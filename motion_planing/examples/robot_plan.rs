//! Local live viewer and offline export; not the unconfirmed course service/action API.
#[path = "support/serialize.rs"]
mod serialize;
use motion_planning::{
    collision::evaluate_pose,
    fixtures::{arm_planning_demo, mixed_planning_demo},
    motion::{PlanRequest, PlanarState, PlanningSession},
    search::{PlannerConfig, Status},
};
use serialize::{numbers, quoted};
use std::{
    error::Error,
    fmt::Write as FmtWrite,
    fs,
    io::{Read, Write},
    net::{TcpListener, TcpStream},
    num::NonZeroUsize,
    path::PathBuf,
    time::Duration,
};

fn config() -> PlannerConfig {
    PlannerConfig::new(0.4, 2_000_000, 10_000).unwrap()
}
fn app(scene: &str) -> Result<PlanningSession, Box<dyn Error>> {
    let (space, start) = match scene {
        "arm" => arm_planning_demo()?,
        "mixed" => mixed_planning_demo()?,
        _ => return Err("scene must be arm or mixed".into()),
    };
    Ok(PlanningSession::new(space, start)?)
}

fn snapshot(session: &PlanningSession, scene: &str, seed: u64) -> Result<String, Box<dyn Error>> {
    let space = session.space();
    let robot = space.robot();
    let world = space.world();
    let mut out=format!("{{\"version\":1,\"scene\":{},\"seed\":\"{seed}\",\"step\":0.4,\"edge_resolution\":{},\"tick_budget\":128,\"max_work\":2000000,\"max_nodes\":10000,\"root\":{},\"base_from_model\":{},\"ranges\":[",
        quoted(scene),space.edge_resolution(),robot.root(),numbers(&robot.base_from_model().matrix()));
    for (i, r) in space.ranges().iter().enumerate() {
        if i > 0 {
            out.push(',');
        }
        write!(out, "[{},{}]", r.min(), r.max())?;
    }
    let bounds = world.base_bounds();
    write!(
        out,
        "],\"base_bounds\":{{\"min\":[{},{}],\"max\":[{},{}]}},\"obstacles\":[",
        bounds.min().x(),
        bounds.min().z(),
        bounds.max().x(),
        bounds.max().z()
    )?;
    for (i, s) in world.obstacles().iter().enumerate() {
        if i > 0 {
            out.push(',');
        }
        write!(
            out,
            "{{\"center\":{},\"radius\":{}}}",
            numbers(&s.center()),
            s.radius()
        )?;
    }
    out.push_str("],\"links\":[");
    for (i, l) in robot.links().iter().enumerate() {
        if i > 0 {
            out.push(',');
        }
        write!(out, "{{\"name\":{},\"bounds\":", quoted(l.name()))?;
        if let Some(b) = l.bounds() {
            write!(
                out,
                "{{\"min\":{},\"max\":{}}}",
                numbers(&b.min()),
                numbers(&b.max())
            )?;
        } else {
            out.push_str("null");
        }
        out.push('}');
    }
    write!(
        out,
        "],\"traversal\":{:?},\"movable\":{:?},\"joints\":[",
        robot.traversal(),
        robot.movable_joints()
    )?;
    for (i, j) in robot.joints().iter().enumerate() {
        if i > 0 {
            out.push(',');
        }
        write!(out,"{{\"name\":{},\"parent\":{},\"child\":{},\"kind\":\"{:?}\",\"axis\":{},\"origin\":{}}}",quoted(j.name()),j.parent(),j.child(),j.kind(),numbers(&j.axis()),numbers(&j.origin().matrix()))?;
    }
    let current = PlanarState::from_configuration(session.displayed())?;
    let evaluation = evaluate_pose(robot, session.displayed(), world)?;
    write!(
        out,
        "],\"current\":{},\"collision\":",
        numbers(current.values())
    )?;
    if let Some(hit) = evaluation.collision {
        write!(out, "{}", hit.link)?;
    } else {
        out.push_str("null");
    }
    out.push_str(",\"transforms\":[");
    for (i, t) in evaluation.frames.iter().enumerate() {
        if i > 0 {
            out.push(',');
        }
        out.push_str(&numbers(&t.matrix()));
    }
    out.push_str("],\"planner\":");
    if let Some(p) = session.planner() {
        let stats = p.statistics();
        write!(out,"{{\"status\":\"{:?}\",\"phase\":\"{:?}\",\"work\":{},\"samples\":{},\"swaps\":{},\"trees\":[",p.status(),p.phase(),stats.work,stats.samples,stats.swaps)?;
        for (i, tree) in p.trees().iter().enumerate() {
            if i > 0 {
                out.push(',');
            }
            write!(out, "{{\"root\":\"{:?}\",\"nodes\":[", tree.root())?;
            for (j, node) in tree.nodes().iter().enumerate() {
                if j > 0 {
                    out.push(',');
                }
                let parent = node
                    .parent()
                    .map_or_else(|| "null".into(), |n| n.to_string());
                write!(
                    out,
                    "{{\"point\":{},\"parent\":{parent}}}",
                    numbers(node.state().values())
                )?;
            }
            out.push_str("]}");
        }
        out.push_str("]}");
    } else {
        out.push_str("null");
    }
    write!(
        out,
        ",\"traversal_index\":{},\"motion_plan\":",
        session.traversal_index()
    )?;
    if let Some(path) = session.motion_plan() {
        out.push('[');
        for (i, state) in path.iter().enumerate() {
            if i > 0 {
                out.push(',');
            }
            out.push_str(&numbers(state.values()));
        }
        out.push(']');
    } else {
        out.push_str("null");
    }
    out.push('}');
    Ok(out)
}

fn read_request(stream: &mut TcpStream) -> Result<(String, String, String), Box<dyn Error>> {
    stream.set_read_timeout(Some(Duration::from_secs(2)))?;
    let mut bytes = Vec::new();
    let mut chunk = [0u8; 1024];
    let end = loop {
        let n = stream.read(&mut chunk)?;
        if n == 0 {
            return Err("incomplete request".into());
        }
        bytes.extend_from_slice(&chunk[..n]);
        if let Some(i) = bytes.windows(4).position(|x| x == b"\r\n\r\n") {
            if i > 8192 {
                return Err("header too large".into());
            }
            break i + 4;
        }
        if bytes.len() > 8192 {
            return Err("header too large".into());
        }
    };
    let headers = std::str::from_utf8(&bytes[..end])?;
    let mut lines = headers.lines();
    let fields: Vec<_> = lines
        .next()
        .ok_or("missing request line")?
        .split_whitespace()
        .collect();
    if fields.len() != 3 {
        return Err("invalid request line".into());
    }
    let method = fields[0].to_owned();
    let route = fields[1].to_owned();
    let mut length = None;
    for line in lines {
        if let Some((name, value)) = line.split_once(':') {
            if name.eq_ignore_ascii_case("transfer-encoding") {
                return Err("transfer encoding not supported".into());
            }
            if name.eq_ignore_ascii_case("content-length") {
                if length.is_some() {
                    return Err("duplicate length".into());
                }
                length = Some(value.trim().parse::<usize>()?);
            }
        }
    }
    let length = length.unwrap_or(0);
    if length > 65536 {
        return Err("body too large".into());
    }
    if bytes.len() - end > length {
        return Err("unexpected trailing data".into());
    }
    while bytes.len() - end < length {
        let remaining = length - (bytes.len() - end);
        let n = stream.read(&mut chunk[..remaining.min(1024)])?;
        if n == 0 {
            return Err("incomplete body".into());
        }
        bytes.extend_from_slice(&chunk[..n]);
    }
    Ok((
        method,
        route,
        std::str::from_utf8(&bytes[end..])?.to_owned(),
    ))
}
fn respond(stream: &mut TcpStream, status: u16, body: &str, mime: &str) -> std::io::Result<()> {
    let reason = match status {
        200 => "OK",
        400 => "Bad Request",
        404 => "Not Found",
        409 => "Conflict",
        _ => "Internal Server Error",
    };
    write!(stream,"HTTP/1.1 {status} {reason}\r\nContent-Type: {mime}; charset=utf-8\r\nContent-Length: {}\r\nCache-Control: no-store\r\nConnection: close\r\n\r\n{body}",body.len())
}
fn serve(port: u16, scene: &str) -> Result<(), Box<dyn Error>> {
    let mut session = app(scene)?;
    let initial = session.displayed().clone();
    let mut seed = 42;
    let listener = TcpListener::bind(("127.0.0.1", port))?;
    println!("LISTENING http://{}", listener.local_addr()?);
    std::io::stdout().flush()?;
    for stream in listener.incoming() {
        let mut stream = stream?;
        stream.set_write_timeout(Some(Duration::from_secs(2)))?;
        let result = (|| -> Result<(u16, String, &'static str), Box<dyn Error>> {
            let (method, route, body) = read_request(&mut stream)?;
            if method == "GET" && route == "/" {
                return Ok((
                    200,
                    include_str!("../viewer/robot_plan.html").into(),
                    "text/html",
                ));
            }
            match (method.as_str(), route.as_str()) {
                ("GET", "/state") => (),
                ("POST", "/tick") => {
                    session.tick(NonZeroUsize::new(128).unwrap());
                }
                ("POST", "/plan") => {
                    let requested = body.trim().parse::<u64>()?;
                    if session.request_plan(requested, config())? == PlanRequest::Busy {
                        return Ok((
                            409,
                            "{\"error\":\"A plan is already running\"}".into(),
                            "application/json",
                        ));
                    }
                    seed = requested;
                }
                ("POST", "/pose") => {
                    let values = body
                        .split(',')
                        .map(str::parse::<f64>)
                        .collect::<Result<Vec<_>, _>>()?;
                    let state = PlanarState::new(values)?;
                    let q = session.space().configuration(&state)?;
                    session.set_displayed(q)?;
                }
                ("POST", "/initial") => session.set_displayed(initial.clone())?,
                ("POST", "/next") | ("POST", "/previous") => {
                    if !session.step_path(route == "/next")? {
                        return Ok((
                            409,
                            "{\"error\":\"No completed motion plan\"}".into(),
                            "application/json",
                        ));
                    }
                }
                _ => {
                    return Ok((
                        404,
                        "{\"error\":\"Unknown local route\"}".into(),
                        "application/json",
                    ))
                }
            }
            Ok((200, snapshot(&session, scene, seed)?, "application/json"))
        })();
        let (status, body, mime) = result.unwrap_or_else(|e| {
            (
                400,
                format!("{{\"error\":{}}}", quoted(&e.to_string())),
                "application/json",
            )
        });
        // A disconnected local client must not terminate the demo runtime.
        if let Err(e) = respond(&mut stream, status, &body, mime) {
            eprintln!("local response: {e}");
        }
    }
    Ok(())
}
fn main() -> Result<(), Box<dyn Error>> {
    let args: Vec<_> = std::env::args().skip(1).collect();
    match args.first().map(String::as_str) {
        Some("--serve") if (2..=3).contains(&args.len()) => {
            serve(args[1].parse()?, args.get(2).map_or("arm", String::as_str))
        }
        Some("--export") if args.len() == 4 => {
            let seed = args[1].parse::<u64>()?;
            let scene = &args[2];
            let output = PathBuf::from(&args[3]);
            let mut session = app(scene)?;
            session.request_plan(seed, config())?;
            let mut ticks = Vec::new();
            while session.planner().unwrap().status() == Status::Running {
                let r = session.tick(NonZeroUsize::new(128).unwrap()).unwrap();
                ticks.push(format!(
                    "{{\"work\":{},\"status\":\"{:?}\",\"phase\":\"{:?}\"}}",
                    r.work, r.status, r.phase
                ));
            }
            let mut data = snapshot(&session, scene, seed)?;
            data.pop();
            write!(data, ",\"ticks\":[{}]}}", ticks.join(","))?;
            if let Some(parent) = output.parent().filter(|p| !p.as_os_str().is_empty()) {
                fs::create_dir_all(parent)?;
            }
            fs::write(&output, data)?;
            println!(
                "status={:?} seed={seed} scene={scene} work={} path_nodes={} output={}",
                session.planner().unwrap().status(),
                session.planner().unwrap().statistics().work,
                session.motion_plan().map_or(0, |p| p.len()),
                output.display()
            );
            Ok(())
        }
        _ => Err(
            "usage: robot_plan --serve PORT [arm|mixed] | --export SEED arm|mixed output.json"
                .into(),
        ),
    }
}
