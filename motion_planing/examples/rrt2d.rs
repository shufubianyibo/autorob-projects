//! Offline trace/view adapter. Planning is Rust; the HTML only replays recorded ticks.

use std::{error::Error, fmt::Write, fs, num::NonZeroUsize, path::PathBuf};

use motion_planning::{
    geometry::{Bounds2, Disk, Point2},
    rrt::{Planner, PlannerConfig, Status},
    world::{demo_world, World2},
};

fn p(x: f64, z: f64) -> Point2 {
    Point2::new(x, z).unwrap()
}
fn point_json(point: Point2) -> String {
    format!("[{},{}]", point.x(), point.z())
}

fn scene(name: &str) -> Result<(World2, Point2, Point2), Box<dyn Error>> {
    let bounds = demo_world().bounds();
    let (world, start, goal) = match name {
        "detour" => (demo_world(), p(-4.0, 0.0), p(4.0, 0.0)),
        "empty" => (World2::new(bounds, vec![]), p(-4.0, 0.0), p(4.0, 0.0)),
        "narrow" => (
            World2::new(
                bounds,
                vec![Disk::new(p(0.0, -3.0), 2.6)?, Disk::new(p(0.0, 3.0), 2.6)?],
            ),
            p(-4.0, 0.0),
            p(4.0, 0.0),
        ),
        "blocked" => (
            World2::new(
                Bounds2::new(p(-1.0, -1.0), p(1.0, 1.0))?,
                vec![Disk::new(p(0.0, 0.0), 1.1)?],
            ),
            p(-0.9, -0.9),
            p(0.9, 0.9),
        ),
        _ => return Err("scene must be detour, empty, narrow, or blocked".into()),
    };
    Ok((world, start, goal))
}

fn frame(planner: &Planner, work: usize) -> String {
    format!(
        "{{\"work\":{work},\"status\":\"{:?}\",\"phase\":\"{:?}\",\"counts\":[{},{}]}}",
        planner.status(),
        planner.phase(),
        planner.trees()[0].nodes().len(),
        planner.trees()[1].nodes().len()
    )
}

fn main() -> Result<(), Box<dyn Error>> {
    let mut args = std::env::args().skip(1);
    let seed = args
        .next()
        .map(|s| s.parse::<u64>())
        .transpose()?
        .unwrap_or(42);
    let scene_name = args.next().unwrap_or_else(|| "detour".into());
    let output = PathBuf::from(args.next().unwrap_or_else(|| "output/rrt2d.html".into()));
    if args.next().is_some() {
        return Err("usage: rrt2d [u64-seed] [scene] [output.html]".into());
    }
    if output.extension().and_then(|s| s.to_str()) != Some("html") {
        return Err("output filename must have an .html extension".into());
    }
    let (world, start, goal) = scene(&scene_name)?;
    let config = PlannerConfig::new(0.5, 300_000, 10_000)?;
    let mut planner = Planner::new(world, start, goal, seed, config)?;
    let tick_budget = NonZeroUsize::new(128).unwrap();
    let mut frames = vec![frame(&planner, 0)];
    while planner.status() == Status::Running {
        let report = planner.tick(tick_budget);
        frames.push(frame(&planner, report.work));
    }
    let mut data = format!("{{\"version\":1,\"seed\":\"{seed}\",\"scene\":\"{scene_name}\",\"step\":{},\"tick_budget\":128,\"max_work\":{},\"max_nodes\":{},\"start\":{},\"goal\":{},",
        config.step_size(), config.work_limit(), config.node_limit(), point_json(start), point_json(goal));
    write!(
        data,
        "\"world\":{{\"min\":{},\"max\":{},\"disks\":[",
        point_json(planner.world().bounds().min()),
        point_json(planner.world().bounds().max())
    )?;
    for (i, disk) in planner.world().obstacles().iter().enumerate() {
        if i > 0 {
            data.push(',');
        }
        write!(
            data,
            "{{\"center\":{},\"radius\":{}}}",
            point_json(disk.center()),
            disk.radius()
        )?;
    }
    data.push_str("]},\"trees\":[");
    for (i, tree) in planner.trees().iter().enumerate() {
        if i > 0 {
            data.push(',');
        }
        write!(data, "{{\"root\":\"{:?}\",\"nodes\":[", tree.root())?;
        for (j, node) in tree.nodes().iter().enumerate() {
            if j > 0 {
                data.push(',');
            }
            let parent = node
                .parent()
                .map_or_else(|| "null".into(), |n| n.to_string());
            write!(
                data,
                "{{\"point\":{},\"parent\":{parent}}}",
                point_json(node.point())
            )?;
        }
        data.push_str("]}");
    }
    data.push_str("],\"path\":");
    if let Some(path) = planner.path() {
        data.push('[');
        for (i, point) in path.iter().enumerate() {
            if i > 0 {
                data.push(',');
            }
            data.push_str(&point_json(*point));
        }
        data.push(']');
    } else {
        data.push_str("null");
    }
    let stats = planner.statistics();
    write!(data, ",\"stats\":{{\"work\":{},\"samples\":{},\"extensions\":{},\"swaps\":{}}},\"frames\":[{}]}}",
        stats.work, stats.samples, stats.extensions, stats.swaps, frames.join(","))?;
    let html = include_str!("../viewer/rrt2d.html").replace("/*TRACE_DATA*/null", &data);
    if let Some(parent) = output.parent().filter(|p| !p.as_os_str().is_empty()) {
        fs::create_dir_all(parent)?;
    }
    fs::write(output.with_extension("json"), &data)?;
    fs::write(&output, html)?;
    println!("status={:?} seed={seed} scene={scene_name} ticks={} work={} swaps={} nodes={} path_nodes={}",
        planner.status(), frames.len() - 1, stats.work, stats.swaps,
        planner.trees().iter().map(|t| t.nodes().len()).sum::<usize>(), planner.path().map_or(0, |p| p.len()));
    println!(
        "viewer={}\ntrace={}",
        output.display(),
        output.with_extension("json").display()
    );
    Ok(())
}
