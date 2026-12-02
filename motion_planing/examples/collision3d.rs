//! Discrete interactive pose gallery. All FK/collision results are computed in Rust.
use motion_planning::{collision::evaluate_pose, fixtures::collision_demo, robot::Configuration};
use std::{error::Error, fmt::Write, fs, path::PathBuf};

fn numbers(values: &[f64]) -> String {
    format!(
        "[{}]",
        values
            .iter()
            .map(f64::to_string)
            .collect::<Vec<_>>()
            .join(",")
    )
}

fn main() -> Result<(), Box<dyn Error>> {
    let mut args = std::env::args().skip(1);
    let output = PathBuf::from(
        args.next()
            .unwrap_or_else(|| "output/collision3d.html".into()),
    );
    if args.next().is_some() || output.extension().and_then(|x| x.to_str()) != Some("html") {
        return Err("usage: collision3d [output.html]".into());
    }
    let (robot, world) = collision_demo()?;
    let xs: Vec<_> = (0..9).map(|i| f64::from(i) * 0.25 - 1.).collect();
    let angles: Vec<_> = (0..13)
        .map(|i| f64::from(i) * std::f64::consts::PI / 12. - std::f64::consts::FRAC_PI_2)
        .collect();
    let extensions: Vec<_> = (0..5).map(|i| f64::from(i) * 0.2).collect();
    let mut data=format!("{{\"version\":1,\"xs\":{},\"angles\":{},\"extensions\":{},\"base_bounds\":{{\"min\":[{},{}],\"max\":[{},{}]}},\"obstacles\":[",
        numbers(&xs),numbers(&angles),numbers(&extensions),world.base_bounds().min().x(),world.base_bounds().min().z(),world.base_bounds().max().x(),world.base_bounds().max().z());
    for (i, sphere) in world.obstacles().iter().enumerate() {
        if i > 0 {
            data.push(',');
        }
        write!(
            data,
            "{{\"center\":{},\"radius\":{}}}",
            numbers(&sphere.center()),
            sphere.radius()
        )?;
    }
    data.push_str("],\"links\":[");
    for (i, link) in robot.links().iter().enumerate() {
        if i > 0 {
            data.push(',');
        }
        // All fixture labels are internal ASCII strings, never caller-supplied script content.
        write!(data, "{{\"name\":\"{}\",\"bounds\":", link.name())?;
        if let Some(bounds) = link.bounds() {
            write!(
                data,
                "{{\"min\":{},\"max\":{}}}",
                numbers(&bounds.min()),
                numbers(&bounds.max())
            )?;
        } else {
            data.push_str("null");
        }
        data.push('}');
    }
    write!(data, "],\"traversal\":{:?},\"joints\":[", robot.traversal())?;
    for (i, joint) in robot.joints().iter().enumerate() {
        if i > 0 {
            data.push(',');
        }
        write!(data,"{{\"name\":\"{}\",\"parent\":{},\"child\":{},\"kind\":\"{:?}\",\"axis\":{},\"origin\":{}}}",
            joint.name(),joint.parent(),joint.child(),joint.kind(),numbers(&joint.axis()),numbers(&joint.origin().matrix()))?;
    }
    write!(
        data,
        "],\"movable\":{:?},\"frames\":[",
        robot.movable_joints()
    )?;
    let mut first = true;
    let mut hits = 0;
    for &x in &xs {
        for &angle in &angles {
            for &extension in &extensions {
                let q = Configuration::planar(x, 0., 0., vec![angle, 0.35, extension])?;
                let evaluation = evaluate_pose(&robot, &q, &world)?;
                if !first {
                    data.push(',');
                }
                first = false;
                write!(
                    data,
                    "{{\"base\":{},\"positions\":{},\"collision\":",
                    numbers(&q.base().matrix()),
                    numbers(q.positions())
                )?;
                if let Some(hit) = evaluation.collision {
                    write!(data, "{}", hit.link)?;
                    hits += 1;
                } else {
                    data.push_str("null");
                }
                data.push_str(",\"transforms\":[");
                for (i, transform) in evaluation.frames.iter().enumerate() {
                    if i > 0 {
                        data.push(',');
                    }
                    data.push_str(&numbers(&transform.matrix()));
                }
                data.push_str("]}");
            }
        }
    }
    data.push_str("]}");
    if let Some(parent) = output.parent().filter(|p| !p.as_os_str().is_empty()) {
        fs::create_dir_all(parent)?;
    }
    fs::write(output.with_extension("json"), &data)?;
    fs::write(
        &output,
        include_str!("../viewer/collision3d.html").replace("/*COLLISION_DATA*/null", &data),
    )?;
    println!(
        "poses={} colliding={hits} free={} links={} dofs={}",
        xs.len() * angles.len() * extensions.len(),
        xs.len() * angles.len() * extensions.len() - hits,
        robot.links().len(),
        robot.movable_joints().len()
    );
    println!(
        "viewer={}\ntrace={}",
        output.display(),
        output.with_extension("json").display()
    );
    Ok(())
}
