//! Stage 0 smoke runner: emits candidates, not a solution or an action trajectory.

use motion_planning::{sampling::Sampler, world::demo_world};

fn main() -> Result<(), Box<dyn std::error::Error>> {
    let mut args = std::env::args().skip(1);
    let seed = match args.next() {
        Some(value) => value.parse::<u64>()?,
        None => 42,
    };
    if args.next().is_some() {
        return Err("usage: sample2d [u64-seed]".into());
    }
    let world = demo_world();
    let mut sampler = Sampler::new(seed);
    println!("# stage=0 seed={seed} candidates=12; samples only, no planner");
    println!("index,x,z,free");
    for index in 0..12 {
        let point = sampler.sample(world.bounds());
        println!(
            "{index},{:.9},{:.9},{}",
            point.x(),
            point.z(),
            world.is_free(point)
        );
    }
    Ok(())
}
