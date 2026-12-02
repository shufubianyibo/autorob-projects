//! 2D adapter for the shared incremental bidirectional search engine.
pub use crate::search::{
    ExtendStatus, Extension, Limit, Phase, PlannerConfig, PlannerError, Root, Statistics, Status,
    TickReport,
};
use crate::{
    geometry::Point2,
    sampling::Sampler,
    search::{EdgeProgress, Engine, SearchSpace},
    world::World2,
};
use std::num::NonZeroUsize;
pub type Node = crate::search::Node<Point2>;
pub type Tree = crate::search::Tree<Point2>;
fn validate_step(step: f64) -> Result<(), PlannerError> {
    if !step.is_finite() || step <= 0.0 || step > 1.0 {
        Err(PlannerError::InvalidStep)
    } else {
        Ok(())
    }
}

/// None means floating-point resolution cannot represent positive bounded progress.
/// Equal endpoints return the endpoint. Never returns a displacement above `step`.
pub fn steer(from: Point2, target: Point2, step: f64) -> Result<Option<Point2>, PlannerError> {
    validate_step(step)?;
    let distance = from.distance(target);
    if distance <= step {
        return Ok(Some(target));
    }
    if !distance.is_finite() {
        return Ok(None);
    }
    let conservative_step = step * (1.0 - 16.0 * f64::EPSILON);
    let x = ((target.x() - from.x()) / distance).mul_add(conservative_step, from.x());
    let z = ((target.z() - from.z()) / distance).mul_add(conservative_step, from.z());
    let candidate = Point2::new(x, z).expect("finite bounded steering");
    if candidate == from || from.distance(candidate) > step {
        return Ok(None);
    }
    Ok(Some(candidate))
}

struct PlaneSpace {
    world: World2,
}
struct PlaneEdge {
    from: Point2,
    to: Point2,
    obstacle: usize,
    blocked: bool,
}
impl SearchSpace for PlaneSpace {
    type Point = Point2;
    type Edge = PlaneEdge;
    fn sample(&self, rng: &mut Sampler) -> Point2 {
        rng.sample(self.world.bounds())
    }
    fn distance(&self, a: &Point2, b: &Point2) -> f64 {
        a.distance(*b)
    }
    fn steer(&self, a: &Point2, b: &Point2, step: f64) -> Option<Point2> {
        steer(*a, *b, step).expect("validated step")
    }
    fn edge(&self, a: &Point2, b: &Point2) -> PlaneEdge {
        PlaneEdge {
            from: *a,
            to: *b,
            obstacle: 0,
            blocked: !self.world.bounds().contains(*a) || !self.world.bounds().contains(*b),
        }
    }
    fn advance_edge(&self, edge: &mut PlaneEdge) -> EdgeProgress {
        if edge.blocked {
            return EdgeProgress::Blocked;
        }
        if let Some(disk) = self.world.obstacles().get(edge.obstacle) {
            edge.obstacle += 1;
            if disk.intersects_segment(edge.from, edge.to) {
                EdgeProgress::Blocked
            } else {
                EdgeProgress::Running
            }
        } else {
            EdgeProgress::Free
        }
    }
}
pub struct Planner {
    engine: Engine<PlaneSpace>,
}
impl Planner {
    pub fn new(
        world: World2,
        start: Point2,
        goal: Point2,
        seed: u64,
        config: PlannerConfig,
    ) -> Result<Self, PlannerError> {
        if !world.is_free(start) {
            return Err(PlannerError::InvalidStart);
        }
        if !world.is_free(goal) {
            return Err(PlannerError::InvalidGoal);
        }
        Ok(Self {
            engine: Engine::new(PlaneSpace { world }, start, goal, seed, config),
        })
    }
    pub fn world(&self) -> &World2 {
        &self.engine.space().world
    }
    pub fn trees(&self) -> &[Tree; 2] {
        self.engine.trees()
    }
    pub fn status(&self) -> Status {
        self.engine.status()
    }
    pub fn statistics(&self) -> Statistics {
        self.engine.statistics()
    }
    pub fn last_extension(&self) -> Option<Extension> {
        self.engine.last_extension()
    }
    pub fn path(&self) -> Option<&[Point2]> {
        self.engine.path()
    }
    pub fn phase(&self) -> Phase {
        self.engine.phase()
    }
    pub fn tick(&mut self, budget: NonZeroUsize) -> TickReport {
        self.engine.tick(budget)
    }
    pub fn cancel(&mut self) {
        self.engine.cancel()
    }
}
