//! Full configuration-space adapter and request/playback state for RRT-Connect.
use crate::{
    collision::{pose_is_collision, World3},
    math3::RigidTransform,
    robot::{Configuration, Robot, RobotError},
    sampling::Sampler,
    search::{
        EdgeProgress, Engine, Phase, PlannerConfig, SearchSpace, Statistics, Status, TickReport,
        Tree,
    },
};
use std::{fmt, num::NonZeroUsize};

#[derive(Clone, Debug, PartialEq, Eq)]
pub enum MotionError {
    Ranges,
    Resolution,
    State,
    NonPlanar,
    InvalidStart,
    InvalidGoal,
    Robot(RobotError),
}
impl From<RobotError> for MotionError {
    fn from(e: RobotError) -> Self {
        Self::Robot(e)
    }
}
impl fmt::Display for MotionError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
  Self::Ranges=>f.write_str("sampling ranges must match every DOF and fit world/model limits"),
  Self::Resolution=>f.write_str("edge resolution must be finite in [0.0001, 1]"),
  Self::State=>f.write_str("configuration has invalid dimension, nonfinite values, or values outside search ranges"),
  Self::NonPlanar=>f.write_str("base must have zero Y translation and zero rotations about X/Z"),
  Self::InvalidStart=>f.write_str("start configuration is in collision or outside search ranges"),
  Self::InvalidGoal=>f.write_str("all-zero home is invalid, outside ranges/limits, or in collision"),
  Self::Robot(e)=>e.fmt(f),
 }
    }
}
impl std::error::Error for MotionError {}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Interval {
    min: f64,
    max: f64,
}
impl Interval {
    pub fn new(min: f64, max: f64) -> Result<Self, MotionError> {
        if !min.is_finite() || !max.is_finite() || min > max || !(max - min).is_finite() {
            return Err(MotionError::Ranges);
        }
        Ok(Self { min, max })
    }
    pub fn min(self) -> f64 {
        self.min
    }
    pub fn max(self) -> f64 {
        self.max
    }
    pub fn contains(self, x: f64) -> bool {
        x.is_finite() && self.min <= x && x <= self.max
    }
}

/// Exactly [base_x, base_z, rotation_about_world_y, all movable joints...].
#[derive(Clone, Debug, PartialEq)]
pub struct PlanarState {
    values: Vec<f64>,
}
impl PlanarState {
    pub fn new(values: Vec<f64>) -> Result<Self, MotionError> {
        if values.len() < 3 || !values.iter().all(|v| v.is_finite()) {
            return Err(MotionError::State);
        }
        Ok(Self { values })
    }
    pub fn values(&self) -> &[f64] {
        &self.values
    }
    pub fn from_configuration(q: &Configuration) -> Result<Self, MotionError> {
        let m = q.base().matrix();
        if m[13] != 0. || m[1] != 0. || m[4] != 0. || m[6] != 0. || m[9] != 0. || m[5] != 1. {
            return Err(MotionError::NonPlanar);
        }
        let mut values = vec![m[12], m[14], m[8].atan2(m[0])];
        values.extend_from_slice(q.positions());
        Self::new(values)
    }
}

#[derive(Clone, Debug)]
pub struct RobotSpace {
    robot: Robot,
    world: World3,
    ranges: Vec<Interval>,
    resolution: f64,
}
impl RobotSpace {
    pub fn model_ranges(
        robot: &Robot,
        world: &World3,
        yaw: Interval,
        continuous: &[Interval],
    ) -> Result<Vec<Interval>, MotionError> {
        let bounds = world.base_bounds();
        let mut out = vec![
            Interval::new(bounds.min().x(), bounds.max().x())?,
            Interval::new(bounds.min().z(), bounds.max().z())?,
            yaw,
        ];
        let mut cursor = 0;
        for &index in robot.movable_joints() {
            let joint = &robot.joints()[index];
            if let Some((lo, hi)) = joint.limits() {
                out.push(Interval::new(lo, hi)?);
            } else {
                let range = *continuous.get(cursor).ok_or(MotionError::Ranges)?;
                cursor += 1;
                out.push(range);
            }
        }
        if cursor != continuous.len() {
            return Err(MotionError::Ranges);
        }
        Ok(out)
    }
    pub fn new(
        robot: Robot,
        world: World3,
        ranges: Vec<Interval>,
        resolution: f64,
    ) -> Result<Self, MotionError> {
        if !resolution.is_finite() || !(0.0001..=1.).contains(&resolution) {
            return Err(MotionError::Resolution);
        }
        if ranges.len() != 3 + robot.movable_joints().len() {
            return Err(MotionError::Ranges);
        }
        let bounds = world.base_bounds();
        for (range, (lo, hi)) in ranges[..2].iter().zip([
            (bounds.min().x(), bounds.max().x()),
            (bounds.min().z(), bounds.max().z()),
        ]) {
            if range.min < lo || range.max > hi {
                return Err(MotionError::Ranges);
            }
        }
        for (&joint, range) in robot.movable_joints().iter().zip(&ranges[3..]) {
            if let Some((lo, hi)) = robot.joints()[joint].limits() {
                if range.min < lo || range.max > hi {
                    return Err(MotionError::Ranges);
                }
            }
        }
        if !ranges
            .iter()
            .fold(0f64, |d, r| d.hypot(r.max - r.min))
            .is_finite()
        {
            return Err(MotionError::Ranges);
        }
        Ok(Self {
            robot,
            world,
            ranges,
            resolution,
        })
    }
    pub fn robot(&self) -> &Robot {
        &self.robot
    }
    pub fn world(&self) -> &World3 {
        &self.world
    }
    pub fn ranges(&self) -> &[Interval] {
        &self.ranges
    }
    pub fn edge_resolution(&self) -> f64 {
        self.resolution
    }
    pub fn validate(&self, state: &PlanarState) -> Result<(), MotionError> {
        if state.values.len() != self.ranges.len()
            || !self
                .ranges
                .iter()
                .zip(&state.values)
                .all(|(r, &v)| r.contains(v))
        {
            return Err(MotionError::State);
        }
        Ok(())
    }
    pub fn configuration(&self, state: &PlanarState) -> Result<Configuration, MotionError> {
        self.validate(state)?;
        Ok(Configuration::planar(
            state.values[0],
            state.values[1],
            state.values[2],
            state.values[3..].to_vec(),
        )?)
    }
    pub fn is_free(&self, state: &PlanarState) -> Result<bool, MotionError> {
        let q = self.configuration(state)?;
        Ok(pose_is_collision(&self.robot, &q, &self.world)?.is_none())
    }
    pub fn distance(&self, a: &PlanarState, b: &PlanarState) -> Result<f64, MotionError> {
        self.validate(a)?;
        self.validate(b)?;
        Ok(distance(a, b))
    }
    pub fn interpolate(
        &self,
        a: &PlanarState,
        b: &PlanarState,
        t: f64,
    ) -> Result<PlanarState, MotionError> {
        self.validate(a)?;
        self.validate(b)?;
        if !t.is_finite() || !(0. ..=1.).contains(&t) {
            return Err(MotionError::State);
        }
        let q = if t == 0. {
            a.clone()
        } else if t == 1. {
            b.clone()
        } else {
            PlanarState::new(
                a.values
                    .iter()
                    .zip(&b.values)
                    .map(|(&a, &b)| (b - a).mul_add(t, a))
                    .collect(),
            )?
        };
        self.validate(&q)?;
        Ok(q)
    }
}
fn distance(a: &PlanarState, b: &PlanarState) -> f64 {
    a.values
        .iter()
        .zip(&b.values)
        .fold(0f64, |d, (&a, &b)| d.hypot(b - a))
}

struct PoseTask {
    q: Configuration,
    frames: Vec<RigidTransform>,
    link: usize,
    obstacle: usize,
    computed: bool,
}
impl PoseTask {
    fn new(space: &RobotSpace, q: Configuration) -> Result<Self, MotionError> {
        space.robot.validate_configuration(&q)?;
        Ok(Self {
            q,
            frames: vec![RigidTransform::identity(); space.robot.links().len()],
            link: 0,
            obstacle: 0,
            computed: false,
        })
    }
    fn advance(&mut self, space: &RobotSpace) -> EdgeProgress {
        let Some(&link) = space.robot.traversal().get(self.link) else {
            return EdgeProgress::Free;
        };
        if !self.computed {
            match space.robot.link_transform(&self.q, &self.frames, link) {
                Ok(t) => self.frames[link] = t,
                Err(_) => return EdgeProgress::Failed,
            }
            self.computed = true;
            return EdgeProgress::Running;
        }
        if let (Some(bounds), Some(sphere)) = (
            space.robot.links()[link].bounds(),
            space.world.obstacles().get(self.obstacle),
        ) {
            let result = self.frames[link]
                .inverse_transform_point(sphere.center())
                .and_then(|c| bounds.intersects_sphere(c, sphere.radius()));
            self.obstacle += 1;
            return match result {
                Ok(true) => EdgeProgress::Blocked,
                Ok(false) => EdgeProgress::Running,
                Err(_) => EdgeProgress::Failed,
            };
        }
        self.link += 1;
        self.obstacle = 0;
        self.computed = false;
        EdgeProgress::Running
    }
}

pub struct RobotEdge {
    from: PlanarState,
    to: PlanarState,
    segments: usize,
    index: usize,
    pose: Option<PoseTask>,
}
impl SearchSpace for RobotSpace {
    type Point = PlanarState;
    type Edge = RobotEdge;
    fn sample(&self, rng: &mut Sampler) -> PlanarState {
        PlanarState {
            values: self
                .ranges
                .iter()
                .map(|r| (r.max - r.min).mul_add(rng.unit(), r.min))
                .collect(),
        }
    }
    fn distance(&self, a: &PlanarState, b: &PlanarState) -> f64 {
        distance(a, b)
    }
    fn steer(&self, a: &PlanarState, b: &PlanarState, step: f64) -> Option<PlanarState> {
        let d = distance(a, b);
        if d <= step {
            return Some(b.clone());
        }
        if !d.is_finite() {
            return None;
        }
        let s = step * (1. - 32. * f64::EPSILON);
        let q = PlanarState {
            values: a
                .values
                .iter()
                .zip(&b.values)
                .map(|(&a, &b)| ((b - a) / d).mul_add(s, a))
                .collect(),
        };
        if q == *a || distance(a, &q) > step || self.validate(&q).is_err() {
            None
        } else {
            Some(q)
        }
    }
    fn edge(&self, a: &PlanarState, b: &PlanarState) -> RobotEdge {
        RobotEdge {
            from: a.clone(),
            to: b.clone(),
            segments: (distance(a, b) / self.resolution).ceil().max(1.) as usize,
            index: 1,
            pose: None,
        }
    }
    fn advance_edge(&self, edge: &mut RobotEdge) -> EdgeProgress {
        if let Some(pose) = &mut edge.pose {
            match pose.advance(self) {
                EdgeProgress::Free => {
                    edge.pose = None;
                    edge.index += 1;
                    if edge.index > edge.segments {
                        EdgeProgress::Free
                    } else {
                        EdgeProgress::Running
                    }
                }
                result => result,
            }
        } else {
            let t = edge.index as f64 / edge.segments as f64;
            let result = self
                .interpolate(&edge.from, &edge.to, t)
                .and_then(|s| self.configuration(&s))
                .and_then(|q| PoseTask::new(self, q));
            match result {
                Ok(pose) => {
                    edge.pose = Some(pose);
                    EdgeProgress::Running
                }
                Err(_) => EdgeProgress::Failed,
            }
        }
    }
}

pub struct MotionPlanner {
    engine: Engine<RobotSpace>,
}
impl MotionPlanner {
    pub fn new(
        space: RobotSpace,
        start: Configuration,
        seed: u64,
        config: PlannerConfig,
    ) -> Result<Self, MotionError> {
        let start = PlanarState::from_configuration(&start)?;
        Self::from_state(space, start, seed, config)
    }
    pub fn from_state(
        space: RobotSpace,
        start: PlanarState,
        seed: u64,
        config: PlannerConfig,
    ) -> Result<Self, MotionError> {
        if space.validate(&start).is_err() {
            return Err(MotionError::InvalidStart);
        }
        if !space.is_free(&start)? {
            return Err(MotionError::InvalidStart);
        }
        let goal = PlanarState::new(vec![0.; space.ranges.len()])?;
        if space.validate(&goal).is_err()
            || !space.is_free(&goal).map_err(|_| MotionError::InvalidGoal)?
        {
            return Err(MotionError::InvalidGoal);
        }
        Ok(Self {
            engine: Engine::new(space, start, goal, seed, config),
        })
    }
    pub fn space(&self) -> &RobotSpace {
        self.engine.space()
    }
    pub fn trees(&self) -> &[Tree<PlanarState>; 2] {
        self.engine.trees()
    }
    pub fn path(&self) -> Option<&[PlanarState]> {
        self.engine.path()
    }
    pub fn status(&self) -> Status {
        self.engine.status()
    }
    pub fn phase(&self) -> Phase {
        self.engine.phase()
    }
    pub fn statistics(&self) -> Statistics {
        self.engine.statistics()
    }
    pub fn tick(&mut self, budget: NonZeroUsize) -> TickReport {
        self.engine.tick(budget)
    }
    pub fn cancel(&mut self) {
        self.engine.cancel()
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum PlanRequest {
    Started,
    Busy,
}
pub struct PlanningSession {
    space: RobotSpace,
    displayed: Configuration,
    planner: Option<MotionPlanner>,
    index: usize,
}
impl PlanningSession {
    pub fn new(space: RobotSpace, displayed: Configuration) -> Result<Self, MotionError> {
        space.robot.forward_kinematics(&displayed)?;
        Ok(Self {
            space,
            displayed,
            planner: None,
            index: 0,
        })
    }
    pub fn space(&self) -> &RobotSpace {
        &self.space
    }
    pub fn displayed(&self) -> &Configuration {
        &self.displayed
    }
    pub fn set_displayed(&mut self, q: Configuration) -> Result<(), MotionError> {
        self.space.robot.forward_kinematics(&q)?;
        self.displayed = q;
        Ok(())
    }
    pub fn planner(&self) -> Option<&MotionPlanner> {
        self.planner.as_ref()
    }
    pub fn traversal_index(&self) -> usize {
        self.index
    }
    pub fn motion_plan(&self) -> Option<&[PlanarState]> {
        self.planner.as_ref().and_then(MotionPlanner::path)
    }
    pub fn request_plan(
        &mut self,
        seed: u64,
        config: PlannerConfig,
    ) -> Result<PlanRequest, MotionError> {
        if self
            .planner
            .as_ref()
            .is_some_and(|p| p.status() == Status::Running)
        {
            return Ok(PlanRequest::Busy);
        }
        let planner = MotionPlanner::new(self.space.clone(), self.displayed.clone(), seed, config)?;
        self.planner = Some(planner);
        self.index = 0;
        Ok(PlanRequest::Started)
    }
    pub fn tick(&mut self, budget: NonZeroUsize) -> Option<TickReport> {
        self.planner.as_mut().map(|p| p.tick(budget))
    }
    /// Direct full-configuration assignment. No controller or implicit interpolation.
    pub fn step_path(&mut self, forward: bool) -> Result<bool, MotionError> {
        let Some(path) = self.motion_plan() else {
            return Ok(false);
        };
        let index = if forward {
            (self.index + 1).min(path.len() - 1)
        } else {
            self.index.saturating_sub(1)
        };
        let q = self.space.configuration(&path[index])?;
        self.displayed = q;
        self.index = index;
        Ok(true)
    }
}
