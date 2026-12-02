//! Robot-world collision at a supplied pose. Queries never mutate model/config/view.

use crate::{
    geometry::{Bounds2, Point2},
    math3::{finite, MathError, RigidTransform, Vector3},
    robot::{Configuration, Robot, RobotError},
};

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Sphere {
    center: Vector3,
    radius: f64,
}
impl Sphere {
    pub fn new(center: Vector3, radius: f64) -> Result<Self, MathError> {
        finite(center)?;
        if !radius.is_finite() || radius < 0. {
            return Err(MathError::InvalidRadius);
        }
        Ok(Self { center, radius })
    }
    pub fn center(self) -> Vector3 {
        self.center
    }
    pub fn radius(self) -> f64 {
        self.radius
    }
}

#[derive(Clone, Debug)]
pub struct World3 {
    base_bounds: Bounds2,
    obstacles: Vec<Sphere>,
}
impl World3 {
    /// Ground-plane boundary applies to BASE X/Z only, not every link or base Y.
    pub fn new(base_bounds: Bounds2, obstacles: Vec<Sphere>) -> Self {
        Self {
            base_bounds,
            obstacles,
        }
    }
    pub fn base_bounds(&self) -> Bounds2 {
        self.base_bounds
    }
    pub fn obstacles(&self) -> &[Sphere] {
        &self.obstacles
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum CollisionKind {
    BaseBoundary,
    Sphere { obstacle: usize },
}
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct CollisionHit {
    pub link: usize,
    pub kind: CollisionKind,
}
#[derive(Clone, Debug)]
pub struct PoseEvaluation {
    pub frames: Vec<RigidTransform>,
    pub collision: Option<CollisionHit>,
}

pub fn evaluate_pose(
    robot: &Robot,
    q: &Configuration,
    world: &World3,
) -> Result<PoseEvaluation, RobotError> {
    let frames = robot.forward_kinematics(q)?; // Validate the whole pose even for a base-boundary hit.
    let position = q.base().position();
    let point = Point2::new(position[0], position[2]).expect("validated rigid base");
    let mut collision = None;
    if !world.base_bounds.contains(point) {
        collision = Some(CollisionHit {
            link: robot.root(),
            kind: CollisionKind::BaseBoundary,
        });
    } else {
        'links: for &link in robot.traversal() {
            let Some(bounds) = robot.links()[link].bounds() else {
                continue;
            };
            for (obstacle, sphere) in world.obstacles.iter().enumerate() {
                let center = frames[link].inverse_transform_point(sphere.center)?;
                if bounds.intersects_sphere(center, sphere.radius)? {
                    collision = Some(CollisionHit {
                        link,
                        kind: CollisionKind::Sphere { obstacle },
                    });
                    break 'links;
                }
            }
        }
    }
    Ok(PoseEvaluation { frames, collision })
}

pub fn pose_is_collision(
    robot: &Robot,
    q: &Configuration,
    world: &World3,
) -> Result<Option<CollisionHit>, RobotError> {
    Ok(evaluate_pose(robot, q, world)?.collision)
}
