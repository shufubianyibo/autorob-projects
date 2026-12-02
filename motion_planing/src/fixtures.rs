//! Constructed local fixtures, not course robot files or a URDF importer.
use crate::{
    collision::{Sphere, World3},
    geometry::{Bounds2, Point2},
    math3::{Aabb3, RigidTransform as T},
    robot::{Configuration, Joint, JointKind as K, Link, Robot, RobotError},
};
use std::f64::consts::FRAC_PI_2;

pub fn collision_demo() -> Result<(Robot, World3), RobotError> {
    let upper = Aabb3::from_geometry(
        Aabb3::new([-0.6, -0.1, -0.1], [0.6, 0.1, 0.1])?,
        [1.; 3],
        T::translation([0.6, 0., 0.])?,
    )?;
    let links = vec![
        Link::new(
            "base",
            Some(Aabb3::new([-0.22, 0., -0.22], [0.22, 0.35, 0.22])?),
        ),
        Link::new("upper_arm", Some(upper)),
        Link::new(
            "forearm",
            Some(Aabb3::new([0., -0.09, -0.09], [0.9, 0.09, 0.09])?),
        ),
        Link::new(
            "sliding_tool",
            Some(Aabb3::new([-0.05, -0.14, -0.14], [0.3, 0.14, 0.14])?),
        ),
        Link::new("fixed_side_link", Some(Aabb3::new([-0.1; 3], [0.1; 3])?)),
    ];
    let joints = vec![
        Joint::new(
            "shoulder_y",
            0,
            1,
            K::Revolute,
            T::translation([0., 0.55, 0.])?,
            [0., 2., 0.],
            Some((-FRAC_PI_2, FRAC_PI_2)),
        )?,
        Joint::new(
            "elbow_z",
            1,
            2,
            K::Continuous,
            T::translation([1.2, 0., 0.])?,
            [0., 0., 1.],
            None,
        )?,
        Joint::new(
            "tool_extension",
            2,
            3,
            K::Prismatic,
            T::translation([0.9, 0., 0.])?,
            [1., 0., 0.],
            Some((0., 0.8)),
        )?,
        Joint::new(
            "side_mount",
            0,
            4,
            K::Fixed,
            T::translation([-0.5, 0.25, 0.])?,
            [0.; 3],
            None,
        )?,
    ];
    let robot = Robot::new(links, joints, T::identity())?;
    let bounds =
        Bounds2::new(Point2::new(-2., -2.).unwrap(), Point2::new(2., 2.).unwrap()).unwrap();
    let world = World3::new(bounds, vec![Sphere::new([1.55, 0.7, 0.], 0.28)?]);
    Ok((robot, world))
}

/// Arm-required route: X must cross -1 while Z/yaw are locked. A straight arm
/// hits the sphere there, so it must fold and later return to exact zero.
pub fn arm_planning_demo(
) -> Result<(crate::motion::RobotSpace, Configuration), crate::motion::MotionError> {
    use crate::motion::{Interval as I, RobotSpace};
    let robot = Robot::new(
        vec![
            Link::new(
                "base",
                Some(Aabb3::new([-0.08, 0., -0.08], [0.08, 0.16, 0.08]).map_err(RobotError::from)?),
            ),
            Link::new(
                "folding_arm",
                Some(Aabb3::new([-0.04, -0.04, 0.], [0.04, 0.04, 1.25]).map_err(RobotError::from)?),
            ),
        ],
        vec![Joint::new(
            "fold_y",
            0,
            1,
            K::Revolute,
            T::translation([0., 0.5, 0.]).map_err(RobotError::from)?,
            [0., 1., 0.],
            Some((0., FRAC_PI_2)),
        )?],
        T::identity(),
    )?;
    let bounds = Bounds2::new(
        Point2::new(-2.5, -0.25).unwrap(),
        Point2::new(0.5, 0.25).unwrap(),
    )
    .unwrap();
    let world = World3::new(
        bounds,
        vec![Sphere::new([-1., 0.5, 1.15], 0.18).map_err(RobotError::from)?],
    );
    let ranges = vec![
        I::new(-2., 0.)?,
        I::new(0., 0.)?,
        I::new(0., 0.)?,
        I::new(0., FRAC_PI_2)?,
    ];
    let space = RobotSpace::new(robot, world, ranges, 0.05)?;
    Ok((space, Configuration::planar(-2., 0., 0., vec![0.])?))
}

pub fn mixed_planning_demo(
) -> Result<(crate::motion::RobotSpace, Configuration), crate::motion::MotionError> {
    use crate::motion::{Interval as I, RobotSpace};
    let (robot, old_world) = collision_demo()?;
    let world = World3::new(
        old_world.base_bounds(),
        vec![Sphere::new([0.8, 0.55, 0.6], 0.2).map_err(RobotError::from)?],
    );
    let ranges = RobotSpace::model_ranges(
        &robot,
        &world,
        I::new(-std::f64::consts::PI, std::f64::consts::PI)?,
        &[I::new(-std::f64::consts::PI, std::f64::consts::PI)?],
    )?;
    let space = RobotSpace::new(robot, world, ranges, 0.05)?;
    Ok((
        space,
        Configuration::planar(-1., 0.5, 0.2, vec![-0.7, 0.35, 0.2])?,
    ))
}
