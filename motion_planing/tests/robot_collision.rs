use motion_planning::{
    collision::{evaluate_pose, pose_is_collision, CollisionKind, Sphere, World3},
    geometry::{Bounds2, Point2},
    math3::{normalized, Aabb3, MathError, RigidTransform as T, Vector3},
    robot::{Configuration, Joint, JointKind as K, Link, Robot, RobotError},
};
use std::f64::consts::{FRAC_PI_2, FRAC_PI_4, PI};

fn near(a: Vector3, b: Vector3) {
    for i in 0..3 {
        assert!((a[i] - b[i]).abs() < 1e-10, "{a:?} != {b:?}");
    }
}
fn box3(min: Vector3, max: Vector3) -> Aabb3 {
    Aabb3::new(min, max).unwrap()
}
fn small() -> Aabb3 {
    box3([-0.05; 3], [0.05; 3])
}
fn ground() -> Bounds2 {
    Bounds2::new(
        Point2::new(-20., -20.).unwrap(),
        Point2::new(20., 20.).unwrap(),
    )
    .unwrap()
}
fn q(base: T, positions: Vec<f64>) -> Configuration {
    Configuration::new(base, positions).unwrap()
}
fn single(bounds: Option<Aabb3>) -> Robot {
    Robot::new(vec![Link::new("base", bounds)], vec![], T::identity()).unwrap()
}

// Root is not index zero, joints are not in traversal order, and a fixed link
// follows each movable branch. DOF order must be branch_slide then shoulder.
fn branched() -> Robot {
    Robot::new(
        ["branch", "tool", "root", "arm", "fixed_branch_tip"]
            .map(|n| Link::new(n, Some(small())))
            .to_vec(),
        vec![
            Joint::new(
                "tool_mount",
                3,
                1,
                K::Fixed,
                T::translation([1., 0., 0.]).unwrap(),
                [0.; 3],
                None,
            )
            .unwrap(),
            Joint::new(
                "branch_slide",
                2,
                0,
                K::Prismatic,
                T::translation([0., 0., 1.]).unwrap(),
                [0., 2., 0.],
                Some((-1., 1.)),
            )
            .unwrap(),
            Joint::new(
                "shoulder",
                2,
                3,
                K::Revolute,
                T::translation([1., 0., 0.]).unwrap(),
                [0., 0., 2.],
                Some((-PI, PI)),
            )
            .unwrap(),
            Joint::new(
                "branch_mount",
                0,
                4,
                K::Fixed,
                T::translation([0., 1., 0.]).unwrap(),
                [0.; 3],
                None,
            )
            .unwrap(),
        ],
        T::identity(),
    )
    .unwrap()
}

#[test]
fn rigid_transform_composition_inverse_and_rpy_have_known_results() {
    let t = T::from_rpy([2., 3., 4.], [0., 0., FRAC_PI_2]).unwrap();
    near(t.transform_point([1., 0., 0.]).unwrap(), [2., 4., 4.]);
    near(
        t.inverse_transform_point([2., 4., 4.]).unwrap(),
        [1., 0., 0.],
    );
    near(
        t.inverse().unwrap().transform_point([2., 4., 4.]).unwrap(),
        [1., 0., 0.],
    );
    let identity = t.compose(t.inverse().unwrap()).unwrap().matrix();
    for (a, b) in identity.iter().zip(T::identity().matrix()) {
        assert!((a - b).abs() < 1e-10);
    }
    let r = T::axis_angle([1., 1., 1.], 2. * PI / 3.).unwrap();
    near(r.transform_point([1., 0., 0.]).unwrap(), [0., 1., 0.]);
    let all = T::from_rpy([0.; 3], [FRAC_PI_2, FRAC_PI_2, FRAC_PI_2]).unwrap();
    // Rx maps Y->Z, Ry maps Z->X, Rz maps X->Y.
    near(all.transform_point([0., 1., 0.]).unwrap(), [0., 1., 0.]);
    near(
        T::planar(2., 3., FRAC_PI_2)
            .unwrap()
            .transform_point([1., 0., 0.])
            .unwrap(),
        [2., 0., 2.],
    );
}

#[test]
fn nonrigid_nonfinite_and_zero_axis_inputs_are_rejected() {
    for index in [0, 4, 15] {
        let mut matrix = T::identity().matrix();
        matrix[index] = 2.;
        assert!(T::from_matrix(matrix).is_err());
    }
    let mut reflected = T::identity().matrix();
    reflected[0] = -1.;
    assert_eq!(T::from_matrix(reflected), Err(MathError::NonRigid));
    let mut nonfinite = T::identity().matrix();
    nonfinite[0] = f64::NAN;
    assert_eq!(T::from_matrix(nonfinite), Err(MathError::NonFinite));
    let mut perspective = T::identity().matrix();
    perspective[3] = 1e-15;
    assert!(T::from_matrix(perspective).is_err());
    assert!(T::translation([f64::NAN, 0., 0.]).is_err());
    assert!(T::axis_angle([0.; 3], 0.).is_err());
    assert!(T::axis_angle([0., 1., 0.], f64::INFINITY).is_err());
    near(normalized([1e300, 0., 0.]).unwrap(), [1., 0., 0.]);
    near(normalized([1e-300, 0., 0.]).unwrap(), [1., 0., 0.]);
    let mut rounded = T::identity().matrix();
    rounded[0] += 1e-12;
    let repaired = T::from_matrix(rounded).unwrap();
    assert_eq!(repaired.matrix(), T::identity().matrix());
}

#[test]
fn geometry_offsets_rotation_and_scale_are_baked_into_link_bounds() {
    let source = box3([0., -1., -0.5], [2., 1., 0.5]);
    let origin = T::from_rpy([1., 2., 3.], [0., 0., FRAC_PI_2]).unwrap();
    let bounds = Aabb3::from_geometry(source, [2., -3., 4.], origin).unwrap();
    near(bounds.min(), [-2., 2., 1.]);
    near(bounds.max(), [4., 6., 5.]);
    assert!(Aabb3::from_geometry(source, [1., 0., 1.], origin).is_err());
    assert!(Aabb3::from_geometry(source, [1., f64::INFINITY, 1.], origin).is_err());
    assert!(Aabb3::new([1.; 3], [0.; 3]).is_err());
    assert!(Aabb3::new([f64::NAN; 3], [0.; 3]).is_err());
    assert!(Aabb3::from_geometry(box3([0.; 3], [f64::MAX; 3]), [2.; 3], T::identity()).is_err());
}

#[test]
fn sphere_box_faces_edges_corners_inside_and_degenerate_geometry() {
    let bounds = box3([-1.; 3], [1.; 3]);
    for (center, radius) in [
        ([0.; 3], 0.),
        ([2., 0., 0.], 1.),
        ([2., 2., 0.], 2f64.sqrt()),
        ([2.; 3], 3f64.sqrt()),
    ] {
        assert!(bounds.intersects_sphere(center, radius).unwrap());
    }
    assert!(!bounds.intersects_sphere([2., 0., 0.], 0.999).unwrap());
    assert!(!bounds.intersects_sphere([3.; 3], 1.).unwrap());
    assert!(box3([0.; 3], [0.; 3])
        .intersects_sphere([0.; 3], 0.)
        .unwrap());
    assert!(bounds.intersects_sphere([f64::NAN; 3], 1.).is_err());
    assert!(bounds.intersects_sphere([0.; 3], -1.).is_err());
    assert!(Sphere::new([0.; 3], f64::INFINITY).is_err());
    assert_eq!(Sphere::new([0.; 3], -1.), Err(MathError::InvalidRadius));
    // Avoid an overflowing squared-distance comparison turning infinity <= infinity true.
    assert!(!box3([0.; 3], [0.; 3])
        .intersects_sphere([1e200; 3], 1e200)
        .unwrap());
}

#[test]
fn full_tree_fk_includes_base_origins_fixed_links_and_raw_prismatic_axis() {
    let robot = branched();
    assert_eq!(robot.root(), 2);
    assert_eq!(robot.traversal(), [2, 0, 4, 3, 1]);
    assert_eq!(robot.movable_joints(), [1, 2]);
    let base = T::planar(10., 5., FRAC_PI_2).unwrap();
    let frames = robot
        .forward_kinematics(&q(base, vec![0.25, FRAC_PI_2]))
        .unwrap();
    near(frames[0].position(), [11., 0.5, 5.]);
    near(frames[4].position(), [11., 1.5, 5.]);
    near(frames[3].position(), [10., 0., 4.]);
    near(frames[1].position(), [10., 1., 4.]);
    near(
        frames[1].transform_point([0., 1., 0.]).unwrap(),
        [10., 1., 5.],
    );
}

#[test]
fn explicit_asset_conversion_maps_z_up_to_y_up() {
    let robot = Robot::new(
        vec![Link::new("root", None), Link::new("tip", None)],
        vec![Joint::new(
            "fixed",
            0,
            1,
            K::Fixed,
            T::translation([0., 0., 2.]).unwrap(),
            [0.; 3],
            None,
        )
        .unwrap()],
        T::axis_angle([1., 0., 0.], -FRAC_PI_2).unwrap(),
    )
    .unwrap();
    let frames = robot
        .forward_kinematics(&q(T::planar(1., 3., FRAC_PI_2).unwrap(), vec![]))
        .unwrap();
    near(frames[1].position(), [1., 2., 3.]);
}

#[test]
fn topology_and_joint_validation_reject_disconnected_cycles_and_duplicate_names() {
    let identity = T::identity();
    let fixed = |name: &str, parent, child| {
        Joint::new(name, parent, child, K::Fixed, identity, [0.; 3], None).unwrap()
    };
    assert!(Robot::new(vec![], vec![], identity).is_err());
    assert!(Robot::new(
        vec![Link::new("same", None), Link::new("same", None)],
        vec![fixed("j", 0, 1)],
        identity
    )
    .is_err());
    let links = || ["a", "b", "c", "d"].map(|n| Link::new(n, None)).to_vec();
    assert!(Robot::new(
        links(),
        vec![fixed("ab", 0, 1), fixed("cd", 2, 3), fixed("dc", 3, 2)],
        identity
    )
    .is_err());
    assert!(Robot::new(
        links(),
        vec![fixed("a", 0, 1), fixed("b", 2, 1), fixed("c", 0, 3)],
        identity
    )
    .is_err());
    assert!(Robot::new(
        links(),
        vec![fixed("a", 0, 1), fixed("a", 0, 2), fixed("c", 0, 3)],
        identity
    )
    .is_err());
    assert!(Joint::new("j", 0, 1, K::Revolute, identity, [0.; 3], Some((-1., 1.))).is_err());
    assert!(Joint::new("j", 0, 1, K::Prismatic, identity, [1., 0., 0.], None).is_err());
    assert!(Joint::new(
        "j",
        0,
        1,
        K::Continuous,
        identity,
        [1., 0., 0.],
        Some((-1., 1.))
    )
    .is_err());
}

#[test]
fn configuration_validation_is_explicit_and_never_clamps() {
    let robot = branched();
    assert_eq!(
        robot.forward_kinematics(&q(T::identity(), vec![0.])).err(),
        Some(RobotError::Configuration)
    );
    let outside = q(T::identity(), vec![2., 0.]);
    assert_eq!(
        robot.forward_kinematics(&outside).err(),
        Some(RobotError::Limit)
    );
    assert_eq!(outside.positions(), [2., 0.]);
    assert!(Configuration::new(T::identity(), vec![f64::NAN]).is_err());
    let continuous = Robot::new(
        vec![Link::new("a", None), Link::new("b", None)],
        vec![Joint::new(
            "spin",
            0,
            1,
            K::Continuous,
            T::identity(),
            [0., 1., 0.],
            None,
        )
        .unwrap()],
        T::identity(),
    )
    .unwrap();
    assert!(continuous
        .forward_kinematics(&q(T::identity(), vec![20. * PI]))
        .is_ok());
}

#[test]
fn rotated_link_test_uses_link_frame_not_world_aabb() {
    let robot = single(Some(box3([-1., -0.1, -0.1], [1., 0.1, 0.1])));
    let pose = q(
        T::from_rpy([2., 0.5, -1.], [0., FRAC_PI_4, 0.]).unwrap(),
        vec![],
    );
    let hit = World3::new(ground(), vec![Sphere::new([1.6, 0.5, -0.6], 0.05).unwrap()]);
    assert_eq!(
        pose_is_collision(&robot, &pose, &hit)
            .unwrap()
            .unwrap()
            .link,
        0
    );
    let clear = World3::new(ground(), vec![Sphere::new([2.6, 0.5, -0.4], 0.05).unwrap()]);
    // This sphere lies inside the rotated link's WORLD AABB, but outside its OBB.
    assert!(pose_is_collision(&robot, &pose, &clear).unwrap().is_none());
}

#[test]
fn moving_a_branch_detects_named_link_and_queries_are_pure() {
    let robot = branched();
    let base = T::planar(10., 5., FRAC_PI_2).unwrap();
    let hit_pose = q(base, vec![0.25, FRAC_PI_2]);
    let snapshot = hit_pose.clone();
    let world = World3::new(ground(), vec![Sphere::new([11., 0.5, 5.], 0.02).unwrap()]);
    let before = robot.forward_kinematics(&hit_pose).unwrap();
    let hit = pose_is_collision(&robot, &hit_pose, &world)
        .unwrap()
        .unwrap();
    assert_eq!(robot.links()[hit.link].name(), "branch");
    assert_eq!(hit.kind, CollisionKind::Sphere { obstacle: 0 });
    assert!(
        pose_is_collision(&robot, &q(base, vec![0., FRAC_PI_2]), &world)
            .unwrap()
            .is_none()
    );
    assert_eq!(hit_pose, snapshot);
    assert_eq!(robot.forward_kinematics(&hit_pose).unwrap(), before);
}

#[test]
fn base_boundary_is_inclusive_xz_only_and_does_not_contain_every_link() {
    let bounds =
        Bounds2::new(Point2::new(-1., -1.).unwrap(), Point2::new(1., 1.).unwrap()).unwrap();
    let world = World3::new(bounds, vec![]);
    let robot = single(Some(box3([5., 0., 0.], [6., 1., 1.])));
    assert!(pose_is_collision(
        &robot,
        &q(T::translation([1., 100., -1.]).unwrap(), vec![]),
        &world
    )
    .unwrap()
    .is_none());
    let hit = pose_is_collision(
        &robot,
        &q(T::planar(1.001, 0., 0.).unwrap(), vec![]),
        &world,
    )
    .unwrap()
    .unwrap();
    assert_eq!(hit.kind, CollisionKind::BaseBoundary);
    assert_eq!(hit.link, robot.root());
    let shifted = Robot::new(
        vec![Link::new("root", None)],
        vec![],
        T::translation([10., 0., 0.]).unwrap(),
    )
    .unwrap();
    assert!(
        pose_is_collision(&shifted, &q(T::identity(), vec![]), &world)
            .unwrap()
            .is_none()
    );
}

#[test]
fn geometry_free_links_are_skipped_and_one_of_multiple_hits_is_returned() {
    let joints = vec![Joint::new("fixed", 0, 1, K::Fixed, T::identity(), [0.; 3], None).unwrap()];
    let world = World3::new(
        ground(),
        vec![
            Sphere::new([0.; 3], 1.).unwrap(),
            Sphere::new([0.; 3], 2.).unwrap(),
        ],
    );
    for (root_bounds, expected) in [(None, 1), (Some(small()), 0)] {
        let robot = Robot::new(
            vec![
                Link::new("root", root_bounds),
                Link::new("child", Some(small())),
            ],
            joints.clone(),
            T::identity(),
        )
        .unwrap();
        let evaluation = evaluate_pose(&robot, &q(T::identity(), vec![]), &world).unwrap();
        assert_eq!(evaluation.frames.len(), 2);
        assert_eq!(evaluation.collision.unwrap().link, expected);
    }
}

#[test]
fn numerical_overflow_returns_error_instead_of_collision_free() {
    let robot = Robot::new(
        vec![Link::new("a", None), Link::new("b", Some(small()))],
        vec![Joint::new(
            "slide",
            0,
            1,
            K::Prismatic,
            T::identity(),
            [1e300, 0., 0.],
            Some((-1e300, 1e300)),
        )
        .unwrap()],
        T::identity(),
    )
    .unwrap();
    assert!(pose_is_collision(
        &robot,
        &q(T::identity(), vec![1e300]),
        &World3::new(ground(), vec![])
    )
    .is_err());
    assert!(T::translation([-f64::MAX, 0., 0.])
        .unwrap()
        .inverse_transform_point([f64::MAX, 0., 0.])
        .is_err());
}

#[test]
fn deep_tree_traversal_is_iterative() {
    let n = 2000;
    let links = (0..n)
        .map(|i| Link::new(format!("link_{i}"), None))
        .collect();
    let joints = (1..n)
        .map(|i| {
            Joint::new(
                format!("joint_{i}"),
                i - 1,
                i,
                K::Fixed,
                T::translation([0.001, 0., 0.]).unwrap(),
                [0.; 3],
                None,
            )
            .unwrap()
        })
        .collect();
    let robot = Robot::new(links, joints, T::identity()).unwrap();
    let frames = robot.forward_kinematics(&q(T::identity(), vec![])).unwrap();
    near(frames[n - 1].position(), [(n - 1) as f64 * 0.001, 0., 0.]);
}
