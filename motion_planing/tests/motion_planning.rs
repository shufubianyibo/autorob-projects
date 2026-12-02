use motion_planning::{
    collision::{pose_is_collision, Sphere, World3},
    fixtures::{arm_planning_demo, collision_demo, mixed_planning_demo},
    math3::{Aabb3, RigidTransform as T},
    motion::{
        Interval as I, MotionError, MotionPlanner, PlanRequest, PlanarState, PlanningSession,
        RobotSpace,
    },
    robot::{Configuration, Joint, JointKind, Link, Robot},
    search::{EdgeProgress, Limit, Phase, PlannerConfig, SearchSpace, Status},
};
use std::{f64::consts::PI, num::NonZeroUsize};
fn b(n: usize) -> NonZeroUsize {
    NonZeroUsize::new(n).unwrap()
}
fn cfg() -> PlannerConfig {
    PlannerConfig::new(0.4, 2_000_000, 10_000).unwrap()
}
fn run(p: &mut MotionPlanner, budget: usize) {
    while p.status() == Status::Running {
        let old = p.statistics().work;
        let report = p.tick(b(budget));
        assert!(report.work > 0 && report.work <= budget);
        assert_eq!(p.statistics().work - old, report.work);
    }
    assert_eq!(p.tick(b(budget)).work, 0);
}
fn planar(q: &Configuration) {
    let m = q.base().matrix();
    assert_eq!(m[13], 0.);
    for i in [1, 4, 6, 9] {
        assert_eq!(m[i], 0.);
    }
    assert_eq!(m[5], 1.);
}
fn validate(p: &MotionPlanner, start: &Configuration) {
    assert_eq!(p.status(), Status::Solved, "{:?}", p.statistics());
    let path = p.path().unwrap();
    let space = p.space();
    assert_eq!(
        path.first().unwrap(),
        &PlanarState::from_configuration(start).unwrap()
    );
    assert!(path.last().unwrap().values().iter().all(|&x| x == 0.));
    for tree in p.trees() {
        for (i, node) in tree.nodes().iter().enumerate() {
            let q = space.configuration(node.state()).unwrap();
            planar(&q);
            assert!(pose_is_collision(space.robot(), &q, space.world())
                .unwrap()
                .is_none());
            if let Some(parent) = node.parent() {
                assert!(parent < i);
                assert!(
                    space
                        .distance(tree.nodes()[parent].state(), node.state())
                        .unwrap()
                        <= 0.4
                );
            }
        }
    }
    for pair in path.windows(2) {
        assert_ne!(pair[0], pair[1]);
        let distance = space.distance(&pair[0], &pair[1]).unwrap();
        assert!(distance <= 0.4);
        let n = (distance / 0.01).ceil().max(1.) as usize;
        for i in 0..=n {
            let state = space
                .interpolate(&pair[0], &pair[1], i as f64 / n as f64)
                .unwrap();
            let q = space.configuration(&state).unwrap();
            planar(&q);
            assert!(space.is_free(&state).unwrap());
        }
    }
}

#[test]
fn planar_state_rejects_forbidden_axes_nonfinite_and_bad_dimensions() {
    for base in [
        T::translation([0., 1e-16, 0.]).unwrap(),
        T::axis_angle([1., 0., 0.], 1e-16).unwrap(),
        T::axis_angle([0., 0., 1.], 0.1).unwrap(),
    ] {
        assert_eq!(
            PlanarState::from_configuration(&Configuration::new(base, vec![0.]).unwrap()).err(),
            Some(MotionError::NonPlanar)
        );
    }
    assert!(PlanarState::new(vec![0., 0.]).is_err());
    assert!(PlanarState::new(vec![0., 0., f64::NAN]).is_err());
    let (space, _) = mixed_planning_demo().unwrap();
    let state = PlanarState::new(vec![0., 0., 0.3, 0.1, 1.2, 0.2]).unwrap();
    let q = space.configuration(&state).unwrap();
    planar(&q);
    assert_eq!(q.positions(), [0.1, 1.2, 0.2]);
    assert_eq!(
        PlanarState::from_configuration(&q).unwrap().values().len(),
        6
    );
    assert!(space
        .validate(&PlanarState::new(vec![0.; 5]).unwrap())
        .is_err());
}

#[test]
fn ranges_and_continuous_joint_sampling_must_be_explicit_and_valid() {
    let (robot, world) = collision_demo().unwrap();
    let yaw = I::new(-PI, PI).unwrap();
    assert!(RobotSpace::model_ranges(&robot, &world, yaw, &[]).is_err());
    let ranges = RobotSpace::model_ranges(&robot, &world, yaw, &[yaw]).unwrap();
    assert_eq!(ranges.len(), 6);
    assert!(RobotSpace::new(robot.clone(), world.clone(), ranges.clone(), 0.).is_err());
    assert!(RobotSpace::new(robot.clone(), world.clone(), ranges.clone(), 1e-9).is_err());
    let mut bad = ranges.clone();
    bad[0] = I::new(-3., 3.).unwrap();
    assert!(RobotSpace::new(robot.clone(), world.clone(), bad, 0.05).is_err());
    let mut bad = ranges;
    bad[5] = I::new(-1., 1.).unwrap();
    assert!(RobotSpace::new(robot, world, bad, 0.05).is_err());
    assert!(I::new(f64::NAN, 1.).is_err());
    assert!(I::new(2., 1.).is_err());
}

#[test]
fn arm_must_fold_even_though_both_endpoint_joint_values_are_zero() {
    for seed in [0, 1, 7, 42] {
        let (space, start) = arm_planning_demo().unwrap();
        assert!(!space
            .is_free(&PlanarState::new(vec![-1., 0., 0., 0.]).unwrap())
            .unwrap());
        let mut planner = MotionPlanner::new(space, start.clone(), seed, cfg()).unwrap();
        run(&mut planner, 127);
        validate(&planner, &start);
        assert!(planner.path().unwrap().iter().any(|s| s.values()[3] > 0.3));
    }
}

#[test]
fn mixed_model_search_and_metric_include_all_six_dofs() {
    for seed in [0, 42] {
        let (space, start) = mixed_planning_demo().unwrap();
        let a = PlanarState::new(vec![0.; 6]).unwrap();
        let c = PlanarState::new(vec![0., 0., 0., 0., 0.6, 0.8]).unwrap();
        assert!((space.distance(&a, &c).unwrap() - 1.).abs() < 1e-12);
        let mut planner = MotionPlanner::new(space, start.clone(), seed, cfg()).unwrap();
        run(&mut planner, 256);
        validate(&planner, &start);
    }
}

#[test]
fn edge_checks_reject_collisions_between_free_endpoints() {
    let (space, start) = arm_planning_demo().unwrap();
    let a = PlanarState::from_configuration(&start).unwrap();
    let goal = PlanarState::new(vec![0.; 4]).unwrap();
    assert!(space.is_free(&a).unwrap() && space.is_free(&goal).unwrap());
    let mut edge = space.edge(&a, &goal);
    let mut progress = EdgeProgress::Running;
    let mut work = 0;
    while progress == EdgeProgress::Running {
        progress = space.advance_edge(&mut edge);
        work += 1;
        assert!(work < 10_000);
    }
    assert_eq!(progress, EdgeProgress::Blocked);
    assert!(work > 10);
}

#[test]
fn tick_partition_preserves_full_robot_search_and_collision_suspends() {
    let (space, start) = arm_planning_demo().unwrap();
    let mut a = MotionPlanner::new(space.clone(), start.clone(), 42, cfg()).unwrap();
    let mut c = MotionPlanner::new(space, start, 42, cfg()).unwrap();
    let mut edge_ticks = 0;
    while a.status() == Status::Running {
        let old = a.statistics().work;
        let report = a.tick(b(1));
        assert_eq!(report.work, 1);
        assert_eq!(a.statistics().work, old + 1);
        if report.phase == Phase::CheckEdge {
            edge_ticks += 1;
        }
    }
    run(&mut c, 251);
    assert_eq!(a.path(), c.path());
    assert_eq!(a.statistics(), c.statistics());
    assert!(edge_ticks > 100);
}

#[test]
fn a_callback_never_starts_more_than_one_outer_attempt() {
    let (space, start) = arm_planning_demo().unwrap();
    let mut planner = MotionPlanner::new(space, start, 42, cfg()).unwrap();
    while planner.status() == Status::Running {
        let before = planner.statistics().samples;
        planner.tick(b(100_000));
        assert!(planner.statistics().samples - before <= 1);
    }
    assert_eq!(planner.status(), Status::Solved);
}

#[test]
fn invalid_start_home_and_identical_home_are_handled_before_search() {
    let (space, _) = arm_planning_demo().unwrap();
    assert_eq!(
        MotionPlanner::from_state(
            space.clone(),
            PlanarState::new(vec![-1., 0., 0., 0.]).unwrap(),
            42,
            cfg()
        )
        .err(),
        Some(MotionError::InvalidStart)
    );
    let home = Configuration::planar(0., 0., 0., vec![0.]).unwrap();
    let mut equal = MotionPlanner::new(space.clone(), home, 42, cfg()).unwrap();
    assert_eq!(equal.status(), Status::Solved);
    assert_eq!(equal.path().unwrap().len(), 1);
    assert_eq!(equal.tick(b(10)).work, 0);
    let world = World3::new(
        space.world().base_bounds(),
        vec![Sphere::new([0., 0., 0.], 0.3).unwrap()],
    );
    let blocked =
        RobotSpace::new(space.robot().clone(), world, space.ranges().to_vec(), 0.05).unwrap();
    assert_eq!(
        MotionPlanner::new(
            blocked,
            Configuration::planar(-2., 0., 0., vec![0.]).unwrap(),
            42,
            cfg()
        )
        .err(),
        Some(MotionError::InvalidGoal)
    );
    let robot = Robot::new(
        vec![
            Link::new("a", None),
            Link::new("b", Some(Aabb3::new([0.; 3], [0.; 3]).unwrap())),
        ],
        vec![Joint::new(
            "j",
            0,
            1,
            JointKind::Revolute,
            T::identity(),
            [0., 1., 0.],
            Some((1., 2.)),
        )
        .unwrap()],
        T::identity(),
    )
    .unwrap();
    let world = World3::new(space.world().base_bounds(), vec![]);
    let ranges = RobotSpace::model_ranges(&robot, &world, I::new(0., 0.).unwrap(), &[]).unwrap();
    let no_zero = RobotSpace::new(robot, world, ranges, 0.05).unwrap();
    assert_eq!(
        MotionPlanner::new(
            no_zero,
            Configuration::planar(0., 0., 0., vec![1.5]).unwrap(),
            42,
            cfg()
        )
        .err(),
        Some(MotionError::InvalidGoal)
    );
}

#[test]
fn work_node_and_cancellation_limits_never_expose_partial_robot_paths() {
    let (space, start) = arm_planning_demo().unwrap();
    let mut limited = MotionPlanner::new(
        space.clone(),
        start.clone(),
        42,
        PlannerConfig::new(0.4, 8, 100).unwrap(),
    )
    .unwrap();
    run(&mut limited, 100);
    assert_eq!(limited.status(), Status::Exhausted(Limit::Work));
    assert_eq!(limited.statistics().work, 8);
    assert!(limited.path().is_none());
    let mut capped = MotionPlanner::new(
        space.clone(),
        start.clone(),
        42,
        PlannerConfig::new(0.4, 10000, 2).unwrap(),
    )
    .unwrap();
    run(&mut capped, 100);
    assert_eq!(capped.status(), Status::Exhausted(Limit::Nodes));
    assert!(capped.path().is_none());
    let mut cancelled = MotionPlanner::new(space, start, 42, cfg()).unwrap();
    cancelled.tick(b(8));
    cancelled.cancel();
    assert_eq!(cancelled.status(), Status::Cancelled);
    assert_eq!(cancelled.tick(b(100)).work, 0);
    assert!(cancelled.path().is_none());
}

#[test]
fn arithmetic_failure_inside_an_edge_cannot_be_accepted_as_free() {
    let (template, _) = arm_planning_demo().unwrap();
    let robot = Robot::new(
        vec![Link::new("root", None), Link::new("moving_frame", None)],
        vec![Joint::new(
            "large_slide",
            0,
            1,
            JointKind::Prismatic,
            T::translation([f64::MAX * 0.9, 0., 0.]).unwrap(),
            [f64::MAX, 0., 0.],
            Some((0., 1.)),
        )
        .unwrap()],
        T::identity(),
    )
    .unwrap();
    let world = World3::new(template.world().base_bounds(), vec![]);
    let ranges = vec![
        I::new(-1., 0.).unwrap(),
        I::new(0., 0.).unwrap(),
        I::new(0., 0.).unwrap(),
        I::new(0., 1.).unwrap(),
    ];
    let space = RobotSpace::new(robot, world, ranges, 0.05).unwrap();
    let start = Configuration::planar(-1., 0., 0., vec![0.]).unwrap();
    let mut planner = MotionPlanner::new(space, start, 42, cfg()).unwrap();
    run(&mut planner, 128);
    assert_eq!(planner.status(), Status::Failed);
    assert!(planner.path().is_none());
    assert_eq!(
        planner
            .trees()
            .iter()
            .map(|t| t.nodes().len())
            .sum::<usize>(),
        2
    );
}

#[test]
fn session_snapshots_start_rejects_overlap_and_assigns_path_without_controllers() {
    let (space, start) = arm_planning_demo().unwrap();
    let mut session = PlanningSession::new(space.clone(), start.clone()).unwrap();
    assert!(!session.step_path(true).unwrap());
    assert_eq!(
        session.request_plan(42, cfg()).unwrap(),
        PlanRequest::Started
    );
    session.tick(b(1));
    let moved = Configuration::planar(0., 0., 0., vec![0.]).unwrap();
    session.set_displayed(moved.clone()).unwrap();
    assert_eq!(session.request_plan(7, cfg()).unwrap(), PlanRequest::Busy);
    while session.planner().unwrap().status() == Status::Running {
        session.tick(b(128));
    }
    assert_eq!(session.displayed(), &moved);
    let path = session.motion_plan().unwrap().to_vec();
    assert_eq!(path[0], PlanarState::from_configuration(&start).unwrap());
    for _ in 0..path.len() + 2 {
        session.step_path(true).unwrap();
    }
    assert_eq!(session.traversal_index(), path.len() - 1);
    assert_eq!(
        session.displayed(),
        &space.configuration(path.last().unwrap()).unwrap()
    );
    for _ in 0..path.len() + 2 {
        session.step_path(false).unwrap();
    }
    assert_eq!(session.traversal_index(), 0);
    assert_eq!(session.displayed(), &space.configuration(&path[0]).unwrap());
    assert_eq!(
        session.request_plan(7, cfg()).unwrap(),
        PlanRequest::Started
    );
    assert!(session.motion_plan().is_none());
    assert_eq!(session.traversal_index(), 0);
}
