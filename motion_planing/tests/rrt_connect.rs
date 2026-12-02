use std::num::NonZeroUsize;

use motion_planning::{
    geometry::{Bounds2, Disk, Point2},
    rrt::{steer, ExtendStatus, Limit, Phase, Planner, PlannerConfig, PlannerError, Root, Status},
    world::{demo_world, World2},
};

fn p(x: f64, z: f64) -> Point2 {
    Point2::new(x, z).unwrap()
}
fn config() -> PlannerConfig {
    PlannerConfig::new(0.5, 300_000, 10_000).unwrap()
}
fn budget(n: usize) -> NonZeroUsize {
    NonZeroUsize::new(n).unwrap()
}
fn empty() -> World2 {
    World2::new(demo_world().bounds(), vec![])
}

fn run(planner: &mut Planner, n: usize) {
    while planner.status() == Status::Running {
        let before = planner.statistics().work;
        let report = planner.tick(budget(n));
        assert!(report.work > 0 && report.work <= n);
        assert_eq!(planner.statistics().work - before, report.work);
    }
    assert_eq!(planner.tick(budget(n)).work, 0);
}

// Independent quadratic segment/circle oracle for these moderate-size fixtures.
fn validate_edge(world: &World2, a: Point2, b: Point2, step: f64) {
    assert!(world.bounds().contains(a) && world.bounds().contains(b));
    assert!(a.distance(b) <= step, "oversized step: {}", a.distance(b));
    let dx = b.x() - a.x();
    let dz = b.z() - a.z();
    let aa = dx * dx + dz * dz;
    for disk in world.obstacles() {
        let x = a.x() - disk.center().x();
        let z = a.z() - disk.center().z();
        let cc = x * x + z * z - disk.radius() * disk.radius();
        assert!(cc > 0.0);
        if aa > 0.0 {
            let bb = 2.0 * (x * dx + z * dz);
            let discriminant = bb * bb - 4.0 * aa * cc;
            if discriminant >= 0.0 {
                let first = (-bb - discriminant.sqrt()) / (2.0 * aa);
                let last = (-bb + discriminant.sqrt()) / (2.0 * aa);
                assert!(
                    last < 0.0 || first > 1.0,
                    "independent oracle found collision"
                );
            }
        }
    }
}

fn validate(planner: &Planner, start: Point2, goal: Point2, step: f64) {
    assert_eq!(planner.status(), Status::Solved);
    let path = planner.path().unwrap();
    assert_eq!(path.first(), Some(&start));
    assert_eq!(path.last(), Some(&goal));
    for pair in path.windows(2) {
        assert_ne!(pair[0], pair[1], "duplicate meeting node");
        validate_edge(planner.world(), pair[0], pair[1], step);
    }
    assert_eq!(planner.trees()[0].root(), Root::Start);
    assert_eq!(planner.trees()[1].root(), Root::Goal);
    for tree in planner.trees() {
        assert_eq!(tree.nodes()[0].parent(), None);
        for (index, node) in tree.nodes().iter().enumerate().skip(1) {
            let parent = node.parent().unwrap();
            assert!(
                parent < index,
                "acyclic indexed parents must precede children"
            );
            validate_edge(
                planner.world(),
                tree.nodes()[parent].point(),
                node.point(),
                step,
            );
        }
    }
}

#[test]
fn segment_tests_cover_between_endpoints_tangency_and_zero_length() {
    let world = demo_world();
    assert!(!world.edge_is_free(p(-2.0, 0.0), p(2.0, 0.0)));
    assert!(!world.edge_is_free(p(-2.0, 1.0), p(2.0, 1.0)));
    assert!(world.edge_is_free(p(-2.0, 1.000001), p(2.0, 1.000001)));
    assert!(!world.edge_is_free(p(0.0, 0.0), p(0.0, 0.0)));
    assert!(world.edge_is_free(p(2.0, 0.0), p(2.0, 0.0)));
    assert!(!world.edge_is_free(p(2.0, 0.0), p(6.0, 0.0)));
    let point_obstacle = Disk::new(p(0.0, 0.0), 0.0).unwrap();
    assert!(point_obstacle.intersects_segment(p(-1.0, 0.0), p(1.0, 0.0)));
    assert!(!point_obstacle.intersects_segment(p(-1.0, 1.0), p(1.0, 1.0)));
    assert!(point_obstacle.intersects_segment(p(-f64::MAX, 0.0), p(f64::MAX, 0.0)));
}

#[test]
fn steering_covers_distance_cases_and_unrepresentable_progress() {
    let origin = p(0.0, 0.0);
    assert_eq!(steer(origin, origin, 1.0).unwrap(), Some(origin));
    for target in [p(0.3, 0.4), p(1.0, 0.0)] {
        assert_eq!(steer(origin, target, 1.0).unwrap(), Some(target));
    }
    let far = p(3.0, 4.0);
    let next = steer(origin, far, 1.0).unwrap().unwrap();
    assert!(next.distance(origin) <= 1.0 && next.distance(origin) > 0.999);
    assert!((next.x() / next.z() - 0.75).abs() < 1e-14);
    assert_eq!(
        steer(p(1e100, 0.0), p(1e100 + 1e90, 0.0), 1.0).unwrap(),
        None
    );
    assert_eq!(
        steer(p(-f64::MAX, 0.0), p(f64::MAX, 0.0), 1.0).unwrap(),
        None
    );
    for step in [0.0, -1.0, 1.001, f64::INFINITY, f64::NAN] {
        assert_eq!(steer(origin, far, step), Err(PlannerError::InvalidStep));
    }
}

#[test]
fn invalid_roots_and_resource_configuration_are_rejected() {
    for step in [0.0, -0.1, 2.0, f64::NAN] {
        assert!(PlannerConfig::new(step, 10, 10).is_err());
    }
    assert!(PlannerConfig::new(0.5, 0, 10).is_err());
    assert!(PlannerConfig::new(0.5, 10, 1).is_err());
    assert!(NonZeroUsize::new(0).is_none());
    for start in [p(0.0, 0.0), p(6.0, 0.0)] {
        assert_eq!(
            Planner::new(demo_world(), start, p(4.0, 0.0), 42, config()).err(),
            Some(PlannerError::InvalidStart)
        );
    }
    assert_eq!(
        Planner::new(demo_world(), p(-4.0, 0.0), p(0.0, 0.0), 42, config()).err(),
        Some(PlannerError::InvalidGoal)
    );
}

#[test]
fn valid_identical_endpoints_finish_without_work() {
    let start = p(-4.0, 0.0);
    let mut planner = Planner::new(demo_world(), start, start, 0, config()).unwrap();
    assert_eq!(planner.tick(budget(1)).work, 0);
    assert_eq!(planner.path(), Some([start].as_slice()));
    validate(&planner, start, start, 0.5);
}

#[test]
fn seeded_empty_and_detour_worlds_have_valid_trees_and_paths() {
    for world in [empty(), demo_world()] {
        for seed in 0..16 {
            let mut planner =
                Planner::new(world.clone(), p(-4.0, 0.0), p(4.0, 0.0), seed, config()).unwrap();
            run(&mut planner, 31);
            validate(&planner, p(-4.0, 0.0), p(4.0, 0.0), 0.5);
        }
    }
}

#[test]
fn narrow_passage_is_solved_for_recorded_seeds() {
    let world = World2::new(
        demo_world().bounds(),
        vec![
            Disk::new(p(0.0, -3.0), 2.6).unwrap(),
            Disk::new(p(0.0, 3.0), 2.6).unwrap(),
        ],
    );
    for seed in [0, 7, 42, 99] {
        let mut planner =
            Planner::new(world.clone(), p(-4.0, 0.0), p(4.0, 0.0), seed, config()).unwrap();
        run(&mut planner, 64);
        validate(&planner, p(-4.0, 0.0), p(4.0, 0.0), 0.5);
    }
}

#[test]
fn tick_partition_does_not_change_search_or_path() {
    let mut first = Planner::new(demo_world(), p(-4.0, 0.0), p(4.0, 0.0), 42, config()).unwrap();
    let mut second = Planner::new(demo_world(), p(-4.0, 0.0), p(4.0, 0.0), 42, config()).unwrap();
    run(&mut first, 1);
    run(&mut second, 257);
    assert_eq!(first.path(), second.path());
    assert_eq!(first.statistics(), second.statistics());
    for tree in 0..2 {
        assert_eq!(first.trees()[tree].nodes(), second.trees()[tree].nodes());
    }
}

#[test]
fn single_work_ticks_suspend_connect_collision_and_reconstruction() {
    let mut obstacles = vec![];
    for i in 0..100 {
        obstacles.push(Disk::new(p(100.0 + f64::from(i), 100.0), 0.1).unwrap());
    }
    let world = World2::new(demo_world().bounds(), obstacles);
    let mut planner = Planner::new(world, p(-4.0, 0.0), p(4.0, 0.0), 42, config()).unwrap();
    let mut phases = [false; 5];
    let mut edge_ticks_without_insert = 0;
    let mut saw_advanced = false;
    while planner.status() == Status::Running {
        let nodes: usize = planner.trees().iter().map(|t| t.nodes().len()).sum();
        let report = planner.tick(budget(1));
        assert_eq!(report.work, 1);
        match report.phase {
            Phase::Sample => phases[0] = true,
            Phase::Nearest => phases[1] = true,
            Phase::CheckEdge => {
                phases[2] = true;
                if planner
                    .trees()
                    .iter()
                    .map(|t| t.nodes().len())
                    .sum::<usize>()
                    == nodes
                {
                    edge_ticks_without_insert += 1;
                }
            }
            Phase::Trace => phases[3] = true,
            Phase::Assemble => phases[4] = true,
            Phase::Finished => (),
        }
        saw_advanced |= planner
            .last_extension()
            .is_some_and(|e| e.status == ExtendStatus::Advanced);
        if planner.status() == Status::Running {
            assert!(planner.path().is_none());
        }
    }
    assert!(phases[1..].iter().all(|v| *v));
    assert!(edge_ticks_without_insert >= 100 && saw_advanced);
    validate(&planner, p(-4.0, 0.0), p(4.0, 0.0), 0.5);
}

#[test]
fn tree_swaps_keep_start_to_goal_path_orientation_for_both_parities() {
    let mut parities = [false; 2];
    let mut saw_trapped = false;
    for seed in 0..64 {
        let mut planner =
            Planner::new(demo_world(), p(-4.0, 0.0), p(4.0, 0.0), seed, config()).unwrap();
        while planner.status() == Status::Running {
            planner.tick(budget(1));
            saw_trapped |= planner
                .last_extension()
                .is_some_and(|e| e.status == ExtendStatus::Trapped);
        }
        validate(&planner, p(-4.0, 0.0), p(4.0, 0.0), 0.5);
        if planner.statistics().swaps > 0 {
            parities[planner.statistics().swaps % 2] = true;
        }
        if parities == [true, true] {
            break;
        }
    }
    assert!(saw_trapped && parities == [true, true]);
}

#[test]
fn impossible_scene_and_node_limits_terminate_without_a_path() {
    let world = World2::new(
        Bounds2::new(p(-1.0, -1.0), p(1.0, 1.0)).unwrap(),
        vec![Disk::new(p(0.0, 0.0), 1.1).unwrap()],
    );
    // The closed disk spans every z at x=0, separating these valid endpoints.
    let mut blocked = Planner::new(
        world,
        p(-0.9, -0.9),
        p(0.9, 0.9),
        42,
        PlannerConfig::new(0.5, 20_000, 10_000).unwrap(),
    )
    .unwrap();
    run(&mut blocked, 73);
    assert_eq!(blocked.status(), Status::Exhausted(Limit::Work));
    assert_eq!(blocked.statistics().work, 20_000);
    assert!(blocked.path().is_none());
    let mut capped = Planner::new(
        empty(),
        p(-4.0, 0.0),
        p(4.0, 0.0),
        42,
        PlannerConfig::new(0.5, 100, 2).unwrap(),
    )
    .unwrap();
    run(&mut capped, 100);
    assert_eq!(capped.status(), Status::Exhausted(Limit::Nodes));
    assert_eq!(
        capped
            .trees()
            .iter()
            .map(|t| t.nodes().len())
            .sum::<usize>(),
        2
    );
    assert!(capped.path().is_none());
}

#[test]
fn tiny_work_limit_stops_exactly_and_reinitializing_discards_prior_state() {
    let mut planner = Planner::new(
        empty(),
        p(-4.0, 0.0),
        p(4.0, 0.0),
        42,
        PlannerConfig::new(0.5, 1, 10).unwrap(),
    )
    .unwrap();
    assert_eq!(planner.tick(budget(100)).work, 1);
    assert_eq!(planner.status(), Status::Exhausted(Limit::Work));
    planner = Planner::new(empty(), p(0.0, 0.0), p(0.0, 0.0), 42, config()).unwrap();
    assert_eq!(planner.statistics().work, 0);
    assert_eq!(planner.path().unwrap(), [p(0.0, 0.0)]);
}

#[test]
fn cancellation_stops_pending_work_and_hides_partial_reconstruction() {
    for phase in [Phase::Nearest, Phase::Assemble] {
        let mut planner = Planner::new(empty(), p(-4.0, 0.0), p(4.0, 0.0), 42, config()).unwrap();
        while planner.phase() != phase && planner.status() == Status::Running {
            planner.tick(budget(1));
        }
        assert_eq!(planner.phase(), phase);
        planner.tick(budget(1));
        let before = planner.statistics();
        planner.cancel();
        assert_eq!(planner.status(), Status::Cancelled);
        assert!(planner.path().is_none());
        assert_eq!(planner.tick(budget(100)).work, 0);
        assert_eq!(planner.statistics(), before);
        planner.cancel();
        assert_eq!(planner.status(), Status::Cancelled);
    }
    let start = p(0.0, 0.0);
    let mut solved = Planner::new(empty(), start, start, 42, config()).unwrap();
    solved.cancel();
    assert_eq!(solved.status(), Status::Solved);
    assert_eq!(solved.path().unwrap(), [start]);
}
