use motion_planning::{
    geometry::{Bounds2, Disk, Point2},
    sampling::Sampler,
    world::{demo_world, World2},
    InputError,
};

fn point(x: f64, z: f64) -> Point2 {
    Point2::new(x, z).unwrap()
}

#[test]
fn invalid_coordinates_and_geometry_are_rejected() {
    for value in [f64::NAN, f64::INFINITY, f64::NEG_INFINITY] {
        assert_eq!(Point2::new(value, 0.0), Err(InputError::NonFinitePoint));
        assert_eq!(Point2::new(0.0, value), Err(InputError::NonFinitePoint));
        assert_eq!(
            Disk::new(point(0.0, 0.0), value),
            Err(InputError::InvalidRadius)
        );
    }
    assert_eq!(
        Disk::new(point(0.0, 0.0), -1.0),
        Err(InputError::InvalidRadius)
    );
    for max in [point(0.0, 1.0), point(1.0, 0.0), point(-1.0, 1.0)] {
        assert_eq!(
            Bounds2::new(point(0.0, 0.0), max),
            Err(InputError::InvalidBounds)
        );
    }
    assert!(Bounds2::new(point(-f64::MAX, -1.0), point(f64::MAX, 1.0)).is_err());
    // Individually finite spans can still give an infinite diagonal.
    assert!(Bounds2::new(point(0.0, 0.0), point(f64::MAX, f64::MAX)).is_err());
}

#[test]
fn rectangle_boundary_is_inclusive_and_disk_tangency_is_blocked() {
    let world = World2::new(
        Bounds2::new(point(-2.0, -2.0), point(2.0, 2.0)).unwrap(),
        vec![Disk::new(point(0.0, 0.0), 1.0).unwrap()],
    );
    for p in [point(-2.0, -2.0), point(2.0, 2.0), point(2.0, 0.0)] {
        assert!(world.is_free(p));
    }
    for p in [
        point(2.01, 0.0),
        point(0.0, -2.01),
        point(0.0, 0.0),
        point(1.0, 0.0),
    ] {
        assert!(!world.is_free(p));
    }
    assert!(world.is_free(point(1.00001, 0.0)));
    assert!(Disk::new(point(3.0, 4.0), 0.0)
        .unwrap()
        .contains(point(3.0, 4.0)));
    assert_eq!(point(0.0, 0.0).distance(point(3.0, 4.0)), 5.0);
}

#[test]
fn random_stream_has_fixed_seed_vectors_and_zero_seed_is_valid() {
    let mut sampler = Sampler::new(0);
    assert_eq!(sampler.next_u64(), 0xe220a8397b1dcdaf);
    assert_eq!(sampler.next_u64(), 0x6e789e6aa1b965f4);
    let mut clone = sampler.clone();
    assert_eq!(sampler.next_u64(), clone.next_u64());
    assert_ne!(Sampler::new(1).next_u64(), Sampler::new(2).next_u64());
}

#[test]
fn samples_replay_and_stay_in_bounds_including_large_offsets() {
    for bounds in [
        demo_world().bounds(),
        Bounds2::new(point(1e100, -2e100), point(2e100, -1e100)).unwrap(),
    ] {
        for seed in [0, 42, u64::MAX] {
            let mut first = Sampler::new(seed);
            let mut second = Sampler::new(seed);
            for _ in 0..4096 {
                let p = first.sample(bounds);
                assert_eq!(p, second.sample(bounds));
                assert!(bounds.contains(p));
                assert!(p.distance(bounds.min()).is_finite());
            }
        }
    }
    let mut sampler = Sampler::new(u64::MAX);
    for _ in 0..4096 {
        assert!((0.0..1.0).contains(&sampler.unit()));
    }
}

#[test]
fn sampling_a_fully_blocked_world_does_not_retry_or_hang() {
    let bounds = Bounds2::new(point(-1.0, -1.0), point(1.0, 1.0)).unwrap();
    let world = World2::new(bounds, vec![Disk::new(point(0.0, 0.0), 5.0).unwrap()]);
    let mut actual = Sampler::new(42);
    let mut expected = actual.clone();
    for _ in 0..12 {
        assert!(!world.is_free(actual.sample(world.bounds())));
        expected.next_u64();
        expected.next_u64();
    }
    assert_eq!(actual.next_u64(), expected.next_u64());
}
