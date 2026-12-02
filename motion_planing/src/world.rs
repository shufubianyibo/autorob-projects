//! Local 2D fixtures and state validity. No course world schema is assumed.

use crate::geometry::{Bounds2, Disk, Point2};

#[derive(Clone, Debug)]
pub struct World2 {
    bounds: Bounds2,
    obstacles: Vec<Disk>,
}

impl World2 {
    /// Obstacles may overlap or extend outside the world. Their geometry is already
    /// validated by Disk; obstacle centers need not lie inside the base boundary.
    pub fn new(bounds: Bounds2, obstacles: Vec<Disk>) -> Self {
        Self { bounds, obstacles }
    }

    pub fn bounds(&self) -> Bounds2 {
        self.bounds
    }

    pub fn obstacles(&self) -> &[Disk] {
        &self.obstacles
    }

    /// Point validity only. Two free endpoints do not establish a free edge.
    pub fn is_free(&self, point: Point2) -> bool {
        self.bounds.contains(point) && !self.obstacles.iter().any(|o| o.contains(point))
    }

    /// Rectangles are convex: in-bounds endpoints keep the whole segment in bounds.
    /// This synchronous helper is for validators; the planner scans disks incrementally.
    pub fn edge_is_free(&self, from: Point2, to: Point2) -> bool {
        self.bounds.contains(from)
            && self.bounds.contains(to)
            && !self
                .obstacles
                .iter()
                .any(|o| o.intersects_segment(from, to))
    }
}

/// Constructed sampling demo, not a supplied course world or a path-planning result.
pub fn demo_world() -> World2 {
    let min = Point2::new(-5.0, -5.0).unwrap();
    let max = Point2::new(5.0, 5.0).unwrap();
    let center = Point2::new(0.0, 0.0).unwrap();
    World2::new(
        Bounds2::new(min, max).unwrap(),
        vec![Disk::new(center, 1.0).unwrap()],
    )
}
