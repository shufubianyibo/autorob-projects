//! Checked 2D geometry. Coordinates are X/Z in a local Y-up reference world.

use crate::InputError;

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Point2 {
    x: f64,
    z: f64,
}

impl Point2 {
    pub fn new(x: f64, z: f64) -> Result<Self, InputError> {
        if !x.is_finite() || !z.is_finite() {
            return Err(InputError::NonFinitePoint);
        }
        Ok(Self { x, z })
    }

    pub fn x(self) -> f64 {
        self.x
    }

    pub fn z(self) -> f64 {
        self.z
    }

    /// May be infinity for extremely distant arbitrary points. Within one validated
    /// Bounds2 this distance is finite, because its diagonal must be finite.
    pub fn distance(self, other: Self) -> f64 {
        (self.x - other.x).hypot(self.z - other.z)
    }
}

/// A nondegenerate sampling rectangle with inclusive validity boundaries.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Bounds2 {
    min: Point2,
    max: Point2,
}

impl Bounds2 {
    pub fn new(min: Point2, max: Point2) -> Result<Self, InputError> {
        let dx = max.x - min.x;
        let dz = max.z - min.z;
        if dx <= 0.0 || dz <= 0.0 || !dx.hypot(dz).is_finite() {
            return Err(InputError::InvalidBounds);
        }
        Ok(Self { min, max })
    }

    pub fn min(self) -> Point2 {
        self.min
    }

    pub fn max(self) -> Point2 {
        self.max
    }

    pub fn contains(self, point: Point2) -> bool {
        self.min.x <= point.x
            && point.x <= self.max.x
            && self.min.z <= point.z
            && point.z <= self.max.z
    }
}

/// A closed circular obstacle for a point robot; tangency counts as collision.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Disk {
    center: Point2,
    radius: f64,
}

impl Disk {
    pub fn new(center: Point2, radius: f64) -> Result<Self, InputError> {
        if !radius.is_finite() || radius < 0.0 {
            return Err(InputError::InvalidRadius);
        }
        Ok(Self { center, radius })
    }

    pub fn center(self) -> Point2 {
        self.center
    }

    pub fn radius(self) -> f64 {
        self.radius
    }

    pub fn contains(self, point: Point2) -> bool {
        self.center.distance(point) <= self.radius
    }

    /// Analytic closest-point test for a closed segment, with a conservative
    /// roundoff margin. No discretized collision sampling is used.
    pub fn intersects_segment(self, a: Point2, b: Point2) -> bool {
        if self.contains(a) || self.contains(b) {
            return true;
        }
        let dx = b.x - a.x;
        let dz = b.z - a.z;
        if dx == 0.0 && dz == 0.0 {
            return false;
        }
        let cx = self.center.x - a.x;
        let cz = self.center.z - a.z;
        let scale = dx
            .abs()
            .max(dz.abs())
            .max(cx.abs())
            .max(cz.abs())
            .max(self.radius);
        if !scale.is_finite() {
            return true; // Unrepresentable relative geometry fails closed.
        }
        let (dx, dz, cx, cz) = (dx / scale, dz / scale, cx / scale, cz / scale);
        let denominator = dx * dx + dz * dz;
        if denominator == 0.0 {
            return true; // Underflow: do not certify an uncertain edge as free.
        }
        let t = ((cx * dx + cz * dz) / denominator).clamp(0.0, 1.0);
        (cx - t * dx).hypot(cz - t * dz) <= self.radius / scale + 16.0 * f64::EPSILON
    }
}
