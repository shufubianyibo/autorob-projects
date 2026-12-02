//! Checked rigid transforms: column-major matrices, column vectors, right-handed axes.

use std::fmt;

pub type Vector3 = [f64; 3];

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum MathError {
    NonFinite,
    InvalidAxis,
    NonRigid,
    InvalidBox,
    InvalidScale,
    InvalidRadius,
}

impl fmt::Display for MathError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.write_str(match self {
            Self::NonFinite => "nonfinite input or arithmetic overflow",
            Self::InvalidAxis => "axis must be finite and nonzero",
            Self::NonRigid => {
                "transform must contain a proper orthonormal rotation and affine last row"
            }
            Self::InvalidBox => "box needs finite, ordered minimum and maximum corners",
            Self::InvalidScale => "geometry scale must be finite and nonzero on every axis",
            Self::InvalidRadius => "sphere radius must be finite and nonnegative",
        })
    }
}
impl std::error::Error for MathError {}

pub fn finite(v: Vector3) -> Result<Vector3, MathError> {
    if v.iter().all(|x| x.is_finite()) {
        Ok(v)
    } else {
        Err(MathError::NonFinite)
    }
}

pub fn normalized(v: Vector3) -> Result<Vector3, MathError> {
    let v = finite(v)?;
    let scale = v.iter().map(|x| x.abs()).fold(0.0, f64::max);
    if scale == 0.0 {
        return Err(MathError::InvalidAxis);
    }
    let v = v.map(|x| x / scale);
    let length = v[0].hypot(v[1]).hypot(v[2]);
    Ok(v.map(|x| x / length))
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct RigidTransform {
    matrix: [f64; 16],
}

impl RigidTransform {
    pub fn identity() -> Self {
        Self {
            matrix: [
                1., 0., 0., 0., 0., 1., 0., 0., 0., 0., 1., 0., 0., 0., 0., 1.,
            ],
        }
    }

    pub fn from_matrix(mut matrix: [f64; 16]) -> Result<Self, MathError> {
        if !matrix.iter().all(|x| x.is_finite()) {
            return Err(MathError::NonFinite);
        }
        // Exact affine row: accepted input never hides scale/perspective here.
        if matrix[3] != 0.0 || matrix[7] != 0.0 || matrix[11] != 0.0 || matrix[15] != 1.0 {
            return Err(MathError::NonRigid);
        }
        for a in 0..3 {
            for b in 0..3 {
                let dot: f64 = (0..3).map(|r| matrix[4 * a + r] * matrix[4 * b + r]).sum();
                let expected = if a == b { 1.0 } else { 0.0 };
                if (dot - expected).abs() > 1e-10 || !dot.is_finite() {
                    return Err(MathError::NonRigid);
                }
            }
        }
        let det = matrix[0] * (matrix[5] * matrix[10] - matrix[9] * matrix[6])
            - matrix[4] * (matrix[1] * matrix[10] - matrix[9] * matrix[2])
            + matrix[8] * (matrix[1] * matrix[6] - matrix[5] * matrix[2]);
        if (det - 1.0).abs() > 1e-10 {
            return Err(MathError::NonRigid);
        }
        // Interpret tolerance-sized rotation roundoff as a rigid rotation, rather
        // than retaining a tiny scale/shear that would invalidate R^T inversion.
        let x = normalized([matrix[0], matrix[1], matrix[2]])?;
        let y = [matrix[4], matrix[5], matrix[6]];
        let dot: f64 = (0..3).map(|i| x[i] * y[i]).sum();
        let y = normalized(std::array::from_fn(|i| y[i] - dot * x[i]))?;
        let z = [
            x[1] * y[2] - x[2] * y[1],
            x[2] * y[0] - x[0] * y[2],
            x[0] * y[1] - x[1] * y[0],
        ];
        matrix[0..3].copy_from_slice(&x);
        matrix[4..7].copy_from_slice(&y);
        matrix[8..11].copy_from_slice(&z);
        Ok(Self { matrix })
    }

    pub fn translation(xyz: Vector3) -> Result<Self, MathError> {
        let xyz = finite(xyz)?;
        let mut out = Self::identity();
        out.matrix[12..15].copy_from_slice(&xyz);
        Ok(out)
    }

    pub fn axis_angle(axis: Vector3, angle: f64) -> Result<Self, MathError> {
        if !angle.is_finite() {
            return Err(MathError::NonFinite);
        }
        let [x, y, z] = normalized(axis)?;
        let (s, c) = angle.sin_cos();
        let t = 1.0 - c;
        Self::from_matrix([
            c + x * x * t,
            y * x * t + z * s,
            z * x * t - y * s,
            0.,
            x * y * t - z * s,
            c + y * y * t,
            z * y * t + x * s,
            0.,
            x * z * t + y * s,
            y * z * t - x * s,
            c + z * z * t,
            0.,
            0.,
            0.,
            0.,
            1.,
        ])
    }

    /// URDF-style origin: translation * Rz(rpy[2]) * Ry(rpy[1]) * Rx(rpy[0]).
    pub fn from_rpy(xyz: Vector3, rpy: Vector3) -> Result<Self, MathError> {
        finite(rpy)?;
        Self::translation(xyz)?
            .compose(Self::axis_angle([0., 0., 1.], rpy[2])?)?
            .compose(Self::axis_angle([0., 1., 0.], rpy[1])?)?
            .compose(Self::axis_angle([1., 0., 0.], rpy[0])?)
    }

    pub fn planar(x: f64, z: f64, rotation_y: f64) -> Result<Self, MathError> {
        Self::translation([x, 0., z])?.compose(Self::axis_angle([0., 1., 0.], rotation_y)?)
    }

    pub fn matrix(self) -> [f64; 16] {
        self.matrix
    }
    pub fn position(self) -> Vector3 {
        [self.matrix[12], self.matrix[13], self.matrix[14]]
    }

    pub fn transform_point(self, point: Vector3) -> Result<Vector3, MathError> {
        let point = finite(point)?;
        finite(std::array::from_fn(|r| {
            self.matrix[12 + r]
                + (0..3)
                    .map(|c| self.matrix[4 * c + r] * point[c])
                    .sum::<f64>()
        }))
    }

    /// World-to-link: R^T (world_point - t), without a generic matrix inverse.
    pub fn inverse_transform_point(self, point: Vector3) -> Result<Vector3, MathError> {
        finite(point)?;
        let delta = finite(std::array::from_fn(|r| point[r] - self.matrix[12 + r]))?;
        finite(std::array::from_fn(|r| {
            (0..3).map(|c| self.matrix[4 * r + c] * delta[c]).sum()
        }))
    }

    pub fn inverse(self) -> Result<Self, MathError> {
        let mut out = Self::identity().matrix;
        for c in 0..3 {
            for r in 0..3 {
                out[4 * c + r] = self.matrix[4 * r + c];
            }
        }
        let t = self.inverse_transform_point([0., 0., 0.])?;
        out[12..15].copy_from_slice(&t);
        Self::from_matrix(out)
    }

    /// self_from_parent * parent_from_child: result maps child to self's frame.
    pub fn compose(self, other: Self) -> Result<Self, MathError> {
        let mut out = Self::identity().matrix;
        for c in 0..3 {
            for r in 0..3 {
                out[4 * c + r] = (0..3)
                    .map(|k| self.matrix[4 * k + r] * other.matrix[4 * c + k])
                    .sum();
            }
        }
        let t = self.transform_point(other.position())?;
        out[12..15].copy_from_slice(&t);
        Self::from_matrix(out)
    }
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Aabb3 {
    min: Vector3,
    max: Vector3,
}

impl Aabb3 {
    pub fn new(min: Vector3, max: Vector3) -> Result<Self, MathError> {
        if finite(min).is_err() || finite(max).is_err() || (0..3).any(|i| min[i] > max[i]) {
            return Err(MathError::InvalidBox);
        }
        Ok(Self { min, max })
    }
    pub fn min(self) -> Vector3 {
        self.min
    }
    pub fn max(self) -> Vector3 {
        self.max
    }
    pub fn corners(self) -> [Vector3; 8] {
        std::array::from_fn(|i| {
            std::array::from_fn(|axis| {
                if i & (1 << axis) == 0 {
                    self.min[axis]
                } else {
                    self.max[axis]
                }
            })
        })
    }

    /// Convert a geometry-local/mesh AABB to a link-local AABB. Nonuniform or
    /// negative scale is baked into corners BEFORE applying the geometry origin.
    /// This conservatively bounds rotated geometry; link transforms remain rigid.
    pub fn from_geometry(
        bounds: Self,
        scale: Vector3,
        link_from_geometry: RigidTransform,
    ) -> Result<Self, MathError> {
        if finite(scale).is_err() || scale.contains(&0.0) {
            return Err(MathError::InvalidScale);
        }
        let mut min = [f64::INFINITY; 3];
        let mut max = [f64::NEG_INFINITY; 3];
        for point in bounds.corners() {
            let scaled = finite(std::array::from_fn(|i| point[i] * scale[i]))?;
            let point = link_from_geometry.transform_point(scaled)?;
            for i in 0..3 {
                min[i] = min[i].min(point[i]);
                max[i] = max[i].max(point[i]);
            }
        }
        Self::new(min, max)
    }

    /// Hypot implements the closest-point distance without overflowing squared gaps.
    pub fn intersects_sphere(self, center: Vector3, radius: f64) -> Result<bool, MathError> {
        finite(center)?;
        if !radius.is_finite() || radius < 0.0 {
            return Err(MathError::InvalidRadius);
        }
        let delta = finite(std::array::from_fn(|i| {
            center[i] - center[i].clamp(self.min[i], self.max[i])
        }))?;
        let distance = delta[0].hypot(delta[1]).hypot(delta[2]);
        let scale = center
            .iter()
            .chain(self.min.iter())
            .chain(self.max.iter())
            .map(|x| x.abs())
            .fold(radius, f64::max);
        let margin = 32.0 * f64::EPSILON * scale;
        Ok(distance <= radius || distance - radius <= margin)
    }
}
