//! Root-frame chain FK. No state is retained between requests.
use crate::robot::{JointType, Robot, Vector3};
use serde_json::Value;
use std::collections::HashMap;

/// Column-major, exactly as in Project 3: element (row, col) is 4*col+row.
pub type Matrix4 = [f64; 16];
pub fn identity() -> Matrix4 {
    [
        1., 0., 0., 0., 0., 1., 0., 0., 0., 0., 1., 0., 0., 0., 0., 1.,
    ]
}
pub fn multiply(a: &Matrix4, b: &Matrix4) -> Matrix4 {
    let mut out = [0.; 16];
    for c in 0..4 {
        for r in 0..4 {
            for k in 0..4 {
                out[4 * c + r] += a[4 * k + r] * b[4 * c + k];
            }
        }
    }
    out
}
pub fn translation(t: &Matrix4) -> Vector3 {
    [t[12], t[13], t[14]]
}
pub fn rotate(t: &Matrix4, v: Vector3) -> Vector3 {
    std::array::from_fn(|r| (0..3).map(|c| t[4 * c + r] * v[c]).sum())
}
fn pose(xyz: Vector3, [x, y, z, w]: [f64; 4]) -> Matrix4 {
    [
        1. - 2. * (y * y + z * z),
        2. * (x * y + z * w),
        2. * (x * z - y * w),
        0.,
        2. * (x * y - z * w),
        1. - 2. * (x * x + z * z),
        2. * (y * z + x * w),
        0.,
        2. * (x * z + y * w),
        2. * (y * z - x * w),
        1. - 2. * (x * x + y * y),
        0.,
        xyz[0],
        xyz[1],
        xyz[2],
        1.,
    ]
}
fn origin(xyz: Vector3, rpy: Vector3) -> Matrix4 {
    let (sr, cr) = (rpy[0] / 2.).sin_cos();
    let (sp, cp) = (rpy[1] / 2.).sin_cos();
    let (sy, cy) = (rpy[2] / 2.).sin_cos();
    let mut q = [
        sr * cp * cy - cr * sp * sy,
        cr * sp * cy + sr * cp * sy,
        cr * cp * sy - sr * sp * cy,
        cr * cp * cy + sr * sp * sy,
    ];
    let norm = q[0].hypot(q[1]).hypot(q[2]).hypot(q[3]);
    for v in &mut q {
        *v /= norm;
    }
    pose(xyz, q)
}
pub fn normalized(axis: Vector3) -> Result<Vector3, String> {
    let scale = axis.iter().map(|v| v.abs()).fold(0., f64::max);
    if scale == 0. || !axis.iter().all(|v| v.is_finite()) {
        return Err("invalid rotation axis".into());
    }
    let scaled = axis.map(|v| v / scale);
    let norm = scaled[0].hypot(scaled[1]).hypot(scaled[2]);
    Ok(scaled.map(|v| v / norm))
}
#[derive(Debug)]
pub struct Chain<'a> {
    robot: &'a Robot,
    /// All path joints, fixed included, in root-to-link order.
    joints: Vec<usize>,
    movable: Vec<usize>,
}
#[derive(Debug)]
pub struct JointFrame {
    pub joint_index: usize,
    /// Root-frame pose after origin and before this joint's motion.
    pub before_motion: Matrix4,
}
#[derive(Debug)]
pub struct ChainState {
    /// Positions in the same order as Chain::joint_names().
    pub positions: Vec<f64>,
    pub movable_frames: Vec<JointFrame>,
    pub endeffector: Matrix4,
}
/// Course layout: one [linear xyz, angular xyz] row per named joint.
#[derive(Debug)]
pub struct Jacobian {
    pub joint_names: Vec<String>,
    pub rows: Vec<[f64; 6]>,
}
impl Robot {
    pub fn chain(&self, endeffector: &str) -> Result<Chain<'_>, String> {
        let mut link = *self
            .link_index
            .get(endeffector)
            .ok_or_else(|| format!("unknown endeffector link: {endeffector}"))?;
        let mut joints = Vec::new();
        while link != self.root {
            let index = self.parent_joint[link].ok_or("link has no path to root")?;
            joints.push(index);
            link = self.joints[index].parent;
            if joints.len() > self.joints.len() {
                return Err("cycle in chain".into());
            }
        }
        joints.reverse();
        let movable = joints
            .iter()
            .copied()
            .filter(|&i| self.joints[i].kind != JointType::Fixed)
            .collect();
        Ok(Chain {
            robot: self,
            joints,
            movable,
        })
    }
}
impl Chain<'_> {
    /// Evaluate a fresh configuration, then differentiate the end-effector link origin.
    pub fn jacobian(&self, joint_state: &Value) -> Result<Jacobian, String> {
        let state = self.evaluate(joint_state)?;
        let end = translation(&state.endeffector);
        let mut rows = Vec::with_capacity(self.movable.len());
        for frame in &state.movable_frames {
            let joint = &self.robot.joints[frame.joint_index];
            let (linear, angular) = match joint.kind {
                JointType::Revolute | JointType::Continuous => {
                    // Normalize before rotation to avoid overflow for large finite axes.
                    let z = rotate(&frame.before_motion, normalized(joint.axis)?);
                    let origin = translation(&frame.before_motion);
                    let d = [end[0] - origin[0], end[1] - origin[1], end[2] - origin[2]];
                    (
                        [
                            z[1] * d[2] - z[2] * d[1],
                            z[2] * d[0] - z[0] * d[2],
                            z[0] * d[1] - z[1] * d[0],
                        ],
                        z,
                    )
                }
                JointType::Prismatic => (rotate(&frame.before_motion, joint.axis), [0.; 3]),
                JointType::Fixed => unreachable!("fixed joints have no movable frame"),
            };
            let row = [
                linear[0], linear[1], linear[2], angular[0], angular[1], angular[2],
            ];
            if !row.iter().all(|v| v.is_finite()) {
                return Err("non-finite Jacobian entry".into());
            }
            rows.push(row);
        }
        Ok(Jacobian {
            joint_names: self.joint_names().into_iter().map(str::to_owned).collect(),
            rows,
        })
    }

    pub fn joint_indices(&self) -> &[usize] {
        &self.joints
    }
    pub fn movable_indices(&self) -> &[usize] {
        &self.movable
    }
    pub fn joint_names(&self) -> Vec<&str> {
        self.movable
            .iter()
            .map(|&i| self.robot.joints[i].name.as_str())
            .collect()
    }
    pub fn evaluate(&self, joint_state: &Value) -> Result<ChainState, String> {
        let names = joint_state
            .get("name")
            .and_then(Value::as_array)
            .ok_or("joint_state.name must be an array")?;
        let values = joint_state
            .get("position")
            .and_then(Value::as_array)
            .ok_or("joint_state.position must be an array")?;
        if names.len() != values.len() {
            return Err("joint state arrays have different lengths".into());
        }
        let wanted: HashMap<_, _> = self
            .movable
            .iter()
            .enumerate()
            .map(|(slot, &i)| (self.robot.joints[i].name.as_str(), slot))
            .collect();
        let mut positions = vec![0.; self.movable.len()];
        for (name, value) in names.iter().zip(values) {
            let name = name.as_str().ok_or("joint name must be a string")?;
            if let Some(&slot) = wanted.get(name) {
                let q = value
                    .as_f64()
                    .filter(|v| v.is_finite())
                    .ok_or("chain joint position must be a finite number")?;
                positions[slot] = q;
            }
        }
        let mut current = identity();
        let mut movable_frames = Vec::new();
        let mut slot = 0;
        for &index in &self.joints {
            let joint = &self.robot.joints[index];
            current = multiply(&current, &origin(joint.origin.xyz, joint.origin.rpy));
            if joint.kind != JointType::Fixed {
                movable_frames.push(JointFrame {
                    joint_index: index,
                    before_motion: current,
                });
                let q = positions[slot];
                slot += 1;
                let motion = match joint.kind {
                    JointType::Prismatic => pose(joint.axis.map(|v| v * q), [0., 0., 0., 1.]),
                    JointType::Revolute | JointType::Continuous => {
                        let axis = normalized(joint.axis)?;
                        let (s, c) = (q / 2.).sin_cos();
                        pose([0.; 3], [axis[0] * s, axis[1] * s, axis[2] * s, c])
                    }
                    JointType::Fixed => unreachable!(),
                };
                current = multiply(&current, &motion);
            }
            if !current.iter().all(|v| v.is_finite()) {
                return Err("non-finite FK transform".into());
            }
        }
        Ok(ChainState {
            positions,
            movable_frames,
            endeffector: current,
        })
    }
}
