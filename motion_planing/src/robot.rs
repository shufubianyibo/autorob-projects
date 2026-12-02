//! Immutable owned topology and full-tree FK for a supplied, request-local pose.

use crate::math3::{finite, normalized, Aabb3, MathError, RigidTransform, Vector3};
use std::{collections::HashSet, fmt};

#[derive(Clone, Debug, PartialEq, Eq)]
pub enum RobotError {
    Math(MathError),
    Topology,
    Joint,
    Configuration,
    Limit,
}
impl From<MathError> for RobotError {
    fn from(e: MathError) -> Self {
        Self::Math(e)
    }
}
impl fmt::Display for RobotError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::Math(e) => e.fmt(f),
            Self::Topology => f.write_str("robot needs unique names and one connected rooted tree"),
            Self::Joint => f.write_str("joint axis/type/limits are invalid"),
            Self::Configuration => {
                f.write_str("configuration needs one finite position per movable joint")
            }
            Self::Limit => f.write_str("joint position is outside its limits"),
        }
    }
}
impl std::error::Error for RobotError {}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum JointKind {
    Fixed,
    Revolute,
    Continuous,
    Prismatic,
}

#[derive(Clone, Debug)]
pub struct Link {
    name: String,
    bounds: Option<Aabb3>,
}
impl Link {
    /// None denotes an explicitly geometry-free frame, not a missing inferred mesh.
    pub fn new(name: impl Into<String>, bounds: Option<Aabb3>) -> Self {
        Self {
            name: name.into(),
            bounds,
        }
    }
    pub fn name(&self) -> &str {
        &self.name
    }
    pub fn bounds(&self) -> Option<Aabb3> {
        self.bounds
    }
}

#[derive(Clone, Debug)]
pub struct Joint {
    name: String,
    parent: usize,
    child: usize,
    kind: JointKind,
    origin: RigidTransform,
    axis: Vector3,
    limits: Option<(f64, f64)>,
}
impl Joint {
    pub fn new(
        name: impl Into<String>,
        parent: usize,
        child: usize,
        kind: JointKind,
        origin: RigidTransform,
        axis: Vector3,
        limits: Option<(f64, f64)>,
    ) -> Result<Self, RobotError> {
        finite(axis)?;
        match kind {
            JointKind::Fixed | JointKind::Continuous if limits.is_some() => {
                return Err(RobotError::Joint)
            }
            JointKind::Revolute | JointKind::Prismatic => {
                if !limits.is_some_and(|(lo, hi)| lo.is_finite() && hi.is_finite() && lo <= hi) {
                    return Err(RobotError::Joint);
                }
            }
            _ => (),
        }
        let axis = match kind {
            JointKind::Revolute | JointKind::Continuous => normalized(axis)?,
            JointKind::Prismatic => {
                normalized(axis)?;
                axis
            } // p4 convention: q * axis as written.
            JointKind::Fixed => axis,
        };
        Ok(Self {
            name: name.into(),
            parent,
            child,
            kind,
            origin,
            axis,
            limits,
        })
    }
    pub fn name(&self) -> &str {
        &self.name
    }
    pub fn parent(&self) -> usize {
        self.parent
    }
    pub fn child(&self) -> usize {
        self.child
    }
    pub fn kind(&self) -> JointKind {
        self.kind
    }
    pub fn origin(&self) -> RigidTransform {
        self.origin
    }
    pub fn axis(&self) -> Vector3 {
        self.axis
    }
    pub fn limits(&self) -> Option<(f64, f64)> {
        self.limits
    }
}

#[derive(Clone, Debug, PartialEq)]
pub struct Configuration {
    base: RigidTransform,
    positions: Vec<f64>,
}
impl Configuration {
    /// The collision core accepts arbitrary rigid base poses, not just planar ones.
    pub fn new(base: RigidTransform, positions: Vec<f64>) -> Result<Self, RobotError> {
        if !positions.iter().all(|v| v.is_finite()) {
            return Err(RobotError::Configuration);
        }
        Ok(Self { base, positions })
    }
    pub fn planar(
        x: f64,
        z: f64,
        rotation_y: f64,
        positions: Vec<f64>,
    ) -> Result<Self, RobotError> {
        Self::new(RigidTransform::planar(x, z, rotation_y)?, positions)
    }
    pub fn base(&self) -> RigidTransform {
        self.base
    }
    pub fn positions(&self) -> &[f64] {
        &self.positions
    }
}

#[derive(Clone, Debug)]
pub struct Robot {
    links: Vec<Link>,
    joints: Vec<Joint>,
    root: usize,
    traversal: Vec<usize>,
    parent_joint: Vec<Option<usize>>,
    movable: Vec<usize>,
    joint_to_dof: Vec<Option<usize>>,
    base_from_model: RigidTransform,
}
impl Robot {
    /// Explicit asset-frame conversion keeps URDF Z-up separate from world Y-up.
    pub fn new(
        links: Vec<Link>,
        joints: Vec<Joint>,
        base_from_model: RigidTransform,
    ) -> Result<Self, RobotError> {
        let n = links.len();
        if n == 0 || joints.len() != n - 1 {
            return Err(RobotError::Topology);
        }
        let mut names = HashSet::new();
        if links
            .iter()
            .any(|l| l.name.is_empty() || !names.insert(l.name.as_str()))
        {
            return Err(RobotError::Topology);
        }
        names.clear();
        if joints
            .iter()
            .any(|j| j.name.is_empty() || !names.insert(j.name.as_str()))
        {
            return Err(RobotError::Topology);
        }
        let mut parent_joint = vec![None; n];
        let mut children = vec![Vec::new(); n];
        for (i, joint) in joints.iter().enumerate() {
            if joint.parent >= n
                || joint.child >= n
                || joint.parent == joint.child
                || parent_joint[joint.child].is_some()
            {
                return Err(RobotError::Topology);
            }
            parent_joint[joint.child] = Some(i);
            children[joint.parent].push(joint.child);
        }
        let roots: Vec<_> = (0..n).filter(|&i| parent_joint[i].is_none()).collect();
        if roots.len() != 1 {
            return Err(RobotError::Topology);
        }
        let root = roots[0];
        let mut traversal = Vec::with_capacity(n);
        let mut visited = vec![false; n];
        let mut stack = vec![root];
        while let Some(link) = stack.pop() {
            if visited[link] {
                return Err(RobotError::Topology);
            }
            visited[link] = true;
            traversal.push(link);
            stack.extend(children[link].iter().rev().copied());
        }
        if traversal.len() != n {
            return Err(RobotError::Topology);
        }
        let mut movable = Vec::new();
        let mut joint_to_dof = vec![None; joints.len()];
        for &link in &traversal {
            if let Some(index) = parent_joint[link] {
                if joints[index].kind != JointKind::Fixed {
                    joint_to_dof[index] = Some(movable.len());
                    movable.push(index);
                }
            }
        }
        Ok(Self {
            links,
            joints,
            root,
            traversal,
            parent_joint,
            movable,
            joint_to_dof,
            base_from_model,
        })
    }
    pub fn links(&self) -> &[Link] {
        &self.links
    }
    pub fn joints(&self) -> &[Joint] {
        &self.joints
    }
    pub fn root(&self) -> usize {
        self.root
    }
    pub fn traversal(&self) -> &[usize] {
        &self.traversal
    }
    pub fn movable_joints(&self) -> &[usize] {
        &self.movable
    }
    pub fn base_from_model(&self) -> RigidTransform {
        self.base_from_model
    }

    /// Returns link-to-world transforms indexed by original link index. Includes
    /// all branches, fixed origins, arbitrary axes, and world/model/base conversion.
    pub fn forward_kinematics(&self, q: &Configuration) -> Result<Vec<RigidTransform>, RobotError> {
        self.validate_configuration(q)?;
        let mut frames = vec![RigidTransform::identity(); self.links.len()];
        for &link in &self.traversal {
            frames[link] = self.link_transform(q, &frames, link)?;
        }
        Ok(frames)
    }

    pub(crate) fn validate_configuration(&self, q: &Configuration) -> Result<(), RobotError> {
        if q.positions.len() != self.movable.len() {
            return Err(RobotError::Configuration);
        }
        for (&index, &value) in self.movable.iter().zip(&q.positions) {
            if self.joints[index]
                .limits
                .is_some_and(|(lo, hi)| value < lo || value > hi)
            {
                return Err(RobotError::Limit);
            }
        }
        Ok(())
    }

    /// One FK link step, shared by synchronous queries and the resumable planner.
    pub(crate) fn link_transform(
        &self,
        q: &Configuration,
        frames: &[RigidTransform],
        link: usize,
    ) -> Result<RigidTransform, RobotError> {
        let Some(index) = self.parent_joint[link] else {
            return Ok(q.base.compose(self.base_from_model)?);
        };
        let joint = &self.joints[index];
        let value = self.joint_to_dof[index].map_or(0., |i| q.positions[i]);
        let motion = match joint.kind {
            JointKind::Fixed => RigidTransform::identity(),
            JointKind::Revolute | JointKind::Continuous => {
                RigidTransform::axis_angle(joint.axis, value)?
            }
            JointKind::Prismatic => {
                RigidTransform::translation(std::array::from_fn(|i| value * joint.axis[i]))?
            }
        };
        Ok(frames[joint.parent]
            .compose(joint.origin)?
            .compose(motion)?)
    }
}
