//! Project 3's two-pass URDF validation, translated to an owned Rust model.
use roxmltree::Node;
use std::collections::{HashMap, HashSet};

pub type Vector3 = [f64; 3];
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum JointType {
    Fixed,
    Revolute,
    Continuous,
    Prismatic,
}
#[derive(Clone, Debug)]
pub struct Origin {
    pub xyz: Vector3,
    pub rpy: Vector3,
}
#[derive(Clone, Debug)]
pub struct Joint {
    pub name: String,
    pub kind: JointType,
    pub parent: usize,
    pub child: usize,
    pub origin: Origin,
    pub axis: Vector3,
    pub limits: Option<(f64, f64)>,
}
#[derive(Debug)]
pub struct Robot {
    pub name: String,
    pub links: Vec<String>,
    pub joints: Vec<Joint>,
    pub children: Vec<Vec<usize>>,
    pub root: usize,
    pub(crate) parent_joint: Vec<Option<usize>>,
    pub(crate) link_index: HashMap<String, usize>,
}
fn child<'a, 'i>(node: Node<'a, 'i>, tag: &str) -> Option<Node<'a, 'i>> {
    node.children()
        .find(|n| n.is_element() && n.tag_name().name() == tag)
}
fn attribute<'a>(node: Node<'a, '_>, key: &str) -> Result<&'a str, String> {
    node.attribute(key)
        .ok_or_else(|| format!("{} missing {key}", node.tag_name().name()))
}
// Match the course decimal grammar without a regex dependency.
fn number(text: &str) -> Result<f64, String> {
    let bytes = text.as_bytes();
    let mut i = 0;
    if matches!(bytes.first(), Some(b'+' | b'-')) {
        i += 1;
    }
    let start = i;
    while bytes.get(i).is_some_and(u8::is_ascii_digit) {
        i += 1;
    }
    let mut digits = i - start;
    if bytes.get(i) == Some(&b'.') {
        i += 1;
        let start = i;
        while bytes.get(i).is_some_and(u8::is_ascii_digit) {
            i += 1;
        }
        digits += i - start;
    }
    if digits == 0 {
        return Err(format!("invalid decimal: {text}"));
    }
    if matches!(bytes.get(i), Some(b'e' | b'E')) {
        i += 1;
        if matches!(bytes.get(i), Some(b'+' | b'-')) {
            i += 1;
        }
        let start = i;
        while bytes.get(i).is_some_and(u8::is_ascii_digit) {
            i += 1;
        }
        if i == start {
            return Err(format!("invalid exponent: {text}"));
        }
    }
    if i != bytes.len() {
        return Err(format!("invalid decimal: {text}"));
    }
    let value = text.parse::<f64>().map_err(|e| e.to_string())?;
    if !value.is_finite() {
        return Err("non-finite number".into());
    }
    Ok(value)
}
fn vector(text: Option<&str>, fallback: Vector3) -> Result<Vector3, String> {
    let Some(text) = text else {
        return Ok(fallback);
    };
    let mut tokens = text
        .split([' ', '\t', '\r', '\n'])
        .filter(|s| !s.is_empty());
    let mut result = [0.; 3];
    for value in &mut result {
        *value = number(tokens.next().ok_or("vector needs three numbers")?)?;
    }
    if tokens.next().is_some() {
        return Err("vector has more than three numbers".into());
    }
    Ok(result)
}
fn origin(node: Option<Node<'_, '_>>) -> Result<Origin, String> {
    Ok(Origin {
        xyz: vector(node.and_then(|n| n.attribute("xyz")), [0.; 3])?,
        rpy: vector(node.and_then(|n| n.attribute("rpy")), [0.; 3])?,
    })
}
fn visual(node: Node<'_, '_>) -> Result<(), String> {
    origin(child(node, "origin"))?;
    let geometry = child(node, "geometry").ok_or("visual missing geometry")?;
    let shape = geometry
        .children()
        .find(Node::is_element)
        .ok_or("empty geometry")?;
    match shape.tag_name().name() {
        "box" => {
            vector(Some(attribute(shape, "size")?), [0.; 3])?;
        }
        "cylinder" => {
            number(attribute(shape, "radius")?)?;
            number(attribute(shape, "length")?)?;
        }
        "sphere" => {
            number(attribute(shape, "radius")?)?;
        }
        "mesh" => {
            attribute(shape, "filename")?;
            vector(shape.attribute("scale"), [1.; 3])?;
        }
        _ => return Err("unsupported visual geometry".into()),
    }
    Ok(())
}
impl Robot {
    pub fn from_value(value: &serde_json::Value) -> Result<Self, String> {
        Self::parse(value.as_str().ok_or("robot_description must be a string")?)
    }
    pub fn parse(text: &str) -> Result<Self, String> {
        let doc = roxmltree::Document::parse(text).map_err(|e| e.to_string())?;
        let robot = doc.root_element();
        if robot.tag_name().name() != "robot" {
            return Err("root must be robot".into());
        }
        let mut result = Self {
            name: robot.attribute("name").unwrap_or("robot").into(),
            links: vec![],
            joints: vec![],
            children: vec![],
            root: 0,
            parent_joint: vec![],
            link_index: HashMap::new(),
        };
        for node in robot
            .children()
            .filter(|n| n.is_element() && n.tag_name().name() == "link")
        {
            let name = attribute(node, "name")?;
            if result
                .link_index
                .insert(name.into(), result.links.len())
                .is_some()
            {
                return Err("duplicate link".into());
            }
            result.links.push(name.into());
            if let Some(node) = child(node, "visual") {
                visual(node)?;
            }
        }
        if result.links.is_empty() {
            return Err("robot has no links".into());
        }
        result.children.resize(result.links.len(), vec![]);
        result.parent_joint.resize(result.links.len(), None);
        let mut joint_names = HashSet::new();
        for node in robot
            .children()
            .filter(|n| n.is_element() && n.tag_name().name() == "joint")
        {
            let name = attribute(node, "name")?.to_owned();
            if !joint_names.insert(name.clone()) {
                return Err("duplicate joint".into());
            }
            let kind = match attribute(node, "type")? {
                "fixed" => JointType::Fixed,
                "continuous" => JointType::Continuous,
                "revolute" => JointType::Revolute,
                "prismatic" => JointType::Prismatic,
                _ => return Err("unsupported joint type".into()),
            };
            let link = |tag| -> Result<usize, String> {
                let name = attribute(
                    child(node, tag).ok_or_else(|| format!("missing {tag}"))?,
                    "link",
                )?;
                result
                    .link_index
                    .get(name)
                    .copied()
                    .ok_or_else(|| format!("unknown link {name}"))
            };
            let parent = link("parent")?;
            let descendant = link("child")?;
            if parent == descendant || result.parent_joint[descendant].is_some() {
                return Err("invalid child ownership".into());
            }
            let axis = vector(
                child(node, "axis").and_then(|n| n.attribute("xyz")),
                [1., 0., 0.],
            )?;
            if kind != JointType::Fixed && axis == [0.; 3] {
                return Err("zero movable axis".into());
            }
            let limits = if matches!(kind, JointType::Revolute | JointType::Prismatic) {
                let limit = child(node, "limit").ok_or("joint requires limit")?;
                Some((
                    number(limit.attribute("lower").unwrap_or("0"))?,
                    number(limit.attribute("upper").unwrap_or("0"))?,
                ))
            } else {
                None
            };
            let joint = Joint {
                name,
                kind,
                parent,
                child: descendant,
                origin: origin(child(node, "origin"))?,
                axis,
                limits,
            };
            result.parent_joint[descendant] = Some(result.joints.len());
            result.children[parent].push(result.joints.len());
            result.joints.push(joint);
        }
        let roots: Vec<_> = result
            .parent_joint
            .iter()
            .enumerate()
            .filter(|(_, p)| p.is_none())
            .map(|(i, _)| i)
            .collect();
        if roots.len() != 1 {
            return Err("robot needs exactly one root".into());
        }
        result.root = roots[0];
        let mut seen = vec![false; result.links.len()];
        let mut stack = vec![result.root];
        let mut count = 0;
        while let Some(link) = stack.pop() {
            if seen[link] {
                return Err("cycle in robot".into());
            }
            seen[link] = true;
            count += 1;
            for &j in &result.children[link] {
                stack.push(result.joints[j].child);
            }
        }
        if count != result.links.len() {
            return Err("disconnected robot".into());
        }
        Ok(result)
    }
}
