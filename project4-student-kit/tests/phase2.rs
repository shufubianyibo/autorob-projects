//! Cargo integration tests; not an external/grader test_* entry point.
use project4_starter::{
    kinematics::{identity, normalized, rotate, translation},
    robot::{JointType, Robot},
};
use serde_json::json;
use std::f64::consts::FRAC_PI_2;

fn close(actual: &[f64], expected: &[f64]) {
    assert_eq!(actual.len(), expected.len());
    for (a, b) in actual.iter().zip(expected) {
        assert!((a - b).abs() < 1e-10, "{actual:?} != {expected:?}");
    }
}
fn two_links(kind: &str, extra: &str) -> String {
    format!("<robot><link name='tip'/><link name='base'/><joint name='j' type='{kind}'><parent link='base'/><child link='tip'/>{extra}</joint></robot>")
}
fn empty() -> serde_json::Value {
    json!({"name":[],"position":[]})
}

#[test]
fn xml_features_defaults_and_owned_names() {
    let xml = r#"<?xml version="1.0"?><?course ok?>
<robot xmlns="urn:robot" xmlns:xacro="urn:xacro">
<!-- <joint name='fake'/> -->
<joint name='j&amp;&#65;' type='continuous'><parent link='b&amp;'/><child link='tip'/><axis/><origin xyz=' +1 &#10; .25 -2E+0 ' rpy='0 0 0'></origin><limit lower='bad'/></joint>
<link name='tip'/><link name='b&amp;'/>
<gazebo><![CDATA[<joint/>]]><link/><joint/></gazebo><transmission><joint name='ignored'/></transmission>
</robot>"#;
    let robot = Robot::parse(&xml.replace('\n', "\r\n")).unwrap();
    assert_eq!(robot.name, "robot");
    assert_eq!(robot.links[robot.root], "b&");
    assert_eq!(robot.joints.len(), 1);
    assert_eq!(robot.joints[0].name, "j&A");
    assert_eq!(robot.joints[0].axis, [1., 0., 0.]);
    assert_eq!(robot.joints[0].limits, None);
    close(&robot.joints[0].origin.xyz, &[1., 0.25, -2.]);
    let owned = Robot::parse(&String::from("  \n<robot><link name='only'/></robot>")).unwrap();
    assert_eq!(owned.links, vec!["only"]);
    assert!(owned.chain("only").unwrap().joint_names().is_empty());
}

#[test]
fn numeric_grammar_and_limit_rules() {
    for valid in ["1", "-0.5", ".25", "3.", "+1", "1.5e-1", "-2E+0", "1e-400"] {
        let robot = Robot::parse(&two_links(
            "prismatic",
            &format!("<limit lower='{valid}'/><origin xyz='{valid} 0 0'/>"),
        ))
        .unwrap();
        assert_eq!(robot.joints[0].limits.unwrap().1, 0.);
    }
    for invalid in [
        "", "two", "1_000", "0,5", "+", ".", "1e", "1e+", "1 2", "nan", "inf", "1e999", "0x1p0",
    ] {
        assert!(
            Robot::parse(&two_links(
                "revolute",
                &format!("<limit lower='{invalid}'/>")
            ))
            .is_err(),
            "{invalid}"
        );
    }
    for invalid in ["", "1 2", "1 2 3 4", "0,0,1", "0 two 0"] {
        assert!(Robot::parse(&two_links("fixed", &format!("<axis xyz='{invalid}'/>"))).is_err());
    }
    let fixed = Robot::parse(&two_links(
        "fixed",
        "<axis xyz='0 0 0'/><limit lower='bad'/>",
    ))
    .unwrap();
    assert_eq!(fixed.joints[0].kind, JointType::Fixed);
    for kind in ["revolute", "prismatic"] {
        assert!(Robot::parse(&two_links(kind, "")).is_err());
    }
    assert!(Robot::parse(&two_links("continuous", "<axis xyz='0 0 0'/>")).is_err());
}

#[test]
fn reject_required_invalid_descriptions_and_recover() {
    for xml in ["", "   ", "<robot>", "<other><link name='a'/></other>", "<robot/>",
        "<robot><gazebo><link name='a'/></gazebo></robot>",
        "<robot><link/></robot>", "<robot><link name='a'/><link name='b'/></robot>",
        "<robot><link name='a'/><joint type='fixed'/></robot>",
        "<robot><link name='a'/><joint name='j'/></robot>",
        "<robot><link name='a'/><joint name='j' type='fixed'><parent/><child link='a'/></joint></robot>",
        "<robot><link name='a'/><joint name='j' type='fixed'><parent link='missing'/><child link='a'/></joint></robot>",
        "<robot><link name='a'/><link name='a'/></robot>",
        "<robot><link name='a'/></robot><robot/>"] {
        assert!(Robot::parse(xml).is_err(),"accepted {xml}");
        assert!(Robot::parse("<robot><link name='ok'/></robot>").is_ok());
    }
    for kind in ["floating", "planar", "Revolute", "nonsense"] {
        assert!(Robot::parse(&two_links(kind, "")).is_err());
    }
    for value in [json!(null), json!(12), json!({}), json!([]), json!(false)] {
        assert!(Robot::from_value(&value).is_err());
    }
    // Unique root plus disconnected cycle must not pass or loop forever.
    let cycle="<robot><link name='root'/><link name='a'/><link name='b'/><joint name='x' type='fixed'><parent link='a'/><child link='b'/></joint><joint name='y' type='fixed'><parent link='b'/><child link='a'/></joint></robot>";
    assert!(Robot::parse(cycle).is_err());
}

#[test]
fn first_visual_validation_but_geometry_does_not_move_links() {
    for shape in [
        "<box size='1 2 3'/>",
        "<cylinder radius='.5' length='1.'/>",
        "<sphere radius='1e-1'/>",
        "<mesh filename='package://missing' scale='1 2 3'/>",
    ] {
        let xml=format!("<robot><link name='base'><visual><origin xyz='99 88 77'/><geometry>{shape}</geometry></visual><visual/></link></robot>");
        let robot = Robot::parse(&xml).unwrap();
        close(
            &robot
                .chain("base")
                .unwrap()
                .evaluate(&empty())
                .unwrap()
                .endeffector,
            &identity(),
        );
    }
    for bad in [
        "<visual/>",
        "<visual><geometry/></visual>",
        "<visual><geometry><capsule/></geometry></visual>",
        "<visual><geometry><box/></geometry></visual>",
        "<visual><geometry><sphere radius='x'/></geometry></visual>",
        "<visual><geometry><cylinder radius='1'/></geometry></visual>",
        "<visual><geometry><mesh/></geometry></visual>",
        "<visual><origin rpy='1 2'/><geometry><sphere radius='1'/></geometry></visual>",
    ] {
        assert!(Robot::parse(&format!("<robot><link name='a'>{bad}</link></robot>")).is_err());
    }
}

const BRANCH: &str = "<robot><link name='tip'/><link name='right'/><link name='base'/><link name='arm'/><link name='mount'/>
<joint name='tip_fixed' type='fixed'><parent link='mount'/><child link='tip'/><origin xyz='1 0 0'/></joint>
<joint name='other' type='prismatic'><parent link='base'/><child link='right'/><limit/></joint>
<joint name='slide' type='prismatic'><parent link='arm'/><child link='mount'/><axis xyz='2 0 0'/><limit lower='0' upper='.1'/></joint>
<joint name='turn' type='revolute'><parent link='base'/><child link='arm'/><axis xyz='0 0 2'/><limit lower='0' upper='.1'/></joint></robot>";
#[test]
fn branches_root_order_request_local_state_and_pre_motion_frames() {
    let robot = Robot::parse(BRANCH).unwrap();
    let chain = robot.chain("tip").unwrap();
    assert_eq!(chain.joint_names(), vec!["turn", "slide"]);
    assert_eq!(chain.joint_indices(), &[3, 2, 0]);
    let state=chain.evaluate(&json!({"name":["slide","turn","other","unknown","tip_fixed"],"position":[2,FRAC_PI_2,"ignored",false,null],"header":false,"velocity":12})).unwrap();
    close(&state.positions, &[FRAC_PI_2, 2.]);
    close(&translation(&state.endeffector), &[0., 5., 0.]); // exceeds limits without clamping
    close(
        &rotate(&state.movable_frames[1].before_motion, [1., 0., 0.]),
        &[0., 1., 0.],
    );
    close(
        &translation(&state.movable_frames[1].before_motion),
        &[0., 0., 0.],
    );
    close(
        &translation(&chain.evaluate(&empty()).unwrap().endeffector),
        &[1., 0., 0.],
    );
    close(
        &chain
            .evaluate(&json!({"name":["slide"],"position":[1]}))
            .unwrap()
            .positions,
        &[0., 1.],
    );
    for bad in [
        json!({"name":["turn"],"position":[]}),
        json!({"name":["turn"],"position":[true]}),
        json!({"name":["slide"],"position":["2"]}),
    ] {
        assert!(chain.evaluate(&bad).is_err());
    }
    assert!(robot.chain("missing").is_err());
    assert!(robot
        .chain("base")
        .unwrap()
        .evaluate(&empty())
        .unwrap()
        .movable_frames
        .is_empty());
    assert_eq!(robot.chain("right").unwrap().joint_names(), vec!["other"]);
}

#[test]
fn rotated_origin_fixed_middle_and_continuous_axis() {
    let xml=format!("<robot><link name='a'/><link name='b'/><link name='c'/><link name='d'/>
<joint name='rotate' type='continuous'><parent link='a'/><child link='b'/><axis xyz='0 0 1e200'/></joint>
<joint name='fixed' type='fixed'><parent link='b'/><child link='c'/><origin xyz='1 0 0' rpy='0 0 {FRAC_PI_2}'/></joint>
<joint name='slide' type='prismatic'><parent link='c'/><child link='d'/><origin xyz='1 0 0'/><axis xyz='2 0 0'/><limit/></joint></robot>");
    let robot = Robot::parse(&xml).unwrap();
    let chain = robot.chain("d").unwrap();
    let state = chain
        .evaluate(
            &json!({"name":["rotate","slide"],"position":[FRAC_PI_2+4.*std::f64::consts::PI,0.7]}),
        )
        .unwrap();
    close(
        &translation(&state.movable_frames[1].before_motion),
        &[-1., 1., 0.],
    );
    close(&translation(&state.endeffector), &[-2.4, 1., 0.]);
    close(
        &normalized([1e-200, 1e-200, 0.]).unwrap(),
        &[1. / 2f64.sqrt(), 1. / 2f64.sqrt(), 0.],
    );
    let fixed = Robot::parse(&two_links("fixed", "<origin xyz='1 2 3'/>")).unwrap();
    let state = fixed.chain("tip").unwrap().evaluate(&empty()).unwrap();
    assert!(state.positions.is_empty());
    close(&translation(&state.endeffector), &[1., 2., 3.]);
}

#[test]
fn rpy_matches_independent_sequential_vector_rotations() {
    // Independent expected vector: fixed X, then Y, then Z rotations, no matrix helper.
    let (r, p, y) = (0.3f64, -0.6f64, 1.2f64);
    let xml = two_links("fixed", &format!("<origin rpy='{r} {p} {y}'/>"));
    let robot = Robot::parse(&xml).unwrap();
    let t = robot
        .chain("tip")
        .unwrap()
        .evaluate(&empty())
        .unwrap()
        .endeffector;
    for v in [[1., 0., 0.], [0., 1., 0.], [0., 0., 1.]] {
        let a = [
            v[0],
            r.cos() * v[1] - r.sin() * v[2],
            r.sin() * v[1] + r.cos() * v[2],
        ];
        let b = [
            p.cos() * a[0] + p.sin() * a[2],
            a[1],
            -p.sin() * a[0] + p.cos() * a[2],
        ];
        let expected = [
            y.cos() * b[0] - y.sin() * b[1],
            y.sin() * b[0] + y.cos() * b[1],
            b[2],
        ];
        close(&rotate(&t, v), &expected);
    }
}

#[test]
fn long_chain_and_real_robots() {
    let mut xml = String::from("<robot><link name='l0'/>");
    for i in 1..=2000 {
        xml.push_str(&format!("<link name='l{i}'/><joint name='j{i}' type='continuous'><parent link='l{}'/><child link='l{i}'/><origin xyz='.001 0 0'/></joint>",i-1));
    }
    xml.push_str("</robot>");
    assert!(xml.len() > 65536);
    let robot = Robot::parse(&xml).unwrap();
    let chain = robot.chain("l2000").unwrap();
    assert_eq!(chain.joint_names().len(), 2000);
    close(
        &translation(&chain.evaluate(&empty()).unwrap().endeffector),
        &[2., 0., 0.],
    );
    for path in [
        "robots_副本/pan_tilt.urdf",
        "robots_副本/fetch/fetch.urdf",
        "robots_副本/dual_arm_cleaner.urdf",
    ] {
        let text = std::fs::read_to_string(path).unwrap();
        let robot = Robot::parse(&text).unwrap_or_else(|e| panic!("{path}: {e}"));
        for link in &robot.links {
            assert!(
                robot.chain(link).unwrap().evaluate(&empty()).is_ok(),
                "{path}: {link}"
            );
        }
    }
}
