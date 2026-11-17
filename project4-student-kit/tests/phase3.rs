//! Pure Jacobian checks. Reference FK deliberately uses row-major matrices and Rodrigues.
use project4_starter::robot::{JointType, Robot};
use serde_json::{json, Value};
use std::collections::HashMap;
use std::f64::consts::FRAC_PI_2;

const TWO_LINK: &str = "<robot><link name='base'/><link name='upper'/><link name='fore'/><link name='tip'/>
<joint name='shoulder' type='revolute'><parent link='base'/><child link='upper'/><axis xyz='0 0 1'/><limit lower='-3' upper='3'/></joint>
<joint name='elbow' type='revolute'><parent link='upper'/><child link='fore'/><origin xyz='1 0 0'/><axis xyz='0 0 1'/><limit lower='-3' upper='3'/></joint>
<joint name='tip_mount' type='fixed'><parent link='fore'/><child link='tip'/><origin xyz='1 0 0'/></joint></robot>";
fn empty() -> Value {
    json!({"name":[], "position":[]})
}
fn assert_rows(actual: &[[f64; 6]], expected: &[[f64; 6]], tolerance: f64) {
    assert_eq!(actual.len(), expected.len());
    for (i, (a, b)) in actual.iter().zip(expected).enumerate() {
        for k in 0..6 {
            assert!(
                (a[k] - b[k]).abs() <= tolerance,
                "row {i}, component {k}: {} != {}",
                a[k],
                b[k]
            );
        }
    }
}
#[test]
fn worked_example_and_planar_configurations() {
    let robot = Robot::parse(TWO_LINK).unwrap();
    let chain = robot.chain("tip").unwrap();
    let result = chain
        .jacobian(&json!({"name":["shoulder","elbow"],"position":[0,FRAC_PI_2]}))
        .unwrap();
    assert_eq!(result.joint_names, vec!["shoulder", "elbow"]);
    assert_rows(
        &result.rows,
        &[[-1., 1., 0., 0., 0., 1.], [-1., 0., 0., 0., 0., 1.]],
        1e-12,
    );
    for (q1, q2) in [(0.3f64, -0.9f64), (7., -4.), (-1.7, 2.4)] {
        let expected = [
            [
                -q1.sin() - (q1 + q2).sin(),
                q1.cos() + (q1 + q2).cos(),
                0.,
                0.,
                0.,
                1.,
            ],
            [-(q1 + q2).sin(), (q1 + q2).cos(), 0., 0., 0., 1.],
        ];
        assert_rows(
            &chain
                .jacobian(&json!({"name":["elbow","shoulder"],"position":[q2,q1]}))
                .unwrap()
                .rows,
            &expected,
            1e-12,
        );
    }
}
#[test]
fn rotated_origins_fixed_middle_tip_and_branch() {
    let xml=format!("<robot><link name='tip'/><link name='mount'/><link name='base'/><link name='rot'/><link name='slide'/><link name='branch'/>
<joint name='last' type='fixed'><parent link='slide'/><child link='tip'/><origin xyz='1 0 0'/></joint>
<joint name='other' type='continuous'><parent link='base'/><child link='branch'/></joint>
<joint name='move' type='prismatic'><parent link='mount'/><child link='slide'/><axis xyz='2 0 0'/><limit/></joint>
<joint name='fixed' type='fixed'><parent link='rot'/><child link='mount'/><origin xyz='1 0 0'/></joint>
<joint name='turn' type='continuous'><parent link='base'/><child link='rot'/><origin xyz='3 4 5' rpy='{FRAC_PI_2} 0 0'/><axis xyz='0 0 9'/></joint></robot>");
    let robot = Robot::parse(&xml).unwrap();
    let chain = robot.chain("tip").unwrap();
    let value = chain
        .jacobian(&json!({"name":["move","other","last"],"position":[0.5,false,"ignored"]}))
        .unwrap();
    assert_eq!(value.joint_names, vec!["turn", "move"]);
    // Rotated z points along -Y; tip is 3m along +X from joint origin.
    assert_rows(
        &value.rows,
        &[[0., 0., 3., 0., -1., 0.], [2., 0., 0., 0., 0., 0.]],
        1e-12,
    );
    let value = chain
        .jacobian(&json!({"name":["turn","move"],"position":[FRAC_PI_2,0.5]}))
        .unwrap();
    assert_rows(
        &value.rows,
        &[[-3., 0., 0., 0., -1., 0.], [0., 0., 2., 0., 0., 0.]],
        1e-12,
    );
    assert!(robot
        .chain("base")
        .unwrap()
        .jacobian(&empty())
        .unwrap()
        .rows
        .is_empty());
    let fixed=Robot::parse("<robot><link name='a'/><link name='b'/><joint name='fixed' type='fixed'><parent link='a'/><child link='b'/><origin xyz='1 2 3'/></joint></robot>").unwrap();
    let result = fixed.chain("b").unwrap().jacobian(&empty()).unwrap();
    assert!(result.rows.is_empty() && result.joint_names.is_empty());
}
#[test]
fn partial_state_errors_and_extreme_axis_scales() {
    let robot = Robot::parse(TWO_LINK).unwrap();
    let chain = robot.chain("tip").unwrap();
    for bad in [
        json!({"name":["elbow"],"position":[]}),
        json!({"name":["elbow"],"position":[true]}),
        json!({"name":["shoulder"],"position":["0"]}),
    ] {
        assert!(chain.jacobian(&bad).is_err());
    }
    let partial = chain
        .jacobian(
            &json!({"name":["elbow","unknown","tip_mount"],"position":[FRAC_PI_2,null,false]}),
        )
        .unwrap();
    assert_rows(
        &partial.rows,
        &[[-1., 1., 0., 0., 0., 1.], [-1., 0., 0., 0., 0., 1.]],
        1e-12,
    );
    assert_rows(
        &chain.jacobian(&empty()).unwrap().rows,
        &[[0., 2., 0., 0., 0., 1.], [0., 1., 0., 0., 0., 1.]],
        1e-12,
    );
    for scale in ["1e-200", "1e200"] {
        let scaled =
            Robot::parse(&TWO_LINK.replace("xyz='0 0 1'", &format!("xyz='0 0 {scale}'"))).unwrap();
        assert_rows(
            &scaled
                .chain("tip")
                .unwrap()
                .jacobian(&empty())
                .unwrap()
                .rows,
            &[[0., 2., 0., 0., 0., 1.], [0., 1., 0., 0., 0., 1.]],
            1e-12,
        );
    }
}

// Independent oracle: no production FK, chain extraction, normalization, or matrix helpers.
type M = [[f64; 4]; 4];
fn id() -> M {
    [
        [1., 0., 0., 0.],
        [0., 1., 0., 0.],
        [0., 0., 1., 0.],
        [0., 0., 0., 1.],
    ]
}
fn mul(a: M, b: M) -> M {
    std::array::from_fn(|r| std::array::from_fn(|c| (0..4).map(|k| a[r][k] * b[k][c]).sum()))
}
fn rodrigues(axis: [f64; 3], angle: f64) -> M {
    let n = axis[0].hypot(axis[1]).hypot(axis[2]);
    let a = axis.map(|x| x / n);
    let cross = [[0., -a[2], a[1]], [a[2], 0., -a[0]], [-a[1], a[0], 0.]];
    let mut t = id();
    for r in 0..3 {
        for c in 0..3 {
            t[r][c] = angle.cos() * f64::from(r == c)
                + (1. - angle.cos()) * a[r] * a[c]
                + angle.sin() * cross[r][c];
        }
    }
    t
}
fn reference(robot: &Robot, positions: &HashMap<String, f64>) -> HashMap<String, M> {
    let mut poses = HashMap::new();
    let mut pending = vec![(robot.root, id())];
    while let Some((link, t)) = pending.pop() {
        poses.insert(robot.links[link].clone(), t);
        // Scan parent relations rather than using the production chain or adjacency.
        for joint in robot.joints.iter().filter(|j| j.parent == link) {
            let [r, p, y] = joint.origin.rpy;
            let mut o = mul(
                mul(rodrigues([0., 0., 1.], y), rodrigues([0., 1., 0.], p)),
                rodrigues([1., 0., 0.], r),
            );
            for (i, &v) in joint.origin.xyz.iter().enumerate() {
                o[i][3] = v;
            }
            let q = *positions.get(&joint.name).unwrap_or(&0.);
            let motion = match joint.kind {
                JointType::Fixed => id(),
                JointType::Revolute | JointType::Continuous => rodrigues(joint.axis, q),
                JointType::Prismatic => {
                    let mut m = id();
                    for (i, &v) in joint.axis.iter().enumerate() {
                        m[i][3] = q * v;
                    }
                    m
                }
            };
            pending.push((joint.child, mul(mul(t, o), motion)));
        }
    }
    poses
}
fn finite_difference(robot: &Robot, link: &str, positions: HashMap<String, f64>) {
    let names: Vec<_> = positions.keys().cloned().collect();
    let values: Vec<_> = names.iter().map(|n| positions[n]).collect();
    let actual = robot
        .chain(link)
        .unwrap()
        .jacobian(&json!({"name":names,"position":values}))
        .unwrap();
    let base = reference(robot, &positions)[link];
    let h = 1e-6;
    for (name, row) in actual.joint_names.iter().zip(&actual.rows) {
        let q = *positions.get(name).unwrap_or(&0.);
        let mut plus = positions.clone();
        plus.insert(name.clone(), q + h);
        let mut minus = positions.clone();
        minus.insert(name.clone(), q - h);
        let p = reference(robot, &plus)[link];
        let m = reference(robot, &minus)[link];
        let mut expected = [0.; 6];
        for r in 0..3 {
            expected[r] = (p[r][3] - m[r][3]) / (2. * h);
        }
        // dR/dq * R^T is the root-frame angular-velocity skew matrix.
        let omega: [[f64; 3]; 3] = std::array::from_fn(|r| {
            std::array::from_fn(|c| {
                (0..3)
                    .map(|k| (p[r][k] - m[r][k]) / (2. * h) * base[c][k])
                    .sum()
            })
        });
        expected[3] = (omega[2][1] - omega[1][2]) / 2.;
        expected[4] = (omega[0][2] - omega[2][0]) / 2.;
        expected[5] = (omega[1][0] - omega[0][1]) / 2.;
        assert_rows(&[*row], &[expected], 2e-6);
    }
}
fn spatial_robot(n: usize) -> Robot {
    let mut xml=String::from("<robot><link name='base'/><link name='side'/><joint name='side_joint' type='continuous'><parent link='base'/><child link='side'/></joint>");
    let mut parent = String::from("base");
    for i in 0..n {
        let kind = ["revolute", "continuous", "prismatic"][i % 3];
        xml.push_str(&format!("<link name='l{i}'/><joint name='j{i}' type='{kind}'><parent link='{parent}'/><child link='l{i}'/><origin xyz='.1 -.2 .3' rpy='.2 -.4 .1'/><axis xyz='1 2 -1'/><limit lower='-.1' upper='.1'/></joint><link name='f{i}'/><joint name='fixed{i}' type='fixed'><parent link='l{i}'/><child link='f{i}'/><origin xyz='.05 .1 -.03' rpy='-.1 .3 .2'/></joint>"));
        parent = format!("f{i}");
    }
    xml.push_str("</robot>");
    Robot::parse(&xml).unwrap()
}
#[test]
fn spatial_nine_dof_linear_and_angular_finite_differences() {
    let robot = spatial_robot(9);
    assert_eq!(
        robot
            .chain("f8")
            .unwrap()
            .jacobian(&empty())
            .unwrap()
            .rows
            .len(),
        9
    );
    for sample in 0..5 {
        let mut positions: HashMap<_, _> = (0..9)
            .map(|i| (format!("j{i}"), 0.17 * (i as f64) - 0.31 * (sample as f64)))
            .collect();
        positions.insert("side_joint".into(), 123.);
        finite_difference(&robot, "f8", positions);
    }
    finite_difference(
        &robot,
        "f5",
        HashMap::from([("j0".into(), 0.7), ("j3".into(), -0.8)]),
    );
}
#[test]
fn real_robot_linear_and_angular_finite_differences() {
    for path in [
        "robots_副本/pan_tilt.urdf",
        "robots_副本/fetch/fetch.urdf",
        "robots_副本/dual_arm_cleaner.urdf",
    ] {
        let robot = Robot::parse(&std::fs::read_to_string(path).unwrap()).unwrap();
        let positions = robot
            .joints
            .iter()
            .enumerate()
            .filter(|(_, j)| j.kind != JointType::Fixed)
            .map(|(i, j)| (j.name.clone(), 0.03 * (i as f64 + 1.)))
            .collect::<HashMap<_, _>>();
        for (i, link) in robot.links.iter().enumerate() {
            if robot.children[i].is_empty() {
                finite_difference(&robot, link, positions.clone());
            }
        }
    }
}
#[test]
fn long_chain_has_one_finite_row_per_joint() {
    let robot = spatial_robot(100);
    let result = robot.chain("f99").unwrap().jacobian(&empty()).unwrap();
    assert_eq!(
        result.joint_names,
        (0..100).map(|i| format!("j{i}")).collect::<Vec<_>>()
    );
    assert_eq!(result.rows.len(), 100);
    assert!(result.rows.iter().flatten().all(|v| v.is_finite()));
}
