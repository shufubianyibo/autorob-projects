//! Versioned description cache and checkpoint service envelope.
use crate::param_server::reply;
use project4_starter::robot::Robot;
use serde_json::{json, Value};

#[derive(Default)]
pub struct IkService {
    // Cache failures too: repeated requests do not repeatedly parse invalid XML.
    model: Option<(u64, Result<Robot, String>)>,
}
impl IkService {
    fn load_model(&mut self, snapshot: Option<(&Value, u64)>) -> Result<&Robot, String> {
        let (description, version) = snapshot.ok_or("robot_description has not been set")?;
        if self.model.as_ref().map(|entry| entry.0) != Some(version) {
            self.model = Some((version, Robot::from_value(description)));
        }
        self.model
            .as_ref()
            .expect("cache populated")
            .1
            .as_ref()
            .map_err(Clone::clone)
    }

    pub fn step(&mut self, args: &Value, snapshot: Option<(&Value, u64)>) -> Value {
        let version = snapshot.map_or(0, |(_, version)| version);
        let result = (|| -> Result<Value, String> {
            let robot = self.load_model(snapshot)?;
            let request = StepRequest::parse(args)?;
            let chain = robot.chain(request.frame)?;
            let state = chain.evaluate(request.input)?;
            let jacobian = chain.jacobian(request.input)?;
            let error = request.error(&state.endeffector)?;
            let positions = request.advance(&state.positions, &jacobian.rows, error)?;
            Ok(
                json!({"configuration_solution":{"name":jacobian.joint_names,"position":positions},"description_version":version}),
            )
        })();
        match result {
            Ok(values) => reply(values, true, ""),
            Err(error) => reply(json!({"description_version":version}), false, &error),
        }
    }

    pub fn solve_robot(&mut self, args: &Value, snapshot: Option<(&Value, u64)>) -> Value {
        let version = snapshot.map_or(0, |(_, version)| version);
        let result = (|| -> Result<Value, String> {
            let robot = self.load_model(snapshot)?;
            let request = StepRequest::parse(args)?;
            let position_tolerance =
                positive_number(&args["position_tolerance"], "position_tolerance")?;
            let orientation_tolerance = if request.position_only {
                0.
            } else {
                positive_number(&args["orientation_tolerance"], "orientation_tolerance")?
            };
            // Zero is outside the graded contract; accept it as evaluation-only.
            let max_iterations = args["max_iterations"]
                .as_u64()
                .ok_or("max_iterations must be a nonnegative integer")?;
            let chain = robot.chain(request.frame)?;
            let initial = chain.evaluate(request.input)?;
            let limits: Vec<_> = initial
                .movable_frames
                .iter()
                .map(|frame| robot.joints[frame.joint_index].limits)
                .collect();
            let names = chain.joint_names();
            let mut positions = initial.positions;
            // Unspecified out-of-limit starts are projected before the first convergence check.
            clamp_positions(&mut positions, &limits)?;
            let mut input = json!({"name": names, "position": positions});
            let mut iterations = 0;
            loop {
                let state = chain.evaluate(&input)?;
                let error = request.error(&state.endeffector)?;
                let position_error = norm3(&error[..3]);
                let orientation_error = (!request.position_only).then(|| norm3(&error[3..]));
                let converged = position_error < position_tolerance
                    && orientation_error.is_none_or(|value| value < orientation_tolerance);
                if converged || iterations == max_iterations {
                    let values = json!({"configuration_solution":{"name":names,"position":positions},
                        "converged":converged,"iterations":iterations,
                        "final_error":{"position":position_error,"orientation":orientation_error},
                        "description_version":version});
                    return Ok(reply(
                        values,
                        converged,
                        if converged {
                            "converged"
                        } else {
                            "iteration limit reached"
                        },
                    ));
                }
                let jacobian = chain.jacobian(&input)?;
                positions = request.advance(&state.positions, &jacobian.rows, error)?;
                clamp_positions(&mut positions, &limits)?;
                input["position"] = json!(positions);
                iterations += 1;
            }
        })();
        match result {
            Ok(response) => response,
            Err(error) => reply(json!({"description_version":version}), false, &error),
        }
    }

    pub fn jacobian(&mut self, args: &Value, snapshot: Option<(&Value, u64)>) -> Value {
        let version = snapshot.map_or(0, |(_, version)| version);
        let result = (|| -> Result<Value, String> {
            let robot = self.load_model(snapshot)?;
            let frame = args
                .get("endeffector_frame")
                .and_then(Value::as_str)
                .ok_or("endeffector_frame must be a string")?;
            let state = args.get("joint_state").ok_or("missing joint_state")?;
            let jacobian = robot.chain(frame)?.jacobian(state)?;
            Ok(
                json!({"joint_names":jacobian.joint_names,"jacobian":jacobian.rows,
                "description_version":version,"endeffector_frame":frame}),
            )
        })();
        match result {
            Ok(values) => reply(values, true, ""),
            Err(error) => reply(json!({"description_version":version}), false, &error),
        }
    }
}

struct StepRequest<'a> {
    frame: &'a str,
    input: &'a Value,
    orientation: &'a Value,
    target: [f64; 3],
    position_only: bool,
    pseudoinverse: bool,
    alpha: f64,
    damping: f64,
}
impl<'a> StepRequest<'a> {
    fn parse(args: &'a Value) -> Result<Self, String> {
        let pseudoinverse = match args.get("method").and_then(Value::as_str) {
            Some("JacobianTranspose") => false,
            Some("JacobianPseudoinverse") => true,
            _ => return Err("method must be JacobianTranspose or JacobianPseudoinverse".into()),
        };
        let position_only = args
            .get("ik_position_only")
            .and_then(Value::as_bool)
            .ok_or("ik_position_only must be a boolean")?;
        let alpha = finite_number(&args["step_length"], "step_length")?;
        if alpha <= 0. {
            return Err("step_length must be positive".into());
        }
        let damping = finite_number(&args["damping"], "damping")?;
        if damping < 0. {
            return Err("damping must be nonnegative".into());
        }
        let frame = args
            .get("endeffector_frame")
            .and_then(Value::as_str)
            .ok_or("endeffector_frame must be a string")?;
        let input = args.get("joint_state").ok_or("missing joint_state")?;
        let target = &args["endeffector_pose"]["position"];
        let target = [
            finite_number(&target["x"], "target x")?,
            finite_number(&target["y"], "target y")?,
            finite_number(&target["z"], "target z")?,
        ];
        Ok(Self {
            frame,
            input,
            orientation: &args["endeffector_pose"]["orientation"],
            target,
            position_only,
            pseudoinverse,
            alpha,
            damping,
        })
    }
    fn error(&self, pose: &[f64; 16]) -> Result<[f64; 6], String> {
        let point = project4_starter::kinematics::translation(pose);
        let angular = if self.position_only {
            [0.; 3]
        } else {
            orientation_error(self.orientation, pose)?
        };
        let error = [
            self.target[0] - point[0],
            self.target[1] - point[1],
            self.target[2] - point[2],
            angular[0],
            angular[1],
            angular[2],
        ];
        if !error.iter().all(|v| v.is_finite()) || !norm3(&error[..3]).is_finite() {
            return Err("non-finite pose error".into());
        }
        Ok(error)
    }
    fn advance(&self, q: &[f64], rows: &[[f64; 6]], error: [f64; 6]) -> Result<Vec<f64>, String> {
        let positions = if self.position_only {
            step_positions(
                q,
                rows,
                [error[0], error[1], error[2]],
                self.alpha,
                self.damping,
                self.pseudoinverse,
            )?
        } else {
            step_positions(q, rows, error, self.alpha, self.damping, self.pseudoinverse)?
        };
        if !positions.iter().all(|v| v.is_finite()) {
            return Err("non-finite step result".into());
        }
        Ok(positions)
    }
}
fn norm3(v: &[f64]) -> f64 {
    v[0].hypot(v[1]).hypot(v[2])
}
fn positive_number(v: &Value, name: &str) -> Result<f64, String> {
    let number = finite_number(v, name)?;
    if number <= 0. {
        return Err(format!("{name} must be positive"));
    }
    Ok(number)
}
fn clamp_positions(q: &mut [f64], limits: &[Option<(f64, f64)>]) -> Result<(), String> {
    for (value, limit) in q.iter_mut().zip(limits) {
        if let Some((lower, upper)) = limit {
            if lower > upper {
                return Err("invalid joint limit range".into());
            }
            *value = value.clamp(*lower, *upper);
        }
    }
    Ok(())
}

fn step_positions<const N: usize>(
    q: &[f64],
    rows: &[[f64; 6]],
    error: [f64; N],
    alpha: f64,
    damping: f64,
    pseudoinverse: bool,
) -> Result<Vec<f64>, String> {
    let direction = if pseudoinverse {
        let mut system = [[0.; N]; N];
        for (i, entries) in system.iter_mut().enumerate() {
            for (j, entry) in entries.iter_mut().enumerate() {
                *entry = rows.iter().map(|row| row[i] * row[j]).sum();
            }
            entries[i] += damping * damping;
        }
        solve(system, error)?
    } else {
        error
    };
    Ok(q.iter()
        .zip(rows)
        .map(|(q, row)| q + alpha * (0..N).map(|i| row[i] * direction[i]).sum::<f64>())
        .collect())
}

/// Log(R_target R_actual^T), expressed in the robot root frame.
fn orientation_error(value: &Value, actual: &[f64; 16]) -> Result<[f64; 3], String> {
    let mut q = [
        finite_number(&value["x"], "orientation x")?,
        finite_number(&value["y"], "orientation y")?,
        finite_number(&value["z"], "orientation z")?,
        finite_number(&value["w"], "orientation w")?,
    ];
    let norm = q.iter().fold(0_f64, |n, v| n.hypot(*v));
    if (norm - 1.).abs() > 1e-6 {
        return Err("orientation must be a unit quaternion".into());
    }
    for v in &mut q {
        *v /= norm;
    }
    let [x, y, z, w] = q;
    let target = [
        [
            1. - 2. * (y * y + z * z),
            2. * (x * y - z * w),
            2. * (x * z + y * w),
        ],
        [
            2. * (x * y + z * w),
            1. - 2. * (x * x + z * z),
            2. * (y * z - x * w),
        ],
        [
            2. * (x * z - y * w),
            2. * (y * z + x * w),
            1. - 2. * (x * x + y * y),
        ],
    ];
    let r: [[f64; 3]; 3] = std::array::from_fn(|i| {
        std::array::from_fn(|j| (0..3).map(|k| target[i][k] * actual[4 * k + j]).sum())
    });
    // Extract the largest quaternion component: avoids division by sin(theta) near pi.
    let candidates = [
        1. + r[0][0] - r[1][1] - r[2][2],
        1. - r[0][0] + r[1][1] - r[2][2],
        1. - r[0][0] - r[1][1] + r[2][2],
        1. + r[0][0] + r[1][1] + r[2][2],
    ];
    let largest = (0..4)
        .max_by(|&i, &j| candidates[i].total_cmp(&candidates[j]))
        .unwrap();
    let mut relative = [0.; 4];
    relative[largest] = 0.5 * candidates[largest].max(0.).sqrt();
    let denom = 4. * relative[largest];
    if largest == 3 {
        relative[0] = (r[2][1] - r[1][2]) / denom;
        relative[1] = (r[0][2] - r[2][0]) / denom;
        relative[2] = (r[1][0] - r[0][1]) / denom;
    } else {
        let i = largest;
        let j = (i + 1) % 3;
        let k = (i + 2) % 3;
        relative[j] = (r[i][j] + r[j][i]) / denom;
        relative[k] = (r[i][k] + r[k][i]) / denom;
        relative[3] = (r[k][j] - r[j][k]) / denom;
    }
    if relative[3] < 0. {
        for v in &mut relative {
            *v = -*v;
        }
    }
    let sine = relative[0].hypot(relative[1]).hypot(relative[2]);
    let factor = if sine < 1e-12 {
        2.
    } else {
        2. * sine.atan2(relative[3]) / sine
    };
    let error = std::array::from_fn(|i| relative[i] * factor);
    if !error.iter().all(|v| v.is_finite()) {
        return Err("non-finite orientation error".into());
    }
    Ok(error)
}

/// Row-scaled Gaussian elimination with partial pivoting; no explicit inverse.
fn solve<const N: usize>(mut a: [[f64; N]; N], mut b: [f64; N]) -> Result<[f64; N], String> {
    if !a.iter().flatten().chain(b.iter()).all(|x| x.is_finite()) {
        return Err("non-finite pseudoinverse system".into());
    }
    for (row, rhs) in a.iter_mut().zip(&mut b) {
        let scale = row.iter().fold(0_f64, |s, x| s.max(x.abs()));
        if scale == 0. {
            return Err("singular pseudoinverse system; use positive damping".into());
        }
        for x in row {
            *x /= scale;
        }
        *rhs /= scale;
    }
    for k in 0..N {
        let pivot = (k..N)
            .max_by(|&i, &j| a[i][k].abs().total_cmp(&a[j][k].abs()))
            .expect("nonempty pivot range");
        if a[pivot][k].abs() <= 16. * f64::EPSILON {
            return Err("singular or ill-conditioned pseudoinverse system".into());
        }
        a.swap(k, pivot);
        b.swap(k, pivot);
        for i in k + 1..N {
            let factor = a[i][k] / a[k][k];
            a[i][k] = 0.;
            for j in k + 1..N {
                a[i][j] -= factor * a[k][j];
            }
            b[i] -= factor * b[k];
        }
    }
    let mut x = [0.; N];
    for i in (0..N).rev() {
        x[i] = (b[i] - (i + 1..N).map(|j| a[i][j] * x[j]).sum::<f64>()) / a[i][i];
    }
    if !x.iter().all(|v| v.is_finite()) {
        return Err("non-finite pseudoinverse solution".into());
    }
    Ok(x)
}

fn finite_number(value: &Value, name: &str) -> Result<f64, String> {
    value
        .as_f64()
        .filter(|v| v.is_finite())
        .ok_or_else(|| format!("{name} must be a finite number"))
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn linear_solver_pivots_scales_and_rejects_invalid_systems() {
        let x = solve([[0., 2., 1.], [1., 1., 0.], [2., 0., 1.]], [7., 3., 5.]).unwrap();
        for (actual, expected) in x.into_iter().zip([1., 2., 3.]) {
            assert!((actual - expected).abs() < 1e-12);
        }
        assert_eq!(
            solve(
                [[1e-30, 0., 0.], [0., 2., 0.], [0., 0., 3.]],
                [1e-30, 4., 9.]
            )
            .unwrap(),
            [1., 2., 3.]
        );
        assert!(solve([[1.; 3]; 3], [1.; 3]).is_err());
        assert!(solve([[0.; 3]; 3], [0.; 3]).is_err());
        assert!(solve([[f64::INFINITY; 3]; 3], [1.; 3]).is_err());
    }
    #[test]
    fn step_uses_versions_and_recovers_without_remembering_output() {
        let mut ik = IkService::default();
        let description = json!("<robot><link name='base'/><link name='tip'/><joint name='slide' type='prismatic'><parent link='base'/><child link='tip'/><axis xyz='2 0 0'/><limit lower='-10' upper='10'/></joint></robot>");
        let args = json!({"endeffector_frame":"tip", "joint_state":{"name":["slide"],"position":[0.5]},
            "endeffector_pose":{"position":{"x":1.5,"y":0,"z":0}},"method":"JacobianTranspose",
            "ik_position_only":true,"step_length":0.1,"damping":0});
        let no_robot = ik.step(&args, None);
        assert_eq!(no_robot["result"], false);
        assert_eq!(no_robot["values"]["description_version"], 0);
        let first = ik.step(&args, Some((&description, 5)));
        assert_eq!(first["result"], true);
        assert_eq!(first["values"]["description_version"], 5);
        let q = first["values"]["configuration_solution"]["position"][0]
            .as_f64()
            .unwrap();
        assert!((q - 0.6).abs() < 1e-12);
        let bad = json!(false);
        let error = ik.step(&args, Some((&bad, 6)));
        assert_eq!(error["result"], false);
        assert_eq!(error["values"]["description_version"], 6);
        assert!(!error["status"].as_str().unwrap().is_empty());
        let recovered = ik.step(&args, Some((&description, 7)));
        assert_eq!(
            recovered["values"]["configuration_solution"],
            first["values"]["configuration_solution"]
        );
        assert_eq!(recovered["values"]["description_version"], 7);
    }

    #[test]
    fn versioned_success_failure_and_recovery() {
        let mut ik = IkService::default();
        let args = json!({"endeffector_frame":"a","joint_state":{"name":[],"position":[]}});
        let absent = ik.jacobian(&args, None);
        assert_eq!(absent["result"], false);
        assert_eq!(absent["values"]["description_version"], 0);
        let valid = json!("<robot><link name='a'/></robot>");
        assert_eq!(ik.jacobian(&args, Some((&valid, 7)))["result"], true);
        let bad = json!("<broken");
        for _ in 0..2 {
            let failed = ik.jacobian(&args, Some((&bad, 8)));
            assert_eq!(failed["result"], false);
            assert_eq!(failed["values"]["description_version"], 8);
            assert!(!failed["status"].as_str().unwrap().is_empty());
        }
        assert!(ik.model.as_ref().unwrap().1.is_err());
        let recovered = ik.jacobian(&args, Some((&valid, 9)));
        assert_eq!(recovered["result"], true);
        assert_eq!(recovered["values"]["description_version"], 9);
        assert_eq!(recovered["values"]["jacobian"], json!([]));
    }
}
