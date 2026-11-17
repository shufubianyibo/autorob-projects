#!/usr/bin/env python3
"""Compile representative incorrect implementations in a temp directory.

PASS means the tests detected the named bug. A compile error is an infrastructure
failure, never a detected mutation. Workspace source/build objects are untouched
after the normal baseline build; each mutant replaces exactly one linked object.
"""
import argparse
import os
from pathlib import Path
import shlex
import subprocess
import sys
import tempfile

from run_tests import ROOT, command, report


MUTATIONS = (
    ("Midpoint frozen stage time", "integrators", "derivative(t+dt/2,middle)", "derivative(t,middle)"),
    ("Verlet frozen final time", "integrators", "derivative(t+dt,predicted)", "derivative(t,predicted)"),
    ("RK4 frozen final time", "integrators", "derivative(t+dt,shifted(s,k3,dt))", "derivative(t,shifted(s,k3,dt))"),
    ("Euler updates position using new velocity", "integrators",
     "if (method==Integrator::euler) return shifted(s,k1,dt);",
     "if (method==Integrator::euler) { auto r=shifted(s,k1,dt); r.q[0]+=k1.v[0]*dt*dt; return r; }"),
    ("Verlet omits velocity predictor", "integrators", "s.v[i]+k1.v[i]*dt;", "s.v[i];"),
    ("RK4 loses fourth-order weights", "integrators", "k1.q[i]+2*k2.q[i]+2*k3.q[i]+k4.q[i]",
     "k1.q[i]+k2.q[i]+k3.q[i]+k4.q[i]"),
    ("Uniform rods lose rotational inertia", "arm_dynamics", "/12.0;", "/120.0;"),
    ("Relative joint angles become absolute angles", "arm_dynamics", "q[i]+(i?phi[i-1]:0.0)", "q[i]"),
    ("Christoffel derivative subtraction has wrong sign", "arm_dynamics",
     "dmass[c][a][b]+dmass[b][a][c]-dmass[a][b][c]",
     "dmass[c][a][b]+dmass[b][a][c]+dmass[a][b][c]"),
    ("Forward dynamics adds gravity", "arm_dynamics",
     "effort[i]-dynamics.coriolis[i]-dynamics.gravity[i]",
     "effort[i]-dynamics.coriolis[i]+dynamics.gravity[i]"),
    ("PID derivative reverses commanded velocity", "pid",
     "target_velocity_[i]-velocity[i]", "velocity[i]-target_velocity_[i]"),
    ("PID integral omits dt", "pid", "integral_[i]+position_error*dt", "integral_[i]+position_error"),
    ("PID removes anti-windup clamp", "pid",
     "std::clamp(integral_[i]+position_error*dt,\n                                -integral_limit_,integral_limit_)",
     "(integral_[i]+position_error*dt)"),
    ("Three-link IK adds rather than subtracts wrist offset", "kinematics",
     "target.x-lengths[2]*std::cos(phi)", "target.x+lengths[2]*std::cos(phi)"),
    ("Three-link IK uses relative rather than absolute orientation", "kinematics",
     "phi-result[0]-result[1]", "phi-result[1]"),
    ("Action dwell fails to reset after epsilon excursion", "ik_action",
     "if (distance>epsilon_) { inside_since_.reset(); return false; }",
     "if (distance>epsilon_) { return false; }"),
    ("Action rejects exact epsilon boundary", "ik_action", "distance>epsilon_", "distance>=epsilon_"),
)
OBJECTS = ("arm_dynamics", "integrators", "pid", "kinematics", "ik_action",
           "arm_params", "middleware", "json")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--make", default="make")
    args = parser.parse_args()
    if not command(shlex.split(args.make)+["--no-print-directory", "test-binaries"],
                   "Build mutation-test baseline", timeout=300):
        return 1
    if not command([str(ROOT/"build/test_contracts")], "Unmodified numerical contracts",
                   structured=True):
        return 1
    compiler = shlex.split(os.environ.get("CXX", "c++"))
    flags = shlex.split(os.environ.get("CPPFLAGS", "")) + ["-std=c++17", "-O0", "-I", str(ROOT/"include")]
    ok = True
    with tempfile.TemporaryDirectory(prefix="pendularm-mutants-") as directory:
        temporary = Path(directory)
        for name, module, old, new in MUTATIONS:
            original = (ROOT/"src"/f"{module}.cpp").read_text()
            if original.count(old) != 1:
                report(False, f"Mutation fixture must match once: {name}")
                ok = False
                continue
            source = temporary/f"{module}.cpp"
            source.write_text(original.replace(old, new))
            obj, binary = temporary/f"{module}.o", temporary/"test_contracts"
            compile_commands = (
                compiler+flags+["-c", str(source), "-o", str(obj)],
                compiler+flags+[str(ROOT/"local_tests/test_contracts.cpp")]+
                [str(obj if item==module else ROOT/"build"/f"{item}.o") for item in OBJECTS]+
                ["-o", str(binary)],
            )
            try:
                for invocation in compile_commands:
                    subprocess.run(invocation, cwd=ROOT, capture_output=True, text=True,
                                   check=True, timeout=120)
                result = subprocess.run([str(binary)], capture_output=True, text=True, timeout=20)
                # A crash or compiler error is not evidence that a named assertion worked.
                detected = result.returncode == 1 and any(
                    line.startswith("FAIL ") for line in result.stdout.splitlines())
                report(detected, f"Tests detect bug: {name}")
                if not detected:
                    print(f"{name}: exit={result.returncode}\n{result.stdout}\n{result.stderr}", file=sys.stderr)
                ok = detected and ok
            except (OSError, subprocess.SubprocessError) as error:
                report(False, f"Mutation could not be built or executed: {name}")
                print(str(error), file=sys.stderr)
                if isinstance(error, subprocess.CalledProcessError):
                    print(error.stderr, file=sys.stderr)
                ok = False
    return 0 if ok else 1


if __name__ == "__main__":
    sys.exit(main())
