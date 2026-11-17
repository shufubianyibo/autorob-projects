# Test coverage and mutation guards

Reference: `prompts/Overview - AutoRob — Agentic Edition.pdf` (16 pages), especially
“Testing” and “Common pitfalls” on pages 12–15. Detailed contracts in
`spec/FK_API.md` and `spec/ROBOT_DESCRIPTION.md` take precedence.

`make test` builds offline, runs the C++ parser checks, and runs external TCP
regressions. Each result is `PASS readable test name` or `FAIL readable test name`.
Full assertion/subtest details, test timing prints and build diagnostics are saved
in `build/test-results.log`. A failing build, assertion, exception, fixture setup,
cleanup, unexpected success, expected failure or skipped test makes the command
fail. GNU/BSD make may append its own exit-status diagnostic on failure.
Tests do not continue past a failed build. Other suites continue after test failures.
An occupied port fails setup rather than stopping a user-owned runtime.

| PDF concept / likely mutation | Automated checks |
|---|---|
| Arbitrary parameter values, missing/name errors, version per key | phase1 parameter and service tests |
| Truncated lines, 64-KiB buffers, fragmented JSON | phase1 large fragmented value; phase7 near-1-MiB Fetch request **and reply** |
| Every mandatory URDF validity rule, invalid replacement | phase2 rejection subcases; phase7 retains complete nonzero snapshots and loaded version |
| Root is not first link; branches or fixed joints dropped | phase3 rotated branching, phase5 mixed tree, contract default-axis and planar-arm tests |
| Nested XML tags accidentally become robot members | contract nested joint/link tags; phase2 namespace/CDATA/comments |
| Entity-decoded names break JSON serialization | contract quotes/ampersands/less-than/Unicode names |
| Visual, collision, inertial or mimic data leaks into FK | contract visual/collision/inertia/mimic test |
| Four valid visual shapes, mesh filenames need no file access | contract all-four-shapes acceptance test |
| Wrong vector lengths, malformed fixed axes, missing optional state fields | contract invalid-vector and optional velocity/effort/empty-axis tests |
| Defaults, numeric spellings, ignored fixed limits/zero fixed axis | C++ parser checks, phase2 defaults and contract default/ignored-limit tests |
| RPY order or rotation transpose; singularity near pi | phase3 mixed RPY, contract single-axis +/-pi/near-pi |
| Motion before origin, wrong axis normalization | phase5 mixed non-unit rotated origins, prismatic and revolute/continuous checks |
| Wrong world multiplication or matrix serialization | independent row-major matrix oracle in phases4–6, contract hand-calculated tip |
| Unknown/fixed names move joints; omitted joints retain positions | phase5 replacement, empty, repeated and decreasing-stamp inputs |
| Limits incorrectly clamp FK | phase5 deliberately exceeds limits; supplemental to the spec's in-limit input guarantee |
| Timestamp overwritten by wall clock | phase5 supplied/decreasing stamps checked on both topics |
| Global pose ignored/wrong order, root omitted, viewer correction in FK | phase6 full 3D pose before load and after dynamic input; every world matrix checked |
| Old robot transforms merged after reload | phase4 standalone external TF replacement, phase6 persistent and late subscribers |
| Publishing only on new input, incomplete late messages | phase3/6 periodic rates and first late-subscriber messages |
| Real model parsing and large/deep tree traversal | unmodified Fetch, near-MiB padded Fetch, 1,000-joint tree |
| Slow startup, premature ready signal | phase10 complete accepted-description/TF/world readiness under 10 s |
| Demo leaks into make run, servo/FSM malfunction | phase8 startup isolation, six observed states, last-point servo targets/limits, invalid logic and controls |
| Reporter hides failed subtest/fixture or marks skip as pass | test_reporting intentional synthetic failure tests |

Math expectations are independent Rodrigues and homogeneous-matrix calculations,
not imported production code. Quaternion sign is not constrained. Rotation
wrapping by a full 2*pi is mathematically indistinguishable in FK matrices; no
claim is made that output-only tests can detect every equivalent internal change.

## Real mutation checks

`make mutation-test` compiles four deliberately broken runtimes in temporary
copies and requires the selected TCP test to fail an assertion. It first checks
the same tests against the unmodified runtime. Compile/setup errors are not
counted as detected mutations. The working source is never changed. Detailed
results are saved in `build/mutation-results.log`.

Mutations: default X axis changed to Z; rotation composed before origin;
prismatic axis normalized; world parent/local multiplication reversed.
This is a representative smoke test, not an exhaustive mutation score.

## Limits and manual checks

The portfolio video, browser appearance, attribution and remote publication
require human/browser review; prior Phase 9 results are in agent-notes/phase9.
No test claims physical pushing/climbing. Optional FSM persistence services are
not implemented. Linux/course-image execution, forbidden-library policy review,
and grading-platform upload cannot be certified by the local TCP suite.
`make clean`, archive extraction/build and standalone demo were verified in
Phase 10. Normal `make test` does not delete the user's build to repeat clean.

## Grader discovery and lifecycle

Only `tests/test_parameters.py`, `test_urdf.py`, `test_fk.py`, `test_world.py`
and `test_edge_cases.py` are submitted as directly discoverable tests. Shared
assertions remain in this directory (`test_support/`). The adapter uses only
TCP clients and replaces local process-owning fixtures. No fresh-start-only
assertions, demos, compile checks or mutation compilations run inside grader
scripts. Those remain fully exercised by `make test` and `make mutation-test`.
Reload state retention is unspecified by the contract: grader scripts explicitly
publish a zero JointState after an accepted load instead of requiring a reset.
Each test resets global pose; scripts can share a persistent runtime and run
in any order. Failures are never turned into skips or successes on port conflict.
