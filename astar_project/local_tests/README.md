# AutoRob course tests

Run from the project root:

```sh
make test
```

Standard output contains exactly one `PASS test_name` or `FAIL test_name` line per
executed case, including the initial build. Names describe the contract or bug,
for example:

```text
PASS Map occupancy 50: correct free/blocked endpoints and corridor
PASS A*: never wrap the last column into the next row
PASS A*: exclusive decimal upper edges reject rounding into the last cell
```

The command exits nonzero if any case fails. GNU/BSD Make may additionally print
its own failure diagnostic on **stderr**. Compiler output, tracebacks, raw responses
and runtime diagnostics are captured in `build/test-results/<case_id>.log`.
`build/test-results/results.json` records case IDs, names, outcomes and elapsed
seconds. A failure does not suppress subsequent cases. An initial build or port
availability failure stops the run because later results would not be trustworthy.

Only Python 3's standard library and the existing C++ build tools are needed.
There are no downloads. Port 9095 must be unused; the runner never attaches to an
existing runtime. Each case runs in a separate worker with an outer timeout and
owned-runtime cleanup, preventing stale map/provider state from contaminating the
next case. A timed-out case is FAIL, never silently skipped. Tests must run with
permission to bind/connect to loopback; sandbox restrictions produce an explicit
FAIL Environment line and a diagnostic log.

## Course coverage and mutation targets

| PDF requirement | Named cases / regression groups | Bugs detected |
| --- | --- | --- |
| Pages 2–3: Make targets, foreground runtime, startup failure, clean | `build`, `lifecycle`, `clean_build`, `student_map`, `shutdown_*` | Failed build masked; second runtime; stale processes; non-idempotent clean |
| Page 3: numeric binary min-heap | `heapify_*`, `heap_sort_*`, `course_constraints` | Wrong child, max-heap, missing duplicates, empty-pop errors, incomplete sift-down |
| Page 4: valid student/external maps | `student_map`, `large_map`, `invalid_*` | Missing metadata, invalid dimensions/resolution, bad data length/types, invalid origin |
| Page 4: row-major occupancy semantics | `occupancy_*`, `row_major` | 49/50 off-by-one, unknown treated as free, x/y transposition |
| Page 4: newer valid map replaces old | `replacement`, `integration`, `grading_edges` | Stale dimensions, cached g/closed/parents, mutation of an in-flight snapshot |
| Page 5: world-to-cell conversion | `decimal_bounds`, `grading_edges` | Truncation, origin/resolution omitted, wrong exclusive upper boundary |
| Page 5: shortest 4-connected paths | `directions`, `no_diagonals`, `row_wrap`, `bfs_optimality`, `large_map` | Row wrapping, diagonals/corner cutting, teleportation, reversed endpoints, nonoptimal relaxation |
| Page 5: cell-center Path poses | `centers`, `singleton`, every successful plan assertion | Missing +0.5, wrong frame/Z/orientation, empty start==goal path |
| Page 5: failures and exact /path | `missing_map`, `grading_edges`, `heap_dependency_failure`, every plan assertion | Success for blocked/outside/unreachable endpoints, stale/extra publication, missing or mismatched path |
| Pages 4–5: actual /heap_sort dependency | `integration`, `heap_dependency_failure`, `same_client_plans` | Bypassing service, ignoring failed/malformed heap result, wrong correlation |
| Page 6 and protocol document: multi-client integration | `protocol_frames`, `provider_ids`, `connection_cleanup`, `slow_client`, `integration` | Broken framing/IDs, wrong-owner responses, cross-topic delivery, leaked threads, slow-peer blocking |

The independent BFS oracle computes distance/reachability, never a required exact
route: all equal-cost routes are accepted. Heap tests check multiset and heap
property, not one implementation-specific heap layout. The 100 seeded BFS cases
supplement the existing 80-case suite. Invalid-map tests deliberately make the
candidate map observably different, so accidental acceptance cannot pass by luck.

Publication checks drain a successful path, complete a caller-side barrier, then
check the subscriber stream for extra/stale paths. This avoids confusing delayed
socket delivery from an earlier success with a new failed request's publication.

Finite test timeouts are harness safety budgets, not asserted grading limits.
The default suite includes an 80x80 detour and >1 MiB map; the earlier 150/200-square
worst-case performance investigation remains available separately via
`python3 local_tests/test_hidden_candidates.py` and is not a new performance guarantee.
Source scans for banned APIs are supplementary checks, not proof of algorithmic
compliance. Offline behavior means builds use local tools; no network-isolation
emulator is installed by these tests.

## Focused runs

```sh
python3 local_tests/run_tests.py --list
python3 local_tests/run_tests.py --filter occupancy
python3 local_tests/run_tests.py --filter decimal_bounds
```

For a prebuilt alternate runtime, use `--skip-build --runtime /absolute/binary`.
This is intended for focused planner/heap tests, not Make lifecycle tests (which
explicitly invoke the project's Make targets).

## Verify that tests detect mutations

```sh
make test-mutations
```

This creates a temporary source copy, builds a baseline, verifies the selected
case passes, inserts one mutation, requires the mutated program to compile, then
requires the same case to fail. It restores/rebuilds the scratch source between
mutations. Real source and normal binaries are never edited. Cases include:

- accepting occupancy 50 or negative occupancy as free;
- omitting successful path publication;
- reversing the g-score relaxation comparison;
- returning corners instead of cell centers;
- reversing the path order;
- allowing left movement to wrap a row;
- choosing the larger right heap child;
- accepting an incorrectly sized occupancy array;
- omitting the decimal world-boundary guard.

Output is `PASS Mutation caught: ...` only when the baseline passed, mutant
compiled, and test rejected it. Detailed logs and results are under
`build/mutation-results/`. This is a representative mutation check, not a claim
that every possible mutation is detected. Run it separately from `make test`:
both commands intentionally use the course's fixed port 9095.

`make clean` removes generated test and mutation logs along with build artifacts.
The older standalone test scripts remain usable for historical reproductions;
`make test` is the canonical aggregate command.

## Grader discovery

These local orchestration tests live outside tests/ because they own their runtimes.
The grader starts make run itself and discovers tests/test_*.py; those scripts must
only connect to the existing runtime. See ../tests/README.md.


## Core algorithm differential tests

`python3 local_tests/run_tests.py --filter core_` exercises the public services:
- 3,314 heap inputs: exhaustive arrays up to length seven over {-1,0,1},
  random sizes around complete-tree boundaries, and finite extreme doubles.
  Checks input multiset, every parent/child relation and ascending sort output.
- All 512 obstacle layouts on a 3x3 grid and all 81 ordered endpoint pairs:
  41,472 requests compared with independent BFS, including unreachable and
  blocked endpoints, singleton paths and identical publication.
- Long forced snake corridors and 80 seeded larger mazes checked against BFS.
- Disconnected free goals on 150x150 and 200x200 maps. A local five-second
  response budget catches unoptimized-build regressions. This is an engineering
  regression budget on the local machine, not a known grader time limit.

These exhaustive/benchmark tests remain outside grader discovery because they
own a runtime and can exceed the grader's per-script time allowance.


## Publisher registration regression

`python3 local_tests/run_tests.py --filter publisher_ownership` reproduces
advertise A -> subscribe B (confirmed) -> unadvertise A -> immediate publish A.
B must receive nothing. Also covers never-advertised clients, exact topic and
connection ownership, re-advertisement, repeated unadvertisement and reconnects.
The client-only helper is also called by the grader-discovered entry point.
Normal map/fragmentation/load clients advertise explicitly; generic send does
not auto-advertise, so unauthorized publication tests remain meaningful.
