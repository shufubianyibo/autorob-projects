# Stage 2: robot-world collision contracts

Implemented 2026-11-30. These are local Rust contracts, not a course wire format or URDF
schema. No dependency, model, or source was imported from p4; it remains a read-only reference.

## Geometry and frames

`math3::Vector3` is `[f64; 3]`; all geometry, motion, and transform constructors check
finite values. `RigidTransform` privately stores a column-major 4x4 matrix; index
`4*column+row` acts on column vectors. `a.compose(b)` means `a * b`. Coordinates are
right-handed; the local planning world is Y-up. Angles are radians.

`translation`, `axis_angle`, `from_rpy`, `planar`, and `from_matrix` build checked transforms.
`from_rpy(xyz, [roll_x, pitch_y, yaw_z])` means `T * Rz * Ry * Rx`, the URDF-style origin
convention. `planar(x,z,rotation_y)` instead means `T(x,0,z) * Ry(rotation_y)`. These two
uses of rotation must not be confused. An explicit `Robot::base_from_model` transform
handles asset orientation; for example Rx(-pi/2) maps model Z-up into world Y-up.

`from_matrix` checks the exact affine last row, column orthonormality, and determinant +1
within 1e-10. It normalizes tolerance-sized rotational roundoff using Gram-Schmidt and a
right-handed cross product. Larger scale/shear, reflections, perspective, and nonfinite
values fail. This normalization keeps stored transforms rigid to floating-point accuracy;
it is not permission to use nonrigid mesh transforms as link transforms. Rigid inversion
uses `[R^T, -R^T t]`; point conversion uses `R^T * (point_world - t)` directly.

`Aabb3::new(min,max)` permits degenerate axes, rejects nonfinite or reversed corners.
`Aabb3::from_geometry(source_bounds, scale, link_from_geometry)` transforms all eight
corners, applying scale before the geometry origin, then takes a link-local AABB.
Nonuniform and negative finite nonzero scales are supported. Overflow is an error.
This preserves geometry offsets/scales conservatively; a rotated geometry may produce
a loose box. The caller supplies mesh-local bounds; no mesh loader or bounds inference
from a filename exists. For a link with several geometries, supply a box enclosing all
of them; no importer currently builds that union automatically.

## Robot topology and configuration

`Link::new(name, Option<Aabb3>)` provides the link-local collision box. None explicitly
means a geometry-free frame; it must not stand in for a mesh whose bounds are unknown.
`Joint::new` supplies name, parent/child link indices, type, rigid origin, axis, and limits.
`Robot::new` owns validated immutable links/joints plus asset conversion. Link and joint
names must be nonempty and unique within their respective collections. There must be one
connected rooted tree: no self-parent, missing index, duplicate parent, or disconnected cycle.
The root may be any link index. Traversal is iterative to handle deep trees safely.

Link indices retain input order. Traversal is depth-first/root-first, with siblings in
joint declaration order. `movable_joints()` lists joint indices in that traversal order;
the configuration vector uses exactly this explicit list. Fixed joints contribute an
origin but no DOF. The API does not depend on hash iteration or joint input being sorted.

- Revolute: normalize nonzero axis; require finite inclusive ordered position limits.
- Continuous: normalize axis; no hard limits; any finite angle is accepted.
- Prismatic: require nonzero finite axis and finite limits; translate by `q * axis` as
  written, matching p4's convention. A nonunit axis therefore changes physical displacement.
- Fixed: no DOF/limits; axis is finite and ignored, including a zero vector.

`Configuration::new(base, positions)` accepts an arbitrary rigid base pose and finite
joint values. `Configuration::planar` is a convenience for stage 3. FK checks vector size
and bounded joint limits, without clamping. Stage 2 collision can evaluate nonplanar
poses; stage 3's sampler/initial-pose validation must separately enforce the planar rule.
No joint controller, mutable display state, implicit zero filling, or saved pose is used.

`Robot::forward_kinematics` returns every link-to-world transform in original link-index
order. Root is `world_from_base * base_from_model`; descendants compose parent transform,
joint origin, then joint motion. Every branch and fixed origin is traversed. Overflow or
invalid arithmetic propagates as `RobotError`, never a collision-free result.

## World and collision result

`World3` owns a checked ground-plane `Bounds2` and spheres with finite centers and finite
nonnegative radii. Spheres need not lie entirely within the base boundary. The boundary
policy checks the BASE's X/Z position inclusively, not the whole robot or base Y. It uses
the base pose before asset conversion. This follows the local ground-plane baseline;
confirm against any future course world schema rather than inventing a Y restriction.

`collision::pose_is_collision(&robot, &configuration, &world)` returns
`Result<Option<CollisionHit>, RobotError>`. None means no detected world collision. A hit
contains a stable link index and either `BaseBoundary` or `Sphere { obstacle }`; recover
the name using `robot.links()[hit.link].name()`. `evaluate_pose` additionally returns all
FK transforms for drawing, with the same collision result.

Validate the complete pose/FK first. An out-of-bounds base reports the root link. Otherwise
visit links in deterministic traversal order and spheres in input order, skipping explicitly
geometry-free links. Transform each sphere center into the link frame, clamp it to the
local AABB, and compare closest-point distance to radius. `hypot` avoids overflow from
squared gaps while implementing the same geometric test. Tangency is collision, with a
conservative 32-epsilon margin scaled to local box/center/radius magnitude. Radius remains
unchanged because transforms are rigid. Return the first hit; highlighting one is sufficient.

Queries take shared references and never mutate model, configuration, or display state.
There is no self-collision, whole-robot boundary containment, swept-volume check, or exact
mesh collision. Boxes conservatively approximate link geometry. Numerical margins can
produce near-contact false positives; unrepresentable required arithmetic returns an error.
These calls are synchronous O(links + links * obstacles). Stage 3 now uses resumable
per-link/per-sphere jobs sharing this math; see [MOTION_PLANNING.md](MOTION_PLANNING.md).

## Interactive inspection and evidence

```sh
make collision-demo
python3 test_support/check_collision3d.py
```

Open `output/collision3d.html`. The constructed five-link robot has revolute, continuous,
prismatic, and fixed joints, including a branch and a baked geometry offset. The gallery
contains 585 Rust-evaluated poses: nine Base X values, thirteen shoulder angles, and five
tool extensions. Its elbow stays at 0.35 radians. Sliders choose a discrete pose; red
wireframe shows the returned link. Clear/colliding presets and three camera views aid
inspection. JavaScript only draws recorded transforms and collision results. It does
not implement FK/collision or send a course request. The arbitrary-pose Rust API is not
limited to the gallery, but the local HTML is not a live continuous pose-query frontend.

`output/collision3d.json` exports the same frames. The independent Python checker derives
fixture transforms analytically, compares all 2,925 link transforms, computes closest
points in world coordinates, and verifies every reported first hit. Results: 491 clear,
94 colliding, with upper-arm/forearm/tool hits. Rust tests also cover other robots,
arbitrary axes/asset orientation, multiple hits, malformed inputs, a 2,000-link chain,
rotated-box false positives, numerical overflow, and query purity.

No current P5 robot/world files have been imported, and no URDF/mesh parser or course API
adapter exists yet. Do not claim provided-asset coverage or hosted checkpoint readiness.
