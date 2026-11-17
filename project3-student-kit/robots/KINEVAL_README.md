# KinEval cleaner export

Generated file: `robot_dual_arm_cleaner.js` (12 links, 11 joints: six prismatic,
five fixed). Source: `dual_arm_cleaner.urdf`.

The export follows the official legacy KinEval `robots/robot_urdf_example.js`
robot-object schema. `links_geom_imported=true` supplies Three.js mesh objects,
preserving material colors. Box dimensions, cylinder dimensions, visual origins,
joint origins, axes, types and limits are preserved in meters/radians. Three.js
Y-axis cylinders are rotated into URDF Z-axis cylinders before visual origins
are applied. The invisible base uses a single point for finite bounding bounds.

Regenerate from the project root:

    python3 scripts/export_kineval.py

## Running preview

The tested local instance is `/tmp/cleaner-kineval`, using official stencil commit
`0cc52b3978bd7b370d8bcef77eb61d38b0e04ddf`. Its HTTP server is running at:

http://127.0.0.1:8000/home.html?robot=robots/robot_dual_arm_cleaner.js

Restart the server if necessary:

    python3 -m http.server 8000 --bind 127.0.0.1 --directory /tmp/cleaner-kineval

To use another KinEval checkout, copy `robot_dual_arm_cleaner.js` into its
`robots/` directory and open the same `home.html?robot=robots/robot_dual_arm_cleaner.js`
URL on that checkout's HTTP server. No external mesh assets are needed.

The official stencil has unfinished FK and a bouncing-links tutorial enabled.
For an assembled **schematic pose preview**, also copy
`kineval_cleaner_preview.js` into `robots/`, and add this after the final inline
script in `home.html`, just before `</body>`:

    <script src="robots/kineval_cleaner_preview.js"></script>

For this dedicated preview, comment out the default robot preload
`kineval.loadJSFile("robots/robot_mr2.js","robot");` to avoid racing the custom
robot load, and change the default/preloaded world to `worlds/world_empty.js`.
Those changes are already applied only in the temporary tested instance.
The adapter disables the tutorial, provides retracted, 5 cm lift, and 5 cm lift + 8 cm slide presets,
frames the camera, makes the chassis translucent to reveal the arms, and removes
an upstream invalid OrbitControls event listener. The adapter composes the prismatic preset transforms in the browser only; it does
not add joint-state handling to the C++ runtime, collision detection or physics.
Use the preset buttons; GUI angle fields do not drive the preview. Lifted presets
include a prescribed 5 cm chassis offset for display, not a contact response. Do not enable the tutorial checkbox.

For a completed KinEval FK implementation, omit the preview adapter and use
its normal imported-URDF coordinate conversion. The export retains URDF Z-up
joint data; its optional static transforms rotate -90 degrees about X at the
root to display Z-up in the legacy Y-up scene. Do not apply that correction twice.

## Verification and limits

- Evaluated export against the stencil's actual Three.js r92: all geometry
  bounds and transforms finite.
- Audited all 11 joints against XML: exact types, parents/children, origins,
  axes and limits.
- Browser rendered chassis, both side arms and both bottom support feet;
  fresh page load produced no console errors/warnings.
- Materials and both primitive types present in this URDF are supported.
  The export helper intentionally rejects other geometry types; it is not a
  general mesh/xacro/inertia/collision exporter.
- All three schematic presets were visualized without console errors. Runtime
  nonzero FK and physical step climbing/pushing were not tested.
- Original URDF and Project 3 runtime were not modified.

Reference: https://github.com/autorob/kineval-stencil
