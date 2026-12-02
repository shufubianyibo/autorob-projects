# Live viewer and local portfolio

Run in two terminals from the project root:

```sh
make demo
make viewer
```

Open http://127.0.0.1:8001/ for the live viewer and
http://127.0.0.1:8001/portfolio.html for the portfolio page and recorded video.
The bridge can also accompany `make run` with an externally loaded robot.
It reads parameters and subscribes to topics; it never sets descriptions or publishes motion.

The renderer supports the first box/cylinder visual per link, including visual
origin and named colors. World matrices come from `/xform_world`; no joint FK
is recomputed. Z-up is preserved. The camera is fixed for the cleaner, and the
cylinder body is translucent to expose underside motion. Meshes and spheres
are currently omitted. This is a kinematic view, not physical climbing.

`portfolio.html`, `style.css`, and `assets/` form a portable static portfolio
artifact. Copy them into the course website to publish; this task does not
identify or deploy to a remote course portfolio. The live-viewer link requires
the local Python bridge and will not work on a static host alone.

To record again, make `@napi-rs/canvas` resolvable by Node (for example through
NODE_PATH), and install ffmpeg. With demo and viewer already running:

```sh
node scripts/record_demo.cjs
```

The recorder samples actual `/xform_world` and `/fsm/status` snapshots at 10 Hz
for 16 seconds and draws them using the same `viewer/app.js` canvas renderer.
It checks all six states, meaningful link displacements and column-major
matrix composition. ffmpeg encodes the frames to H.264 MP4. `assets/capture.json`
retains the observed timestamps, matrices and states for inspection. This is
runtime-driven rendering, not a recording of desktop interactions. Browser
appearance and playback are verified separately. Recording dependencies are
not needed for normal viewing; Python 3 and a browser suffice, with no CDN.

RX-200 hardware sessions use the optional controls described in
[RX200 setup](../docs/RX200.md). The snapshot collector remains read-only;
the separate RX200 adapter loads its model, forwards feedback, and sends
explicitly enabled commands. `make rx200` starts the runtime and viewer without
the cleaner's simulated servo/FSM.
