<h1 align="center">ramms-tools</h1>

<p align="center">
  <b>Drive the RAMMS simulator and RammpUI from Python and the shell</b><br>
  Robots and curb crossings, sensors and camera frames, generated worlds, and the
  robot's own recordings, over Unreal's Remote Control API and RMSS.
</p>

<p align="center">
  <img alt="Python 3.10 to 3.14" src="https://img.shields.io/badge/python-3.10%20%E2%80%93%203.14-3776AB?logo=python&logoColor=white">
  <img alt="NumPy 1.21 and later: safe on a ROS 2 Humble robot" src="https://img.shields.io/badge/numpy-%E2%89%A51.21%20(ROS%202%20Humble%20safe)-013243?logo=numpy&logoColor=white">
  <img alt="Talks Remote Control, RMSS and the editor's Python" src="https://img.shields.io/badge/talks-Remote%20Control%20%7C%20RMSS%20%7C%20editor%20Python-4c8eda">
  <a href="https://github.com/rammp-org/ramms-tools/releases/latest"><img alt="Release" src="https://img.shields.io/github/v/release/rammp-org/ramms-tools"></a>
  <a href="LICENSE"><img alt="MIT license" src="https://img.shields.io/badge/license-MIT-2ea44f"></a>
</p>

<p align="center">
  <a href="#what-you-can-do">What you can do</a> ·
  <a href="#quick-start">Quick start</a> ·
  <a href="#commands">Commands</a> ·
  <a href="#documentation">Documentation</a> ·
  <a href="#related-repositories">Related repositories</a>
</p>

## What you can do

<table>
  <tr>
    <td width="50%" valign="top">
      <img src="https://raw.githubusercontent.com/rammp-org/ramms-sim/main/doc/images/readme/hero.webp" width="100%" alt="RAMMP Gen1, with its rider and Kinova arm, climbing a 15 cm curb by itself on a generated downtown street"><br>
      <b>Drive any robot, cross a curb.</b> Controls, drive modes and whole
      curb crossings, the same calls on every robot, because they go through
      the controls the robot describes.<br>
      <code>ramms-curb go --wait</code> · <code>robot.curb.cross()</code>
    </td>
    <td width="50%" valign="top">
      <img src="https://raw.githubusercontent.com/rammp-org/ramms-sim/main/doc/images/readme/camera_views.webp" width="100%" alt="The seat, wrist and Orbbec Gemini cameras, with depth, class segmentation and motion vectors, recorded together while the chair drives"><br>
      <b>Sense like the robot.</b> Add ToF, sonar, IMU and cameras while it
      runs; get colour, depth, motion and segmentation as NumPy arrays, and
      IMU samples straight from the physics engine.<br>
      <code>ramms-sensors camera front_camera --save shots</code> · <code>streams.grab()</code>
    </td>
  </tr>
  <tr>
    <td width="50%" valign="top">
      <img src="https://raw.githubusercontent.com/rammp-org/ramms-sim/main/doc/images/readme/worldgen_seeds.webp" width="100%" alt="One suburban preset regenerated with eight different seeds"><br>
      <b>Generate worlds by the thousand.</b> Seeded streets, parks, homes and
      offices, with a ground-truth manifest of routes, clear widths, grades,
      curb ramps and accessibility issues for every seed.<br>
      <code>ramms-worldgen batch --preset PRE_Park --seeds 1-50 --out data/park</code>
    </td>
    <td width="50%" valign="top">
      <img src="docs/images/rammpui-bag-detections.webp" width="100%" alt="A recorded bag replayed into RammpUI on the Jetson: the camera overlay with the fridge, table and microwave boxed, then the 3D view tilting to show the same objects as labels over the depth surface"><br>
      <b>Replay the robot into its UI.</b> Play a ROS 2 bag from the chair into
      RammpUI with no ROS install: cameras, detections, joints, fisheyes and
      predicted depth, through the interfaces the robot uses.<br>
      <code>ramms-bag play BAG --start 25 --end 45</code>
    </td>
  </tr>
</table>

<sub>The first three are the [RAMMS simulator](https://github.com/rammp-org/ramms-sim);
the last is [RammpUI](https://github.com/rammp-org/rammp-ui) on the chair's Jetson,
with a recording from the robot played in by `ramms-bag`.</sub>

And more: test every interface the robot's UI bridge uses without ROS
(`ramms-ui-bridge-test`), stream frames, meshes and IMU samples over RMSS in
both directions, watch it all in a terminal dashboard (`ramms-tui`), and call
any allow-listed Unreal function from Python.

## Quick start

```bash
pip install 'git+https://github.com/rammp-org/ramms-tools.git@v0.5.0'
```

NumPy is the only requirement, and the floor stays at what ROS 2 Humble ships,
so this is safe to install on the robot. Extras add the rest: `[tui]` for the
dashboard, `[bag]` for compressed bags, `[ws]` for the WebSocket client, `[all]`
for everything ([the list](docs/getting-started.md#optional-extras)).

Open the [RAMMS simulator](https://github.com/rammp-org/ramms-sim) in Unreal
Engine 5.8, press **Play** on a curb map (`/Game/Maps/Curb`), and:

```bash
ramms-control robots                          # the robots in the world, and their drive modes
ramms-control drive --forward 0.3 --seconds 2
ramms-curb status                             # the crossing's phase and status line
ramms-curb go --wait                          # cross the curb ahead, holding the stick while it runs
```

Or from Python:

```python
from ramms_tools.robot import Robot

robot = Robot.find()                          # the first robot in the world
robot.drive(forward=0.3, seconds=2)           # re-sent at 10 Hz, then released
run = robot.curb.cross(on_event=print)        # start, hold the stick, report each phase
print(run.succeeded, run.stats)
```

## Commands

| | |
|---|---|
| **Robots** | `ramms-control` any robot's controls and drive modes · `ramms-curb` curb crossings and the Gen2 seat · `ramms-kinova` · `ramms-gripper` · `ramms-rammp-gen1` · `ramms-pose` |
| **Sensing** | `ramms-sensors` sensors, rigs, physics-engine IMUs, camera frames · `ramms-imu` an actor's motion |
| **Streaming** | `ramms-stream` receive and monitor RMSS · `ramms-stream-test` test frames and capture replay · `ramms-map` a map's mesh to RammpUI |
| **RammpUI** | `ramms-bag` replay a robot bag · `ramms-ui-bridge-test` check the bridge interfaces · `ramms-notify` · `ramms-status` |
| **Worlds** | `ramms-worldgen` presets, seeds, terrain, palettes, manifests, datasets, traffic |
| **Dashboard** | `ramms-tui` |

Every command takes `--help`. The [CLI reference](docs/cli.md) has their
subcommands and where each is documented.

## Documentation

The guides are in [`docs/`](docs), and published with search on the RAMMP docs
site at <https://rammp-org.github.io/ramms-tools/>.

| Guide | What's in it |
|---|---|
| [Getting started](docs/getting-started.md) | Install and extras, connecting to the editor, a packaged game or another machine, what each tool needs, first steps, troubleshooting |
| [Robots](docs/robots.md) | Controls, drive modes, held commands, curb crossings, the seat; the arm, gripper and motors one by one |
| [Sensing](docs/sensing.md) | ToF, sonar, IMU and cameras; physics-engine IMUs and every-step samples |
| [Streaming over RMSS](docs/streaming.md) | Receiving and sending frames, metadata and formats, test streams, capture replay, map meshes |
| [Replaying robot bags](docs/replaying-bags.md) | A recording from the chair in RammpUI, step by step; lens conversion, camera mounts, predicted depth |
| [Testing the bridge interfaces](docs/ui-bridge-test.md) | Panels, objects, events, styles, POIs, markers, the depth sheet, joints |
| [World generation](docs/world-generation.md) | Presets, seeds, the manifest, terrain, palettes, datasets, traffic, packaged builds |
| [The dashboard](docs/dashboard.md) | `ramms-tui`'s pages |
| [Remote Control from Python](docs/remote-control.md) | `UnrealRemote`, the WebSocket client, the allow-list, coordinate frames, the editor's Python |
| [Command-line tools](docs/cli.md) | Every command, its subcommands, exit codes |
| [Developing ramms-tools](docs/development.md) | Tests without Unreal, packaging rules for the robot, adding a tool, releases |

## Related repositories

- **[ramms-sim](https://github.com/rammp-org/ramms-sim):** the RAMMS simulator of
  the RAMMP robots, which most of these tools drive.
- **[rammp-ui](https://github.com/rammp-org/rammp-ui):** RammpUI, the operator's
  touchscreen on the chair. `ramms-bag`, `ramms-ui-bridge-test` and `ramms-map`
  work against it.
- **[rammp-UI-bridge](https://github.com/rammp-org/rammp-UI-bridge):** the ROS 2
  nodes on the robot that drive RammpUI. They install this package for its RMSS
  streaming.
- **[ramms-worldgen](https://github.com/rammp-org/ramms-worldgen):** the world
  generator `ramms-worldgen` drives, with its parameters and presets.

## License

MIT. See [LICENSE](LICENSE).
