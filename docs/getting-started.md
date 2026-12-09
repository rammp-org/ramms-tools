# Getting started

ramms-tools is a Python package of libraries and command-line tools for
RAMMS-based Unreal Engine projects: the [RAMMS simulator](https://github.com/rammp-org/ramms-sim)
and [RammpUI](https://github.com/rammp-org/rammp-ui), the operator's touchscreen.
It needs Python 3.10 or later and NumPy, and nothing else for most tools.

- [Install](#install), and the [optional extras](#optional-extras).
- [Connecting to Unreal](#connecting-to-unreal): the editor, a packaged game,
  another machine, a headless run.
- [What each tool needs in Unreal](#what-each-tool-needs-in-unreal).
- [Options every tool takes](#options-every-tool-takes).
- [First steps](#first-steps).
- [Troubleshooting](#troubleshooting).

## Install

```bash
# From a clone of this repository (editable / development install)
pip install -e .

# Or install directly from GitHub (default branch -- moves under you)
pip install git+https://github.com/rammp-org/ramms-tools.git

# Pin to a release tag instead, for robots and other projects that depend on
# this one. Tags are what lets a consumer upgrade deliberately.
pip install 'git+https://github.com/rammp-org/ramms-tools.git@v0.5.0'

# With extras: the dashboard, compressed frames, the WebSocket client ...
pip install -e '.[tui,compression,ws]'
```

The [releases](https://github.com/rammp-org/ramms-tools/releases) list what
each tag added.

**NumPy is the only requirement,** at 1.21 or later. The floor deliberately
matches what Ubuntu 22.04 / ROS 2 Humble ships (`python3-numpy` 1.21.5), so
installing this package onto a robot does **not** upgrade the system NumPy.
Doing so would break the system `python3-scipy`, which is built against
NumPy < 1.25. Newer NumPy (including 2.x) works and is used on development
machines; nothing here requires it.

### Optional extras

| Extra | Adds | For |
|---|---|---|
| `tui` | Textual | the dashboard, [`ramms-tui`](dashboard.md) |
| `compression` | Pillow, lz4 | JPEG and LZ4 frames in the [stream client](streaming.md#compression) |
| `exr` | OpenEXR, Imath | replaying CameraCapture's EXR files with [`ramms-stream-test`](streaming.md#ramms-stream-test-test-frames-and-capture-replay) |
| `bag` | Pillow, zstandard, lz4, PyYAML | [`ramms-bag`](replaying-bags.md): compressed camera frames, compressed MCAP chunks and camera mounts as YAML |
| `ws` | websockets | the [Remote Control WebSocket client](remote-control.md#over-the-websocket) |
| `all` | all of the above | |
| `dev` | pytest, websockets | the tests (`pytest` from the repository root) |

OpenCV is used when it is installed (faster JPEG decoding and camera conversion
in `ramms-bag`), but no extra asks for it, because it pins NumPy.

## Connecting to Unreal

ramms-tools talks to Unreal over three ports:

| Port | What | Used by |
|---|---|---|
| 30010 | Remote Control, HTTP | almost everything: discovery, every function call |
| 30020 | Remote Control, WebSocket | the [WebSocket client](remote-control.md#over-the-websocket) |
| 30030 | RMSS, RammsStreaming's binary stream (TCP) | cameras, IMU streams, maps: [Streaming over RMSS](streaming.md) |

- **The editor and play-in-editor (PIE):** Remote Control is on by default.
  The bridges the tools call reach the play world while one is running, and the
  editor's world otherwise. (A WebSocket `object.call` is the exception:
  [Over the WebSocket](remote-control.md#over-the-websocket).)
- **A packaged or `-game` build:** Unreal turns Remote Control's web server off
  outside the editor. Launch with `-RCWebControlEnable`, for example
  `Ramms.exe Map_Gen_Downtown -RCWebControlEnable -windowed`. (RammpUI adds it
  itself.)
- **Another machine:** pass `--host` (or `host=` in Python). If Remote Control's
  HTTP doesn't answer from there, it is listening on `localhost` only: set
  `[HTTPServer.Listeners] DefaultBindAddress` in the engine's config, or use the
  WebSocket.
- **Headless** (a cluster, CI): launch with `-RenderOffScreen`, not
  `-nullrhi`. Remote Control does not start when the engine cannot render.
- **RMSS** is served while the stream server runs: in RAMMS once the sensing
  streams start (`ramms-sensors streams start`, see [Sensing](sensing.md)), in
  RammpUI whenever `Map_UI` plays.
- **The allow-list:** UE 5.6 and later refuse a remote function call that is
  not allow-listed. RAMMS and RammpUI list what these tools call; a new call
  needs an entry. See [The allow-list](remote-control.md#the-allow-list).

## What each tool needs in Unreal

- For robot control: the **RammsCore** plugin with `URammsCoreBridge`
- For any robot's controls, drive modes and curb crossing (`ramms_tools.control`, `ramms_tools.robot`,
  `ramms-control`, `ramms-curb`): a pawn with a `URammsRobotControlSurfaceComponent` (RammsCore)
- For robot sensing (`ramms_tools.sensing`, `ramms-sensors`): RammsCore's `URammsSensingBridge`, and
  **RammsStreaming** for the camera frames
- For moving traffic (`ramms-worldgen traffic`): the **RammsCrowd** plugin on a traffic level
- For skeletal pose control: the **RammsCore** plugin with `URammsSkeletalPoseComponent`
- For UI features: the **RammsUI** plugin with `URammsRemoteBridge`
- For replaying robot bags into the UI (`ramms-bag`): a running [RammpUI](https://github.com/rammp-org/rammp-ui)
- For binary streaming: the **RammsStreaming** plugin (TCP port 30030)
- For world generation: the **RammsWorldGen** plugin with `URammsWorldGenBridge`
- For the dashboard: the **Textual** library (`pip install 'ramms-tools[tui]'`)

The RAMMS simulator has all of these. RammpUI has RammsCore, RammsUI and
RammsStreaming.

## Options every tool takes

| Option | What it is |
|---|---|
| `--host` | The machine Unreal runs on (default `127.0.0.1`) |
| `--port` | Remote Control's HTTP port (default `30010`). For `ramms-stream`, `ramms-stream-test` and `ramms-map` it is the RMSS port (default `30030`) |
| `-v` / `--verbose` | Log the traffic |
| `-h` / `--help` | Every option, and examples |

Two tools differ. `ramms-bag` takes `--host`, `--rc-port` and `--rmss-port`
after its subcommand. `ramms-ui-bridge-test` takes `--host`, `--port`,
`--stream-port` and `--preset` before its subcommand. The
[CLI reference](cli.md) lists every tool.

## First steps

With the simulator open in the editor and a robot level playing:

```bash
ramms-control robots                    # the robots in the world, their generation and drive mode
ramms-control describe                  # every control the first robot offers
ramms-control drive --forward 0.3 --seconds 2
ramms-sensors rig apply rammp_gen1      # a ToF, a sonar, an IMU and an RGB-D camera
ramms-sensors read front_tof --measure --grid
ramms-worldgen world                    # the map, and its world generators
```

The same from Python:

```python
from ramms_tools.robot import Robot

robot = Robot.find()                     # the first robot in the world
print(robot.mode, [a.id for a in robot.surface.axes()])
robot.drive(forward=0.3, seconds=2)      # re-sent at 10 Hz for 2 s, then released
```

Then:
- [Robots](robots.md): drive modes, curb crossings and the seat.
- [Sensing](sensing.md): sensors, IMU readings and camera frames as NumPy arrays.
- [World generation](world-generation.md): seeded worlds and their ground truth.
- [Replaying robot bags](replaying-bags.md): the robot's recordings in RammpUI.

## Troubleshooting

| Symptom | Cause |
|---|---|
| Connection refused on 30010 | Unreal isn't running, or a packaged / `-game` build was started without `-RCWebControlEnable` |
| A call is refused as not allowed | The function isn't on the project's allow-list: [The allow-list](remote-control.md#the-allow-list) |
| No robot found | Nothing is playing, or the level has no robot pawn with a control surface |
| Nothing arrives over RMSS | The stream server isn't running, or the client hasn't subscribed: the server sends a connection nothing until it does |
| A held drive command stutters or stops early | The editor is in the background and runs at a few frames a second: see [Held commands](robots.md#held-commands-the-deadman-and-older-sims-that-latch) |
| `ModuleNotFoundError` for Textual, Pillow, lz4 ... | Install the [extra](#optional-extras) the tool needs |
