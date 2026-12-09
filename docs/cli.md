# Command-line tools

`pip install` puts 17 commands on your path. Every one takes `--help`, which
lists its options and gives examples. [Options every tool takes](getting-started.md#options-every-tool-takes)
covers `--host`, `--port` and `--verbose`.

## Robots

| Command | What it does | Subcommands | Guide |
|---|---|---|---|
| `ramms-control` | Any robot's controls: read, set, trigger and release them, drive, and switch drive modes | `robots`, `describe`, `get`, `set`, `trigger`, `release`, `text`, `watch`, `drive`, `mode` | [Robots](robots.md#ramms-control-any-robots-controls) |
| `ramms-curb` | Curb crossings on RAMMP Gen1 or Gen2: status, assist, detection, a whole crossing with the stick held, the Gen2 seat | `status`, `watch`, `assist`, `style`, `detect`, `go`, `abort`, `stats`, `plan`, `seat`, `drive` | [Robots](robots.md#ramms-curb-curb-crossings) |
| `ramms-kinova` | The Kinova Gen3 arm's joints | | [Robots](robots.md#ramms-kinova-the-kinova-gen3-arm) |
| `ramms-gripper` | The gripper: open, close, finger angles | | [Robots](robots.md#ramms-gripper-the-gripper) |
| `ramms-rammp-gen1` | The RAMMP Gen1 base's motors, one at a time | | [Robots](robots.md#ramms-rammp-gen1-the-rammp-gen1-bases-motors) |
| `ramms-pose` | Any actor with a skeletal pose component: joints by index or name, sweeps | | [Robots](robots.md#ramms-pose-any-skeletal-pose) |
| `ramms-tui` | A terminal dashboard for all of the above, and IMU and stream monitors | | [The dashboard](dashboard.md) |

## Sensing

| Command | What it does | Subcommands | Guide |
|---|---|---|---|
| `ramms-sensors` | Add, read and watch a robot's sensors; IMU readings and samples from the physics engine; camera frames over RMSS | `list`, `add`, `remove`, `read`, `watch`, `imu`, `bodies`, `rig`, `streams`, `classes`, `camera` | [Sensing](sensing.md#ramms-sensors-sensing-from-the-shell) |
| `ramms-imu` | An actor's, component's or bone's pose and motion, worked out from its transform over Remote Control | | [Sensing](sensing.md#ramms-imu-an-actors-motion-over-remote-control) |

## Streaming over RMSS

| Command | What it does | Subcommands | Guide |
|---|---|---|---|
| `ramms-stream` | Receive frames and watch each channel; save them; ping the server; replay saved frames (`--replay`) | | [Streaming](streaming.md#ramms-stream-receive-and-monitor) |
| `ramms-stream-test` | Send synthetic test frames, or replay CameraCapture's EXR captures, as named streams | | [Streaming](streaming.md#ramms-stream-test-test-frames-and-capture-replay) |
| `ramms-map` | Send a map's surface mesh (a PLY) and the chair's pose to RammpUI | `info`, `send`, `clear` | [Streaming](streaming.md#ramms-map-a-maps-mesh-to-rammpui) |

## RammpUI

| Command | What it does | Subcommands | Guide |
|---|---|---|---|
| `ramms-bag` | Replay a ROS 2 bag recorded on the robot into a running RammpUI, without ROS | `info`, `play` | [Replaying robot bags](replaying-bags.md) |
| `ramms-ui-bridge-test` | Drive and check every interface the robot's UI bridge uses: panels, objects, cameras, events, POIs, markers, joints | `discover`, `selftest`, `panel`, `objects`, `worldstate`, `camera`, `stream`, `events`, `styles`, `pois`, `markers`, `depthsheet`, `joints`, `walkthrough` | [Testing the bridge interfaces](ui-bridge-test.md) |
| `ramms-notify` | Show a notification through RammsUI's remote bridge | | [Testing the bridge interfaces](ui-bridge-test.md#notifications-and-the-status-panel) |
| `ramms-status` | Set RammsUI's status panel: battery, speed, mode, e-stop | | [Testing the bridge interfaces](ui-bridge-test.md#notifications-and-the-status-panel) |

## World generation

| Command | What it does | Subcommands | Guide |
|---|---|---|---|
| `ramms-worldgen` | Presets, maps and generators; generate and randomise; parameters, terrain and palettes; the ground-truth manifest; datasets of many seeds; traffic | `world`, `presets`, `palettes`, `maps`, `open`, `spawn`, `generate`, `randomize`, `cleanup`, `status`, `params`, `glass`, `manifest`, `batch`, `inspect`, `terrain`, `traffic` | [World generation](world-generation.md#ramms-worldgen-from-the-shell) |

## Exit codes and stopping

- **Checks exit non-zero on failure:** `ramms-curb go --wait` unless the
  crossing ends Done, `ramms-ui-bridge-test discover` and `selftest`,
  `ramms-bag play --verify`, and `examples/worldgen_smoke.py`. Scripts and CI can
  rely on it.
- **Ctrl+C, SIGTERM and SIGHUP** make the robot tools release whatever they hold
  before exiting (exit code 130). See
  [Held commands](robots.md#held-commands-the-deadman-and-older-sims-that-latch).
