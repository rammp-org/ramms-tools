# ramms-tools

ramms-tools drives RAMMS-based Unreal Engine projects from Python and the shell:
the [RAMMS simulator](https://github.com/rammp-org/ramms-sim) of the RAMMP robots,
and [RammpUI](https://github.com/rammp-org/rammp-ui), the operator's touchscreen on
the real chair. With it you can:

- **drive any robot:** its controls, drive modes and whole curb crossings, the
  same way on every robot;
- **sense:** add sensors at runtime, read physics-engine IMUs, and get camera
  colour, depth, motion and segmentation as NumPy arrays;
- **generate worlds:** seeded streets, parks and buildings with a ground-truth
  manifest, and datasets of many seeds;
- **replay the robot's recordings** into RammpUI without ROS, and test every
  interface the robot's UI bridge uses;
- **stream** frames, meshes and IMU samples over RMSS in both directions.

<p align="center">
  <img src="images/rammpui-bag-detections.webp" width="40%" alt="A recorded bag replayed into RammpUI on the Jetson: the camera overlay with the fridge, table and microwave boxed, then the 3D view tilting to show the same objects as labels over the depth surface">
</p>

## How it connects

```mermaid
flowchart LR
    subgraph You["Your machine"]
        Py["Python:<br/>ramms_tools"]
        CLI["17 commands:<br/>ramms-control, ramms-bag, ..."]
    end
    subgraph UE["Unreal: the simulator or RammpUI"]
        RC["Remote Control<br/>HTTP :30010, WebSocket :30020"]
        RMSS["RMSS stream server<br/>TCP :30030"]
        PyEd["The editor's Python<br/>(remote execution)"]
    end
    Py --> RC
    CLI --> RC
    Py <--> RMSS
    CLI <--> RMSS
    Py -. "checks only" .-> PyEd
```

- **Remote Control** carries almost everything: finding actors and calling
  their functions, through the bridges the RAMMS plugins expose.
- **RMSS** carries the heavy data: camera frames out of the simulator, cameras
  and maps into RammpUI, IMU samples at the physics rate.
- **The editor's Python** is only for checks Remote Control deliberately can't
  reach, such as where a marker landed in the play world.

## Guides

- [Getting started](getting-started.md): install, the optional extras,
  connecting to the editor, a packaged game or another machine, and first steps.
- [Robots](robots.md): controls, drive modes, curb crossings and the seat; the
  arm, gripper and motors one by one.
- [Sensing](sensing.md): ToF, sonar, IMU and cameras.
- [Streaming over RMSS](streaming.md): receive and send frames, test streams,
  replay captures, and send a map's mesh to RammpUI.
- [Replaying robot bags](replaying-bags.md): a recording from the chair, played
  into RammpUI.
- [Testing the bridge interfaces](ui-bridge-test.md): every surface the
  robot's UI bridge drives, checked without ROS.
- [World generation](world-generation.md): presets, seeds, terrain, palettes,
  the manifest, datasets and traffic.
- [The dashboard](dashboard.md): `ramms-tui`.
- [Remote Control from Python](remote-control.md): `UnrealRemote`, the
  WebSocket client, the allow-list, coordinate frames and the editor's Python.
- [Command-line tools](cli.md): every command, what it does and where it is
  documented.
- [Developing ramms-tools](development.md): tests, packaging rules, adding a
  tool, releases.

## Python packages

| Package | What it is |
|---|---|
| `ramms_tools.unreal_remote` | `UnrealRemote`: Remote Control over HTTP, and `.websocket`: over the WebSocket |
| `ramms_tools.control` | Any robot's control surface: read, set, hold and release its controls |
| `ramms_tools.robot` | `Robot`: drive modes, curb crossings (Gen1 and Gen2) and the Gen2 seat |
| `ramms_tools.sensing` | Sensors and rigs, physics-engine IMUs, camera and IMU streams |
| `ramms_tools.streaming` | RMSS: `StreamClient`, `StreamSender`, frame decoding, compression, mesh blocks, EXR |
| `ramms_tools.worldgen` | `WorldGen`, `Manifest` and `Traffic` |
| `ramms_tools.rosbag` | Read rosbag2 bags (sqlite3 and MCAP) without ROS, and decode their messages |
| `ramms_tools.bagplay` | Turn a bag into what RammpUI receives from the robot |
| `ramms_tools.ros_ue` | ROS 2 to Unreal conversions: frames, units, joints, detections |
| `ramms_tools.transforms` | UE's left-handed frames: quaternions, Euler angles, world to local |
| `ramms_tools.editor_exec` | Run Python in a running editor |
| `ramms_tools.tui` | The dashboard |

## Source

ramms-tools is [rammp-org/ramms-tools](https://github.com/rammp-org/ramms-tools) on
GitHub, MIT-licensed. Its [README](../README.md) has the quick start, and its
[releases](https://github.com/rammp-org/ramms-tools/releases) say what each
version added.
