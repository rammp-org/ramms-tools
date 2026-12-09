# The dashboard (`ramms-tui`)

A terminal dashboard, built with [Textual](https://textual.textualize.io/), for
watching and driving the simulator: any robot's controls and curb crossings, the
RAMMP Gen1 base's motors, the Kinova arm and gripper, IMU data and the RMSS
streams, live. It reads and drives the simulator over Remote Control, as the
command-line tools do.

```bash
pip install 'ramms-tools[tui]'     # the TUI extra: Textual
ramms-tui                          # connects to Unreal on this machine
ramms-tui --host 192.168.1.10      # or on another one
```

## Pages

| Tab | What it shows |
|-----|-------------|
| Dashboard | Overview cards for arm, gripper, RAMMP Gen1, system status, and IMU |
| Arm | 7 joint controls with ±buttons, input fields, Home/Refresh; gripper state, Open/Close/Toggle, finger angle controls |
| RAMMP Gen1 | Dynamic motor controls (angular & linear) |
| IMU | Real-time streaming with target selection and coordinate frame toggle |
| Stream | RMSS stream monitor — connect to streaming server (subscribes to every channel on connect; the server sends nothing before a subscribe), view per-channel FPS/bandwidth/dropped frames |
| Robot | Any robot's control surface: robot and drive-mode selectors, curb panel (phase, status coloured by severity, assist / style, cross / stop, Gen2 detection), enum selectors and action buttons per group, live readback, sensors with their latest readings |

The IMU page supports **World**, **Local**, or **Both** coordinate frames.
In Local mode, linear velocity, angular velocity, and linear acceleration are
transformed into the body frame of the target object using the current
orientation.

The Robot page works through the same control surface as
[`ramms-control`](robots.md#ramms-control-any-robots-controls), so it fits
whichever robot is in the world.
