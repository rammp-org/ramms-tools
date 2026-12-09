# Sensing: ToF, sonar, IMU and cameras

Add sensors to a robot while the simulation runs, read them, and get its
cameras' colour, depth, motion and segmentation as NumPy arrays. IMU readings
come from the physics engine itself, for any body, at every physics step.

- [In Python](#in-python): `ramms_tools.sensing`.
- [`ramms-sensors`](#ramms-sensors-sensing-from-the-shell): the same from the shell.
- [`ramms-imu`](#ramms-imu-an-actors-motion-over-remote-control): an actor's
  pose and motion, read over Remote Control.

It needs RammsCore's `URammsSensingBridge` in the simulator, and the
RammsStreaming plugin for the camera frames. [Streaming over RMSS](streaming.md)
covers the stream client underneath.

## In Python

`ramms_tools.sensing` adds sensors to a robot at runtime through the
`URammsSensingBridge`, reads them, and decodes its cameras' RMSS streams:

```python
from ramms_tools.sensing import CameraStreams, Sensing, SensorMount

robot.sensors.apply_rig("rammp_gen1")         # preset: front ToF, sonar, IMU, RGB-D camera ("chair" for the Chaos chair)
robot.sensors.add(SensorMount("left_sonar", "Sonar", parent="chassis", location=(30, 30, 25), rotation=(0, 60, 0)))
tof = robot.sensors.read("front_tof", measure=True)
print(tof.min_distance_cm, tof.grid())        # (rows, columns) cm, NaN = no hit
imu = robot.sensors.read("imu")
print(imu.linear_acceleration, imu.units, imu.linear_acceleration_ms2())   # raw cm/s^2, converted

sensing = Sensing()
status = sensing.start_streams()              # RMSS server + capture (needs PIE or a game)
cam = next(s for s in robot.sensors.list() if s.name == "front_camera")
with CameraStreams.from_sensor(cam, port=status.port) as streams:   # this robot's camera: its actor and channel
    f = streams.grab()                        # one capture: {"color": (H,W,3) RGB, "depth": (h,w) float32 cm,
                                              #  "motion": (h,w,2) float32 px/frame, "mask": (H,W) uint8}
    print(f["mask"].classes)                  # {3: "Car", ...}; sensing.segmentation_classes() for the table
```

Stream ids carry only the camera's name, and the Gen1 / Gen2 rigs and the
`chair` preset all name theirs `front_camera`: pick a robot's camera by its
actor (and channel), never by name alone -- `CameraStreams.from_sensor`, or
`actor=` on `CameraStreams` / `CameraStreams.from_status` (which refuses a name
several actors stream). A camera placed by hand can stream under its stream
source's name: `from_sensor` / `from_status` take the stream ids the sim
reports. Every camera frame's metadata names its `actor` and its capture
`frame` number; `grab()` returns a `FrameSet` of one capture -- the newest
complete one, or at the timeout the newest with the most roles, with
`complete` False and `missing` naming the rest (never frames of two captures
passed off as one set). `StreamStatus.port` is None while the RMSS server is
not running. The server sends a connection no frames until it subscribes;
`CameraStreams` and `ImuStream` subscribe on connect.

Adding / removing sensors and starting streams need a play world (PIE or a
game) on sims from the fix round; older sims keep a mount added in the editor
world and build it at BeginPlay (`"built": false`). A parent component the
actor does not have is an error. Sensor names are 1..64 characters of
`A-Z a-z 0-9 _ -` (no `.`), not ending in `_depth`, `_dmv`, `_seg` or `_stream`.
`start_streams` cannot turn disk writes on (the sim refuses it over the bridge);
`stop_streams` undoes only what the streams set up.

Every sensor looks along its local +X; mount locations are cm from the parent
component (a MuJoCo body such as `chassis`, or `""` for the root), rotations
(pitch, yaw, roll) degrees; a sonar's `sonar_cone_deg` is a half-angle. A
camera with base channel C streams colour on C (`camera/<name>/color`, FrameRGB
bgra8), depth on C+100 (`camera/<name>/depth`, float32 cm), motion on C+200
(`motion/<name>`, FrameMotion rg32f) and its mask on C+300 (`mask/<name>`,
FrameData mono8, with the class table in the metadata);
`ramms_tools.streaming.frames` decodes any of them to numpy. The RAMMP Gen1 and
Gen2 curb pawns ship with a rig baked in (`imu`, `front_tof`, `front_sonar`,
`front_camera`); the presets (`ramms_tools/sensing/rigs.py`) put the same sensors
on robots without one: `rammp_gen1` (that rig) and `chair` (the Chaos chair on the
generated levels). The mounts are plausible front-of-robot positions, not measured
from the hardware. `apply_rig` also takes a JSON file of mounts.

**IMU from the physics engine, no component needed.** An IMU reading for any body
comes straight from the engine that simulates it:

```python
print(robot.sensors.imu_bodies())             # [{"name": "chassis", "engine": "mujoco", ...}, ...]
r = robot.sensors.body_imu("chassis", offset=(50, 0, 15), wait=2.0)   # a point on the chassis, cm
print(r.source, r.linear_acceleration, r.angular_velocity, r.linear_velocity, r.sim_time)
```

The reading takes its body by name: a MuJoCo body, a component, or a Chaos
skeletal bone. MuJoCo and Chaos bodies are sampled every physics step at the
sensor's point, so lever-arm and centripetal terms are included. The
acceleration is what an accelerometer reads: +g up at rest, about 0 in free
fall. The IMU components use the same engines: an IMU sensor reports
`source` `mujoco`, `chaos` or `kinematic`, the last being transform differencing
for bodies no engine simulates. A point's first read starts tracking it, so it
has no sample yet; `wait=` re-reads until one arrives. `sim_time` is None until
there is a sample.

**Every physics-step sample.** The sim keeps about 2 s of each tracked point's
samples (1024 at MuJoCo's 500 Hz). Read them all over Remote Control with a
cursor, or have the sim stream them over RMSS:

```python
from ramms_tools.sensing import ImuStream

for s in sensing.follow_imu_samples(robot.actor_path, "chassis", period=0.1, duration=5.0):   # ReadImuSamplesJson
    print(s.seq, s.sim_time, s.linear_acceleration, s.angular_velocity)    # cm/s^2 (gravity in), deg/s, sensor frame

info = sensing.start_imu_stream(robot.actor_path, "imu")       # an IMU sensor or a body; channel >= 1000
with ImuStream.from_info(info) as stream:                      # FrameData imu_f64x18: the samples of each game tick
    for s in stream.samples(duration=5.0):
        ...
sensing.stop_imu_stream(robot.actor_path, "imu")
```

`read_imu_samples(since=...)` is one call (`next` is the cursor to pass back,
`dropped` the samples lost before the oldest kept); the follower's and the
stream's `dropped` count what was lost. Each sample has seq, sim_time,
acceleration, angular velocity and angular acceleration (sensor frame), velocity
and orientation (world). An IMU stream's id is `imu/<actor name>/<target>` (the
body's name for target `""`). Subscribe to a stream promptly (`ImuStream` does on
connect): the sim stops one that no RMSS client has subscribed to for 30 s and
frees its point. Sim limits: Remote Control callers get 32 of a world's 64
tracked IMU points, a world runs at most 8 IMU streams, body / target names are
at most 256 characters, a stream's port is clamped to 1..65535, and
`ReadImuSamplesJson` returns complete samples only.

## `ramms-sensors`: sensing from the shell

```bash
ramms-sensors rig list                                 # presets (rammp_gen1, chair)
ramms-sensors rig apply rammp_gen1 [--replace]         # or a .json file of mounts
ramms-sensors add left_sonar --kind sonar --parent chassis --at 30,30,25 --rot 0,60,0 --cone 10
ramms-sensors add cam2 --json '{"kind": "camera", "width": 320, "height": 240}' --no-motion
ramms-sensors list                                     # --all: every actor
ramms-sensors read front_tof --measure --grid
ramms-sensors watch --rate 5 --format csv              # table | json | csv
ramms-sensors bodies                                   # bodies an IMU can be read from, and their engine
ramms-sensors imu --body chassis --offset 50,0,15 --rate 20 --format csv   # physics-engine IMU, no component
ramms-sensors imu --body chassis --samples --format csv > imu.csv   # every physics-step sample (Remote Control)
ramms-sensors imu --sensor imu --stream --duration 10              # every sample over RMSS (an IMU stream)
ramms-sensors remove left_sonar                        # rig sensors only
ramms-sensors streams start --every 2 --no-motion      # needs PIE or a game
ramms-sensors streams status | stop
ramms-sensors classes                                  # segmentation classes (mask values)
ramms-sensors camera front_camera --save shots --frames 10      # --robot / --actor: whose front_camera
```

`camera` takes the camera on the robot `--robot` / `--actor` names (the first
robot by default): several robots can have a camera of the same name. It
writes colour `.png` (else `.npy`), depth (float32 cm) and motion `.npy`, masks
`.png` (else `.npy`), a `.json` of each frame's metadata and `classes.json`;
each set is one capture. `imu --samples` / `--stream` print every physics-step
sample (table, `--format json` lines or CSV; the summary goes to stderr);
`--stream` stops the IMU stream at the end unless `--keep-stream`. A negative first value in `--at` / `--rot` needs the `=` form
(`--rot=-20,0,0`). Sonar cones are half-angles; IMU readings are in the
component's units (cm/s^2, deg/s).

## `ramms-imu`: an actor's motion over Remote Control

`ramms-imu` reads an actor's (or one of its components' or bones') transform
over Remote Control and works out its velocity and acceleration. It needs no
sensor on the robot. For what an accelerometer would read, from the physics
engine at every physics step, use [`ramms-sensors imu`](#ramms-sensors-sensing-from-the-shell)
instead.

```bash
ramms-imu --actor BP_RammpGen1_Ramms_C_0                             # Stream from actor
ramms-imu --actor BP_RammpGen1_Ramms_C_0 --component ArmSkMesh       # From a named component
ramms-imu --actor BP_RammpGen1_Ramms_C_0 --component ArmSkMesh --bone end_effector  # From a bone/socket
ramms-imu --actor BP_RammpGen1_Ramms_C_0 --rate 30 --format csv      # 30 Hz CSV output
ramms-imu --actor BP_RammpGen1_Ramms_C_0 --format json --duration 10 # 10s of JSON lines
ramms-imu --actor BP_RammpGen1_Ramms_C_0 --frame local               # Body-frame output
ramms-imu --actor BP_RammpGen1_Ramms_C_0 --frame both                # World + local frames
```

The `--component` flag matches against both the component **class name** and the
component **instance name**, so you can target a specific skeletal mesh by its
name (e.g. `ArmSkMesh`) when an actor has multiple skeletal meshes.

The `--frame` flag controls the coordinate frame for velocity and acceleration:

| Value | Description |
|-------|-------------|
| `world` | (default) All values in UE world coordinates |
| `local` | Velocity & acceleration in the body's local frame |
| `both` | Both world and local values side by side |

Output includes: position (m), orientation (roll/pitch/yaw in degrees),
linear velocity (m/s), estimated linear acceleration (m/s²), and estimated
angular velocity (deg/s).

When available, UE physics APIs (`GetVelocity`, `GetPhysicsLinearVelocity`,
`GetPhysicsAngularVelocityInDegrees`) are used for velocity and angular
velocity; otherwise, values are derived from position/orientation deltas.

Signal filtering options:

| Flag | Description |
|------|-------------|
| `--deadzone` | Position change deadzone in cm (default: 0.5, 0 = off) |
| `--ori-deadzone` | Orientation change deadzone in deg (default: 0.5, 0 = off) |
| `--lpf` | Low-pass filter alpha in (0,1], smaller = smoother (default: 0 = off) |
