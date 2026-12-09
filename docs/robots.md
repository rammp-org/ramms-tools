# Robots: controls, drive modes, curb crossings and the seat

Drive any robot in the simulator from Python or the shell: its controls, its
drive modes, a curb crossing from start to finish, and the RAMMP Gen2 seat. The
same calls work on every robot, because they go through the controls the robot
describes rather than through code written for one robot.

- [In Python](#in-python): `ramms_tools.control` and `ramms_tools.robot`.
- [Held commands](#held-commands-the-deadman-and-older-sims-that-latch): why
  a drive command has to be sent again and again, and what releases it.
- [`ramms-control`](#ramms-control-any-robots-controls): any robot's controls
  from the shell.
- [`ramms-curb`](#ramms-curb-curb-crossings): curb crossings from the shell.
- [The arm, gripper and motors, one by one](#the-arm-gripper-and-motors-one-by-one):
  the older tools for one part each.

It needs the simulator running with Remote Control on (see
[Getting started](getting-started.md#connecting-to-unreal)) and a robot pawn in
the level.

## In Python

Every robot pawn carries a `URammsRobotControlSurfaceComponent` that lists all
its controls under dotted ids (`drive.forward`, `drive.mode`, `curb.assist`,
`curb.status`, `seat.height`, `camera.next` ...). `ramms_tools.control` drives
any of them without robot-specific code; `ramms_tools.robot` adds the drive
modes, the curb crossing and the seat on top.

```python
from ramms_tools.robot import Robot

robot = Robot.find()                          # first robot in the world (or Robot.find("PoweredFront"): a unique part of its name)
cs = robot.surface                            # ramms_tools.control.ControlSurface
for a in cs.axes("Curb"):                     # ControlAxis: kind, units, range, enum_labels, read_only, paired_axis
    print(a.id, a.kind, a.enum_labels)
cs.set_enum("curb.assist", "On")              # Enum by label or index
print(cs.status("curb.status"))               # StatusText(text='Ready', severity='Info')
cs.trigger("camera.next")                     # Action
robot.drive(forward=0.3, turn=0.0, seconds=2) # re-sent at 10 Hz for 2 s, then released (see "Held commands")
with cs.keep_alive({"drive.forward": 0.2}) as ka:   # or keep commands alive in the background; released on exit
    ...

print(robot.modes(), robot.mode)              # [DriveMode(id='curb', ...), ...], 'differential'
robot.set_mode("holonomic")                   # waits for the hand-over; ModeError (with the reason) if refused
robot.drive(forward=0.2, strafe=0.3, seconds=2)     # drive.strafe exists in holonomic modes

curb = robot.curb                             # Gen1Curb or Gen2Curb, chosen by component class
print(curb.phase(), curb.status_line())       # 'Idle', StatusText('Ready', 'Info')
run = curb.cross(on_event=print)              # start, hold the stick (full) while it runs; run.succeeded, run.reason, run.stats
if robot.generation == "gen2":
    d = curb.detect_step_ahead()              # Detection(found, reason, profile=CurbProfile(step_height_cm, ...))
    print(curb.plan(), curb.measured_tilt(), curb.stability_margin())
    robot.seat.set_pivot(0.0, 45.0)           # seat pivot (fore/aft, height cm); set_tilt, reset, outline
```

A crossing moves only while the rider's stick (`drive.forward`) is held
forward; let go, it pauses. `cross()` starts it -- the controller selects the
`curb` drive mode itself; do not select that mode by hand first, which starts
(or, with nothing to cross, refuses and hands back) a crossing by itself -- and
holds the stick at `forward` (default 1.0, full; 0.25..1.0, anything else is
refused) only while the crossing is under way and the robot is in the `curb`
drive mode. The stick's sender reads the phase and the drive mode in the same
request as each send, so it lets go in the round that sees the crossing Done,
Aborted or Faulted -- at most one send lands after the end, and it is released
in the next request -- however long your `on_event` / `should_stop` callbacks
take, and it does not drive the previous mode while the robot is still being
handed over to the curb mode. It holds again if a Gen2 crossing retries a fault
by itself (waited for while its status line says "Faulted, trying again"). A
Gen2 crossing goes at the stick's share of its planned speed, a Gen1 one at its
planned speeds once the stick is past the engage threshold (0.25).

`cross()` does not take over a crossing it did not start -- the rider's, curb
assist's or another client's: a Remote stick outranks the rider's own, who
could then no longer pause or cancel it by letting go -- it returns a `CurbRun`
with `already_running` set, unless `join=True`. `wait_until_done(hold_forward=...)`
does the waiting part on a crossing started otherwise. `CurbProfile` /
`CurbTerrain` edits are sent as edited (`begin`, `check_feasibility`,
`begin_on_terrain`).

### Held commands: the deadman, and older sims that latch

A `Remote` / `Autonomy` command outranks local input (keyboard, gamepad,
touch) for 0.3 s after each send. A **Continuous** control (`drive.forward`,
`drive.turn`, `drive.strafe`, jog axes ...) that is not sent again:

| Sim | What the robot does |
|---|---|
| with the control-surface deadman (RammsCore from 2026-11-15) | springs back to its default 0.3 s after the last Remote / Autonomy send |
| older | **keeps doing the last command** until it is released, set again, or local input moves that control |

So re-send held commands at >= 10 Hz -- `hold()`, `keep_alive()`,
`drive(seconds=)` do -- and release them at the end. Each round goes out as one
Remote Control request (`/remote/batch`, via `UnrealRemote.call_many`): the
engine serves about one request a frame, so N controls sent one request each
would each be refreshed only every N frames, past the deadman's window at a low
frame rate (an unfocused editor runs at a few frames a second). Without a batch
route the client falls back to one request per control and says so; a round
slower than 0.3 s is warned about with its request count. A `KeepAlive` can
also read a condition with each round (`SendGate`) and let go the moment it is
false. ramms-tools releases what
it holds when a hold ends, raises or is interrupted; at interpreter exit it
stops every running `KeepAlive` and releases every Continuous control set once
(`ControlSurface.set`, `drive(once=True)`, `hold(release=False)`,
`KeepAlive.stop(release=False)`) that was not released
(`ramms_tools.control.release_all()`); the CLIs also do it on SIGINT, SIGTERM
and SIGHUP. `drive()` without `seconds` raises: `once=True` sends a single
command explicitly (an older sim keeps it until `stop()`). Nothing can release
after a hard kill (SIGKILL, power or network loss): on an older sim the last
command then stays. Position / Velocity / Enum controls hold their target until
released on every sim. `ramms-control set` takes a Continuous control only with
`--hold SECONDS`.

Out parameters come back beside `ReturnValue` in Remote Control's responses;
`UnrealRemote.call_full()` / `RemoteObjectProxy.call_full()` return the whole
response (`{"OutSeverity": "Info", "ReturnValue": "Ready"}`) where `call()`
keeps only the return value.

RAMMP Gen1 (the curb pawn and the Chaos chair) is in the public project. The
**RAMMP Gen2 (lift-drive)** robot is only in levels built with the private
assets; everything here works on whichever robot
is in the world, and Gen2-only calls say so on a Gen1.

## `ramms-control`: any robot's controls

```bash
ramms-control robots                                # robots in the world, generation, drive mode
ramms-control describe --group Curb                 # controls: kind, units, range, choices
ramms-control get drive.mode curb.status --target   # Enum labels, Text with severity, numbers
ramms-control text curb.status                      # a Text control's words and severity
ramms-control set curb.assist On                    # Enum by label or index
ramms-control set seat.height 45                    # Position: holds until `release`
ramms-control set drive.forward 0.3 --hold 2        # Continuous: only with --hold (re-sent at 10 Hz, then released)
ramms-control trigger camera.next
ramms-control release seat.height
ramms-control watch curb.phase curb.status --rate 5 # or --group Seat; --json for JSON lines
ramms-control drive --forward 0.4 --turn 0.1 --seconds 3   # --strafe in holonomic modes
ramms-control mode                                  # list; `mode holonomic` switches (waits); `mode --cycle`
```

`--source` sets the `ERammsControlSource` (default `Remote`; a Remote command
outranks local input for 0.3 s after each send). Ctrl+C, SIGTERM and SIGHUP
release whatever is held before exiting (exit code 130); see
[Held commands](#held-commands-the-deadman-and-older-sims-that-latch) for what
the sim does with a command that is not re-sent. `--robot` (`-r`) picks a robot
by actor name, path or robot name when the world has several; `--json` prints
machine-readable output.

## `ramms-curb`: curb crossings

Works on whichever robot is in the world: the RAMMP Gen1 curb controller or
the RAMMP Gen2 (lift-drive) curb negotiation (private assets only).

```bash
ramms-curb status                          # phase, status line + severity, assist, drive mode, key sensing
ramms-curb watch --rate 5 --changes        # tilt, base height, speed, margin (Gen2); step (Gen1)
ramms-curb assist on
ramms-curb style rolling                   # Gen1: "Stop and step" or "Rolling"
ramms-curb detect                          # Gen2: step and terrain ahead (Gen1 has no look-ahead)
ramms-curb drive --speed 0.3 --seconds 4   # approach
ramms-curb go --wait                       # start a crossing, hold the stick while it runs, phase log + stats; exit 1 unless Done
ramms-curb go --wait --forward 0.8 --on-interrupt pause    # a Gen2 crossing at 80 % of its planned speed
ramms-curb go --wait --join                # hold the stick for a crossing already under way (the rider's ...)
ramms-curb abort
ramms-curb stats
ramms-curb plan                            # Gen2: plan, schedule, step log, planned tilt
ramms-curb seat --pivot 0,45 --tilt -5     # Gen2 seat (--pivot=-10,45 for a negative fore/aft), --reset, --outline
```

`go` starts the crossing; the controller selects the curb drive mode itself.
A crossing moves only while the stick (`drive.forward`) is held forward:
`go --wait` holds it at `--forward` (default 1.0, full; 0.25..1.0 -- below the
engage threshold a crossing never moves, and anything else is refused) only
while the crossing is under way in the curb drive mode. The sender reads both
with each send and lets go in the round that sees the crossing done, stopped or
faulted (at most one send after it, released at once), holding it again if a
Gen2 crossing retries. Without `--wait`, the crossing waits, paused, for a
stick (`go --wait --join` holds it). A crossing already under way that `go` did not start (the rider's, curb
assist's, another client's) is not taken over unless `--join`; `--no-hold`
only watches it. Ctrl+C / SIGTERM / SIGHUP during `go --wait` release the stick
and abort the crossing (`--on-interrupt pause` leaves it paused:
`go --wait --join` goes on).

## The arm, gripper and motors, one by one

These tools came before the control surface. Each drives one kind of component
directly, found through RammsCore's `URammsCoreBridge`: the Kinova Gen3 arm, a
skeletal pose, the gripper, and the RAMMP Gen1 base's motors. They still work,
and they reach things the control surface doesn't list, such as a single joint's
angle or a single motor's target. For driving a robot, prefer
[`ramms-control`](#ramms-control-any-robots-controls).

### `ramms-kinova`: the Kinova Gen3 arm

```bash
ramms-kinova --describe                          # Show joints and current angles
ramms-kinova --set-joint 0 45.0                  # Set joint 0 to 45°
ramms-kinova --set-all 0 15 180 -150 0 -10 90   # Set all 7 joints
ramms-kinova --home                              # All joints to 0°
ramms-kinova --interactive                       # REPL mode
```

### `ramms-pose`: any skeletal pose

Controls any actor with a `URammsSkeletalPoseComponent` (kinematic bone posing
via `UPoseableMeshComponent`). Works with arbitrary skeletal meshes — not limited
to a specific robot model.

```bash
ramms-pose --list                              # Find poseable actors
ramms-pose --describe                          # Show joints, meshes, and current values
ramms-pose --set-all 0 15 -90 30               # Set all joint targets
ramms-pose --set Shoulder 45.0                 # Set joint by name
ramms-pose --set-index 0 45.0                  # Set joint by index
ramms-pose --home                              # All joints to 0
ramms-pose --sweep 0 -90 90 --period 4         # Sweep joint 0 between -90°..90°
ramms-pose --interactive                       # REPL mode
```

**Interactive commands:**

| Command | Description |
|---------|-------------|
| `state` | Show current joint values and targets |
| `set <idx> <value>` | Set joint by index |
| `setname <name> <value>` | Set joint by name |
| `setall <v0> <v1> ...` | Set all joints (validates count) |
| `home` | All joints to 0 |
| `snap` | Snap to targets (bypass interpolation) |
| `sweep <idx> <lo> <hi> [period]` | Sweep joint (Ctrl+C to stop) |
| `meshes` | List poseable meshes |

Supports both revolute (rotation) and prismatic (translation) joints.
Joint names are auto-populated from physics asset constraints.

### `ramms-gripper`: the gripper

```bash
ramms-gripper --describe                         # Show gripper state and finger angles
ramms-gripper --open                             # Open the gripper
ramms-gripper --close                            # Close the gripper
ramms-gripper --toggle                           # Toggle open/closed
ramms-gripper --set-fingers 45.0 45.0            # Set individual finger angles (degrees)
ramms-gripper --speed 2.0                        # Set motor speed multiplier
ramms-gripper --interactive                      # REPL mode
```

### `ramms-rammp-gen1`: the RAMMP Gen1 base's motors

```bash
ramms-rammp-gen1 --describe                           # Show motors and positions
ramms-rammp-gen1 --set-angular motor_swing_arm_l 5.0   # Set angular motor target (degrees)
ramms-rammp-gen1 --set-linear dw_main_plate_l 2.0     # Set linear motor target (cm)
ramms-rammp-gen1 --home                               # All motors to 0
ramms-rammp-gen1 --interactive                        # REPL mode
```
