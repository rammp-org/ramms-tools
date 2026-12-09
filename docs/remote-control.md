# Remote Control from Python

Everything in ramms-tools talks to Unreal through Unreal's
[Remote Control API](https://dev.epicgames.com/documentation/en-us/unreal-engine/remote-control-for-unreal-engine):
HTTP on port 30010 and a WebSocket on port 30020. This page covers the layer
underneath the tools, for calling something they don't wrap.

- [`UnrealRemote`](#unrealremote-call-any-function): find actors and
  components, and call their functions over HTTP.
- [Over the WebSocket](#over-the-websocket): pushing inputs at a rate and
  receiving events, as RammpUI's bridge does.
- [The allow-list](#the-allow-list): which functions Unreal lets a remote
  client call, and what to add for a new one.
- [Coordinate frames](#coordinate-frames-ramms_toolstransforms): UE's
  left-handed frames.
- [The editor's own Python](#the-editors-own-python-ramms_toolseditor_exec): for
  checks Remote Control doesn't reach.

## `UnrealRemote`: call any function

```python
from ramms_tools.unreal_remote import UnrealRemote

ue = UnrealRemote()  # localhost:30010

# Discover actors
actors = ue.find_actors(class_filter="StaticMeshActor")

# Find components by class name or instance name (single server-side call)
results = ue.find_actors_by_component("KinovaGen3")
results = ue.find_actors_by_component("ArmSkMesh")  # match by instance name

# Call functions on any UObject
comp = ue.actor(results[0]["component_path"])
comp.call("SetJointTarget", JointIndex=0, TargetAngle=45.0)

# Read properties
angles = comp.call("GetAllJointAngles")

# UI features (requires RammsUI plugin)
ue = UnrealRemote(ui_bridge="/Script/RammsUI.Default__RammsRemoteBridge")
ue.ui_bridge.ShowNotification(Message="Hello!", Level="ERammsNotificationLevel::Info")
```

## Over the WebSocket

`ramms_tools.unreal_remote.websocket` talks to the same Remote Control API over
its WebSocket (port 30020, `-RCWebControlEnable` in a packaged game), for a
client that pushes inputs into the engine at a rate or waits for events from
it -- the RAMMP UI bridge's traffic. It needs `pip install 'ramms-tools[ws]'`.

Why not HTTP or the WebSocket's `http` tunnel for that: UE services Remote
Control once per frame, and its WebSocket server writes **at most one message
per client per frame**, from a queue with no limit. Every tunnelled request
costs one of those as its reply, so at 24 FPS a client asking for more than 24
replies a second falls behind silently, and so does every event queued behind
them. Against RammpUI at 24 FPS with 40 `UpdateDetectedObjects` a second, taps
sent through a 15 Hz `PollUIEvents` loop arrived seconds late and repeatedly;
with the calls below they arrive in about 75 ms, once each.

| | What it sends | Replies from UE |
|---|---|---|
| `object_call(path, function, params)` | WS `object.call`, by the UFUNCTION's C++ name | none (a failure shows only in UE's log, as `WebSocket Function call failed`) |
| `request(verb, url, body)` | one request through the `http` tunnel, matched to its reply by `RequestId` | one |
| `preset_call(preset, label, params)` | a preset function call through the tunnel (no owner path needed) | one |
| `batch([(verb, url, body), ...])` | ONE tunnelled `/remote/batch` (UE's own WS `batch` message replies per request) | one |
| `register_preset(name)` | `preset.register`, again on every reconnect | none; then `PresetFieldsChanged` as exposed properties change |
| `rc.index()` / `PresetIndex.load(rc)` | `/remote/presets` + one batch describing them all; `rc.index()` once per connection, shared | two |
| `PropertyEventStream(rc, "UIEventsJson", on_event)` | look-up, `preset.register`, one property read per connection | notifications only |
| `LatestWins().submit(key, send)` | per key, one send at a time, then only the newest asked for meanwhile | at most one outstanding per key |

```python
import asyncio, json
from ramms_tools.unreal_remote.websocket import RemoteControlWebSocket, PresetIndex, PropertyEventStream

async def main():
    rc = RemoteControlWebSocket("127.0.0.1")   # 30020; reconnects until rc.close()
    rc.start()
    await rc.wait_connected()

    # By C++ name: the preset label can be renamed, and object.call needs the bound objects anyway.
    index = await rc.index()   # this connection's, shared; read again after a reconnect
    update = index.function("UpdateDetectedObjects")   # .preset, .label, .function, .owners, .arguments
    await rc.object_call_all(update.owners, update.function, {"DetectedObjectsJSON": json.dumps({"objects": []})})

    # UI events, pushed by UE: each once, in order, none from before this connection.
    stream = PropertyEventStream(rc, "UIEventsJson", on_event=print)
    stream.start()
    await asyncio.sleep(60)
    await rc.close()

asyncio.run(main())
```

From synchronous code, `RemoteControlThread` runs the same on a background
thread: `object_call` returns at once (a future of whether it was sent),
`request` / `batch` / `load_index` block, and `watch_events` callbacks run on
that thread.

```python
from ramms_tools.unreal_remote.websocket import RemoteControlThread

with RemoteControlThread("127.0.0.1") as rc:
    panel = rc.load_index().function("UpdatePanel")
    rc.object_call_all(panel.owners, panel.function, {"PanelJSON": "{}"})
    rc.watch_events("UIEventsJson", on_event=print, wait=5.0)
```

What to know:

- **Anything UE replies to, sent at a rate, goes through a `LatestWins`.** Until
  an `object_call` target is known (UE still starting, discovery not done) the
  only way in is a call UE answers, such as `preset_call`. Fired at the rate
  inputs come in (40 + 10 a second against RammpUI at 24 FPS) the replies
  queued faster than UE sent them, until discovery's own replies came later
  than its timeout and nothing resolved again on that connection. Through
  `LatestWins`, keyed by function, each key has one reply outstanding and only
  its newest state waits, so discovery gets through. Send the `object_call`s
  through the same key once the owners are known, and an older preset call
  can't land after a newer object call.
- **Take owner paths from `await rc.index()`**: this connection's index, read
  once and shared by every caller (the event stream included), and read again
  on each new connection. A restarted UE can bind the same entries to objects
  at other paths, and an `object_call` to a stale one fails without a word.
  `PresetIndex.load(rc)` reads one now for the caller alone;
  `index.current(rc)` says whether an index is this connection's.
- **Play-in-editor: owner paths name the editor's level.** An `object_call` to
  one reaches the editor's copy of the object, which does not tick, and a
  property notification watches that copy. A `preset_call` is resolved into
  the play world, so against PIE use preset calls (`ramms-ui-bridge-test`'s
  `pie_path` maps a path into the play world). A packaged game or `-game` has
  one world, and there the two agree.

- **`object.call` is allow-listed like every remote function call**: the
  function's class needs its `CustomAllowedRemoteFunctionCalls` entry
  ([the allow-list](#the-allow-list)), exactly as for `/remote/object/call` and preset calls -- so a
  function that works through a preset is already allowed. The difference is
  that a refusal is not reported back: it is only in UE's log.
- **Tunnelled URLs are not URL-decoded**: write a label with its spaces
  (`/remote/preset/RCPS/property/UIEvents Json`), not `%20`.
- **Event-buffer properties.** `PropertyEventStream` / `SequencedEventFeed` read a
  property holding the engine's recent events and the latest sequence number --
  `{"latest_seq": N, "events": [{..., "seq": n}, ...]}` like RammsUI's
  `RammsBridgeReceiver.UIEventsJson`, other key names by argument. Because each
  value carries several events, events that change the property within one
  notification interval (which UE sends as one notification) all arrive. A
  sequence that goes back (the level reloaded) starts over; events that fell
  out of the buffer between two notifications are logged. The baseline is
  exact: UE sends a client's messages in the order it queues them, so a
  notification received before the baseline read's reply is already covered
  by it (even when it carries a lower number -- an older value, not a
  restart), and every one after it is taken.
- **Notification timing** is project config: UE sends notifications every
  `WebControl.FramesBetweenPropertyNotifications` frames and, in a packaged game,
  notices a changed property by watching it every
  `RemoteControl.FramesBetweenPropertyWatch` frames (RammpUI: 1 and 2, in
  `[ConsoleVariables]` of `DefaultEngine.ini`). In the editor and `-game` it
  only notices changes the owner reports (`OnObjectPropertyChanged`), which
  `RammsBridgeReceiver` does.

## The allow-list

UE 5.6+ refuses remote function calls that are not allow-listed. The source of
truth is the RAMMS project's `Config/DefaultRemoteControl.ini`: it allows the
static bridges as whole classes, and on components and actors **only the
functions** these tools call -- never a whole component class, which would also
expose everything it inherits (`K2_DestroyComponent` ...) to anyone on the
network -- and no Blueprint child classes. A project of its own needs the same
entries (`+CustomAllowedRemoteFunctionCalls=(ClassPath="/Script/...",FunctionName=("SetControl"),bAllowChildClasses=False)`).
`FunctionName` is optional in UE, so its value goes in parentheses: a bare
`FunctionName="SetControl"` does not parse, and the entry then allows every
function of the class.
A `/remote/batch` request is checked call by call: it needs nothing more.

| Class | Functions ramms-tools calls | Used by |
|---|---|---|
| `/Script/RammsCore.RammsCoreBridge`, `/Script/RammsCore.RammsSensingBridge` | the whole (static) bridge | discovery; `sensing`, `ramms-sensors` |
| `/Script/RammsCore.RammsRobotControlSurfaceComponent` | `GetControlSurfaceJson`, `SetControl`, `TriggerControl`, `ReleaseControl`, `GetControlValue`, `GetControlTarget`, `GetControlText` | `control`, `robot`, `ramms-control`, `ramms-curb`, TUI Robot page |
| `/Script/RammsCore.RammsDriveModeSelector` | `GetAvailableModeIds`, `GetActiveModeId`, `SetActiveMode`, `CycleMode`, `IsSwitchingMode`, `GetSwitchStatus`, `GetMeasuredMotion` | drive modes; the curb stick's gate |
| `/Script/RammsCore.RammsRammpGen1CurbController` | `StartCrossing`, `Abort`, `GetPhase`, `GetStatus`, `GetStatusLine`, `GetStats`, `GetCrossing` | RAMMP Gen1 curb crossing |
| `/Script/RammsCore.RammsCurbNegotiationController` | `CheckFeasibility`, `BeginNegotiation`, `BeginNegotiationOnTerrain`, `NegotiateStepAhead`, `DetectStepAhead`, `DetectTerrainAhead`, `Abort`, `IsNegotiating`, `GetPhase`, `GetPhaseAxle`, `GetStatusText`, `GetStatusLine`, `GetDetectionText`, `GetActiveTerrain`, `GetActiveProfile`, `GetElapsedSeconds`, `GetMeasuredTiltDeg`, `GetPlannedTiltDeg`, `GetBaseHeight`, `GetDriveSpeed`, `GetWheelProgress`, `GetLegHeights`, `GetWheelClearance`, `GetWheelStatus`, `GetStabilityMargin`, `GetPlanDescription`, `GetStepLog`, `GetScheduleLines`, `GetRunStats` | RAMMP Gen2 curb crossing |
| `/Script/RammsCore.RammsSeatMechanismController` | `SetPivotTarget`, `SetTiltDeg`, `ResetSeat`, `GetPivot`, `GetTiltDeg`, `GetReachableOutline` | RAMMP Gen2 seat |
| `/Script/RammsCrowd.RammsTrafficSpawner` | `SpawnTraffic`, `DespawnTraffic`, `GetSpawnedCount` | `ramms-worldgen traffic` |
| `/Script/RammsCrowd.RammsTrafficSignalClock` | `GetSignalState`, `GetControlledCrossingCount` | `ramms-worldgen traffic` |
| `/Script/Engine.Actor` (child classes allowed) | `K2_GetActorLocation`, `K2_GetActorRotation` | traffic car poses, `ramms-imu` |

## Coordinate frames (`ramms_tools.transforms`)

The `ramms_tools.transforms` module provides utilities for working with UE's
left-handed coordinate system:

```python
from ramms_tools.transforms import world_to_local, quat_to_euler, angle_diff

# Convert UE quaternion (from GetSocketTransform) to Euler angles
euler = quat_to_euler(qx, qy, qz, qw)  # → {roll, pitch, yaw} in degrees

# Transform a world-frame vector into a body's local frame
local_vel = world_to_local({"x": vx, "y": vy, "z": vz}, euler)

# Shortest angular difference (handles ±180° wrapping)
delta = angle_diff(170, -170)  # → -20
```

## The editor's own Python (`ramms_tools.editor_exec`)

Some checks need what Remote Control deliberately doesn't expose: the
play-in-editor world, or a component with no Remote Control entry.
`ramms_tools.editor_exec` runs Python inside a running Unreal editor over the
Python plugin's remote execution (Project Settings › Python › Remote Execution).
`ramms-bag play --verify` and `ramms-ui-bridge-test markers` use it.

```python
from ramms_tools.editor_exec import EditorExec, EditorExecError

with EditorExec(project="RammpUI") as editor:    # "*" takes any project's editor
    lines = editor.run("print(1 + 1)")            # the lines the script printed
```

- **Discovery:** a UDP ping finds the editor on 127.0.0.1:6766 (RammpUI and
  RAMMS bind remote execution's multicast group, 239.0.0.1:6766, to loopback).
  The editor then connects back over TCP and runs each command sent on it.
- **Only the named project's editor** gets the commands: another project's
  editor answers the same discovery and must not receive them.
- **A failed script** raises `EditorExecError` with the editor's traceback.
- **Editor only:** a packaged build has no Python. Use it for checks, never for
  anything a running robot UI depends on.
