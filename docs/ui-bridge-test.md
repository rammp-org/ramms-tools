# Testing RammpUI's bridge interfaces (`ramms-ui-bridge-test`)

Exercise the `RammsBridgeReceiver` surfaces the RAMMP UI bridge drives —
panels and buttons, detected-object and world-state views, the camera feed, the
RMSS camera streams, and the UI events that come back — without needing ROS 2
or the bridge itself. Useful for UI work, and for reproducing a bridge problem
in isolation.

<p align="center">
  <img src="images/ui-scene-detections.png" width="40%" alt="RammpUI under ramms-ui-bridge-test: the synthetic scene stream with cup, bowl and faucet boxes behind the camera overlay, and the engine panel asking what to do with fridge_1">
  <img src="images/ui-overlay-detections.png" width="40%" alt="The same, with the camera overlay showing the synthetic stream and the bowl's box">
</p>

- [Commands](#commands).
- [Panels sent again and again](#panels-sent-again-and-again).
- [What it guards against](#what-it-guards-against).
- [Button styles and POIs](#button-styles-and-pois).
- [World markers derived from 2D](#world-markers-derived-from-2d).
- [The depth sheet's test room](#the-depth-sheets-test-room).
- [The robot display's joints](#the-robot-displays-joints).
- [Notifications and the status panel](#notifications-and-the-status-panel).

## Commands

```bash
ramms-ui-bridge-test discover                 # which preset is live, what it exposes, stream IDs
ramms-ui-bridge-test selftest                 # non-interactive transport checks, exits non-zero on failure
ramms-ui-bridge-test panel --scenario error   # idle|selection|progress|paused|error|stress|long-message|empty
ramms-ui-bridge-test panel --scenario stress --repeat 20 --interval 0.5   # the same panel again: nothing may flicker
ramms-ui-bridge-test objects --select cup_1   # tappable boxes, with one highlighted
ramms-ui-bridge-test worldstate               # a sample world state (two objects, one selected)
ramms-ui-bridge-test camera open              # OpenCameraFeed / CloseCameraFeed
ramms-ui-bridge-test stream --seconds 10 --overlay   # synthetic scene colour + depth + overlay
ramms-ui-bridge-test events --follow          # watch button presses and object taps live
ramms-ui-bridge-test styles                   # every button style, read back and checked
ramms-ui-bridge-test pois --tap               # POIs, and a tap dimming the others
ramms-ui-bridge-test markers                  # world markers derived from 2D + depth (editor PIE)
ramms-ui-bridge-test depthsheet --seconds 0   # a synthetic room as the scene depth camera, until Ctrl-C
ramms-ui-bridge-test joints                   # the robot display: joints, monitor, status bar
ramms-ui-bridge-test joints --check           # stow, activate, drive, park -- all read back
ramms-ui-bridge-test joints --set link_1=40   # set joints by name; every other joint held
ramms-ui-bridge-test walkthrough              # guided pass over every surface
```

## Panels sent again and again

Producers send the same panel again all the time (the orchestrator when it takes the
UI back, an engine on every progress tick), and that must not disturb the operator:
a hovered or held button must stay so, no text may redraw, and a scrolled message
must stay where it is. Two things send a panel again and again -- every other time
with its keys in another order, the same panel as different JSON -- for you to
hover, hold and scroll while they do:

- the walkthrough's "The same panel, sent again and again" and "Long message"
  steps, until the step ends, `walkthrough --resend-interval` apart (default 0.5 s);
- `panel --repeat N`: N more times, `panel --interval` apart (default 1 s). It also
  goes with `--pct` (the one progress panel again, as an engine sends it on every
  tick); `--advance`, `--phases` and `--scales` send different panels on purpose, so
  it is refused with them, as is a negative N.

## What it guards against

Three things it guards, all of which fail silently against a real editor:

- **A preset entry bound to nothing** — Remote Control answers HTTP 200 for a
  call that reaches no object at all, so every push looks like it worked and
  the UI never changes. This happens whenever the level holding
  `RammsBridgeReceiver` is moved or replaced: the preset keeps a binding to the
  old path. `discover` prints what each function is bound to and exits non-zero
  when any is orphaned, `selftest` asserts it before running checks that would
  otherwise all "pass", and any call to an unbound function is refused.


- **Preset functions are called by their exposed label, not their C++ name** —
  `Poll UIEvents`, not `PollUIEvents`, which returns
  `"Unable to resolve the preset field."` The tool discovers the mapping from
  the preset rather than hardcoding it.
- **An unrecognised parameter is accepted with HTTP 200 and arrives empty** —
  UE ignores parameters it does not recognise, so the function receives an empty
  string and `UpdatePanel` clears the panel instead of updating it, with no
  error anywhere. Every call is checked against the argument names the preset
  declares before it is sent. (Case does *not* matter: `PanelJSON`, `PanelJson`
  and `paneljson` all land, so the check is case-insensitive and only a genuinely
  unknown name is refused.)

It also encodes `box`/`centroid` as `{"X":..,"Y":..,"Z":..,"W":..}` objects
rather than bare arrays, which UE's JSON struct converter rejects for
`FVector4`/`FVector2D`.

Requires the editor running with Remote Control (HTTP on 30010) and a level
containing `RammsBridgeReceiver`. The preset is **discovered**: it picks the one
that exposes the bridge API *with its bindings intact*, because presence alone
is not enough — an orphaned entry is still listed and still answers HTTP 200.
Projects disagree on the name (RammpUI binds it on `Content/RCPS`, the Ramms
project has only `RCP_RammsBridge`), so any hardcoded default is wrong
somewhere. `--preset` pins one, and a failed discovery names every candidate it
rejected and why. Layout, world state and the camera feed still need eyes:
those scenarios print what you should see, and the tap round-trip is what gets
asserted.

## Button styles and POIs

**Button styles and POIs** are read back from the running HUD (PIE or a game;
in the editor with nothing playing there is no HUD and they are skipped):

- `styles` pushes one button per style, then reads each live `RAMMS_Button`'s
  `PanelButton`, label text, label opacity and brush tint. It checks:
  - every pushed button is on the panel exactly once and shows its own label;
  - names RAMMS_Button doesn't know (`normal`, absent, unknown, a different case)
    are drawn like the style its case-insensitive switch falls back to;
  - its styles (`valid`, `invalid`, `unavailable`, `cancel`, `error`) look
    different from each other.

  The contract's `warning` (the Orchestrator's Cancel buttons) drawn like
  `normal` is printed as a warning, not a failure. `--scenario style-fallback`
  sends unknown, empty and differently-cased names.
- `pois` pushes objects to the POI layer and checks one live POI per object,
  none left from an earlier push, all opaque. With `--tap` it asks for a tap on
  a POI, checks the event came from the POI layer (no `stream_id`, no
  `tap_point`) and that every other POI dims to the layer's
  `UnselectedPOIOpacity`, then asks for a tap on the background and checks they
  all come back.
- `selftest` runs both (POIs without the tap). The walkthrough adds both,
  with a tap.
- `events` labels each object tap with where it came from:
  - `[camera image]`: it carries `tap_point`, or a camera stream id such as
    `camera/scene/color`;
  - `[3D view]`: a bare source such as `scene`;
  - `[POI layer]`: neither. A 3D tap on an object with no source looks the
    same, so this one is a best guess.

Live widgets are found by probing their object names (`RAMMS_Button_C_<k>`,
`RAMMS_POI_C_<k>`), one `/remote/batch` call per 1024 names.
- The number `k` only grows, and a replaced widget stays around with an empty
  `Slot` until garbage collection, so only widgets with a `Slot` count.
- Buttons are rebuilt on every push, so the probe stops shortly after the
  newest.
- POIs are kept per object, so a long-lived one can sit far below newer ones,
  and they are scanned in full.

## World markers derived from 2D

**World markers derived from 2D** (`markers`) check the depth fallback in
`URammsDetectionWorldMarkers`. An object sent without `position_m` is placed by
unprojecting its centroid through its camera's intrinsics, at the range read from
that camera's depth stream, through the stream's pose.

- **Run it in an editor play session.** It drives the marker component through the
  editor's Python (Project Settings > Python > Remote Execution), not Remote Control:
  the project's Remote Control allow-list covers only the bridge receiver, and should.
  `--editor-project` picks the editor (default `RammpUI`).
- **It streams its own camera** over RMSS, on `test/markers/color` and
  `test/markers/depth`, with intrinsics and a pose in the metadata the stream bridge
  already reads. The values are deliberately asymmetric (fx ≠ fy, an off-centre
  principal point, a roll), so a swapped axis or a dropped angle can't pass. Depth is a
  wall at 2 m, a box at 1.2 m and a patch with no return.
- **What it checks:**
  - whether a component in the level places markers from bridge pushes (one
    `position_m` object pushed through the receiver);
  - the whole app path: a 2D object pushed through the receiver in the bridge's
    own form (`{"X", "Y"}` pixels) gets a derived marker from the level's
    component;
  - a derived position from current depth with nothing but the component itself;
  - the projection at the centre, a corner, the opposite corner and the wall,
    against positions computed independently;
  - no position where depth has no return, or for a point outside the image;
  - the bridge's `source: "scene"` alias. That needs the scene camera to
    carry intrinsics, a pose and depth: `markers --scene` streams the test
    camera on the scene camera's own stream ids (taking over the scene view
    while it runs), which decides it and adds an object exactly as the bridge
    sends one;
  - one-object payloads in every form the bridge uses: `centroid` and `box` as
    arrays and as `{"X", ...}` objects, normalized and in pixels, `source` on the
    object or only on the push;
  - sent `position_m` in both frames, as controls.
- **It uses a temporary component of its own** for the derive and payload checks,
  and holds a raw-depth request while it needs one. It destroys the one and releases
  the other afterwards, also after a run that died half way. The level's projection
  manager gives the test camera a projector of its own; that is removed too (not
  under `--scene`, where the projector is the real scene camera's).
- **Its own stream ids by default.** Before RammsUI's world-marker fixes, the stream
  bridge read a stream's intrinsics and size only the first time it saw it, so a
  scene stream first sent without intrinsics (the synthetic video in `walkthrough`
  and `stream` sends none) never gained them. It now re-registers a stream when
  either changes.

## The depth sheet's test room

`depthsheet` streams a synthetic room as the scene camera, with depth,
intrinsics and a pose, for RammsUI's depth sheet (turn the sheet on with
`Ramms.DepthSheet 1` in a Development build's console). The room holds a box
turned 35 degrees and a ball. It streams for `--seconds` (60 by default; 0 until
Ctrl-C) at `--rate` frames a second (10), `--width` by `--height` (320 by 240).
`--noise` adds Gaussian depth noise in millimetres, and `--still` holds the box
still. It needs NumPy and the streaming module.

## The robot display's joints

**The robot display's joints** are checked automatically. They go through
`SetAllJointTargets` (preset label `Set All Joint Targets`) on the display's
`RammsSkeletalPose` component. Each send is a full positional vector, built by joint
name from the component's own list: a short array is accepted but writes only the
first few joints, which on the RAMMP display are the base linkages. `joints --check`,
and the joints section of `selftest`, do this:

1. stow the arm, then make it active, then stow it again;
2. turn the drive wheels, then stop them.

After each step it reads back the joint targets, the skeleton's applied values, the
joint-motion monitor's verdict (`ArmPoseState`, `bWheelsMoving`) and the status bar's
arm and chair text (`Stowed`/`Active`, `DRIVING`/`PARKED`). A status bar it cannot
find counts as one failure, and its indicator checks are skipped rather than passed.
At the end it puts the targets back, except the wheels, which stay where they
stopped: spinning them back would make the chair read `DRIVING` again. A restore
that does not land is a failure too.

Where the joints are sent depends on what is running. The tool reads the editor's
`UnrealEdEngine_0.PlayWorld` (the live play world, or empty when nothing plays), or
finds `GameEngine_0` (a game). If neither answers, it sends nothing.

- **Editor, playing (PIE):** sent straight to the play session's component
  (`/Game/Maps/UEDPIE_<n>_<map>...`, as `PlayWorld` names it), not through the
  preset. A preset entry names the
  editor's level and resolves there even during play. Measured: a preset call wrote
  the editor's copy of the actor and the running robot stayed where it was. The same
  applies to any other sender driving the preset during PIE.
- **Editor, not playing:** refused, because the editor's own level answers on
  those paths and the targets would be written into the actor that the map saves.
  `joints` exits non-zero; `selftest` skips the joint checks and names the reason
  on its last line.
- **A game (packaged, or `UnrealEditor -game`):** sent through the preset, because
  that is the route an external sender uses.

Two Remote Control quirks are handled:

- The preset reports **no arguments** for `SetAllJointTargets` (it leaves out
  `const TArray<double>&` parameters), so the tool pins the argument name, `Values`.
- If the joint entry is left dangling after the display actor is swapped,
  `discover` says what to rebind it to.

Don't run the joint checks while another sender is streaming joints: its next frame
overwrites the test's targets.

## Notifications and the status panel

`ramms-notify` and `ramms-status` drive RammsUI's notification and status
widgets through its `URammsRemoteBridge`.

### `ramms-notify`: notifications

```bash
ramms-notify "Task complete!"
ramms-notify "Low battery" --level warning --duration 8
ramms-notify --demo                              # Demo sequence
ramms-notify --interactive                       # REPL mode
```

### `ramms-status`: the status panel

```bash
ramms-status --battery 0.85
ramms-status --speed 1.5 --mode Autonomous
ramms-status --estop
ramms-status --demo                              # Cycle through states
ramms-status --discover                          # List widgets and actors
```
