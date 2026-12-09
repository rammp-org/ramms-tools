# Replaying robot bags into RammpUI (`ramms-bag`)

<p align="center">
  <img src="images/rammpui-bag-detections.webp" width="45%" alt="A recorded bag replayed into RammpUI on the Jetson: the camera overlay with the fridge, table and microwave boxed, then the 3D view tilting to show the same objects as labels over the depth surface">
</p>

Work on RammpUI with the robot's real data at a desk: `ramms-bag` plays a ROS 2
bag recorded on the chair into a running RammpUI, through the same interfaces
the robot uses. Neither the robot nor ROS is needed.

- [Usage](#usage) and [running a bag, step by step](#running-a-bag-through-rammpui-step-by-step).
- [Troubleshooting](#troubleshooting).
- [What goes where](#what-goes-where), and [details](#details) on poses,
  staleness, lens conversion and camera mounts.
- [Predicted depth views](#predicted-depth-views).

## Usage

Plays a ROS 2 bag recorded on the robot into a running RammpUI (PIE, `-game` or
packaged) through the interfaces the robot itself uses: RMSS for the cameras,
Remote Control for detected objects and the robot display's joints. No ROS
install is needed: the rosbag2 files (sqlite3 `.db3` or MCAP `.mcap`) are read
directly and the messages decoded by `ramms_tools.rosbag`.

```bash
ramms-bag info BAG                          # topics, cameras, objects, and what a replay will and will not show
ramms-bag play BAG                          # real time
ramms-bag play BAG --rate 2 --start 30 --end 60 --loop
ramms-bag play BAG --overlay segmentation   # the overlay slot: wrist (default) | segmentation | segmenter | none
ramms-bag play BAG --positions derived      # no 3D from the tracker: RammsUI derives markers from depth
ramms-bag play BAG --verify                 # afterwards, check the 3D markers landed where the bag says
ramms-bag play BAG --dry-run                # send nothing; count what would be sent
ramms-bag play BAG --camera-mounts cameras.yaml   # poses for cameras the bag's TF lacks (the fisheyes)
ramms-bag play BAG --cameras fisheye_front_left,fisheye_front_right --camera-fps 30
ramms-bag play BAG --cameras none --depth-views fisheye_front_left_depth   # one fisheye's predicted depth
ramms-bag info BAG --camera-mounts calibration.json   # each camera's lens, conversion and pose
```

BAG is a rosbag2 directory (`metadata.yaml` plus `.db3` or `.mcap` files), or
one such file. A zipped bag has to be extracted first; `ramms-bag` prints the
`unzip` command. MCAP chunks compressed with zstd or lz4, and mounts given as
YAML, need `pip install 'ramms-tools[bag]'`.

## Running a bag through RammpUI, step by step

1. **The UI.** Clone [rammp-org/rammp-ui](https://github.com/rammp-org/rammp-ui)
   with its submodules, open `RammpUI.uproject` in Unreal Engine 5.8 and press
   **Play**. `Map_UI` loads by default. Playing starts the RMSS server (port
   30030) and Remote Control (port 30010); a packaged or `-game` build works too.
   RammpUI's guide has a short version of these steps:
   [Replaying robot recordings](https://github.com/rammp-org/rammp-ui/blob/main/doc/replaying_recordings.md).
2. **This package.** `pip install -e .` from this repository (NumPy is the only
   requirement; `--overlay segmenter` and compressed cameras also need Pillow,
   and compressed MCAP chunks and mounts YAML need `pip install -e '.[bag]'`).
3. **The bag.** Copy the recording to the machine and extract it if it is a zip,
   so that `BAG` is the directory holding `metadata.yaml`. Then check what it has:
   ```bash
   ramms-bag info BAG
   ```
   It lists the topics, both cameras' intrinsics and poses, the tracked object
   ids and segmentation classes, and warns when the bag cannot show 3D (see
   *frozen* below).
4. **Play it.**
   ```bash
   ramms-bag play BAG --start 25 --end 45          # 20 s of it: cameras, objects, joints, the wrist camera
   ```
   - **Toggle Scene Camera** in the status bar switches between the scene
     camera, with each tracked object's 2D box, and the 3D view: the point cloud
     from the bag's depth, with a marker and label for each tracked object where
     the bag says it is.
   - Objects with a 3D marker get no POI pill; objects without one (2D only,
     occluded, or no depth for a derived marker) keep theirs.
   - The overlay window opens by itself. It shows the wrist camera, or with
     `--overlay segmentation` the scene frame the segmenter ran on, plus the
     segmenter's own boxes.
   - The robot display follows the arm's recorded joints.
5. **Segmentation masks** are a data stream of the overlay window, not its
   default view. Select it in the editor's Python console while the replay runs:
   ```python
   import unreal
   w = unreal.get_editor_subsystem(unreal.UnrealEditorSubsystem).get_game_world()
   for cam in unreal.ObjectIterator(unreal.RammsCameraWidget):
       if cam.get_world() == w and cam.get_stream_set() == unreal.RammsCameraStreamSet.ENGINE_OVERLAY:
           ids = [str(d.get_editor_property("stream_id")) for d in cam.get_data_streams()]
           cam.set_data_stream_index(next(i for i, d in enumerate(ids) if d.endswith("segmentation")))
           cam.set_view_mode(unreal.RammsCameraViewMode.OVERLAY)           # RGB to go back
   ```
   Select it before the masks arrive: changing the data stream drops the
   current frame until the next one comes.
6. **Check it** (editor PIE, or the editor binary run with `-game`; a packaged
   build has no Python):
   ```bash
   ramms-bag play BAG --start 30 --end 40 --verify
   ramms-bag play BAG --start 30 --end 40 --positions derived --verify
   ```
   `--verify` reads the world markers back through UE's Python remote
   execution, which RammpUI enables in `Config/DefaultEngine.ini`: from the PIE
   world in the editor, or from the game's own world under `-game`. It prints
   one line per check and exits non-zero if any fails.

## Troubleshooting

When something is missing:

| Symptom | Cause |
|---|---|
| `cannot reach the UI's Remote Control preset` / `cannot connect to RMSS` | The UI is not playing, or is on another host (`--host`, `--rc-port`, `--rmss-port`) |
| `joints not replayed` | No robot display with joint targets in the level; everything else still plays |
| Markers stay where the robot began while the camera moves | The bag has no `odom->base_link` (*frozen*): use its `_vo` version, or `--positions derived` |
| `--start ... / --end ... select no part of this ... bag` | The window is outside the bag; `ramms-bag info` gives its length |
| `the --start/--end window holds none of the played topics' messages` | The window is too short to hold a frame (frames are 66 ms apart at 15 Hz) |
| `colour encoding ... is not sent` | Only bgr8, rgb8, bgra8, rgba8 and mono8 colour go out; that camera's depth and the objects still do |
| `no pose for ..._optical_frame in base_link` | The camera's mount is not in the bag's TF: give it with `--camera-mounts`. Without a pose RammsUI does not project the camera |
| `compressed images need OpenCV or Pillow` | `pip install 'ramms-tools[bag]'` (Pillow), or OpenCV for faster decoding and conversion |

## What goes where

| Bag | UI |
|---|---|
| `/scene_camera/color/image_raw` | RMSS ch 0 `camera/scene/color`, with intrinsics (CameraInfo) and the camera's pose (TF) |
| `/scene_camera/depth/image_rect_raw` (16UC1 mm) | RMSS ch 1 `camera/scene/depth`, the same |
| `/perception/object_detections` (the tracker) | `UpdateDetectedObjects`: normalized 2D boxes, and 3D markers from each object's camera-frame pose, size and orientation, with `time_since_detection_s` |
| `/joint_states` | `SetAllJointTargets` on the robot display, by joint name (`arm_joint_N` to `link_{N-1}` in degrees; the gripper's knuckle to its fingers) |
| every other camera: an image topic (Image or CompressedImage) with a `<camera>/camera_info`, e.g. `/fisheye_front_left/image_raw/compressed` | RMSS ch 10, 11, ... (in name order) `camera/<name>/color`, with intrinsics and the camera's pose, which RammsUI projects (planar and ellipsoid projection; a colour stream with a pose gets a projector). A fisheye or distorted camera is converted to a pinhole image first (see *Other cameras* below). `--cameras` picks them, `--camera-fps` paces them (15 by default) |
| overlay slot (`--overlay`) | `wrist`: the wrist camera with its moving pose (ch 2 `engine/overlay`, ch 4 `engine/overlay/depth`). `segmentation`: the scene frame with the segmenter's masks, one value per class (ch 3 `engine/overlay/segmentation`), and the segmenter's own boxes on the overlay (2D only, ids `seg:...`); the overlay's depth channel is emptied first, so an earlier wrist replay's depth cannot place those boxes in 3D. `segmenter`: the segmenter's own rendering (needs Pillow) |

## Details

- **Camera poses** are the camera body frame in `base_link`, sent `relative`,
  so the UE stream receiver stands for the robot's base. Both camera streams
  carry them, where the UI bridge sends them on depth only; RammsUI takes either.
- **Staleness** (`time_since_detection_s`) is counted from the last time the
  5 Hz segmenter actually saw the object: a raw box overlapping the tracked one,
  whatever class the segmenter gave it. A tracker carrying an object forward is
  not a sighting, so an occluded object's age keeps growing. On the `_vo` bag
  this matches the producer's own values within 0.04 s 91% of the time.
- **On exit** (the end, Ctrl-C or an error) the UI is put back: detections are
  cleared, the overlay window closed and the joints restored.
- **`--verify`** re-pushes the newest set of 3D objects and reads back, through
  UE's Python, where the world markers landed. Each must be within 1 cm
  of the bag's own pose, composed with the stream receiver's transform. With
  `--positions derived`, within 1 cm of where RammsUI must derive it from the
  last depth frame sent (the distance to the tracker's own 3D centre is printed
  as well). Joint targets are read back too.
- **Other cameras: lens models and conversion.** RammsUI projects a camera's
  image through a pinhole model (`fx, fy, cx, cy`): a ray `theta` off the
  optical axis lands `f tan(theta)` from the principal point. A fisheye
  (`equidistant`, OpenCV's fisheye model) puts it at `f theta_d` instead, with
  `theta_d = theta (1 + k1 theta^2 + ... + k4 theta^8)`. The two part quickly:
  45 degrees off axis is 1.0 f against 0.79 f, and the edge of a 150-degree
  lens (76 degrees) 4.0 f against 1.3 f. Sent with its K alone, a fisheye would
  land in the wrong directions everywhere but the middle. So with
  `--convert auto` (the default) every camera whose CameraInfo has a fisheye
  model or any nonzero distortion is resampled into a true pinhole image in the
  same optical frame, and sent with that pinhole's K:
  - **A fisheye** becomes the widest centred pinhole view the lens fills
    completely, so there are no black edges to project. It is at most
    `--convert-max-fov` degrees across (140 by default; a pinhole stretches
    towards 180) and at most 1600 px wide. The 2026-12-03 rig's 1280x800
    lenses give 1600x618 at f 291, 140 x 93 degrees.
  - **A lens with ordinary distortion** (`plumb_bob`, `rational_polynomial`)
    keeps its size and K, as `cv2.undistort` does.
  - **Resampling** uses OpenCV's bilinear `remap` when OpenCV is installed (2 to
    3 ms a frame), and NumPy's nearest neighbour otherwise.
  - **`--convert none`** sends the images as recorded. Their metadata
    `intrinsics` then also carry `distortion_model` and `d` (the CameraInfo's),
    for a receiver that understands the model. `ramms-bag info` prints each
    camera's lens and what it will be sent as.
- **`--camera-mounts`** adds camera poses that are not in the bag's TF. The
  fisheye mounts are solved after recording, so that bag has only
  `fisheye_X -> fisheye_X_optical_frame`. It takes either form:
  - a rammp-calibration mounts YAML: a `transforms` list of names, each with
    `parent`, `child`, `xyz` and `quat_xyzw` (or `rpy`), wherever it is nested
    (`mounts: ros__parameters: ...`);
  - a fisheye calibration's `calibration.json`: `cameras.<name>.base_from_optical`,
    the `<name>_optical_frame` in `base_link`.

  A mount replaces the bag's own edge for the same frame.
- **`--loop`** repeats the window; each pass lasts the whole window (at least
  50 ms), however early its last message.
- **The Nov 19 2026 main bag's 3D is frozen.** It has no `odom->base_link` in
  `/tf`, so each tracked object keeps the position it had when the bag began
  while the camera drives on. `info` and `play` warn about this. Use the bag
  re-processed with visual odometry (`_vo`) for 3D markers, or
  `--positions derived`.
- **A compressed scene camera.** Newer bags record the scene camera's colour
  compressed (`/scene_camera/color/image_raw/compressed`). It is decoded and
  sent as the raw one is, so its depth goes too. That needs OpenCV or Pillow.

## Predicted depth views

A bag from the fisheye depth node has a predicted depth for each fisheye it ran
on: `<stem>/depth/image` (16UC1, millimetres) with its own
`<stem>/depth/camera_info`, and the colour the view was rendered from,
`<stem>/view/compressed`, at the same size. For example,
`/fisheye_depth/fisheye_front_left/depth/image`.

- **What is sent.** Each view goes out as a camera of its own,
  `camera/<name>_depth` (for example `camera/fisheye_front_left_depth`): its
  colour on one RMSS channel and its depth on the next, after the other cameras'
  channels. Both carry the view's own pinhole intrinsics (not the fisheye's
  lens) and the pose of its frame, so RammsUI can draw it as a 3D surface or as
  points.
- **Choosing them.** `ramms-bag info` lists the views a bag has.
  `--depth-views` takes `all` (the default), `none`, or names separated by
  commas. `--cameras none --depth-views <name>` sends one view alone.
- **Order.** A view's depth waits until its colour has gone out, as for the
  scene camera. Depth recorded big-endian is sent little-endian, and a damaged
  compressed frame is skipped rather than the whole view.
