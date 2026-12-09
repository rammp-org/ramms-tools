# Streaming over RMSS

RMSS is RAMMS's binary streaming protocol over TCP (port 30030), from the
RammsStreaming plugin. The simulator streams its cameras out over it: colour,
depth, motion vectors, segmentation masks and IMU samples. RammpUI receives the
robot's cameras and its map over it. Each message is a fixed 32-byte header
(magic `RMSS`) followed by JSON metadata and a payload; the
[RammsStreaming README](https://github.com/rammp-org/ramms-streaming#readme)
has the wire format.

- [`ramms-stream`](#ramms-stream-receive-and-monitor): receive frames, watch
  each channel's rate, save them to disk.
- [The Python library](#the-python-library-streamclient-and-streamsender):
  `StreamClient` and `StreamSender`, with the metadata, depth and colour formats.
- [`ramms-stream-test`](#ramms-stream-test-test-frames-and-capture-replay):
  send test frames, or replay captured cameras.
- [`ramms-map`](#ramms-map-a-maps-mesh-to-rammpui): send a map's surface mesh to
  RammpUI.

## `ramms-stream`: receive and monitor

Connects to the RMSS streaming server (default port 30030) to receive and
monitor camera frames and other binary data. The stats show each channel's
stream id and role; `--save` writes motion vectors as `.npy` (float32,
H x W x 2), segmentation masks as `.png` (Pillow) or `.npy`, and IMU stream
messages (FrameData `imu_f64x18`) as `.npy` (float64, n x 18).

```bash
# Receive and display stats
ramms-stream                                     # Subscribe to all channels
ramms-stream -c 0,100,200,300                    # One camera's colour, depth, motion and mask
ramms-stream --save ./captures                   # Save frames to disk

# Test connectivity
ramms-stream --ping
```

For replaying captured frames or sending test data, see
[`ramms-stream-test`](#ramms-stream-test-test-frames-and-capture-replay).

The streaming system uses a custom TCP binary protocol (port 30030) and requires
the **RammsStreaming** UE plugin.  Add `URammsStreamSourceComponent` to actors
with cameras to stream their frames, and `URammsStreamSinkComponent` to receive
images from external sources.  Use `URammsStreamCameraBridge` (RammsUI) to
automatically pipe received stream data into the UI camera widget pipeline.

### Compression

The server supports optional **JPEG** compression for RGB frames and **LZ4**
for depth data.  Enable on the UE side by setting
`URammsStreamingSubsystem::bEnableCompression = true` and adjusting
`JpegQuality` (1–100, default 85).

On the Python side, install the optional dependencies for transparent
decompression:

```bash
pip install 'ramms-tools[compression]'   # Pillow + lz4
pip install 'ramms-tools[all]'           # Pillow + lz4 + textual
```

The `StreamClient` auto-decompresses by default (pass `auto_decompress=False`
to disable).  Compression availability can be checked at runtime:

```python
from ramms_tools.streaming import has_jpeg, has_lz4
print(f"JPEG: {has_jpeg()}, LZ4: {has_lz4()}")
```

## The Python library: StreamClient and StreamSender

The server sends a connection no frames until it has subscribed:
`subscribe(channels)` for those channels, `subscribe()` for every channel.
`StreamClient` warns once when it is polled without a subscription
(`StreamSender`, which only sends, needs none).

```python
from ramms_tools.streaming import StreamClient, StreamSender

# Receive frames from UE (auto-decompresses JPEG/LZ4)
with StreamClient("127.0.0.1", 30030) as client:
    client.subscribe(channels=[0])
    for msg in client.iter_messages():
        meta = msg.get_metadata_json()
        # msg.payload contains raw pixel data (BGRA8 / float32)

        # Per-channel stats
        stats = client.get_channel_stats()
        for ch, cs in stats.items():
            print(f"  Ch {ch}: {cs.fps():.1f} fps, {cs.frames} frames")

# Send images to UE
with StreamSender("127.0.0.1", 30030) as sender:
    import numpy as np
    img = np.zeros((720, 1280, 4), dtype=np.uint8)
    sender.send_numpy_image(channel=0, array=img,
                            stream_id="camera/front/color",
                            name="Front Color",
                            group="front")
```

### Stream associations and metadata

Streams can carry association metadata so that UE automatically links related
data (e.g. color ↔ depth from the same camera):

| Metadata Key | Purpose | Example |
|--------------|---------|---------|
| `stream_id` | Unique identifier used by UE instead of numeric channel | `"camera/wrist/color"` |
| `group` | Shared label linking related streams (color ↔ depth) | `"wrist"` |
| `role` | Stream purpose: `color`, `depth`, `mask`, `infrared` | `"depth"` |
| `name` | Human-readable display name for UE UI | `"Wrist Depth"` |

All send methods (`send_image`, `send_depth`, `send_depth_uint16`, `send_motion`)
accept these as keyword arguments. When provided, they **override** any
matching keys already present in the `metadata` dict, so callers can safely
pass a base metadata dict and override specific fields:

```python
base_meta = {"intrinsics": {...}, "transform": {...}}
sender.send_depth(channel=100, depth_bytes=data, width=w, height=h,
                  metadata=dict(base_meta),  # copy to avoid mutation
                  stream_id="camera/wrist/depth",
                  group="wrist", role="depth",
                  name="Wrist Depth")
```

### Depth formats

The sender supports two depth encodings:

| Method | Format | Units | UE Texture | Use Case |
|--------|--------|-------|------------|----------|
| `send_depth()` | float32 | cm | PF_R32_FLOAT | UE captures, high precision |
| `send_depth_uint16()` | uint16 | mm | PF_G16 | ROS depth, bandwidth-efficient |

The UE sink auto-detects the format from the `fmt` metadata field (`"float32"`
vs `"16uc1"` / `"uint16"` / `"mono16"`) and creates the appropriate texture.
Downstream consumers (PGM shader, camera widget materials) automatically apply
the correct unnormalization and unit conversion.

```python
# Float32 depth in centimeters (from UE captures)
sender.send_depth(channel=100, depth_bytes=depth_f32.tobytes(),
                  width=w, height=h)

# Uint16 depth in millimeters (from ROS / external sensors)
sender.send_depth_uint16(channel=100, depth_bytes=depth_u16.tobytes(),
                         width=w, height=h,
                         stream_id="camera/wrist/depth",
                         group="wrist")
```

### Color formats

The sink accepts three color formats, auto-detected from the `fmt` metadata:

| Format | Bytes/Pixel | Notes |
|--------|-------------|-------|
| `bgra8` | 4 | Native UE format (no conversion) |
| `rgba8` | 4 | Swizzled to BGRA on receipt |
| `rgb8` | 3 | Expanded to BGRA (R↔B swap + alpha=255) |

`send_numpy_image()` auto-detects `rgb8` vs `bgra8` from the array shape
(3 vs 4 channels).

## `ramms-stream-test`: test frames and capture replay

Sends test frames or replays captured camera data to UE via the RMSS streaming
server. Useful for testing the streaming pipeline without a live camera source.

Each stream is identified by a **stream ID** rather than a raw numeric channel.
Stream IDs are generated from configurable templates that support `{name}`
(camera label) and `{index}` (0-based camera index) placeholders:

```bash
# Send synthetic color-bar test frames
ramms-stream-test --synthetic -n 100

# Replay all cameras (auto-discovers subdirectories, generates stream IDs)
ramms-stream-test --capture-dir ./Saved/CameraCaptures/BP_RammpGen1_Ramms_C_0

# Include depth data and filter to a specific camera
ramms-stream-test --send-depth --capture-dir ./Saved/CameraCaptures/BP_RammpGen1_Ramms_C_0 --camera FR_GeminiCamera

# Custom stream ID templates
ramms-stream-test --capture-dir ./captures --color-id "robot/{name}/rgb" --depth-id "robot/{name}/depth"

# Override name placeholder for synthetic mode
ramms-stream-test --synthetic --name front_cam --color-id "test/{name}/color"

# Control chunk size and frame rate
ramms-stream-test --capture-dir ./captures --prefetch 30 --fps 30 -n 0
```

| Flag | Description |
|------|-------------|
| `--synthetic` | Send animated color-bar test frames |
| `--capture-dir` | Replay EXR+JSON data from CameraCapture plugin output |
| `--send-depth` | Include depth data when replaying captures |
| `--camera` | Filter to a specific camera name |
| `--color-id` | Stream ID template for color (default: `camera/{name}/color`) |
| `--depth-id` | Stream ID template for depth (default: `camera/{name}/depth`) |
| `--mask-id` | Stream ID template for masks (default: `mask/{name}`) |
| `--motion-id` | Stream ID template for motion (default: `motion/{name}`) |
| `--name` | Default `{name}` value when no camera label exists |
| `--prefetch` | Chunk size for double-buffered loading (default: 30, 0=all) |
| `-n` / `--num-frames` | Max frames to send (default: 300, 0=all) |
| `--loop` | Loop playback continuously |

In capture replay mode, each discovered camera generates a pair of stream IDs
(e.g. `camera/FL_Capture/color` and `camera/FL_Capture/depth`) sharing the
same group for automatic association in UE. Numeric channel IDs are assigned
internally and are not exposed to the user.

Requires the `exr` optional dependency for capture replay:
```bash
pip install 'ramms-tools[exr]'   # OpenEXR + Imath
```

## `ramms-map`: a map's mesh to RammpUI

Sends a surface mesh (a PLY, such as nvblox's `save_ply` output) to RammpUI's map the way the
robot's bridge does, so the map's display can be worked on without ROS or a mapper. The mesh is
cut into blocks and sent as `MESH_BLOCKS` (`0x07`) messages on the map channel (200); the chair's
pose in the map's frame follows as `METADATA_ONLY` messages on the same channel.

```bash
ramms-map info map.ply --block-size 0.4             # blocks, packed size, messages
ramms-map send map.ply --block-size 0.4 --voxel-size 0.05
ramms-map send map.ply --path odom.csv --loop       # then replay the chair's path: t,x,y,yaw per line
ramms-map send map.ply --pose 1.2 0.0 1.57          # one pose: x, y (m), yaw (rad)
ramms-map clear                                     # forget the map in the UI
```

Block size is the mapper's: nvblox's blocks are 8 voxels (0.4 m at 5 cm, 0.16 m at 2 cm). The
first message of a send carries `clear`, so the UI drops what it had; `--epoch` (default: now)
tells it which map is newest.

### The mesh-block format

`ramms_tools.streaming.meshblocks` is the reference implementation; RammsStreaming's README and
the bridge follow it, and all three test against `tests/fixtures/mesh_blocks_golden.bin`.

```python
from ramms_tools.streaming import StreamSender, meshblocks as mb

blocks = mb.split_mesh(positions, triangles, 0.4, colors, normals)   # or MeshBlock(...) yourself
with StreamSender(queue_size=0) as s:
    s.send_mesh_blocks(200, blocks, 0.4, voxel_size=0.05, epoch=1, clear=True)
    s.send_pose(200, (1.2, 0.0, 0.0), mb.yaw_quaternion(1.57))
    s.send_mesh_blocks(200, [mb.MeshBlock.removal((3, -4, 1))], 0.4, epoch=1)  # one block gone
```

Each block is its index (int16 × 3), vertex and triangle counts (uint16), block-relative 16-bit
positions (up to half a block outside it), RGB colours, octahedral normals (int8 × 2) and 16-bit
triangle indices: about 21 bytes per vertex, a third of nvblox's own message. Coordinates are in
the map's frame in ROS's convention (metres, right-handed, z up). Map messages are never dropped
by the sender's queue; poses may be, as each supersedes the last.
