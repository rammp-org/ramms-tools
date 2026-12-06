"""The other cameras of a bag: lens models, conversion to a pinhole, mounts, and what the player sends.

The fisheye numbers are the 2026-12-03 rig's (equidistant, f 484.67 on 1280x800); the player tests play a
small real MCAP bag with a JPEG fisheye and a raw camera, and read what reached RecordingSinks.
"""

from __future__ import annotations

import json
import math
import sys

import numpy as np
import pytest

from ramms_tools.bagplay import BagSession, PlayOptions, Player, RecordingSinks
from ramms_tools.bagplay.cameras import (
    CameraModel,
    PinholeConversion,
    find_cameras,
    find_depth_views,
    load_camera_mounts,
    wants_conversion,
)
from ramms_tools.ros_ue import TfBuffer, camera_extrinsic
from ramms_tools.rosbag import TopicInfo, encode
from rosbag_fixtures import write_mcap

FISHEYE = {"width": 1280, "height": 800, "k": [484.66667, 0, 639.83333, 0, 484.66667, 399.83333, 0, 0, 1],
           "distortion_model": "equidistant", "d": [0.031329, -0.027551, 0.0027694, 0.0]}


def fisheye():
    return CameraModel.from_info(FISHEYE)


# ── lens models ──────────────────────────────────────────────────────

def test_equidistant_puts_a_ray_at_f_theta_d():
    m = fisheye()
    for deg in (0.0, 10.0, 45.0, 76.0):
        th = math.radians(deg)
        thd = th * (1 + 0.031329 * th ** 2 - 0.027551 * th ** 4 + 0.0027694 * th ** 6)
        u, v = m.pixel(math.tan(th), 0.0)
        assert u == pytest.approx(639.83333 + 484.66667 * thd, abs=1e-6) and v == pytest.approx(399.83333)


def test_models_agree_with_opencv():
    cv2 = pytest.importorskip("cv2")
    rng = np.random.default_rng(1)
    xy = rng.uniform(-1.2, 1.2, (50, 2))
    m = fisheye()
    K = np.array(FISHEYE["k"], dtype=np.float64).reshape(3, 3)
    ref = cv2.fisheye.distortPoints(xy.reshape(-1, 1, 2), K, np.array(FISHEYE["d"])).reshape(-1, 2)
    assert np.allclose(np.stack(m.pixel(xy[:, 0], xy[:, 1]), -1), ref, atol=1e-6)
    pb = CameraModel.from_info({"width": 640, "height": 480, "k": [600, 0, 320, 0, 610, 240, 0, 0, 1],
                                "distortion_model": "plumb_bob", "d": [0.1, -0.05, 0.001, 0.002, 0.01]})
    pts = np.concatenate([xy * 0.5, np.ones((50, 1))], 1)
    ref, _ = cv2.projectPoints(pts, np.zeros(3), np.zeros(3),
                               np.array([[600, 0, 320], [0, 610, 240], [0, 0, 1]], dtype=np.float64), np.array(pb.d))
    assert np.allclose(np.stack(pb.pixel(xy[:, 0] * 0.5, xy[:, 1] * 0.5), -1), ref.reshape(-1, 2), atol=1e-6)


def test_which_cameras_are_converted():
    pinhole = CameraModel(640, 480, 500, 500, 320, 240, "plumb_bob", (0.0,) * 5)
    distorted = CameraModel(640, 480, 500, 500, 320, 240, "plumb_bob", (0.1, 0, 0, 0, 0))
    assert not wants_conversion(pinhole, "auto")
    assert wants_conversion(distorted, "auto") and wants_conversion(fisheye(), "auto")
    assert not wants_conversion(fisheye(), "none")
    assert "distortion_model" not in pinhole.intrinsics()
    assert fisheye().intrinsics()["distortion_model"] == "equidistant"


# ── conversion ───────────────────────────────────────────────────────

def test_fisheye_conversion_is_a_filled_pinhole_view():
    c = PinholeConversion(fisheye(), max_hfov_deg=140)
    assert c.valid.all()                      # no black edges to project
    assert c.hfov_deg == pytest.approx(140, abs=0.5)
    assert 85 < c.vfov_deg < 95               # the lens's top and bottom edges are the limit
    assert c.width <= 1600 and c.width % 2 == 0 and c.height % 2 == 0
    # Every output pixel samples the source where the lens put that pixel's ray.
    for u, v in ((0, 0), (c.width - 1, c.height // 2), (c.width // 3, c.height - 1)):
        x, y = (u - c.cx) / c.fx, (v - c.cy) / c.fy
        su, sv = fisheye().pixel(x, y)
        assert (c.map_x[v, u], c.map_y[v, u]) == (pytest.approx(su, abs=1e-3), pytest.approx(sv, abs=1e-3))
    narrow = PinholeConversion(fisheye(), max_hfov_deg=90)
    assert narrow.hfov_deg == pytest.approx(90, abs=0.5)


def test_conversion_resamples_without_opencv(monkeypatch):
    monkeypatch.setitem(sys.modules, "cv2", None)
    c = PinholeConversion(fisheye(), max_hfov_deg=120)
    assert c.backend == "numpy"
    src = np.zeros((800, 1280, 3), np.uint8)
    src[:, 640:] = 200                        # right half bright
    out = c(src)
    assert out.shape == (c.height, c.width, 3)
    assert out[:, -5:].min() == 200 and out[:, :5].max() == 0
    with pytest.raises(ValueError, match="the camera 1280x800"):
        c(np.zeros((10, 10, 3), np.uint8))


def test_ordinary_distortion_keeps_size_and_k():
    pb = CameraModel(640, 480, 600, 600, 320, 240, "plumb_bob", (0.05, 0, 0, 0, 0))
    c = PinholeConversion(pb)
    assert (c.width, c.height, c.fx, c.cx) == (640, 480, 600, 320)


# ── mounts ───────────────────────────────────────────────────────────

BASE_FROM_OPTICAL = [[0.00755, 0.16570, 0.98615, 0.13149], [0.99997, -0.00376, -0.00702, 0.30861],
                     [0.00254, 0.98617, -0.16572, 0.43546], [0, 0, 0, 1]]
MOUNT_YAML = """# rammp-calibration mounts.yaml
mounts:
  ros__parameters:
    transforms: [fisheye_front_left]
    fisheye_front_left:
      parent: base_link
      child: fisheye_front_left
      xyz: [0.131492, 0.308613, 0.435462]
      quat_xyzw: [-0.996529676, 0.003655545, 0.083142899, 0.001581329]
"""
OPTICAL_EDGE = {"transforms": [{"header": {"stamp_ns": 0, "frame_id": "fisheye_front_left"},
                                "child_frame_id": "fisheye_front_left_optical_frame",
                                "transform": {"translation": {"x": 0.0, "y": 0.0, "z": 0.0},
                                              "rotation": {"x": -0.5, "y": 0.5, "z": -0.5, "w": 0.5}}}]}


def pose_with(mounts):
    tf = TfBuffer()
    tf.add(OPTICAL_EDGE, static=True)        # what the bag's /tf_static has
    tf.add(mounts, static=True)
    return camera_extrinsic(tf, "base_link", "fisheye_front_left_optical_frame")


def test_mounts_yaml_and_calibration_json_give_the_same_pose(tmp_path):
    pytest.importorskip("yaml")
    (tmp_path / "cameras.yaml").write_text(MOUNT_YAML)
    (tmp_path / "calibration.json").write_text(json.dumps(
        {"cameras": {"fisheye_front_left": {"base_from_optical": BASE_FROM_OPTICAL}}}))
    a = pose_with(load_camera_mounts(tmp_path / "cameras.yaml"))
    b = pose_with(load_camera_mounts(tmp_path / "calibration.json"))
    for key in ("x", "y", "z", "roll", "pitch", "yaw"):
        assert a[key] == pytest.approx(b[key], abs=0.05), key
    assert (a["x"], a["y"], a["z"]) == (pytest.approx(13.1492), pytest.approx(-30.8613), pytest.approx(43.5462))
    assert a["pitch"] == pytest.approx(-9.54, abs=0.05) and abs(a["roll"]) > 179


def test_mounts_rpy_and_refusals(tmp_path):
    pytest.importorskip("yaml")
    (tmp_path / "rpy.yaml").write_text("transforms: [cam]\ncam: {parent: base_link, xyz: [1, 0, 0], rpy: [0, 0, 1.5707963]}\n")
    t = load_camera_mounts(tmp_path / "rpy.yaml")["transforms"][0]
    assert t["child_frame_id"] == "cam" and t["transform"]["rotation"]["z"] == pytest.approx(math.sqrt(0.5))
    (tmp_path / "none.yaml").write_text("a: 1\n")
    with pytest.raises(ValueError, match="no 'transforms'"):
        load_camera_mounts(tmp_path / "none.yaml")
    (tmp_path / "empty.json").write_text("{}")
    with pytest.raises(ValueError, match="base_from_optical"):
        load_camera_mounts(tmp_path / "empty.json")


# ── finding cameras ──────────────────────────────────────────────────

def test_find_cameras():
    def t(name, typ, n=5):
        return name, TopicInfo(name, typ, n, 0, 0)
    topics = dict([
        t("/fisheye_front_left/image_raw/compressed", "sensor_msgs/msg/CompressedImage"),
        t("/fisheye_front_left/camera_info", "sensor_msgs/msg/CameraInfo"),
        t("/rear/color/image_raw", "sensor_msgs/msg/Image"),
        t("/rear/color/image_raw/compressed", "sensor_msgs/msg/CompressedImage"),
        t("/rear/color/camera_info", "sensor_msgs/msg/CameraInfo"),
        t("/rear/depth/image_rect_raw", "sensor_msgs/msg/Image"),
        t("/rear/depth/camera_info", "sensor_msgs/msg/CameraInfo"),
        t("/lonely/image_raw", "sensor_msgs/msg/Image"),          # no camera_info
        t("/silent/image_raw", "sensor_msgs/msg/Image", 0),
        t("/silent/camera_info", "sensor_msgs/msg/CameraInfo"),
    ])
    cams = find_cameras(topics, exclude=())
    assert [(c.name, c.image_topic, c.compressed) for c in cams] == [
        ("fisheye_front_left", "/fisheye_front_left/image_raw/compressed", True),
        ("rear_color", "/rear/color/image_raw", False)]
    assert cams[0].stream_id == "camera/fisheye_front_left/color"


# ── the player ───────────────────────────────────────────────────────

T0 = 1_796_329_812_800_000_000
SMALL = {"width": 64, "height": 40, "k": [24.0, 0, 31.5, 0, 24.0, 19.5, 0, 0, 1], "distortion_model": "equidistant",
         "d": [0.03, -0.02, 0.0, 0.0]}


def hdr(ts, frame):
    return {"stamp": {"sec": ts // 10 ** 9, "nanosec": ts % 10 ** 9}, "stamp_ns": ts, "frame_id": frame}


def info_msg(ts, frame, spec):
    return {"header": hdr(ts, frame), "height": spec["height"], "width": spec["width"],
            "distortion_model": spec["distortion_model"], "d": list(spec["d"]), "k": list(spec["k"]),
            "r": [1.0, 0, 0, 0, 1.0, 0, 0, 0, 1.0], "p": [0.0] * 12, "binning_x": 0, "binning_y": 0,
            "roi": {"x_offset": 0, "y_offset": 0, "height": 0, "width": 0, "do_rectify": False}}


def jpeg(w, h):
    Image = pytest.importorskip("PIL.Image")
    import io
    buf = io.BytesIO()
    Image.new("RGB", (w, h), (200, 100, 50)).save(buf, format="JPEG")
    return buf.getvalue()


@pytest.fixture
def fisheye_bag(tmp_path):
    topics = {"/fe/image_raw/compressed": "sensor_msgs/msg/CompressedImage",
              "/fe/camera_info": "sensor_msgs/msg/CameraInfo",
              "/plain/image_raw": "sensor_msgs/msg/Image", "/plain/camera_info": "sensor_msgs/msg/CameraInfo",
              "/tf_static": "tf2_msgs/msg/TFMessage"}
    plain = {"width": 4, "height": 3, "k": [4.0, 0, 1.5, 0, 4.0, 1.0, 0, 0, 1], "distortion_model": "plumb_bob",
             "d": [0.0] * 5}
    data = jpeg(64, 40)
    msgs = [("/tf_static", T0, encode("tf2_msgs/msg/TFMessage", {"transforms": [
        {"header": hdr(T0, "fe"), "child_frame_id": "fe_optical_frame",
         "transform": {"translation": {"x": 0.0, "y": 0.0, "z": 0.0},
                       "rotation": {"x": -0.5, "y": 0.5, "z": -0.5, "w": 0.5}}},
        {"header": hdr(T0, "base_link"), "child_frame_id": "plain_optical_frame",
         "transform": {"translation": {"x": 0.5, "y": 0.0, "z": 1.0},
                       "rotation": {"x": -0.5, "y": 0.5, "z": -0.5, "w": 0.5}}}]}))]
    for i in range(10):          # 30 fps for a third of a second
        ts = T0 + 1_000_000 + i * 33_333_333
        msgs.append(("/fe/camera_info", ts, encode("sensor_msgs/msg/CameraInfo", info_msg(ts, "fe_optical_frame", SMALL))))
        msgs.append(("/fe/image_raw/compressed", ts, encode("sensor_msgs/msg/CompressedImage",
                                                             {"header": hdr(ts, "fe_optical_frame"), "format": "jpeg",
                                                              "data": data})))
        msgs.append(("/plain/camera_info", ts, encode("sensor_msgs/msg/CameraInfo",
                                                      info_msg(ts, "plain_optical_frame", plain))))
        msgs.append(("/plain/image_raw", ts, encode("sensor_msgs/msg/Image", {
            "header": hdr(ts, "plain_optical_frame"), "height": 3, "width": 4, "encoding": "rgb8",
            "is_bigendian": 0, "step": 12, "data": bytes(range(36))})))
    d = tmp_path / "fe_bag"
    d.mkdir()
    write_mcap(d / "fe_bag_0.mcap", topics, msgs)
    mounts = tmp_path / "calibration.json"
    mounts.write_text(json.dumps({"cameras": {"fe": {"base_from_optical": BASE_FROM_OPTICAL}}}))
    return d, mounts


def play(bag, mounts=None, **opts):
    s = BagSession(bag, camera_mounts=mounts, log=lambda *_: None)
    sinks = RecordingSinks()
    player = Player(s, sinks, PlayOptions(rate=0.0, **opts), log=lambda *_: None)
    stats = player.run()
    return sinks, stats, player


def test_the_player_sends_the_other_cameras(fisheye_bag):
    bag, mounts = fisheye_bag
    sinks, stats, player = play(bag, mounts, camera_fps=0)
    by = {}
    for f in sinks.frames:
        by.setdefault(f["stream_id"], []).append(f)
    fe, pl = by["camera/fe/color"], by["camera/plain/color"]
    assert len(fe) == 10 and len(pl) == 10
    assert {f["channel"] for f in fe} == {10} and {f["channel"] for f in pl} == {11}   # in name order
    conv = player.conversions["fe"]
    first = fe[0]
    assert (first["width"], first["height"]) == (conv.width, conv.height)
    assert first["metadata"]["intrinsics"] == conv.intrinsics() and "distortion_model" not in first["metadata"]["intrinsics"]
    assert first["metadata"]["transform_space"] == "relative"
    assert first["metadata"]["transform"]["x"] == pytest.approx(13.149, abs=0.01)   # from the mounts
    assert first["bytes"] == conv.width * conv.height * 3 and first["group"] == "camera/fe"
    assert pl[0]["fmt"] == "rgb8" and pl[0]["metadata"]["intrinsics"] == {"fx": 4.0, "fy": 4.0, "cx": 1.5, "cy": 1.0}
    assert pl[0]["metadata"]["transform"]["z"] == pytest.approx(100.0)
    assert player.conversions["plain"] is None
    assert stats.sent["fe"] == 10


def test_unconverted_fisheyes_carry_their_model_and_no_pose_warns(fisheye_bag):
    bag, _ = fisheye_bag
    sinks, stats, _ = play(bag, None, convert="none", cameras="fe", camera_fps=0)
    fe = [f for f in sinks.frames if f["stream_id"] == "camera/fe/color"]
    assert {f["stream_id"] for f in sinks.frames} == {"camera/fe/color"}
    intr = fe[0]["metadata"]["intrinsics"]
    assert intr["distortion_model"] == "equidistant" and intr["d"] == SMALL["d"] and (fe[0]["width"], fe[0]["height"]) == (64, 40)
    assert "transform" not in fe[0]["metadata"]
    assert any("no pose for fe_optical_frame" in w for w in stats.warnings)
    assert any("sent unconverted" in w for w in stats.warnings)


def test_looping_keeps_sending_the_paced_cameras(fisheye_bag):
    # The pacing remembers each camera's last frame on the bag's clock; a new pass starts that clock
    # over, so a pass that kept it would send nothing after the first.
    bag, mounts = fisheye_bag
    s = BagSession(bag, camera_mounts=mounts, log=lambda *_: None)
    sinks = RecordingSinks()
    player = Player(s, sinks, PlayOptions(rate=0.0, cameras="plain", camera_fps=15), log=lambda *_: None)
    topics = player.topics()
    for _ in range(3):
        player._pass(topics, s.start_ns, s.end_ns + 1)
    assert len(sinks.frames) == 15


def test_camera_selection_and_rate(fisheye_bag):
    bag, mounts = fisheye_bag
    with pytest.raises(ValueError, match="holds none of the played topics"):
        play(bag, mounts, cameras="none")       # this bag has nothing else to play
    sinks, _, _ = play(bag, mounts, cameras="plain", camera_fps=15)
    assert len(sinks.frames) == 5          # every other 30 fps frame
    with pytest.raises(ValueError, match="nope not in this bag"):
        play(bag, mounts, cameras="nope")


# ── predicted depth views ────────────────────────────────────────────

def test_find_depth_views():
    def t(name, typ, n=5):
        return name, TopicInfo(name, typ, n, 0, 0)
    topics = dict([
        t("/fisheye_depth/fisheye_front_left/depth/image", "sensor_msgs/msg/Image"),
        t("/fisheye_depth/fisheye_front_left/depth/camera_info", "sensor_msgs/msg/CameraInfo"),
        t("/fisheye_depth/fisheye_front_left/depth/compressed", "sensor_msgs/msg/CompressedImage"),
        t("/fisheye_depth/fisheye_front_left/view/compressed", "sensor_msgs/msg/CompressedImage"),
        t("/fisheye_depth/fisheye_rear_left/depth/image", "sensor_msgs/msg/Image"),
        t("/fisheye_depth/fisheye_rear_left/depth/camera_info", "sensor_msgs/msg/CameraInfo"),   # no colour
        t("/other/depth/image", "sensor_msgs/msg/Image"),                                         # no camera_info
        t("/scene_camera/depth/image_rect_raw", "sensor_msgs/msg/Image"),
        t("/scene_camera/depth/camera_info", "sensor_msgs/msg/CameraInfo"),
    ])
    views = find_depth_views(topics)
    assert [(v.name, v.color_topic, v.color_compressed) for v in views] == [
        ("fisheye_front_left_depth", "/fisheye_depth/fisheye_front_left/view/compressed", True),
        ("fisheye_rear_left_depth", None, False)]
    assert views[0].group == "camera/fisheye_front_left_depth"
    assert views[0].depth_stream_id == "camera/fisheye_front_left_depth/depth"
    # A depth view is not one of the other cameras, and neither is its rendered colour.
    assert find_cameras(topics, exclude=()) == []


def test_depth_views_with_the_same_last_name_take_their_whole_stem():
    def t(name, typ, n=5):
        return name, TopicInfo(name, typ, n, 0, 0)
    topics = dict([
        t("/left/camera/depth/image", "sensor_msgs/msg/Image"),
        t("/left/camera/depth/camera_info", "sensor_msgs/msg/CameraInfo"),
        t("/right/camera/depth/image", "sensor_msgs/msg/Image"),
        t("/right/camera/depth/camera_info", "sensor_msgs/msg/CameraInfo"),
        t("/fisheye_depth/fisheye_front_left/depth/image", "sensor_msgs/msg/Image"),
        t("/fisheye_depth/fisheye_front_left/depth/camera_info", "sensor_msgs/msg/CameraInfo"),
    ])
    assert [v.name for v in find_depth_views(topics)] == [
        "fisheye_front_left_depth", "left_camera_depth", "right_camera_depth"]
    # A whole stem can still match another's: the later topic gets a number.
    topics.update(dict([t("/left_camera/depth/image", "sensor_msgs/msg/Image"),
                        t("/left_camera/depth/camera_info", "sensor_msgs/msg/CameraInfo")]))
    views = {v.depth_topic: v.name for v in find_depth_views(topics)}
    assert views["/left/camera/depth/image"] == "left_camera_depth"
    assert views["/left_camera/depth/image"] == "left_camera_depth_2"
    assert len(set(views.values())) == len(views)
    # Nor a name one of the other cameras has: a camera /fe_depth/image_raw is "fe_depth".
    topics = dict([t("/fe_depth/image_raw", "sensor_msgs/msg/Image"),
                   t("/fe_depth/camera_info", "sensor_msgs/msg/CameraInfo"),
                   t("/fisheye_depth/fe/depth/image", "sensor_msgs/msg/Image"),
                   t("/fisheye_depth/fe/depth/camera_info", "sensor_msgs/msg/CameraInfo")])
    cameras = find_cameras(topics)
    assert [c.name for c in cameras] == ["fe_depth"]
    assert [v.name for v in find_depth_views(topics, reserved={c.name for c in cameras})] == ["fe_depth_2"]


def test_big_endian_depth_is_sent_little_endian():
    from ramms_tools.bagplay.player import packed_depth
    pixels = np.array([[1500, 2], [3, 65000]], ">u2")
    image = {"data": pixels.tobytes(), "width": 2, "height": 2, "step": 4, "is_bigendian": 1}
    assert np.frombuffer(packed_depth(image), "<u2").tolist() == [1500, 2, 3, 65000]
    little = {"data": pixels.astype("<u2").tobytes(), "width": 2, "height": 2, "step": 4, "is_bigendian": 0}
    assert packed_depth(little) == little["data"]


VIEW = {"width": 8, "height": 6, "k": [4.0, 0, 3.5, 0, 4.0, 2.5, 0, 0, 1], "distortion_model": "plumb_bob",
        "d": [0.0] * 5}


@pytest.fixture
def depth_view_bag(tmp_path):
    return make_depth_view_bag(tmp_path)


def make_depth_view_bag(tmp_path, damaged_first_scene=False):
    stem = "/fisheye_depth/fe"
    topics = {f"{stem}/depth/image": "sensor_msgs/msg/Image", f"{stem}/depth/camera_info": "sensor_msgs/msg/CameraInfo",
              f"{stem}/view/compressed": "sensor_msgs/msg/CompressedImage",
              "/scene_camera/color/image_raw/compressed": "sensor_msgs/msg/CompressedImage",
              "/scene_camera/color/camera_info": "sensor_msgs/msg/CameraInfo",
              "/scene_camera/depth/image_rect_raw": "sensor_msgs/msg/Image",
              "/scene_camera/depth/camera_info": "sensor_msgs/msg/CameraInfo",
              "/tf_static": "tf2_msgs/msg/TFMessage"}
    msgs = [("/tf_static", T0, encode("tf2_msgs/msg/TFMessage", {"transforms": [
        {"header": hdr(T0, "base_link"), "child_frame_id": "fe_depth_view",
         "transform": {"translation": {"x": 0.7, "y": 0.3, "z": 0.5},
                       "rotation": {"x": -0.5, "y": 0.5, "z": -0.5, "w": 0.5}}},
        {"header": hdr(T0, "base_link"), "child_frame_id": "scene_optical",
         "transform": {"translation": {"x": 0.5, "y": 0.0, "z": 1.0},
                       "rotation": {"x": -0.5, "y": 0.5, "z": -0.5, "w": 0.5}}}]}))]
    depth = np.full((6, 8), 1500, "<u2").tobytes()
    for i in range(3):           # ~3 Hz, colour and depth with the same stamp; the colour's header says base_link
        ts = T0 + 1_000_000 + i * 333_333_333
        msgs.append((f"{stem}/view/compressed", ts, encode("sensor_msgs/msg/CompressedImage",
                                                           {"header": hdr(ts, "base_link"), "format": "jpeg",
                                                            "data": jpeg(8, 6)})))
        msgs.append((f"{stem}/depth/image", ts + 1000, encode("sensor_msgs/msg/Image", {
            "header": hdr(ts, "fe_depth_view"), "height": 6, "width": 8, "encoding": "16UC1", "is_bigendian": 0,
            "step": 16, "data": depth})))
        msgs.append((f"{stem}/depth/camera_info", ts + 2000, encode("sensor_msgs/msg/CameraInfo",
                                                                    info_msg(ts, "fe_depth_view", VIEW))))
        msgs.append(("/scene_camera/color/camera_info", ts, encode("sensor_msgs/msg/CameraInfo",
                                                                   info_msg(ts, "scene_optical", VIEW))))
        scene_jpeg = b"\xff\xd8\xff\xe0 damaged" if damaged_first_scene and i == 0 else jpeg(8, 6)
        msgs.append(("/scene_camera/color/image_raw/compressed", ts + 3000, encode(
            "sensor_msgs/msg/CompressedImage", {"header": hdr(ts, "scene_optical"), "format": "jpeg",
                                                "data": scene_jpeg})))
        # The scene depth, stamped as its colour and recorded just after it: it waits for that colour.
        msgs.append(("/scene_camera/depth/camera_info", ts, encode("sensor_msgs/msg/CameraInfo",
                                                                   info_msg(ts, "scene_optical", VIEW))))
        msgs.append(("/scene_camera/depth/image_rect_raw", ts + 4000, encode("sensor_msgs/msg/Image", {
            "header": hdr(ts, "scene_optical"), "height": 6, "width": 8, "encoding": "16UC1", "is_bigendian": 0,
            "step": 16, "data": depth})))
    d = tmp_path / "fd_bag"
    d.mkdir()
    write_mcap(d / "fd_bag_0.mcap", topics, msgs)
    return d


def test_a_depth_view_is_sent_as_a_camera_of_its_own(depth_view_bag):
    sinks, stats, _ = play(depth_view_bag, objects=False, joints=False)
    by = {}
    for f in sinks.frames:
        by.setdefault(f["stream_id"], []).append(f)
    color, depth = by["camera/fe_depth/color"], by["camera/fe_depth/depth"]
    assert len(color) == 3 and len(depth) == 3
    assert {f["group"] for f in color + depth} == {"camera/fe_depth"}
    assert {f["channel"] for f in color} == {10} and {f["channel"] for f in depth} == {11}
    assert depth[0]["kind"] == "depth" and depth[0]["fmt"] == "16uc1" and depth[0]["bytes"] == 8 * 6 * 2
    for f in (color[0], depth[0]):
        # Both take the view's own intrinsics and the pose of its frame, not the colour header's base_link.
        assert f["metadata"]["intrinsics"] == {"fx": 4.0, "fy": 4.0, "cx": 3.5, "cy": 2.5}
        assert f["metadata"]["transform"]["x"] == pytest.approx(70.0) and f["metadata"]["transform"]["z"] == pytest.approx(50.0)
    # Each depth frame follows its colour.
    order = [f["stream_id"] for f in sinks.frames if f["group"] == "camera/fe_depth"]
    assert order == ["camera/fe_depth/color", "camera/fe_depth/depth"] * 3
    assert stats.sent["fe_depth/depth"] == 3


def test_a_compressed_scene_camera_is_the_scene_camera(depth_view_bag):
    sinks, _, _ = play(depth_view_bag, objects=False, joints=False, depth_views="none")
    scene = [f for f in sinks.frames if f["stream_id"] == "camera/scene/color"]
    # bgr8 through OpenCV, rgb8 through the Pillow fallback.
    assert len(scene) == 3 and scene[0]["fmt"] in ("bgr8", "rgb8") and (scene[0]["width"], scene[0]["height"]) == (8, 6)
    assert scene[0]["metadata"]["intrinsics"]["fx"] == 4.0
    assert not [f for f in sinks.frames if f["stream_id"].startswith("camera/scene_camera")]
    # The scene depth goes too: on channel 1, in the scene group, each after its colour. With the compressed
    # colour not taken for the scene camera, the depth waited for a colour that never came.
    depth = [f for f in sinks.frames if f["stream_id"] == "camera/scene/depth"]
    assert len(depth) == 3 and {f["channel"] for f in depth} == {1} and {f["group"] for f in depth} == {"camera/scene"}
    order = [f["stream_id"] for f in sinks.frames if f["group"] == "camera/scene"]
    assert order == ["camera/scene/color", "camera/scene/depth"] * 3


def test_depth_view_selection(depth_view_bag):
    with pytest.raises(ValueError, match="nope not in this bag"):
        play(depth_view_bag, depth_views="nope")


def test_a_depth_views_first_colour_is_never_dropped_as_late(depth_view_bag):
    s = BagSession(depth_view_bag, log=lambda *_: None)
    player = Player(s, RecordingSinks(), PlayOptions(rate=0.0), log=lambda *_: None)
    view = s.depth_views[0]
    assert player._first_colour(view.color_topic)
    assert not player._first_colour(view.depth_topic)
    player._colour_sent.add(view.group)
    assert not player._first_colour(view.color_topic)


def test_a_damaged_jpeg_is_reported_not_raised():
    from ramms_tools.bagplay.cameras import can_decode_compressed, decode_image
    if not can_decode_compressed():
        pytest.skip("needs OpenCV or Pillow")
    image, why = decode_image({"format": "jpeg", "data": b"\xff\xd8\xff\xe0 not really a jpeg"}, True)
    assert image is None and "could not decode" in why


def test_a_damaged_first_scene_frame_is_skipped_not_fatal(tmp_path):
    bag = make_depth_view_bag(tmp_path, damaged_first_scene=True)
    s = BagSession(bag, log=lambda *_: None)
    assert s.scene_size is None  # the first frame gives no size
    sinks = RecordingSinks()
    player = Player(s, sinks, PlayOptions(rate=0.0, depth_views="none", objects=False, joints=False),
                    log=lambda *_: None)
    player.run()
    # The two good frames go, each with its depth after it; the damaged one's depth waits, then goes after
    # the next good colour or not at all, never before any colour.
    order = [f["stream_id"] for f in sinks.frames if f["group"] == "camera/scene"]
    assert order[0] == "camera/scene/color" and order.count("camera/scene/color") == 2
    assert s.scene_size == (8, 6)
    assert any("damaged" in w for w in player.stats.warnings)
