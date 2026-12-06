"""Cameras beyond the scene and wrist ones: their lens models, conversion to a pinhole, and mounts.

RammsUI projects a camera's image through a pinhole model (``fx, fy, cx, cy``): a ray at angle
``theta`` off the optical axis lands ``f * tan(theta)`` from the principal point. A fisheye does not
work that way -- ROS's ``equidistant`` model (OpenCV's fisheye) puts it at
``f * theta_d``, ``theta_d = theta (1 + k1 theta^2 + k2 theta^4 + k3 theta^6 + k4 theta^8)`` -- and
the two part quickly: 45 degrees off axis is 1.0 f against 0.79 f, 76 degrees (the edge of a
150-degree lens) 4.0 f against 1.3 f, and 90 degrees cannot be shown by a pinhole at all. Sent
with its K alone, a fisheye's image lands in the wrong directions everywhere but the middle.

:class:`PinholeConversion` resamples such an image into a true pinhole image: same optical frame
(so the same pose), new K. Each output pixel's ray is pushed through the source camera's own model
to find where the lens put it. For a fisheye the output is the widest pinhole view that the source
fills completely (no black edges to project), up to ``max_hfov_deg`` across -- a pinhole stretches
towards 90 degrees, so a 150-degree lens gives up its outer edges. For a lens with ordinary
distortion (``plumb_bob``, ``rational_polynomial``) the output keeps the source's size and K, as
``cv2.undistort`` does.

The resampling uses OpenCV's ``remap`` (bilinear) when OpenCV is installed, and NumPy's nearest
neighbour otherwise -- fast enough to keep up, a little blockier.

:func:`load_camera_mounts` reads camera poses that are not in the bag's TF: a rammp-calibration
``mounts.yaml`` (``transforms`` with ``parent``, ``child``, ``xyz`` and ``quat_xyzw`` or ``rpy``,
needs PyYAML) or a fisheye calibration's ``calibration.json`` (``cameras.<name>.base_from_optical``).
"""

from __future__ import annotations

import json
import math
import os
from dataclasses import dataclass

import numpy as np

RADIAL_TANGENTIAL = ("plumb_bob", "rational_polynomial")
FISHEYE_MODELS = ("equidistant", "fisheye", "kannala_brandt")
CONVERT_MODES = ("auto", "none")


@dataclass(frozen=True)
class CameraModel:
    """A camera as its CameraInfo describes it (the raw image: K, D and the distortion model)."""
    width: int
    height: int
    fx: float
    fy: float
    cx: float
    cy: float
    model: str = ""
    d: tuple = ()

    @classmethod
    def from_info(cls, info):
        k = info["k"]
        return cls(int(info["width"]), int(info["height"]), float(k[0]), float(k[4]), float(k[2]), float(k[5]),
                   str(info.get("distortion_model", "") or "").lower(), tuple(float(v) for v in info.get("d", ())))

    @property
    def is_fisheye(self):
        return self.model in FISHEYE_MODELS

    @property
    def is_distorted(self):
        """Whether a pinhole with this K misplaces the image: a fisheye always, else any nonzero D."""
        return self.is_fisheye or any(abs(v) > 1e-9 for v in self.d)

    def intrinsics(self):
        """RMSS metadata intrinsics, with the lens model and D when the image is not a pinhole one."""
        out = {"fx": self.fx, "fy": self.fy, "cx": self.cx, "cy": self.cy}
        if self.is_distorted:
            out["distortion_model"] = self.model
            out["d"] = list(self.d)
        return out

    def pixel(self, x, y):
        """Where a ray (x, y, 1) -- normalized pinhole coordinates, z forward -- lands in this camera's image."""
        x = np.asarray(x, dtype=np.float64)
        y = np.asarray(y, dtype=np.float64)
        d = list(self.d) + [0.0] * 8
        if self.is_fisheye:
            r = np.hypot(x, y)
            th = np.arctan(r)
            t2 = th * th
            thd = th * (1 + d[0] * t2 + d[1] * t2 ** 2 + d[2] * t2 ** 3 + d[3] * t2 ** 4)
            s = np.where(r > 1e-12, thd / np.maximum(r, 1e-12), 1.0)
            xd, yd = x * s, y * s
        elif self.model in RADIAL_TANGENTIAL:
            k1, k2, p1, p2, k3 = d[0], d[1], d[2], d[3], d[4]
            k4, k5, k6 = (d[5], d[6], d[7]) if self.model == "rational_polynomial" else (0.0, 0.0, 0.0)
            r2 = x * x + y * y
            radial = (1 + k1 * r2 + k2 * r2 ** 2 + k3 * r2 ** 3) / (1 + k4 * r2 + k5 * r2 ** 2 + k6 * r2 ** 3)
            xd = x * radial + 2 * p1 * x * y + p2 * (r2 + 2 * x * x)
            yd = y * radial + p1 * (r2 + 2 * y * y) + 2 * p2 * x * y
        else:
            xd, yd = x, y
        return self.fx * xd + self.cx, self.fy * yd + self.cy

    def inside(self, u, v, margin=0.5):
        return (u >= -margin) & (u <= self.width - 1 + margin) & (v >= -margin) & (v <= self.height - 1 + margin)


def wants_conversion(model: CameraModel, mode: str) -> bool:
    """Whether ``--convert mode`` resamples this camera: ``auto`` when a pinhole with its K would
    misplace the image (a fisheye, or any nonzero distortion), ``none`` never."""
    return mode == "auto" and model.is_distorted


class PinholeConversion:
    """Resamples one camera's images into a pinhole image (see the module docstring).

    Attributes: ``width``, ``height``, ``fx``, ``fy``, ``cx``, ``cy`` (the output's K), ``hfov_deg`` and
    ``vfov_deg``, and ``backend`` ("opencv" or "numpy").
    """

    def __init__(self, src: CameraModel, max_hfov_deg: float = 140.0, max_width: int = 1600):
        self.src = src
        if src.is_fisheye:
            tx, ty = self._widest_view(src, math.tan(math.radians(min(max_hfov_deg, 178.0) / 2)))
            f = min(src.fx, max_width / (2 * tx))
            self.width = max(2, int(round(2 * f * tx / 2)) * 2)
            self.height = max(2, int(round(2 * f * ty / 2)) * 2)
            self.fx = self.fy = f
            self.cx, self.cy = (self.width - 1) / 2.0, (self.height - 1) / 2.0
        else:
            self.width, self.height = src.width, src.height
            self.fx, self.fy, self.cx, self.cy = src.fx, src.fy, src.cx, src.cy
        self.hfov_deg = math.degrees(math.atan((self.width - 1 - self.cx) / self.fx) + math.atan(self.cx / self.fx))
        self.vfov_deg = math.degrees(math.atan((self.height - 1 - self.cy) / self.fy) + math.atan(self.cy / self.fy))
        u, v = np.meshgrid(np.arange(self.width, dtype=np.float64), np.arange(self.height, dtype=np.float64))
        mu, mv = src.pixel((u - self.cx) / self.fx, (v - self.cy) / self.fy)
        self.valid = src.inside(mu, mv)
        self.map_x, self.map_y = mu.astype(np.float32), mv.astype(np.float32)
        try:
            import cv2
            self._cv2 = cv2
            self.backend = "opencv"
        except ImportError:
            self._cv2 = None
            self.backend = "numpy"
            xi = np.clip(np.rint(mu), 0, src.width - 1).astype(np.intp)
            yi = np.clip(np.rint(mv), 0, src.height - 1).astype(np.intp)
            self._index = (yi * src.width + xi).ravel()
            self._invalid = ~self.valid.ravel()

    @staticmethod
    def _widest_view(src, tx_cap):
        """Half-extents (tan of the half angles) of the widest centred pinhole view the lens fills."""
        def border_ok(tx, ty, n=181):
            s = np.linspace(-1.0, 1.0, n)
            xs = np.concatenate([s * tx, s * tx, np.full(n, tx), np.full(n, -tx)])
            ys = np.concatenate([np.full(n, ty), np.full(n, -ty), s * ty, s * ty])
            return bool(np.all(src.inside(*src.pixel(xs, ys), margin=0.0)))

        def largest(ok, hi):
            lo = 0.0
            if ok(hi):
                return hi
            for _ in range(40):
                mid = (lo + hi) / 2
                lo, hi = (mid, hi) if ok(mid) else (lo, mid)
            return lo

        ty = largest(lambda t: border_ok(1e-6, t), 50.0)
        tx = largest(lambda t: border_ok(t, 1e-6), tx_cap)
        # The corners can fail where the edges do not: shrink the wider side first until the whole border fits.
        for _ in range(200):
            if border_ok(tx, ty):
                break
            if tx > ty:
                tx *= 0.99
            else:
                ty *= 0.99
        return tx, ty

    def __call__(self, image: np.ndarray) -> np.ndarray:
        """The image (H x W or H x W x C, the source's size) as the pinhole camera would have seen it."""
        if image.shape[0] != self.src.height or image.shape[1] != self.src.width:
            raise ValueError(f"the image is {image.shape[1]}x{image.shape[0]}, the camera {self.src.width}x"
                             f"{self.src.height}")
        if self._cv2 is not None:
            return self._cv2.remap(image, self.map_x, self.map_y, self._cv2.INTER_LINEAR,
                                   borderMode=self._cv2.BORDER_CONSTANT)
        flat = image.reshape(self.src.height * self.src.width, -1)
        out = flat[self._index]
        out[self._invalid] = 0
        return out.reshape((self.height, self.width) + image.shape[2:])

    def intrinsics(self):
        return {"fx": self.fx, "fy": self.fy, "cx": self.cx, "cy": self.cy}

    def describe(self):
        return (f"{self.src.model or 'pinhole'} {self.src.width}x{self.src.height} -> pinhole {self.width}x{self.height}, "
                f"f {self.fx:.1f}, {self.hfov_deg:.0f}x{self.vfov_deg:.0f} deg ({self.backend})")


# ── mounts ───────────────────────────────────────────────────────────

def _quat_from_matrix(m):
    """(x, y, z, w) of a 3x3 rotation matrix (Shepperd's method)."""
    m = np.asarray(m, dtype=np.float64)
    tr = m[0, 0] + m[1, 1] + m[2, 2]
    if tr > 0:
        s = math.sqrt(tr + 1.0) * 2
        return ((m[2, 1] - m[1, 2]) / s, (m[0, 2] - m[2, 0]) / s, (m[1, 0] - m[0, 1]) / s, 0.25 * s)
    i = int(np.argmax([m[0, 0], m[1, 1], m[2, 2]]))
    j, k = (i + 1) % 3, (i + 2) % 3
    s = math.sqrt(1.0 + m[i, i] - m[j, j] - m[k, k]) * 2
    q = [0.0, 0.0, 0.0, 0.0]
    q[i] = 0.25 * s
    q[j] = (m[j, i] + m[i, j]) / s
    q[k] = (m[k, i] + m[i, k]) / s
    q[3] = (m[k, j] - m[j, k]) / s
    return tuple(q)


def _quat_from_rpy(roll, pitch, yaw):
    cr, sr = math.cos(roll / 2), math.sin(roll / 2)
    cp, sp = math.cos(pitch / 2), math.sin(pitch / 2)
    cy, sy = math.cos(yaw / 2), math.sin(yaw / 2)
    return (sr * cp * cy - cr * sp * sy, cr * sp * cy + sr * cp * sy, cr * cp * sy - sr * sp * cy,
            cr * cp * cy + sr * sp * sy)


def _transform(parent, child, xyz, quat):
    return {"header": {"stamp_ns": 0, "frame_id": parent}, "child_frame_id": child,
            "transform": {"translation": {"x": float(xyz[0]), "y": float(xyz[1]), "z": float(xyz[2])},
                          "rotation": {"x": quat[0], "y": quat[1], "z": quat[2], "w": quat[3]}}}


def _find_transforms(node):
    """The mapping that holds ``transforms`` (a list of names), wherever the file nests it."""
    if isinstance(node, dict):
        if isinstance(node.get("transforms"), list):
            return node
        for value in node.values():
            found = _find_transforms(value)
            if found is not None:
                return found
    return None


def load_camera_mounts(path, base_frame="base_link"):
    """Static transforms for a TfBuffer (a TFMessage dict: ``{"transforms": [...]}``) from a mounts file.

    ``.json``: a calibration's ``cameras.<name>.base_from_optical`` (4x4, metres), each the
    ``<name>_optical_frame`` in ``base_frame``. Anything else is YAML: rammp-calibration's mounts
    format -- a ``transforms`` list of names, each name a mapping with ``parent``, ``child`` (default:
    the name), ``xyz`` (metres) and ``quat_xyzw`` or ``rpy`` (radians) -- found wherever it nests
    (``mounts: ros__parameters: ...``). Raises ValueError for a file that holds none.
    """
    path = os.fspath(path)
    if path.lower().endswith(".json"):
        with open(path, encoding="utf-8") as fh:
            doc = json.load(fh)
        out = []
        for name, cam in (doc.get("cameras") or {}).items():
            m = cam.get("base_from_optical")
            if m is None:
                continue
            m = np.asarray(m, dtype=np.float64)
            out.append(_transform(base_frame, f"{name}_optical_frame", m[:3, 3], _quat_from_matrix(m[:3, :3])))
        if not out:
            raise ValueError(f"{path} has no cameras.<name>.base_from_optical")
        return {"transforms": out}
    try:
        import yaml
    except ImportError:
        raise ValueError(f"reading {path} needs PyYAML: pip install pyyaml (or 'ramms-tools[bag]')") from None
    with open(path, encoding="utf-8") as fh:
        doc = yaml.safe_load(fh)
    holder = _find_transforms(doc)
    if holder is None:
        raise ValueError(f"{path} has no 'transforms' list of mounts")
    out = []
    for name in holder["transforms"]:
        entry = holder.get(name)
        if not isinstance(entry, dict):
            raise ValueError(f"{path}: transforms names {name!r}, which has no entry")
        if "quat_xyzw" in entry:
            quat = tuple(float(v) for v in entry["quat_xyzw"])
        elif "rpy" in entry:
            quat = _quat_from_rpy(*(float(v) for v in entry["rpy"]))
        else:
            raise ValueError(f"{path}: {name} has neither quat_xyzw nor rpy")
        out.append(_transform(entry.get("parent", base_frame), entry.get("child", name), entry.get("xyz", (0, 0, 0)),
                              quat))
    return {"transforms": out}


# ── finding the cameras in a bag ─────────────────────────────────────

IMAGE_TYPES = ("sensor_msgs/msg/Image", "sensor_msgs/msg/CompressedImage")


@dataclass(frozen=True)
class BagCamera:
    """An image topic and what goes with it: ``name`` (``fisheye_front_left``), its CameraInfo topic."""
    name: str
    image_topic: str
    info_topic: str
    compressed: bool

    @property
    def stream_id(self):
        return f"camera/{self.name}/color"

    @property
    def group(self):
        return f"camera/{self.name}"


def find_cameras(topics, exclude=()):
    """Every image topic not in *exclude* that has a CameraInfo, as BagCamera s sorted by name.

    The camera's name is the topic up to its image part (``/fisheye_front_left/image_raw/compressed``
    -> ``fisheye_front_left``); its CameraInfo is ``<that>/camera_info``. Depth images are left out:
    they are not something to project as colour.
    """
    found = {}
    for name, info in topics.items():
        if name in exclude or info.type not in IMAGE_TYPES or not info.count:
            continue
        parts = [p for p in name.split("/") if p]
        cut = next((i for i, p in enumerate(parts) if p.startswith("image")), None)
        if not cut:
            continue
        stem = parts[:cut]
        if "depth" in stem or any(p.startswith("depth") for p in parts):
            continue
        info_topic = "/" + "/".join(stem) + "/camera_info"
        if info_topic not in topics:
            continue
        cam_name = "_".join(stem)
        if cam_name in found and not found[cam_name].compressed:
            continue   # prefer the raw image when both are recorded
        found[cam_name] = BagCamera(cam_name, name, info_topic, info.type.endswith("CompressedImage"))
    return [found[n] for n in sorted(found)]


@dataclass(frozen=True)
class DepthView:
    """A camera's predicted depth, as the fisheye depth node publishes it: ``<stem>/depth/image`` (16UC1 mm) with
    ``<stem>/depth/camera_info``, a pinhole view of its own (``<stem>_depth_view``, not the fisheye's lens), and
    the colour that view was rendered from, ``<stem>/view/compressed``, the same size. Sent as a camera of its own
    (colour and depth in one group), so RammsUI can draw it as a 3D surface or points."""
    name: str                  # fisheye_front_left_depth
    depth_topic: str
    info_topic: str
    color_topic: str | None
    color_compressed: bool

    @property
    def group(self):
        return f"camera/{self.name}"

    @property
    def color_stream_id(self):
        return f"camera/{self.name}/color"

    @property
    def depth_stream_id(self):
        return f"camera/{self.name}/depth"


def find_depth_views(topics, reserved=()):
    """Every ``<stem>/depth/image`` Image topic with a ``<stem>/depth/camera_info``, as DepthView s by name. Its
    colour is ``<stem>/view/compressed`` or ``<stem>/view``, when the bag has one.

    A view is named after the last part of its stem (``/fisheye_depth/fisheye_front_left`` ->
    ``fisheye_front_left_depth``); views whose last parts are the same take their whole stem instead
    (``/left/camera`` and ``/right/camera`` -> ``left_camera_depth`` and ``right_camera_depth``). Should two
    names still be the same (``/left/camera`` and ``/left_camera``), the later topic's gets ``_2`` (then
    ``_3``...), in topic order, so no two views ever share a name, and with it their channels and stream ids.
    ``reserved``: names already taken (the other cameras', from :func:`find_cameras`), numbered past the same way."""
    found = []
    for name, info in topics.items():
        if not name.endswith("/depth/image") or info.type != "sensor_msgs/msg/Image" or not info.count:
            continue
        stem = name[: -len("/depth/image")]
        info_topic = stem + "/depth/camera_info"
        if info_topic not in topics:
            continue
        color, compressed = None, False
        for topic in (stem + "/view/compressed", stem + "/view"):
            t = topics.get(topic)
            if t and t.count and t.type in IMAGE_TYPES:
                color, compressed = topic, t.type.endswith("CompressedImage")
                break
        found.append((stem.strip("/").split("/"), name, info_topic, color, compressed))
    found.sort(key=lambda f: f[1])
    short = [parts[-1] for parts, *_ in found]
    views, taken = [], set(reserved)
    for parts, *rest in found:
        base = ("_".join(parts) if short.count(parts[-1]) > 1 else parts[-1]) + "_depth"
        name, n = base, 1
        while name in taken:
            n += 1
            name = f"{base}_{n}"
        taken.add(name)
        views.append(DepthView(name, *rest))
    return sorted(views, key=lambda v: v.name)


def can_decode_compressed():
    """Whether OpenCV or Pillow is there to decode compressed frames."""
    for module in ("cv2", "PIL"):
        try:
            __import__(module)
            return True
        except ImportError:
            pass
    return False


def decode_image(msg, compressed):
    """An Image / CompressedImage dict as (H x W x C uint8 array, fmt): fmt "bgr8", "rgb8" or "mono8".

    Compressed frames (JPEG, PNG) need OpenCV or Pillow; returns (None, reason) when neither is there
    or the encoding is not one RMSS takes."""
    if compressed:
        try:
            import cv2
            img = cv2.imdecode(np.frombuffer(msg["data"], np.uint8), cv2.IMREAD_COLOR)
            if img is None:
                return None, f"could not decode a {msg.get('format', '')} frame"
            return img, "bgr8"
        except ImportError:
            pass
        try:
            from PIL import Image
        except ImportError:
            return None, "compressed images need OpenCV or Pillow (pip install 'ramms-tools[bag]')"
        import io
        try:
            img = Image.open(io.BytesIO(msg["data"])).convert("RGB")
        except (OSError, ValueError) as exc:  # a damaged or cut-short frame: reported, as OpenCV's are
            return None, f"could not decode a {msg.get('format', '')} frame ({exc})"
        return np.asarray(img), "rgb8"
    enc = msg["encoding"].lower()
    bpp = {"bgr8": 3, "rgb8": 3, "mono8": 1}.get(enc)
    if bpp is None:
        return None, f"encoding {msg['encoding']} is not sent"
    w, h, step = msg["width"], msg["height"], msg["step"]
    arr = np.frombuffer(bytes(msg["data"]), np.uint8)[:h * step].reshape(h, step)[:, :w * bpp]
    return arr.reshape(h, w, bpp) if bpp > 1 else arr.reshape(h, w), enc
