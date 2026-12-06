"""Mesh blocks: a map's surface sent to UE a block at a time (RMSS ``MESH_BLOCKS``, 0x07).

A map such as nvblox's is a grid of cubic blocks, each holding the triangles of the surface inside
it. A ``MESH_BLOCKS`` message carries any number of blocks; a block sent again replaces the one the
receiver has, and a block with no vertices removes it. The receiver keeps every block it was sent,
so a sender only sends what changed, and sends everything again (after ``clear``) when it
reconnects.

Coordinates are in the map's own frame (``frame`` in the metadata, e.g. ``odom``) in ROS's
convention: metres, right-handed, x forward, y left, z up. The receiver converts to UE's.

Payload: the blocks one after another, little-endian, no padding. Each block is

    int16  ix, iy, iz      block index; the block's low corner is index * block_size
    uint16 n               vertex count (0 with t = 0: the block is removed)
    uint16 t               triangle count
    uint16 position[n][3]  block-relative: p = corner + (q / 65535 * 2 - 0.5) * block_size,
                           so a vertex may lie up to half a block outside its block
    uint8  colour[n][3]    RGB
    int8   normal[n][2]    octahedral, each component / 127
    uint16 triangle[t][3]  indices into this block's vertices, counter-clockwise seen from
                           outside (the side the normals point to) in the right-handed frame

Metadata (JSON): see :func:`mesh_metadata`. The chair's pose in the map's frame travels as a
``METADATA_ONLY`` message on the same channel: see :func:`pose_metadata`.

This module needs only numpy.
"""

from __future__ import annotations

import struct
from dataclasses import dataclass, field
from typing import Iterable, Iterator, Optional, Sequence

import numpy as np

FORMAT = "mesh_blocks_v1"
DEFAULT_CHANNEL = 200

_RECORD = struct.Struct("<hhhHH")  # index, n, t: 10 bytes
_Q_MAX = 65535


@dataclass
class MeshBlock:
    """One block of a surface mesh. ``positions`` are metres in the map's frame."""

    index: tuple[int, int, int]
    positions: np.ndarray = field(default_factory=lambda: np.zeros((0, 3), np.float32))  # (n, 3)
    colors: np.ndarray = field(default_factory=lambda: np.zeros((0, 3), np.uint8))       # (n, 3) RGB
    normals: Optional[np.ndarray] = None                                                 # (n, 3) or None
    triangles: np.ndarray = field(default_factory=lambda: np.zeros((0, 3), np.uint16))   # (t, 3)

    @property
    def removed(self) -> bool:
        return len(self.positions) == 0

    @staticmethod
    def removal(index: Sequence[int]) -> "MeshBlock":
        return MeshBlock(tuple(int(i) for i in index))


# ── Encoding helpers ─────────────────────────────────────────────────


def _sign(v: np.ndarray) -> np.ndarray:
    return np.where(v >= 0.0, 1.0, -1.0)


def oct_encode(normals: np.ndarray) -> np.ndarray:
    """Unit normals (n, 3) to octahedral int8 (n, 2)."""
    n = np.asarray(normals, np.float64)
    s = np.abs(n).sum(axis=1, keepdims=True)
    s[s == 0] = 1.0
    n = n / s
    x, y, z = n[:, 0], n[:, 1], n[:, 2]
    ox = np.where(z < 0, (1.0 - np.abs(y)) * _sign(x), x)
    oy = np.where(z < 0, (1.0 - np.abs(x)) * _sign(y), y)
    return np.clip(np.round(np.stack([ox, oy], axis=1) * 127.0), -127, 127).astype(np.int8)


def oct_decode(encoded: np.ndarray) -> np.ndarray:
    """Octahedral int8 (n, 2) to unit normals (n, 3), float32."""
    e = np.asarray(encoded, np.float64) / 127.0
    x, y = e[:, 0], e[:, 1]
    z = 1.0 - np.abs(x) - np.abs(y)
    t = np.clip(-z, 0.0, None)
    x = x - t * _sign(x)
    y = y - t * _sign(y)
    v = np.stack([x, y, z], axis=1)
    v /= np.linalg.norm(v, axis=1, keepdims=True)
    return v.astype(np.float32)


def quantize(positions: np.ndarray, corner: np.ndarray, block_size: float) -> np.ndarray:
    """Positions (metres) to block-relative uint16; clipped at half a block outside the block."""
    rel = (np.asarray(positions, np.float64) - corner) / block_size
    q = np.round((rel + 0.5) / 2.0 * _Q_MAX)
    return np.clip(q, 0, _Q_MAX).astype(np.uint16)


def dequantize(q: np.ndarray, corner: np.ndarray, block_size: float) -> np.ndarray:
    return (corner + (np.asarray(q, np.float64) / _Q_MAX * 2.0 - 0.5) * block_size).astype(np.float32)


def _corner(index: Sequence[int], block_size: float) -> np.ndarray:
    return np.asarray(index, np.float64) * block_size


def normals_from_triangles(positions: np.ndarray, triangles: np.ndarray) -> np.ndarray:
    """Area-weighted vertex normals, for a mesh that has none."""
    p = np.asarray(positions, np.float64)
    tri = np.asarray(triangles, np.int64)
    out = np.zeros_like(p)
    if len(tri):
        fn = np.cross(p[tri[:, 1]] - p[tri[:, 0]], p[tri[:, 2]] - p[tri[:, 0]])
        for k in range(3):
            np.add.at(out, tri[:, k], fn)
    length = np.linalg.norm(out, axis=1, keepdims=True)
    out = np.where(length > 0, out / np.where(length > 0, length, 1.0), np.array([0.0, 0.0, 1.0]))
    return out.astype(np.float32)


# ── Packing ───────────────────────────────────────────────────────────


def pack_block(block: MeshBlock, block_size: float) -> bytes:
    n = len(block.positions)
    t = len(block.triangles)
    if n > 65535 or t > 65535:
        raise ValueError(f"block {block.index}: {n} vertices, {t} triangles; at most 65535 of each")
    if any(not -32768 <= i <= 32767 for i in block.index):
        raise ValueError(f"block index {block.index} does not fit int16")
    head = _RECORD.pack(*block.index, n, t)
    if n == 0:
        return head
    corner = _corner(block.index, block_size)
    colors = block.colors if block.colors is not None and len(block.colors) == n else np.full((n, 3), 200, np.uint8)
    normals = block.normals if block.normals is not None and len(block.normals) == n \
        else normals_from_triangles(block.positions, block.triangles)
    tri = np.asarray(block.triangles, np.int64)
    if t and (tri.min() < 0 or tri.max() >= n):
        raise ValueError(f"block {block.index}: a triangle refers to a vertex it does not have")
    return b"".join((
        head,
        quantize(block.positions, corner, block_size).astype("<u2").tobytes(),
        np.asarray(colors, np.uint8).reshape(n, 3).tobytes(),
        oct_encode(normals).tobytes(),
        tri.astype("<u2").tobytes(),
    ))


def pack_blocks(blocks: Iterable[MeshBlock], block_size: float) -> bytes:
    return b"".join(pack_block(b, block_size) for b in blocks)


def packed_size(n: int, t: int) -> int:
    return _RECORD.size + (0 if n == 0 else n * (6 + 3 + 2) + t * 6)


def unpack_blocks(payload: bytes, block_size: float, count: Optional[int] = None) -> list[MeshBlock]:
    """Parse a MESH_BLOCKS payload. Raises ValueError if it is short or has bytes left over."""
    mv = memoryview(payload)
    out: list[MeshBlock] = []
    off = 0
    while off < len(mv) and (count is None or len(out) < count):
        if off + _RECORD.size > len(mv):
            raise ValueError(f"block {len(out)}: header cut short at byte {off}")
        ix, iy, iz, n, t = _RECORD.unpack_from(mv, off)
        off += _RECORD.size
        need = 0 if n == 0 else n * 11 + t * 6
        if off + need > len(mv):
            raise ValueError(f"block {len(out)} ({ix}, {iy}, {iz}): needs {need} bytes, {len(mv) - off} left")
        if n == 0:
            out.append(MeshBlock.removal((ix, iy, iz)))
            continue
        corner = _corner((ix, iy, iz), block_size)
        q = np.frombuffer(mv, "<u2", n * 3, off).reshape(n, 3); off += n * 6
        col = np.frombuffer(mv, np.uint8, n * 3, off).reshape(n, 3).copy(); off += n * 3
        nor = np.frombuffer(mv, np.int8, n * 2, off).reshape(n, 2); off += n * 2
        tri = np.frombuffer(mv, "<u2", t * 3, off).reshape(t, 3).astype(np.uint16); off += t * 6
        if t and int(tri.max()) >= n:
            raise ValueError(f"block ({ix}, {iy}, {iz}): a triangle refers to vertex {int(tri.max())} of {n}")
        out.append(MeshBlock((ix, iy, iz), dequantize(q, corner, block_size), col, oct_decode(nor), tri))
    if count is not None and len(out) != count:
        raise ValueError(f"{len(out)} blocks in the payload, metadata says {count}")
    if off != len(mv):
        raise ValueError(f"{len(mv) - off} bytes left after {len(out)} blocks")
    return out


# ── Metadata ──────────────────────────────────────────────────────────


def mesh_metadata(block_size: float, blocks: int, *, frame: str = "odom", voxel_size: Optional[float] = None,
                  epoch: int = 0, clear: bool = False, layer: str = "mesh", source: Optional[str] = None,
                  part: int = 1, parts: int = 1) -> dict:
    """The metadata of one MESH_BLOCKS message.

    ``epoch`` counts the map's clears: a receiver drops anything of an older epoch. ``clear`` asks
    the receiver to forget every block of this layer before applying this message's blocks; the
    first message of every full send carries it. ``part``/``parts`` number the messages of one
    update.
    """
    meta = {"format": FORMAT, "layer": layer, "frame": frame, "units": "m", "block_size": float(block_size),
            "epoch": int(epoch), "clear": bool(clear), "blocks": int(blocks), "part": int(part), "parts": int(parts)}
    if voxel_size is not None:
        meta["voxel_size"] = float(voxel_size)
    if source:
        meta["source"] = source
    return meta


def pose_metadata(position: Sequence[float], orientation: Sequence[float], *, frame: str = "odom",
                  child_frame: str = "base_link", layer: str = "mesh") -> dict:
    """The chair's pose in the map's frame: ``child_frame`` in ``frame``, ROS convention.

    ``position`` is metres (x, y, z); ``orientation`` a unit quaternion (x, y, z, w). Sent as a
    METADATA_ONLY message on the map's channel.
    """
    return {"type": "pose", "layer": layer, "frame": frame, "child_frame": child_frame,
            "position": [float(v) for v in position], "orientation": [float(v) for v in orientation]}


def yaw_quaternion(yaw: float) -> tuple[float, float, float, float]:
    return (0.0, 0.0, float(np.sin(yaw / 2.0)), float(np.cos(yaw / 2.0)))


# ── Cutting a whole mesh into blocks, and parts ───────────────────────


def subdivide_long_edges(positions: np.ndarray, triangles: np.ndarray, colors: np.ndarray, normals: np.ndarray,
                         max_edge: float, max_rounds: int = 24):
    """Split every triangle with an edge longer than ``max_edge`` into four at its edges' midpoints, until
    none is left (colours and normals are interpolated). Returns (positions, triangles, colors, normals).

    A block can only hold vertices within half a block of itself: a triangle whose edges are all at
    most half a block long has every corner within that of its centroid, so it fits the block its
    centroid is in. The midpoints are not shared with a neighbour that was not split, which leaves a
    T-junction on the shared edge but no gap: the midpoint lies on it.
    """
    p = np.asarray(positions, np.float64)
    c = np.asarray(colors, np.float64)
    n = np.asarray(normals, np.float64)
    tri = np.asarray(triangles, np.int64).reshape(-1, 3)
    for _ in range(max_rounds):
        if not len(tri):
            break
        corners = p[tri]
        edges = np.linalg.norm(corners - np.roll(corners, -1, axis=1), axis=2)
        long = edges.max(axis=1) > max_edge
        if not long.any():
            break
        keep, split = tri[~long], tri[long]
        a, b, cc = split[:, 0], split[:, 1], split[:, 2]
        base = len(p)
        k = len(split)
        mids = [(a, b), (b, cc), (cc, a)]
        p = np.concatenate([p] + [(p[i] + p[j]) / 2 for i, j in mids])
        c = np.concatenate([c] + [(c[i] + c[j]) / 2 for i, j in mids])
        nn = [(n[i] + n[j]) for i, j in mids]
        nn = [v / np.maximum(np.linalg.norm(v, axis=1, keepdims=True), 1e-12) for v in nn]
        n = np.concatenate([n] + nn)
        ab = base + np.arange(k)
        bc = base + k + np.arange(k)
        ca = base + 2 * k + np.arange(k)
        tri = np.concatenate([keep, np.stack([a, ab, ca], 1), np.stack([ab, b, bc], 1),
                              np.stack([ca, bc, cc], 1), np.stack([ab, bc, ca], 1)])
    else:
        raise ValueError(f"a triangle still has an edge over {max_edge} m after {max_rounds} rounds of splitting")
    return p.astype(np.float32), tri, np.clip(np.rint(c), 0, 255).astype(np.uint8), n.astype(np.float32)


def split_mesh(positions: np.ndarray, triangles: np.ndarray, block_size: float,
               colors: Optional[np.ndarray] = None, normals: Optional[np.ndarray] = None) -> list[MeshBlock]:
    """Cut a mesh into blocks by triangle centroid. A vertex shared by blocks is copied into each.

    Triangles too big for a block's range (an edge over half a block) are split first
    (:func:`subdivide_long_edges`), so packing never clips a vertex.
    """
    if not np.isfinite(block_size) or block_size <= 0:
        raise ValueError(f"block_size must be a number above 0, not {block_size}")
    p = np.asarray(positions, np.float32)
    tri = np.asarray(triangles, np.int64).reshape(-1, 3)
    if normals is None:
        normals = normals_from_triangles(p, tri)
    if colors is None:
        colors = np.full((len(p), 3), 200, np.uint8)
    p, tri, colors, normals = subdivide_long_edges(p, tri, colors, normals, block_size / 2)
    keys = np.floor(p[tri].mean(axis=1) / block_size).astype(np.int64)
    order = np.lexsort((keys[:, 2], keys[:, 1], keys[:, 0]))
    keys, tri = keys[order], tri[order]
    cuts = np.flatnonzero(np.any(np.diff(keys, axis=0) != 0, axis=1)) + 1
    blocks = []
    for k, t in zip(np.split(keys, cuts), np.split(tri, cuts)):
        if not len(t):
            continue
        vid, local = np.unique(t, return_inverse=True)
        blocks.append(MeshBlock(tuple(int(i) for i in k[0]), p[vid], np.asarray(colors)[vid].astype(np.uint8),
                                np.asarray(normals)[vid].astype(np.float32), local.reshape(-1, 3).astype(np.uint16)))
    return blocks


def iter_parts(blocks: Sequence[MeshBlock], max_bytes: int = 256 * 1024) -> Iterator[list[MeshBlock]]:
    """Group blocks into messages of at most ``max_bytes`` (a single bigger block goes alone)."""
    part: list[MeshBlock] = []
    size = 0
    for b in blocks:
        s = packed_size(len(b.positions), len(b.triangles))
        if part and size + s > max_bytes:
            yield part
            part, size = [], 0
        part.append(b)
        size += s
    if part:
        yield part
