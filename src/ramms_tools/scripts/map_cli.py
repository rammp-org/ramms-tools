"""ramms-map: send a map's surface mesh to RammpUI over RMSS, without ROS or a mapper.

    ramms-map info map.ply --block-size 0.4
    ramms-map send map.ply --block-size 0.4 --voxel-size 0.05
    ramms-map send map.ply --block-size 0.4 --path odom.csv          # then replay the chair's path
    ramms-map clear

The mesh is cut into blocks and sent as MESH_BLOCKS (0x07) messages on the map channel (200), the
first with ``clear`` (see ramms_tools.streaming.meshblocks). A path CSV is ``t,x,y,yaw`` or
``t,x,y,z,qx,qy,qz,qw`` per line (seconds, metres, radians; the chair's base in the map's frame);
its poses are sent at their own pace. A PLY from nvblox's ``save_ply`` service works as is.
"""

from __future__ import annotations

import argparse
import logging
import sys
import time
from typing import Optional

import numpy as np

from ramms_tools.streaming import meshblocks as mb

logger = logging.getLogger("ramms-map")

_PLY_TYPES = {"char": "i1", "int8": "i1", "uchar": "u1", "uint8": "u1", "short": "i2", "int16": "i2",
              "ushort": "u2", "uint16": "u2", "int": "i4", "int32": "i4", "uint": "u4", "uint32": "u4",
              "float": "f4", "float32": "f4", "double": "f8", "float64": "f8"}


def _face_indices(row: dict) -> list:
    """A PLY face's vertex indices: its ``vertex_indices`` (or ``vertex_index``) list, whatever other lists
    (texture coordinates, say) come before it; else its only list."""
    for name in ("vertex_indices", "vertex_index"):
        if name in row:
            return row[name]
    if len(row) == 1:
        return next(iter(row.values()))
    raise ValueError(f"a face has lists {sorted(row)} and none is vertex_indices")


def read_ply(path: str):
    """Read a triangle mesh from PLY (ascii or binary little-endian).

    Returns (positions (n, 3) float32, triangles (t, 3) int64, colors (n, 3) uint8 or None,
    normals (n, 3) float32 or None). Faces with more than three corners are fanned.
    """
    with open(path, "rb") as f:
        if f.readline().strip() != b"ply":
            raise ValueError(f"{path}: not a PLY file")
        fmt, elements = None, []
        while True:
            line = f.readline()
            if not line:
                raise ValueError(f"{path}: header has no end_header")
            words = line.decode("ascii", "replace").split()
            if not words or words[0] in ("comment", "obj_info"):
                continue
            if words[0] == "format":
                fmt = words[1]
            elif words[0] == "element":
                elements.append({"name": words[1], "count": int(words[2]), "props": []})
            elif words[0] == "property":
                if words[1] == "list":
                    elements[-1]["props"].append((words[4], "list", _PLY_TYPES[words[2]], _PLY_TYPES[words[3]]))
                else:
                    elements[-1]["props"].append((words[2], _PLY_TYPES[words[1]], None, None))
            elif words[0] == "end_header":
                break
        if fmt not in ("ascii", "binary_little_endian"):
            raise ValueError(f"{path}: PLY format {fmt!r} is not supported (ascii, binary_little_endian)")
        data = f.read()

    verts, faces = None, []
    if fmt == "ascii":
        tokens = data.split()
        pos = 0
        for el in elements:
            if el["name"] == "vertex":
                k = len(el["props"])
                verts = np.array(tokens[pos:pos + k * el["count"]], dtype=np.float64).reshape(el["count"], k)
                pos += k * el["count"]
            else:
                for _ in range(el["count"]):
                    row = {}
                    for name, kind, ctype, itype in el["props"]:
                        if kind == "list":
                            c = int(tokens[pos]); pos += 1
                            conv = int if np.dtype(itype).kind in "iu" else float
                            row[name] = [conv(t) for t in tokens[pos:pos + c]]; pos += c
                        else:
                            pos += 1
                    if el["name"] == "face":
                        faces.append(_face_indices(row))
    else:
        mv = memoryview(data)
        pos = 0
        for el in elements:
            if all(kind != "list" for _, kind, _, _ in el["props"]):
                dt = np.dtype([(name, "<" + kind) for name, kind, _, _ in el["props"]])
                arr = np.frombuffer(mv, dt, el["count"], pos)
                pos += dt.itemsize * el["count"]
                if el["name"] == "vertex":
                    verts = np.stack([arr[name].astype(np.float64) for name, _, _, _ in el["props"]], axis=1)
                continue
            for _ in range(el["count"]):
                row = {}
                for name, kind, ctype, itype in el["props"]:
                    if kind == "list":
                        c = int(np.frombuffer(mv, "<" + ctype, 1, pos)[0]); pos += np.dtype(ctype).itemsize
                        row[name] = np.frombuffer(mv, "<" + itype, c, pos).tolist(); pos += c * np.dtype(itype).itemsize
                    else:
                        pos += np.dtype(kind).itemsize
                if el["name"] == "face":
                    faces.append(_face_indices(row))
    vel = next(el for el in elements if el["name"] == "vertex")
    names = [p[0] for p in vel["props"]]
    col = lambda n: verts[:, names.index(n)]
    positions = np.stack([col("x"), col("y"), col("z")], axis=1).astype(np.float32)
    normals = np.stack([col("nx"), col("ny"), col("nz")], axis=1).astype(np.float32) if "nx" in names else None
    colors = np.stack([col("red"), col("green"), col("blue")], axis=1).astype(np.uint8) if "red" in names else None
    tris = [(f[0], f[i], f[i + 1]) for f in faces for i in range(1, len(f) - 1)]
    return positions, np.array(tris, dtype=np.int64).reshape(-1, 3), colors, normals


def _positive(text: str) -> float:
    """An argparse type: a finite number above 0."""
    value = float(text)
    if not np.isfinite(value) or value <= 0:
        raise argparse.ArgumentTypeError(f"must be a number above 0, not {text}")
    return value


def read_path(path: str) -> list[tuple[float, tuple, tuple]]:
    """(t, position, quaternion) per line of a ``t,x,y,yaw`` or ``t,x,y,z,qx,qy,qz,qw`` CSV."""
    out = []
    with open(path) as f:
        for line in f:
            try:
                v = [float(x) for x in line.replace(",", " ").split()]
            except ValueError:
                continue  # a header
            if len(v) == 4:
                out.append((v[0], (v[1], v[2], 0.0), mb.yaw_quaternion(v[3])))
            elif len(v) == 8:
                out.append((v[0], tuple(v[1:4]), tuple(v[4:8])))
            elif v:
                raise ValueError(f"{path}: a line has {len(v)} values; t,x,y,yaw or t,x,y,z,qx,qy,qz,qw")
    return out


def _blocks(args):
    positions, tris, colors, normals = read_ply(args.mesh)
    blocks = mb.split_mesh(positions, tris, args.block_size, colors, normals)
    return positions, tris, blocks


def _connect(args):
    from ramms_tools.streaming.sender import StreamSender
    s = StreamSender(args.host, args.port, queue_size=0)
    s.connect()
    return s


def cmd_info(args) -> int:
    positions, tris, blocks = _blocks(args)
    size = sum(mb.packed_size(len(b.positions), len(b.triangles)) for b in blocks)
    parts = len(list(mb.iter_parts(blocks, args.max_kb * 1024)))
    lo, hi = positions.min(axis=0), positions.max(axis=0)
    print(f"{args.mesh}: {len(positions)} vertices, {len(tris)} triangles")
    print(f"bounds: {np.round(lo, 2).tolist()} to {np.round(hi, 2).tolist()} m")
    print(f"{len(blocks)} blocks of {args.block_size} m, {sum(len(b.positions) for b in blocks)} vertices once cut")
    print(f"packed: {size / 1e6:.2f} MB in {parts} message(s) of at most {args.max_kb} kB")
    return 0


def cmd_send(args) -> int:
    _, _, blocks = _blocks(args)
    path = read_path(args.path) if args.path else []
    s = _connect(args)
    try:
        t0 = time.time()
        n = s.send_mesh_blocks(args.channel, blocks, args.block_size, frame=args.frame, voxel_size=args.voxel_size,
                               epoch=args.epoch, clear=True, layer=args.layer, source="ramms-map",
                               max_bytes=args.max_kb * 1024)
        # The sender is synchronous (queue_size=0): when this returns, every message is in the socket.
        print(f"sent {len(blocks)} blocks in {n} message(s), {time.time() - t0:.2f} s")
        if args.pose:
            x, y, yaw = args.pose
            s.send_pose(args.channel, (x, y, 0.0), mb.yaw_quaternion(yaw), frame=args.frame, layer=args.layer)
        while path:
            start, base = time.time(), path[0][0]
            for t, p, q in path:
                delay = (t - base) / args.speed - (time.time() - start)
                if delay > 0:
                    time.sleep(delay)
                s.send_pose(args.channel, p, q, frame=args.frame, layer=args.layer)
            print(f"replayed {len(path)} poses over {path[-1][0] - base:.1f} s")
            if not args.loop:
                break
    except KeyboardInterrupt:
        pass
    finally:
        s.disconnect()
    return 0


def cmd_clear(args) -> int:
    s = _connect(args)
    try:
        s.send_mesh_blocks(args.channel, [], 0.4, frame=args.frame, epoch=args.epoch, clear=True, layer=args.layer)
        print(f"cleared layer {args.layer!r} on channel {args.channel}")
    finally:
        s.disconnect()
    return 0


def main(argv: Optional[list[str]] = None) -> int:
    parser = argparse.ArgumentParser(prog="ramms-map", description=__doc__.split("\n\n")[0],
                                     formatter_class=argparse.RawDescriptionHelpFormatter)
    sub = parser.add_subparsers(dest="command", required=True)

    def common(p, mesh=True):
        if mesh:
            p.add_argument("mesh", help="the mesh, as PLY (ascii or binary little-endian)")
            p.add_argument("--block-size", type=_positive, default=0.4, help="block edge in metres (nvblox: 8 voxels)")
        p.add_argument("--max-kb", type=int, default=256, help="largest message, in kB")

    def connection(p):
        p.add_argument("--host", default="127.0.0.1")
        p.add_argument("--port", type=int, default=30030)
        p.add_argument("--channel", type=int, default=mb.DEFAULT_CHANNEL)
        p.add_argument("--frame", default="odom", help="the frame the mesh and poses are in")
        p.add_argument("--layer", default="mesh")
        p.add_argument("--epoch", type=int, default=int(time.time()) & 0x7FFFFFFF,
                       help="the map's epoch: a receiver clears its map when it changes (default: now)")

    p = sub.add_parser("info", help="what a mesh cuts into")
    common(p)
    p.set_defaults(func=cmd_info)

    p = sub.add_parser("send", help="send a mesh, then optionally the robot's poses")
    common(p)
    connection(p)
    p.add_argument("--voxel-size", type=float, default=None)
    p.add_argument("--pose", type=float, nargs=3, metavar=("X", "Y", "YAW"), help="one pose to send after the mesh")
    p.add_argument("--path", help="CSV of poses to replay after the mesh")
    p.add_argument("--speed", type=_positive, default=1.0)
    p.add_argument("--loop", action="store_true", help="replay the path until Ctrl-C")
    p.set_defaults(func=cmd_send)

    p = sub.add_parser("clear", help="clear the map in the UI")
    common(p, mesh=False)
    connection(p)
    p.set_defaults(func=cmd_clear)

    args = parser.parse_args(argv)
    logging.basicConfig(level=logging.INFO, format="%(levelname)s %(message)s")
    return args.func(args)


if __name__ == "__main__":
    sys.exit(main())
