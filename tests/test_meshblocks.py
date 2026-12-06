"""Mesh blocks (RMSS MESH_BLOCKS, 0x07): packing, the golden file, splitting, and the sender."""

import json
import os

import numpy as np
import pytest

from ramms_tools.streaming import meshblocks as mb
from ramms_tools.streaming.protocol import MessageType, StreamMessage
from ramms_tools.streaming.sender import StreamSender

FIXTURES = os.path.join(os.path.dirname(__file__), "fixtures")
GOLDEN = os.path.join(FIXTURES, "mesh_blocks_golden.bin")
BLOCK = 0.4


def golden_blocks():
    """The blocks in tests/fixtures/mesh_blocks_golden.bin. The bridge (C++) and RammsStreaming (UE)
    test their decoders against the same bytes, so change both if this changes."""
    quad = mb.MeshBlock(
        (0, 0, 0),
        np.array([[0.05, 0.05, 0.1], [0.35, 0.05, 0.1], [0.35, 0.35, 0.1], [0.05, 0.35, 0.1]], np.float32),
        np.array([[255, 0, 0], [0, 255, 0], [0, 0, 255], [255, 255, 255]], np.uint8),
        np.array([[0, 0, 1]] * 4, np.float32),
        np.array([[0, 1, 2], [0, 2, 3]], np.uint16))
    tri = mb.MeshBlock(
        (-1, 2, 0),
        np.array([[-0.3, 0.85, 0.02], [-0.1, 0.85, 0.02], [-0.2, 0.95, 0.3]], np.float32),
        np.array([[10, 20, 30], [40, 50, 60], [70, 80, 90]], np.uint8),
        np.array([[1, 0, 0], [0, -1, 0], [0, 0, -1]], np.float32),
        np.array([[0, 1, 2]], np.uint16))
    return [quad, tri, mb.MeshBlock.removal((3, -4, 1))]


def test_golden_file_matches_the_packer():
    with open(GOLDEN, "rb") as f:
        golden = f.read()
    assert mb.pack_blocks(golden_blocks(), BLOCK) == golden
    assert len(golden) == 10 + 4 * 11 + 2 * 6 + 10 + 3 * 11 + 1 * 6 + 10


def test_golden_file_decodes():
    with open(GOLDEN, "rb") as f:
        blocks = mb.unpack_blocks(f.read(), BLOCK, 3)
    expect = golden_blocks()
    for got, want in zip(blocks, expect):
        assert got.index == want.index
        assert got.removed == want.removed
        if want.removed:
            continue
        np.testing.assert_allclose(got.positions, want.positions, atol=BLOCK / 32000)
        np.testing.assert_array_equal(got.colors, want.colors)
        np.testing.assert_allclose(got.normals, want.normals, atol=0.02)
        np.testing.assert_array_equal(got.triangles, want.triangles)


def test_octahedral_normals_round_trip_within_a_degree():
    rng = np.random.default_rng(1)
    n = rng.normal(size=(5000, 3))
    n /= np.linalg.norm(n, axis=1, keepdims=True)
    back = mb.oct_decode(mb.oct_encode(n))
    worst = np.degrees(np.arccos(np.clip((n * back).sum(axis=1), -1, 1))).max()
    assert worst < 1.5


def test_positions_up_to_half_a_block_outside_survive():
    corner = np.array([0.4, 0.8, 0.0])
    p = corner + np.array([[-0.19, 0.0, 0.0], [0.59, 0.4, 0.2]])
    back = mb.dequantize(mb.quantize(p, corner, BLOCK), corner, BLOCK)
    np.testing.assert_allclose(back, p, atol=1e-5)


def test_split_mesh_keeps_every_triangle_and_packs_back():
    rng = np.random.default_rng(2)
    grid = np.stack(np.meshgrid(np.linspace(0, 2, 21), np.linspace(-1, 1, 21)), -1).reshape(-1, 2)
    p = np.c_[grid, 0.1 * np.sin(grid[:, 0] * 3)].astype(np.float32)
    idx = np.arange(21 * 21).reshape(21, 21)
    tris = np.concatenate([np.stack([idx[:-1, :-1], idx[1:, :-1], idx[1:, 1:]], -1).reshape(-1, 3),
                           np.stack([idx[:-1, :-1], idx[1:, 1:], idx[:-1, 1:]], -1).reshape(-1, 3)])
    colors = rng.integers(0, 255, (len(p), 3)).astype(np.uint8)
    blocks = mb.split_mesh(p, tris, BLOCK, colors)
    assert sum(len(b.triangles) for b in blocks) == len(tris)
    back = mb.unpack_blocks(mb.pack_blocks(blocks, BLOCK), BLOCK, len(blocks))
    for a, b in zip(blocks, back):
        np.testing.assert_allclose(a.positions, b.positions, atol=1e-5)
        np.testing.assert_array_equal(a.triangles, b.triangles)


def test_unpack_refuses_short_and_trailing_bytes():
    raw = mb.pack_blocks(golden_blocks(), BLOCK)
    with pytest.raises(ValueError):
        mb.unpack_blocks(raw[:-1], BLOCK)
    with pytest.raises(ValueError):
        mb.unpack_blocks(raw + b"\0", BLOCK)
    with pytest.raises(ValueError):
        mb.unpack_blocks(raw, BLOCK, count=2)


def test_iter_parts_respects_the_size_limit():
    blocks = golden_blocks() * 50
    parts = list(mb.iter_parts(blocks, max_bytes=300))
    assert sum(len(p) for p in parts) == len(blocks)
    for p in parts:
        assert len(p) == 1 or sum(mb.packed_size(len(b.positions), len(b.triangles)) for b in p) <= 300


def _capture(sender: StreamSender):
    sent = []
    sender._sock = object()  # "connected"; _send_msg is replaced, nothing is written
    sender._send_msg = lambda msg, droppable=True: sent.append((msg, droppable))
    return sent


def test_sender_sends_parts_with_clear_on_the_first_only():
    s = StreamSender(queue_size=0)
    sent = _capture(s)
    n = s.send_mesh_blocks(200, golden_blocks() * 40, BLOCK, voxel_size=0.05, epoch=7, clear=True, max_bytes=1024)
    assert n == len(sent) > 1
    metas = [json.loads(m.get_metadata_string()) for m, _ in sent]
    assert [m["clear"] for m in metas] == [True] + [False] * (n - 1)
    assert [m["part"] for m in metas] == list(range(1, n + 1))
    assert all(m["parts"] == n and m["epoch"] == 7 and m["format"] == mb.FORMAT for m in metas)
    for (msg, droppable), meta in zip(sent, metas):
        assert msg.header.message_type == MessageType.MESH_BLOCKS
        assert msg.header.channel_id == 200
        assert droppable is False
        assert len(mb.unpack_blocks(msg.payload, meta["block_size"], meta["blocks"])) == meta["blocks"]
        assert StreamMessage.deserialize(msg.serialize())[0].header.message_type == MessageType.MESH_BLOCKS


def test_sender_sends_a_bare_clear_and_a_pose():
    s = StreamSender(queue_size=0)
    sent = _capture(s)
    assert s.send_mesh_blocks(200, [], BLOCK, clear=True) == 1
    s.send_pose(200, (1.0, 2.0, 0.0), mb.yaw_quaternion(np.pi / 2))
    clear, pose = (json.loads(m.get_metadata_string()) for m, _ in sent)
    assert clear["clear"] and clear["blocks"] == 0 and sent[0][0].payload == b""
    assert sent[1][0].header.message_type == MessageType.METADATA_ONLY
    assert pose["type"] == "pose" and pose["frame"] == "odom" and pose["child_frame"] == "base_link"
    np.testing.assert_allclose(pose["orientation"], [0, 0, np.sqrt(0.5), np.sqrt(0.5)], atol=1e-9)


def test_map_data_never_waits_on_a_stopped_worker():
    # After a send error the worker stops; a full queue would then never empty. Map data, which waits for
    # room rather than evicting, must see the disconnect instead of hanging.
    import queue
    import threading

    sender = StreamSender(queue_size=1)
    sender._sock = object()  # "connected"
    sender._send_queue = queue.Queue(maxsize=1)
    sender._send_queue.put_nowait("stuck")

    def stop_worker_soon():
        sender._shutdown_event.set()  # as _send_worker does on a send error
        sender._sock = None

    threading.Timer(0.3, stop_worker_soon).start()
    with pytest.raises(RuntimeError):
        sender.send_mesh_blocks(200, [mb.MeshBlock.removal((1, 2, 3))], 0.4)


def test_split_mesh_splits_triangles_too_big_for_a_block():
    # Its centroid is in block (1, 1, 0), whose range reaches only half a block past it: packed as is,
    # the corners at 0 and 2 m would be clipped. Split, every corner fits and the surface is the same.
    p = np.array([[0, 0, 0], [2, 0, 0], [0, 2, 0]], np.float32)
    blocks = mb.split_mesh(p, np.array([[0, 1, 2]]), BLOCK)
    area = 0.0
    for b in blocks:
        corner = np.array(b.index) * BLOCK
        assert (b.positions >= corner - BLOCK / 2 - 1e-6).all() and (b.positions <= corner + 1.5 * BLOCK + 1e-6).all()
        back = mb.unpack_blocks(mb.pack_blocks([b], BLOCK), BLOCK, 1)[0]
        np.testing.assert_allclose(back.positions, b.positions, atol=1e-4)
        t = b.positions[b.triangles.astype(np.int64)]
        area += 0.5 * np.linalg.norm(np.cross(t[:, 1] - t[:, 0], t[:, 2] - t[:, 0]), axis=1).sum()
    assert area == pytest.approx(2.0, rel=1e-4)


def test_a_droppable_message_never_evicts_map_data():
    import queue

    sender = StreamSender(queue_size=2)
    sender._sock = object()  # "connected"
    sender._send_queue = queue.Queue(maxsize=2)
    sender.send_mesh_blocks(200, [mb.MeshBlock.removal((1, 2, 3))], BLOCK)
    sender.send_pose(200, (0.0, 0.0, 0.0), mb.yaw_quaternion(0.0))
    sender.send_pose(200, (1.0, 0.0, 0.0), mb.yaw_quaternion(0.0))  # full: the first pose makes way
    sender.send_pose(200, (2.0, 0.0, 0.0), mb.yaw_quaternion(0.0))
    items = list(sender._send_queue.queue)
    assert items[0].msg.header.message_type == MessageType.MESH_BLOCKS
    assert json.loads(items[1].get_metadata_string())["position"][0] == 2.0
    assert sender.dropped_frames == 2
    # With only map data queued, a frame is dropped rather than evicting it.
    sender._send_queue = queue.Queue(maxsize=1)
    sender.send_mesh_blocks(200, [mb.MeshBlock.removal((1, 2, 3))], BLOCK)
    sender.send_pose(200, (3.0, 0.0, 0.0), mb.yaw_quaternion(0.0))
    assert [type(i).__name__ for i in sender._send_queue.queue] == ["_Kept"] and sender.dropped_frames == 3


def test_ascii_ply_reads_float_lists(tmp_path):
    from ramms_tools.scripts import map_cli

    path = tmp_path / "tri.ply"
    path.write_text("ply\nformat ascii 1.0\nelement vertex 3\nproperty float x\nproperty float y\nproperty float z\n"
                    "element face 1\nproperty list uchar float texcoord\nproperty list uchar int vertex_indices\n"
                    "end_header\n0 0 0\n1 0 0\n0 1 0\n6 0 0 1 0 0.5 0.5 3 0 1 2\n")
    positions, tris, colors, normals = map_cli.read_ply(str(path))
    # The texture coordinates come first: the indices are found by name.
    assert positions.shape == (3, 3) and tris.tolist() == [[0, 1, 2]]


def test_binary_ply_finds_the_indices_by_name(tmp_path):
    import struct

    from ramms_tools.scripts import map_cli

    path = tmp_path / "tri.ply"
    header = ("ply\nformat binary_little_endian 1.0\nelement vertex 3\nproperty float x\nproperty float y\n"
              "property float z\nelement face 1\nproperty list uchar float texcoord\n"
              "property list uchar int vertex_indices\nend_header\n").encode()
    body = struct.pack("<9f", 0, 0, 0, 1, 0, 0, 0, 1, 0)
    body += struct.pack("<B6f", 6, 0, 0, 1, 0, 0.5, 0.5) + struct.pack("<B3i", 3, 0, 1, 2)
    path.write_bytes(header + body)
    positions, tris, colors, normals = map_cli.read_ply(str(path))
    assert tris.tolist() == [[0, 1, 2]]


@pytest.mark.parametrize("size", [0.0, -0.4, float("nan"), float("inf")])
def test_split_mesh_refuses_a_block_size_not_above_zero(size):
    p = np.array([[0, 0, 0], [1, 0, 0], [0, 1, 0]], np.float32)
    with pytest.raises(ValueError):
        mb.split_mesh(p, np.array([[0, 1, 2]]), size)


def test_map_data_put_as_the_worker_stops_is_taken_back():
    # The worker stops (and drains) while a map send waits for room; the put then succeeds into a queue nobody
    # reads. The send must fail and leave no task behind for Queue.join().
    import queue

    sender = StreamSender(queue_size=1)
    sender._sock = object()  # "connected"
    q = sender._send_queue = queue.Queue(maxsize=1)
    q.put_nowait("stuck")
    real_put = q.put

    def put_as_the_worker_stops(item, block=True, timeout=None):
        sender._shutdown_event.set()  # the worker fails...
        q.get_nowait()                # ...and drains
        q.task_done()
        real_put(item, block, timeout)

    q.put = put_as_the_worker_stops
    with pytest.raises(RuntimeError):
        sender.send_mesh_blocks(200, [mb.MeshBlock.removal((1, 2, 3))], BLOCK)
    assert q.unfinished_tasks == 0 and q.empty()


@pytest.mark.parametrize("speed", ["0", "-1", "nan", "inf"])
def test_map_cli_refuses_a_speed_that_is_not_above_zero(speed):
    import argparse

    from ramms_tools.scripts import map_cli

    with pytest.raises(argparse.ArgumentTypeError):
        map_cli._positive(speed)


def test_a_send_timeout_stops_a_send_to_a_stalled_receiver():
    import socket
    import time

    server = socket.socket()
    server.bind(("127.0.0.1", 0))
    server.listen(1)
    sender = StreamSender("127.0.0.1", server.getsockname()[1], queue_size=0)
    sender.connect(send_timeout=0.5)
    peer, _ = server.accept()  # never reads: the buffers fill and the send stalls
    t0 = time.monotonic()
    with pytest.raises(OSError):
        for _ in range(10000):
            sender.send_mesh_blocks(200, [mb.MeshBlock.removal((i, 0, 0)) for i in range(20000)], BLOCK)
    assert time.monotonic() - t0 < 30
    peer.close()
    server.close()
