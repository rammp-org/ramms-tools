"""The MCAP reader: rosbag2 MCAP files read like sqlite3 bags, in log-time order, with no MCAP package.

Every test writes a real MCAP file (tests/rosbag_fixtures.write_mcap) laid out the way rosbag2's MCAP
storage writes one -- chunks, message indexes and a summary -- or cut short with no summary.
"""

from __future__ import annotations

import pytest

from ramms_tools.rosbag import BagError, McapReader, encode, open_bag
from rosbag_fixtures import sample_messages, write_mcap

T0 = 1_796_329_812_800_000_000
TOPICS = {"/odom": "nav_msgs/msg/Odometry", "/cam/camera_info": "sensor_msgs/msg/CameraInfo",
          "/cam/image_raw/compressed": "sensor_msgs/msg/CompressedImage"}


def msgs(n=12):
    """(topic, t, cdr) with the topics interleaved, 10 ms apart."""
    s = sample_messages()
    order = list(TOPICS)
    out = []
    for i in range(n):
        topic = order[i % 3]
        typ = TOPICS[topic]
        m = dict(s[typ])
        m["header"] = dict(m["header"], stamp_ns=T0 + i * 10_000_000)
        out.append((topic, T0 + i * 10_000_000, encode(typ, m)))
    return out


@pytest.mark.parametrize("summary", [True, False])
def test_reads_every_message_in_order_with_counts(tmp_path, summary):
    m = msgs()
    path = write_mcap(tmp_path / "b_0.mcap", TOPICS, m, summary=summary)
    with open_bag(path) as bag:
        assert isinstance(bag, McapReader)
        assert bag.topics["/odom"].count == 4 and bag.topics["/odom"].type == "nav_msgs/msg/Odometry"
        assert bag.topics["/odom"].first_ns == T0 and bag.topics["/odom"].last_ns == T0 + 90_000_000
        assert bag.start_ns == T0 and bag.end_ns == T0 + 110_000_000
        got = [(r.topic, r.timestamp_ns, r.data) for r in bag.messages()]
        assert got == [(t, ts, bytes(d)) for t, ts, d in m]
        info = bag.first("/cam/camera_info")
        assert info["distortion_model"] == sample_messages()["sensor_msgs/msg/CameraInfo"]["distortion_model"]


def test_overlapping_chunks_and_loose_messages_come_out_in_time_order(tmp_path):
    m = msgs(12)
    # A loose message first, then chunks out of time order -- [6..8], [0..2], [9, 10, 3], [4, 5]:
    # a chunk is opened only once no earlier message can be waiting in another.
    written = [m[11]] + m[6:9] + m[0:3] + [m[9], m[10], m[3]] + m[4:6]
    with open_bag(write_mcap(tmp_path / "b.mcap", TOPICS, written, loose=1)) as bag:
        assert [r.timestamp_ns for r in bag.messages()] == [ts for _, ts, _ in m]
        assert [r.timestamp_ns for r in bag.messages(start_ns=T0 + 35_000_000)] == [ts for _, ts, _ in m[4:]]


def test_windows_and_topics(tmp_path):
    m = msgs(30)
    path = write_mcap(tmp_path / "b.mcap", TOPICS, m, chunk_size=4)
    with open_bag(path) as bag:
        lo, hi = T0 + 55_000_000, T0 + 200_000_000
        got = [(r.topic, r.timestamp_ns) for r in bag.messages(topics=["/odom"], start_ns=lo, end_ns=hi)]
        assert got == [(t, ts) for t, ts, _ in m if t == "/odom" and lo <= ts < hi]
        assert list(bag.messages(topics="/nope")) == []
        assert [r.topic for r in bag.messages(topics="/cam/camera_info")][:1] == ["/cam/camera_info"]


def test_split_bag_directory_merges_files(tmp_path):
    m = msgs(20)
    d = tmp_path / "split"
    d.mkdir()
    write_mcap(d / "split_10.mcap", TOPICS, m[1::2])   # _10 after _2: numeric split order
    write_mcap(d / "split_2.mcap", TOPICS, m[0::2])
    with open_bag(d) as bag:
        assert [p.rsplit("_", 1)[-1] for p in bag.paths] == ["2.mcap", "10.mcap"]
        assert [r.timestamp_ns for r in bag.messages()] == [ts for _, ts, _ in m]
        assert bag.topics["/odom"].count == 7


@pytest.mark.parametrize("statistics,chunk_indexes", [(False, True), (False, False), (True, False)])
def test_a_summary_that_cannot_vouch_for_the_data_is_not_trusted(tmp_path, statistics, chunk_indexes):
    # Statistics and chunk indexes are optional: without them (or with indexes the statistics do
    # not add up to) the summary would make a full file look empty, so the file is scanned.
    m = msgs()
    path = write_mcap(tmp_path / "s.mcap", TOPICS, m, statistics=statistics, chunk_indexes=chunk_indexes)
    with open_bag(path) as bag:
        assert [r.timestamp_ns for r in bag.messages()] == [ts for _, ts, _ in m]
        assert bag.topics["/odom"].count == 4


def test_zstd_chunks(tmp_path):
    pytest.importorskip("zstandard")
    m = msgs()
    with open_bag(write_mcap(tmp_path / "z.mcap", TOPICS, m, compression="zstd")) as bag:
        assert [r.data for r in bag.messages()] == [bytes(d) for _, _, d in m]


def test_refusals(tmp_path, monkeypatch):
    (tmp_path / "empty.mcap").write_bytes(b"")
    with pytest.raises(BagError, match="not an MCAP file"):
        open_bag(tmp_path / "empty.mcap")
    with pytest.raises(BagError, match="only ROS 2 CDR"):
        open_bag(write_mcap(tmp_path / "json.mcap", TOPICS, msgs(), encoding="json"))
    with open_bag(write_mcap(tmp_path / "br.mcap", TOPICS, msgs(), compression_label="brotli")) as bag:
        with pytest.raises(BagError, match="compressed with 'brotli'"):
            list(bag.messages())
    monkeypatch.setitem(__import__("sys").modules, "zstandard", None)
    with open_bag(write_mcap(tmp_path / "zs.mcap", TOPICS, msgs(), compression_label="zstd")) as bag:
        with pytest.raises(BagError, match="pip install zstandard"):
            list(bag.messages())
    bag = open_bag(write_mcap(tmp_path / "ok.mcap", TOPICS, msgs()))
    bag.close()
    with pytest.raises(BagError, match="closed"):
        list(bag.messages())


def test_a_directory_of_neither_kind(tmp_path):
    (tmp_path / "e").mkdir()
    with pytest.raises(BagError, match="no .db3 or .mcap files"):
        open_bag(tmp_path / "e")
