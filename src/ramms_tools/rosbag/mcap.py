"""Read-only access to rosbag2 MCAP bags (``.mcap``), with no MCAP or ROS package.

MCAP is rosbag2's default storage since Iron, and what the fisheye recordings use. A file is the
magic, then records -- ``opcode (u8) | length (u64 LE) | content`` -- then the magic again. The ones
read here (MCAP spec v0):

- **Schema** ``id u16, name str, encoding str, data bytes``: ``name`` is the ROS type
  (``sensor_msgs/msg/CompressedImage``), which is all decoding needs.
- **Channel** ``id u16, schema_id u16, topic str, message_encoding str, metadata map``.
- **Message** ``channel_id u16, sequence u32, log_time u64, publish_time u64, data``: ``log_time``
  is when the recorder received it, the same as a sqlite3 bag's ``timestamp``; ``data`` is the
  same CDR (with its encapsulation header) that :func:`ramms_tools.rosbag.decode` reads.
- **Chunk** ``message_start_time u64, message_end_time u64, uncompressed_size u64,
  uncompressed_crc u32, compression str, records (u64-length bytes)``: a block of records,
  stored as is (``""``) or compressed (``"zstd"``, ``"lz4"``).
- In the summary at the end: **ChunkIndex** (where each chunk is, its time range and which
  channels it holds), **MessageIndex** (``log_time, offset`` per channel per chunk) and
  **Statistics** -- so opening a bag reads the summary and the message indexes, not the data.
  All three are optional: the summary is trusted only when its Statistics' message count is
  what the indexes add up to; otherwise the file is scanned.

Strings are ``u32 length + UTF-8``; maps are ``u32 byte length + entries``. Compressed chunks need
``zstandard`` or ``lz4`` (``pip install 'ramms-tools[bag]'``); stored ones need nothing. A file
without a usable summary (a recording that was cut short) is still read, by scanning it once.
"""

from __future__ import annotations

import heapq
import itertools
import os
import struct
from dataclasses import dataclass, field
from typing import Iterator

from ramms_tools.rosbag.cdr import BagError, decode

__all__ = ["McapReader", "MAGIC"]

MAGIC = b"\x89MCAP0\r\n"

OP_HEADER, OP_FOOTER, OP_SCHEMA, OP_CHANNEL, OP_MESSAGE, OP_CHUNK = 0x01, 0x02, 0x03, 0x04, 0x05, 0x06
OP_MESSAGE_INDEX, OP_CHUNK_INDEX, OP_STATISTICS, OP_DATA_END = 0x07, 0x08, 0x0B, 0x0F

_U16, _U32, _U64 = struct.Struct("<H"), struct.Struct("<I"), struct.Struct("<Q")
_RECORD = struct.Struct("<BQ")
_MESSAGE_HEAD = struct.Struct("<HIQQ")


class _Cursor:
    """Reads MCAP primitives from a bytes-like object."""

    __slots__ = ("buf", "pos")

    def __init__(self, buf, pos=0):
        self.buf, self.pos = buf, pos

    def u16(self):
        v = _U16.unpack_from(self.buf, self.pos)[0]; self.pos += 2; return v

    def u32(self):
        v = _U32.unpack_from(self.buf, self.pos)[0]; self.pos += 4; return v

    def u64(self):
        v = _U64.unpack_from(self.buf, self.pos)[0]; self.pos += 8; return v

    def raw(self, n):
        if self.pos + n > len(self.buf):
            raise BagError("an MCAP record runs past its end")
        v = bytes(self.buf[self.pos:self.pos + n]); self.pos += n; return v

    def string(self):
        return self.raw(self.u32()).decode("utf-8")

    def bytes32(self):
        return self.raw(self.u32())

    def u16_u64_map(self):
        end = self.u32() + self.pos
        out = {}
        while self.pos < end:
            k = self.u16(); out[k] = self.u64()
        return out


@dataclass
class _Channel:
    topic: str
    type: str


@dataclass
class _ChunkRef:
    start_ns: int
    end_ns: int
    offset: int            # of the Chunk record (its opcode)
    length: int            # the whole record
    channels: set
    index_offsets: dict = field(default_factory=dict)  # channel id -> MessageIndex record offset


def _decompress(compression: str, data: bytes, size: int, where: str) -> bytes:
    if compression == "":
        return data
    if compression == "zstd":
        try:
            import zstandard
        except ImportError:
            raise BagError(f"{where} has zstd-compressed chunks: pip install zstandard "
                           "(or 'ramms-tools[bag]')") from None
        return zstandard.ZstdDecompressor().decompress(data, max_output_size=size)
    if compression == "lz4":
        try:
            import lz4.frame
        except ImportError:
            raise BagError(f"{where} has lz4-compressed chunks: pip install lz4 (or 'ramms-tools[bag]')") from None
        return lz4.frame.decompress(data)
    raise BagError(f"{where} has chunks compressed with {compression!r}, which is not read")


class _McapFile:
    """One ``.mcap`` file: its channels, and its chunks from the summary (or from one scan)."""

    def __init__(self, path: str):
        self.path = path
        self.fh = open(path, "rb")
        self.schemas: dict[int, str] = {}
        self.channels: dict[int, _Channel] = {}
        self.chunks: list[_ChunkRef] = []
        self.loose: list[tuple[int, int, int]] = []    # (log_time, offset, channel) of messages outside chunks
        self.counts: dict[int, list] = {}              # channel -> [count, first, last]
        try:
            if self.fh.read(len(MAGIC)) != MAGIC:
                raise BagError(f"{path} is not an MCAP file")
            if not self._read_summary():
                self._scan()
        except BaseException:
            self.close()
            raise

    # ── records ──

    def _record_at(self, offset: int):
        self.fh.seek(offset)
        head = self.fh.read(_RECORD.size)
        if len(head) < _RECORD.size:
            raise BagError(f"{self.path}: a record at {offset} runs past the end of the file")
        op, length = _RECORD.unpack(head)
        body = self.fh.read(length)
        if len(body) < length:
            raise BagError(f"{self.path}: a record at {offset} runs past the end of the file")
        return op, body

    def _schema(self, body):
        c = _Cursor(body); sid = c.u16(); self.schemas[sid] = c.string()

    def _channel(self, body):
        c = _Cursor(body); cid = c.u16(); sid = c.u16(); topic = c.string(); enc = c.string()
        if enc != "cdr":
            raise BagError(f"{self.path}: {topic} is {enc!r}-encoded; only ROS 2 CDR is read")
        self.channels[cid] = _Channel(topic, self.schemas.get(sid, ""))

    def _count(self, cid, t):
        entry = self.counts.get(cid)
        if entry is None:
            self.counts[cid] = [1, t, t]
        else:
            entry[0] += 1
            entry[1] = min(entry[1], t)
            entry[2] = max(entry[2], t)

    # ── the summary: channels, chunk indexes, message indexes ──

    def _read_summary(self) -> bool:
        size = self.fh.seek(0, os.SEEK_END)
        footer_len = _RECORD.size + 8 + 8 + 4
        if size < len(MAGIC) * 2 + footer_len:
            return False
        self.fh.seek(size - len(MAGIC) - footer_len)
        tail = self.fh.read(footer_len + len(MAGIC))
        if tail[-len(MAGIC):] != MAGIC or tail[0] != OP_FOOTER:
            return False   # cut short: no footer
        summary_start = _U64.unpack_from(tail, _RECORD.size)[0]
        if summary_start == 0:
            return False
        footer_at = size - len(MAGIC) - footer_len
        self.fh.seek(summary_start)
        summary = self.fh.read(footer_at - summary_start)
        pos, chunk_indexes, stated_count = 0, [], None
        while pos + _RECORD.size <= len(summary):
            op, length = _RECORD.unpack_from(summary, pos)
            body = memoryview(summary)[pos + _RECORD.size:pos + _RECORD.size + length]
            pos += _RECORD.size + length
            if op == OP_SCHEMA:
                self._schema(body)
            elif op == OP_CHANNEL:
                self._channel(body)
            elif op == OP_CHUNK_INDEX:
                c = _Cursor(body)
                start, end, offset, length_ = c.u64(), c.u64(), c.u64(), c.u64()
                index_offsets = c.u16_u64_map()
                chunk_indexes.append(_ChunkRef(start, end, offset, length_, set(index_offsets), index_offsets))
            elif op == OP_STATISTICS:
                stated_count = _Cursor(body).u64()
        if stated_count is None:
            # The summary's indexes and statistics are optional; without the statistics nothing says
            # the indexes cover every message (a file may have none at all and still hold messages):
            # scan the data instead. rosbag2 always writes them.
            self.schemas, self.channels = {}, {}
            return False
        self.chunks = sorted(chunk_indexes, key=lambda ch: (ch.start_ns, ch.offset))
        # Per-topic counts and time ranges from the message indexes: 16 bytes a message, no message data.
        for chunk in self.chunks:
            for cid, off in chunk.index_offsets.items():
                op, body = self._record_at(off)
                if op != OP_MESSAGE_INDEX:
                    raise BagError(f"{self.path}: the chunk index points at a {op:#x} record, not a message index")
                c = _Cursor(body)
                c.u16()
                end = c.u32() + c.pos
                while c.pos < end:
                    t = c.u64(); c.u64()
                    self._count(cid, t)
        if stated_count != sum(n for n, _, _ in self.counts.values()):
            # Messages outside chunks (allowed, though rosbag2 never writes them), or chunks the
            # summary does not index, are in no index: read the data section once instead, which
            # finds everything.
            self.schemas, self.channels, self.chunks, self.counts = {}, {}, [], {}
            return False
        return True

    # ── no summary: one pass over the data ──

    def _scan(self):
        self.fh.seek(len(MAGIC))
        while True:
            offset = self.fh.tell()
            head = self.fh.read(_RECORD.size)
            if len(head) < _RECORD.size:
                break   # cut short mid-record: keep what was whole
            op, length = _RECORD.unpack(head)
            if op in (OP_FOOTER, OP_DATA_END):
                break
            if op == OP_CHUNK:
                body = self.fh.read(length)
                if len(body) < length:
                    break
                ref = _ChunkRef(0, 0, offset, _RECORD.size + length, set())
                times = []
                for kind, cid, t, _ in self._chunk_records(body, register=True):
                    if kind == OP_MESSAGE:
                        ref.channels.add(cid); times.append(t); self._count(cid, t)
                if times:
                    ref.start_ns, ref.end_ns = min(times), max(times)
                    self.chunks.append(ref)
            elif op in (OP_SCHEMA, OP_CHANNEL, OP_MESSAGE):
                body = self.fh.read(length)
                if len(body) < length:
                    break
                if op == OP_SCHEMA:
                    self._schema(body)
                elif op == OP_CHANNEL:
                    self._channel(body)
                else:
                    cid, _, t, _ = _MESSAGE_HEAD.unpack_from(body)
                    self.loose.append((t, offset, cid)); self._count(cid, t)
            else:
                self.fh.seek(length, os.SEEK_CUR)
        self.chunks.sort(key=lambda ch: (ch.start_ns, ch.offset))

    def _chunk_records(self, body, register=False):
        """(opcode, channel, log_time, data) for each message in a Chunk record's body; registers its
        schemas and channels when ``register`` (a bag without a summary has them only in the chunks)."""
        c = _Cursor(body)
        c.u64(); c.u64(); size = c.u64(); c.u32()
        compression = c.string()
        records = _decompress(compression, c.raw(c.u64()), size, self.path)
        pos = 0
        while pos + _RECORD.size <= len(records):
            op, length = _RECORD.unpack_from(records, pos)
            start = pos + _RECORD.size
            pos = start + length
            if op == OP_MESSAGE:
                cid, _, t, _ = _MESSAGE_HEAD.unpack_from(records, start)
                yield OP_MESSAGE, cid, t, records[start + _MESSAGE_HEAD.size:pos]
            elif register and op == OP_SCHEMA:
                self._schema(memoryview(records)[start:pos])
            elif register and op == OP_CHANNEL:
                self._channel(memoryview(records)[start:pos])

    def read_chunk(self, ref: _ChunkRef):
        op, body = self._record_at(ref.offset)
        if op != OP_CHUNK:
            raise BagError(f"{self.path}: expected a chunk at {ref.offset}, found a {op:#x} record")
        return [(t, cid, data) for _, cid, t, data in self._chunk_records(body, register=not self.channels)]

    def read_loose(self, offset):
        op, body = self._record_at(offset)
        cid, _, t, _ = _MESSAGE_HEAD.unpack_from(body)
        return t, cid, body[_MESSAGE_HEAD.size:]

    def close(self):
        if self.fh:
            self.fh.close()
            self.fh = None


class McapReader:
    """A rosbag2 MCAP bag of one or more ``.mcap`` files, read in log-time order.

    The same interface as :class:`ramms_tools.rosbag.BagReader` (``topics``, ``start_ns``,
    ``end_ns``, ``duration_s``, ``messages``, ``decode``, ``first``, ``close``), so a player or a
    tool takes either. Usually made by :func:`ramms_tools.rosbag.open_bag`.
    """

    def __init__(self, paths):
        from ramms_tools.rosbag.reader import TopicInfo
        self.paths = [os.fspath(p) for p in paths]
        self._files: list[_McapFile] = []
        self._closed = False
        try:
            for p in self.paths:
                self._files.append(_McapFile(p))
        except BaseException:
            self.close()
            raise
        acc: dict[str, list] = {}
        for f in self._files:
            for cid, ch in f.channels.items():
                n, lo, hi = f.counts.get(cid, (0, None, None))
                entry = acc.setdefault(ch.topic, [ch.type, 0, None, None])
                if entry[0] != ch.type:
                    raise BagError(f"topic {ch.topic} is {entry[0]} in one file and {ch.type} in {f.path}")
                entry[1] += n
                if n:
                    entry[2] = lo if entry[2] is None else min(entry[2], lo)
                    entry[3] = hi if entry[3] is None else max(entry[3], hi)
        self.topics = {name: TopicInfo(name, typ, n, lo or 0, hi or 0) for name, (typ, n, lo, hi) in sorted(acc.items())}
        live = [t for t in self.topics.values() if t.count]
        self.start_ns = min((t.first_ns for t in live), default=0)
        self.end_ns = max((t.last_ns for t in live), default=0)
        self.duration_s = (self.end_ns - self.start_ns) / 1e9

    def messages(self, topics=None, start_ns=None, end_ns=None):
        """Yield :class:`RawMessage` s in log-time order, as :meth:`BagReader.messages` does
        (*start_ns* inclusive, *end_ns* exclusive, unknown topic names ignored).

        Chunks are opened only when the next message could come from them -- a chunk whose time
        range starts after the message at hand waits -- so chunks that overlap in time still come
        out in order, and starting late, or a few topics, skips the rest of the file."""
        self._check_open()
        if isinstance(topics, str):
            topics = (topics,)
        wanted = None if topics is None else set(topics)
        streams = [self._file_messages(f, wanted, start_ns, end_ns) for f in self._files]
        from operator import attrgetter
        return streams[0] if len(streams) == 1 else heapq.merge(*streams, key=attrgetter("timestamp_ns"))

    def _file_messages(self, f: _McapFile, wanted, start_ns, end_ns) -> Iterator:
        from ramms_tools.rosbag.reader import RawMessage
        ids = None if wanted is None else {cid for cid, ch in f.channels.items() if ch.topic in wanted}
        lo = -1 if start_ns is None else int(start_ns)
        hi = None if end_ns is None else int(end_ns)
        order = itertools.count()
        heap = []   # (time, order, kind, payload): kind 0 = a chunk to open, 1 = a message
        for ref in f.chunks:
            if ids is not None and ref.channels and not (ref.channels & ids):
                continue
            if ref.end_ns < lo or (hi is not None and ref.start_ns >= hi):
                continue
            heapq.heappush(heap, (ref.start_ns, next(order), 0, ref))
        for t, off, cid in f.loose:
            if (ids is None or cid in ids) and t >= lo and (hi is None or t < hi):
                heapq.heappush(heap, (t, next(order), 2, off))
        while heap:
            if f.fh is None:
                raise BagError("the bag is closed")
            t, _, kind, payload = heapq.heappop(heap)
            if kind == 0:
                for mt, cid, data in sorted(f.read_chunk(payload), key=lambda m: m[0]):
                    if (ids is None or cid in ids) and mt >= lo and (hi is None or mt < hi):
                        heapq.heappush(heap, (mt, next(order), 1, (cid, data)))
                continue
            if kind == 2:
                t, cid, data = f.read_loose(payload)
            else:
                cid, data = payload
            ch = f.channels.get(cid)
            if ch is None:
                raise BagError(f"{f.path}: a message is on channel {cid}, which the file never defines")
            yield RawMessage(ch.topic, ch.type, t, bytes(data))

    def decode(self, raw, keep_data: bool = True) -> dict:
        return decode(raw.type, raw.data, keep_data)

    def first(self, topic: str):
        it = self.messages(topics=(topic,))
        try:
            raw = next(it, None)
        finally:
            it.close()
        return None if raw is None else self.decode(raw)

    def _check_open(self):
        if self._closed:
            raise BagError("the bag is closed")

    def close(self):
        self._closed = True
        for f in self._files:
            f.close()

    def __enter__(self):
        return self

    def __exit__(self, *exc):
        self.close()

    def __repr__(self):
        return f"McapReader({len(self.paths)} file(s), {len(self.topics)} topics, {self.duration_s:.3f} s)"
