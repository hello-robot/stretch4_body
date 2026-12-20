"""
Stretch records: the binary on-disk format of stretch_data_collector.

A record is a 16-byte header and a payload, little endian: magic "SR", version u8, kind
u8, payload length u16, Modbus CRC-16 of the payload u16, host wall clock in
microseconds u64. Records are written in chunks (one a second), each behind a 28-byte
chunk header: magic "SC", version u8, 0, payload length u32, first and last record time
u64, record count u32. One file of chunks per UTC day, records-YYYYMMDD.sr, and an index
beside it, records-YYYYMMDD.srx, one 28-byte entry per chunk: first and last time u64,
offset u64, length u32. The .sr file is the record; the index is rebuilt from it after a
crash. Same layout as the lab's Rust reader (stretch_bridge record.rs, dayfile.rs).
"""
import datetime
import glob
import os
import struct

MAGIC = b'SR'
VERSION = 1
HEADER = struct.Struct('<2sBBHHQ')
CHUNK_MAGIC = b'SC'
CHUNK = struct.Struct('<2sBBIQQI')
INDEX = struct.Struct('<QQQI')


def _crc_entry(b):
    for _ in range(8):
        b = (b >> 1) ^ 0xA001 if b & 1 else b >> 1
    return b


_CRC_TABLE = [_crc_entry(b) for b in range(256)]


def crc16_modbus(buf):
    crc = 0xFFFF
    for b in buf:
        crc = (crc >> 8) ^ _CRC_TABLE[(crc ^ b) & 0xFF]
    return crc


def encode(kind, t_us, payload):
    return HEADER.pack(MAGIC, VERSION, kind, len(payload), crc16_modbus(payload), t_us) + payload


def record(kind, t_us, payload):
    """(kind, t_us, payload, encoded): what write_chunk takes, encoded once when made."""
    return kind, t_us, payload, encode(kind, t_us, payload)


def read_all(buf):
    """(kind, t_us, payload) for every whole, valid record in buf, stepping over chunk
    headers and a byte at a time past anything damaged."""
    out = []
    i, n = 0, len(buf)
    while i + HEADER.size <= n:
        if buf[i:i + 2] == CHUNK_MAGIC and i + CHUNK.size <= n:
            i += CHUNK.size
            continue
        magic, version, kind, length, crc, t_us = HEADER.unpack_from(buf, i)
        payload = buf[i + HEADER.size:i + HEADER.size + length]
        if magic == MAGIC and version == VERSION and len(payload) == length and crc16_modbus(payload) == crc:
            out.append((kind, t_us, bytes(payload)))
            i += HEADER.size + length
        else:
            i += 1
    return out


def day_of(t_us):
    return datetime.datetime.fromtimestamp(t_us // 1_000_000, datetime.timezone.utc).strftime('%Y%m%d')


class DayFiles:
    def __init__(self, directory):
        self.dir = directory

    def data_path(self, day):
        return os.path.join(self.dir, 'records-%s.sr' % day)

    def index_path(self, day):
        return os.path.join(self.dir, 'records-%s.srx' % day)

    def write_chunk(self, records):
        """Append one chunk of record() tuples, sorted by time, to the day of the first;
        the data is synced before its index entry is written."""
        if not records:
            return
        first, last = records[0][1], records[-1][1]
        day = day_of(first)
        body = b''.join(r[3] for r in records)
        chunk = CHUNK.pack(CHUNK_MAGIC, 1, 0, len(body), first, last, len(records)) + body
        path = self.data_path(day)
        new = not os.path.exists(path)
        with os.fdopen(os.open(path, os.O_WRONLY | os.O_APPEND | os.O_CREAT, 0o600), 'ab') as f:
            offset = f.seek(0, os.SEEK_END)
            f.write(chunk)
            f.flush()
            os.fdatasync(f.fileno())
        with open(self.index_path(day), 'ab') as f:
            f.write(INDEX.pack(first, last, offset, len(chunk)))
        if new:
            dfd = os.open(self.dir, os.O_RDONLY)
            os.fsync(dfd)
            os.close(dfd)

    def repair(self, day):
        """Cut a torn chunk off the end of a day's data and rebuild its index from the
        chunk headers. Run before appending after a crash or power cut."""
        path = self.data_path(day)
        if not os.path.exists(path):
            return
        entries = []
        size = os.path.getsize(path)
        with open(path, 'r+b') as f:
            offset = 0
            while offset + CHUNK.size <= size:
                f.seek(offset)
                magic, _, _, length, first, last, _ = CHUNK.unpack(f.read(CHUNK.size))
                if magic != CHUNK_MAGIC or offset + CHUNK.size + length > size:
                    break
                entries.append(INDEX.pack(first, last, offset, CHUNK.size + length))
                offset += CHUNK.size + length
            f.truncate(offset)
        with open(self.index_path(day), 'wb') as f:
            f.write(b''.join(entries))

    def read(self, from_us, to_us, kinds=None):
        """Every record between the two times (inclusive), through the indexes."""
        out = []
        day = datetime.datetime.fromtimestamp(from_us // 1_000_000, datetime.timezone.utc).date()
        while day.strftime('%Y%m%d') <= day_of(to_us):
            name = day.strftime('%Y%m%d')
            if os.path.exists(self.index_path(name)):
                with open(self.index_path(name), 'rb') as fi, open(self.data_path(name), 'rb') as fd:
                    for first, last, offset, length in INDEX.iter_unpack(fi.read()):
                        if last < from_us or first > to_us:
                            continue
                        fd.seek(offset)
                        out.extend(r for r in read_all(fd.read(length))
                                   if from_us <= r[1] <= to_us and (kinds is None or r[0] in kinds))
            day += datetime.timedelta(days=1)
        return out

    def trim(self, max_bytes, keep_day):
        """Delete whole days, oldest first, until the store fits max_bytes. keep_day is
        never deleted."""
        days = sorted(p[-11:-3] for p in glob.glob(os.path.join(self.dir, 'records-*.sr')))
        sizes = {d: sum(os.path.getsize(p) for p in (self.data_path(d), self.index_path(d))
                        if os.path.exists(p)) for d in days}
        total = sum(sizes.values())
        for d in days:
            if total <= max_bytes or d == keep_day:
                break
            for p in (self.data_path(d), self.index_path(d)):
                if os.path.exists(p):
                    os.remove(p)
            total -= sizes[d]
