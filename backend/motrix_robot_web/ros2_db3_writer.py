"""Zero-dependency ROS 2 rosbag2 SQLite3 (`.db3`) writer with CDR serializers.

Used by the MotrixSim 1.0 simulated-mapping worker to record a standard ROS 2 bag
(`sensor_msgs/msg/PointCloud2`, `sensor_msgs/msg/Imu`, `nav_msgs/msg/Odometry`) while
it streams live sensor data into the native Robust-SLAM LIO runner. The resulting bag
can be replayed offline by `robust_lio_bag_runner`, `ros2 bag play`, or the Web
Bag-SLAM panel without any ROS 2 runtime dependency (stdlib `sqlite3` + `struct` only).
"""

from __future__ import annotations

import math
import sqlite3
import struct
from pathlib import Path

# sensor_msgs/msg/PointField datatypes
PF_FLOAT32 = 7
PF_FLOAT64 = 8

_QOS_SENSOR = (
    "- history: 3\n  depth: 0\n  reliability: 2\n  durability: 2\n"
    "  deadline:\n    sec: 2147483647\n    nsec: 4294967295\n"
    "  lifespan:\n    sec: 2147483647\n    nsec: 4294967295\n"
    "  liveliness: 1\n  liveliness_lease_duration:\n    sec: 2147483647\n    nsec: 4294967295\n"
    "  avoid_ros_namespace_conventions: false"
)


class CdrWriter:
    """Little-endian XCDR1 (CDR_LE) serializer; alignment is relative to the 4-byte encapsulation header."""

    def __init__(self) -> None:
        self.buf = bytearray(b"\x00\x01\x00\x00")

    def _align(self, n: int) -> None:
        rem = (len(self.buf) - 4) % n
        if rem:
            self.buf.extend(b"\x00" * (n - rem))

    def u8(self, v: int) -> None:
        self.buf.append(int(v) & 0xFF)

    def u32(self, v: int) -> None:
        self._align(4)
        self.buf.extend(struct.pack("<I", int(v)))

    def i32(self, v: int) -> None:
        self._align(4)
        self.buf.extend(struct.pack("<i", int(v)))

    def f64(self, v: float) -> None:
        self._align(8)
        self.buf.extend(struct.pack("<d", float(v)))

    def f64s(self, vals) -> None:
        self._align(8)
        self.buf.extend(struct.pack(f"<{len(vals)}d", *[float(x) for x in vals]))

    def string(self, s: str) -> None:
        raw = s.encode("utf-8") + b"\x00"
        self.u32(len(raw))
        self.buf.extend(raw)

    def raw_bytes_seq(self, data: bytes) -> None:
        self.u32(len(data))
        self.buf.extend(data)

    def header(self, t_s: float, frame_id: str) -> None:
        sec = int(math.floor(t_s))
        nsec = int(round((t_s - sec) * 1e9))
        if nsec >= 1_000_000_000:
            sec += 1
            nsec -= 1_000_000_000
        self.i32(sec)
        self.u32(nsec)
        self.string(frame_id)

    def bytes(self) -> bytes:
        return bytes(self.buf)


def encode_pointcloud2(
    t_s: float,
    frame_id: str,
    point_bytes: bytes,
    n_points: int,
    fields: tuple[tuple[str, int, int], ...] = (
        ("x", 0, PF_FLOAT32),
        ("y", 4, PF_FLOAT32),
        ("z", 8, PF_FLOAT32),
        ("intensity", 12, PF_FLOAT32),
        ("offset_time", 16, PF_FLOAT32),
    ),
    point_step: int = 20,
) -> bytes:
    """Serialize an unorganized (height=1) `sensor_msgs/msg/PointCloud2` from packed little-endian rows."""
    if len(point_bytes) != n_points * point_step:
        raise ValueError(f"point_bytes length {len(point_bytes)} != {n_points} * {point_step}")
    w = CdrWriter()
    w.header(t_s, frame_id)
    w.u32(1)  # height
    w.u32(n_points)  # width
    w.u32(len(fields))
    for name, offset, dtype in fields:
        w.string(name)
        w.u32(offset)
        w.u8(dtype)
        w.u32(1)  # count
    w.u8(0)  # is_bigendian
    w.u32(point_step)
    w.u32(point_step * n_points)  # row_step
    w.raw_bytes_seq(point_bytes)
    w.u8(1)  # is_dense
    return w.bytes()


def encode_imu(t_s: float, frame_id: str, gyro, acc, orientation=(0.0, 0.0, 0.0, 1.0)) -> bytes:
    """Serialize `sensor_msgs/msg/Imu` (orientation xyzw, angular_velocity rad/s, linear_acceleration)."""
    w = CdrWriter()
    w.header(t_s, frame_id)
    w.f64s(orientation)
    w.f64s([-1.0] + [0.0] * 8)  # orientation unknown
    w.f64s(gyro)
    w.f64s([0.0] * 9)
    w.f64s(acc)
    w.f64s([0.0] * 9)
    return w.bytes()


def encode_odometry(t_s: float, frame_id: str, child_frame_id: str, pos, quat_xyzw, lin=(0.0, 0.0, 0.0), ang=(0.0, 0.0, 0.0)) -> bytes:
    """Serialize `nav_msgs/msg/Odometry` (used for simulator ground-truth trajectory)."""
    w = CdrWriter()
    w.header(t_s, frame_id)
    w.string(child_frame_id)
    w.f64s(pos)
    w.f64s(quat_xyzw)
    w.f64s([0.0] * 36)
    w.f64s(lin)
    w.f64s(ang)
    w.f64s([0.0] * 36)
    return w.bytes()


class Ros2Db3Writer:
    """Minimal rosbag2 `sqlite3` storage writer (schema compatible with ROS 2 Humble+ readers)."""

    def __init__(self, path: str | Path, ros_distro: str = "humble", batch_size: int = 200) -> None:
        self.path = Path(path)
        self.path.parent.mkdir(parents=True, exist_ok=True)
        if self.path.exists():
            self.path.unlink()
        self.con = sqlite3.connect(str(self.path))
        self.con.execute("PRAGMA journal_mode=WAL")
        self.con.execute("PRAGMA synchronous=NORMAL")
        self.con.executescript(
            """
            CREATE TABLE schema(schema_version INTEGER PRIMARY KEY, ros_distro TEXT NOT NULL);
            CREATE TABLE metadata(id INTEGER PRIMARY KEY, metadata_version INTEGER NOT NULL, metadata TEXT NOT NULL);
            CREATE TABLE topics(id INTEGER PRIMARY KEY, name TEXT NOT NULL, type TEXT NOT NULL,
                                serialization_format TEXT NOT NULL, offered_qos_profiles TEXT NOT NULL);
            CREATE TABLE messages(id INTEGER PRIMARY KEY, topic_id INTEGER NOT NULL,
                                  timestamp INTEGER NOT NULL, data BLOB NOT NULL);
            CREATE INDEX timestamp_idx ON messages (timestamp ASC);
            """
        )
        self.con.execute("INSERT INTO schema(schema_version, ros_distro) VALUES (3, ?)", (ros_distro,))
        self._topics: dict[str, int] = {}
        self._pending: list[tuple[int, int, bytes]] = []
        self._batch = max(1, int(batch_size))
        self.message_count = 0
        self.bytes_written = 0
        self.t_min_ns: int | None = None
        self.t_max_ns: int | None = None
        self._closed = False

    def add_topic(self, name: str, msg_type: str) -> int:
        if name in self._topics:
            return self._topics[name]
        cur = self.con.execute(
            "INSERT INTO topics(name, type, serialization_format, offered_qos_profiles) VALUES (?, ?, 'cdr', ?)",
            (name, msg_type, _QOS_SENSOR),
        )
        tid = int(cur.lastrowid)
        self._topics[name] = tid
        return tid

    def write(self, topic: str, t_s: float, data: bytes) -> None:
        if self._closed:
            return
        tid = self._topics[topic]
        ts_ns = int(round(float(t_s) * 1e9))
        self._pending.append((tid, ts_ns, data))
        self.message_count += 1
        self.bytes_written += len(data)
        self.t_min_ns = ts_ns if self.t_min_ns is None else min(self.t_min_ns, ts_ns)
        self.t_max_ns = ts_ns if self.t_max_ns is None else max(self.t_max_ns, ts_ns)
        if len(self._pending) >= self._batch:
            self.flush()

    def flush(self) -> None:
        if self._pending and not self._closed:
            self.con.executemany("INSERT INTO messages(topic_id, timestamp, data) VALUES (?, ?, ?)", self._pending)
            self.con.commit()
            self._pending.clear()

    def close(self) -> None:
        if self._closed:
            return
        self.flush()
        try:
            self.con.execute("PRAGMA wal_checkpoint(TRUNCATE)")
            self.con.execute("PRAGMA journal_mode=DELETE")
        except sqlite3.Error:
            pass
        self.con.close()
        self._closed = True

    @property
    def duration_s(self) -> float:
        if self.t_min_ns is None or self.t_max_ns is None:
            return 0.0
        return (self.t_max_ns - self.t_min_ns) * 1e-9
