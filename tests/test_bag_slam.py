"""Contract tests for adjustable-speed Bag-to-SLAM mapping engine (ROS 2 .db3 + .pcd + MapRegistry)."""
from __future__ import annotations

import math
import sqlite3
import struct
import time
from pathlib import Path

from fastapi.testclient import TestClient

from motrix_robot_web.app import create_app


def _pack_cdr_string(s: str) -> bytes:
    raw = s.encode("utf-8") + b"\x00"
    return struct.pack("<I", len(raw)) + raw


def _pad4(buf: bytearray) -> None:
    rem = len(buf) % 4
    if rem:
        buf.extend(b"\x00" * (4 - rem))


def _pad8(buf: bytearray) -> None:
    rem = len(buf) % 8
    if rem:
        buf.extend(b"\x00" * (8 - rem))


def _encode_cdr_odom(sec: int, x: float, y: float, yaw: float) -> bytes:
    b = bytearray()
    b.extend(struct.pack("<iI", sec, 0))
    b.extend(_pack_cdr_string("odom"))
    _pad4(b)
    b.extend(_pack_cdr_string("base_link"))
    _pad8(b)
    qz = math.sin(yaw * 0.5)
    qw = math.cos(yaw * 0.5)
    b.extend(struct.pack("<7d", x, y, 0.0, 0.0, 0.0, qz, qw))
    return b"\x00\x01\x00\x00" + bytes(b)


def _encode_cdr_laserscan(sec: int, ranges: list[float]) -> bytes:
    b = bytearray()
    b.extend(struct.pack("<iI", sec, 0))
    b.extend(_pack_cdr_string("laser"))
    _pad4(b)
    n = len(ranges)
    ang_min = -math.pi
    ang_max = math.pi
    ang_inc = (ang_max - ang_min) / max(1, n)
    b.extend(struct.pack("<7fI", ang_min, ang_max, ang_inc, 0.0, 0.1, 0.1, 20.0, n))
    b.extend(struct.pack(f"<{n}f", *ranges))
    return b"\x00\x01\x00\x00" + bytes(b)


def _write_synthetic_ros2_db3(path: Path) -> None:
    con = sqlite3.connect(str(path))
    cur = con.cursor()
    cur.execute("CREATE TABLE topics (id INTEGER PRIMARY KEY, name TEXT, type TEXT, serialization_format TEXT)")
    cur.execute("CREATE TABLE messages (id INTEGER PRIMARY KEY, topic_id INTEGER, timestamp INTEGER, data BLOB)")
    cur.execute("INSERT INTO topics VALUES (1, '/odom', 'nav_msgs/msg/Odometry', 'cdr')")
    cur.execute("INSERT INTO topics VALUES (2, '/scan', 'sensor_msgs/msg/LaserScan', 'cdr')")

    ranges = [3.0] * 72
    for i in range(12):
        ts_ns = (1000 + i) * 1_000_000_000
        x = i * 0.4
        cur.execute("INSERT INTO messages (topic_id, timestamp, data) VALUES (?, ?, ?)", (1, ts_ns, _encode_cdr_odom(1000 + i, x, 0.0, 0.0)))
        cur.execute("INSERT INTO messages (topic_id, timestamp, data) VALUES (?, ?, ?)", (2, ts_ns + 10_000_000, _encode_cdr_laserscan(1000 + i, ranges)))
    con.commit()
    con.close()


def test_bag_slam_ros2_db3_adjustable_speed_and_save_to_registry(tmp_path: Path) -> None:
    app = create_app(data_dir=tmp_path / "data")
    with TestClient(app) as client:
        # 1. Upload synthetic ROS 2 .db3 bag
        db_file = tmp_path / "demo_corridor.db3"
        _write_synthetic_ros2_db3(db_file)
        up = client.post(
            "/api/navigation/bag-slam/upload?filename=demo_corridor.db3",
            content=db_file.read_bytes(),
        )
        assert up.status_code == 200, up.text
        bag_path = up.json()["path"]

        # 2. Discover sources includes uploaded .db3 and built-in .pcd
        srcs = client.get("/api/navigation/bag-slam/sources").json()["sources"]
        assert any(s["name"] == "demo_corridor.db3" for s in srcs)

        # 3. Start mapping at 4x, dynamically bump to 8x mid-run, wait for completion
        st = client.post("/api/navigation/bag-slam/start", json={"source_path": bag_path, "speed": 4.0, "resolution": 0.1})
        assert st.status_code == 200
        assert client.post("/api/navigation/bag-slam/speed", json={"speed": 8.0}).json()["speed"] == 8.0

        final_st = {}
        for _ in range(80):
            final_st = client.get("/api/navigation/bag-slam/status").json()
            if final_st["state"] in ("completed", "error"):
                break
            time.sleep(0.05)
        assert final_st["state"] == "completed", final_st
        assert final_st["frames_done"] == 12
        assert final_st["points_accumulated"] > 200
        assert final_st["has_preview"] is True

        # 4. Live map.png returns valid PNG header
        png_resp = client.get("/api/navigation/bag-slam/map.png")
        assert png_resp.status_code == 200
        assert png_resp.content[:8] == b"\x89PNG\r\n\x1a\n"

        # 5. Save directly to MapRegistry -> immediately appears in self-selectable maps list
        saved = client.post("/api/navigation/bag-slam/save", json={"name": "Corridor Bag SLAM"})
        assert saved.status_code == 200, saved.text
        saved_id = saved.json()["map"]["id"]
        all_maps = client.get("/api/navigation/maps").json()["maps"]
        assert any(m["id"] == saved_id for m in all_maps)
