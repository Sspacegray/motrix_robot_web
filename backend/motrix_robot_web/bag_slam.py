"""Live Adjustable-Speed Bag-to-SLAM Mapping Engine (ROS 2 .db3 / .mcap / .pcd).

Zero-external-ROS-dependency progressive SLAM mapper for `motrix_robot_web`:
  - Discovers local & uploaded `.db3` (ROS 2 SQLite), `.mcap`, and `.pcd` LiDAR sources.
  - Parses real ROS 2 `.db3` CDR `sensor_msgs/msg/LaserScan`, `sensor_msgs/msg/PointCloud2`,
    and `nav_msgs/msg/Odometry` / `geometry_msgs/msg/PoseStamped` topics directly via stdlib `sqlite3`.
  - Also supports progressive sensor-sweep SLAM replay of `.pcd` LiDAR datasets so users
    can inspect & tune mapping resolution / speed (`0.5x`–`8x`) immediately.
  - Dynamically adjusts playback speed (`0.25x`–`10.0x`) mid-run, streams live evolving
    2D occupancy PNG (`map.png`) with trajectory overlay, and persists finished maps + 3D `.pcd`
    directly into `MapRegistry` for immediate selection in Navigation.
"""

from __future__ import annotations

import math
import sqlite3
import struct
import threading
import time
import zlib
from dataclasses import dataclass, field
from pathlib import Path
from typing import Any

from .map_registry import MapRegistry, encode_png_gray, parse_pcd_xyz


def _png_chunk(tag: bytes, payload: bytes) -> bytes:
    crc = zlib.crc32(tag + payload) & 0xFFFFFFFF
    return struct.pack(">I", len(payload)) + tag + payload + struct.pack(">I", crc)


def encode_png_rgb(width: int, height: int, rgb: bytes | bytearray) -> bytes:
    """Pure-Python 8-bit RGB PNG encoder (color type 2) for live SLAM trajectory preview."""
    if width <= 0 or height <= 0 or len(rgb) != width * height * 3:
        raise ValueError(f"Invalid RGB buffer: {width}x{height}, len={len(rgb)}")
    sig = b"\x89PNG\r\n\x1a\n"
    ihdr = struct.pack(">IIBBBBB", width, height, 8, 2, 0, 0, 0)
    stride = width * 3
    raw = bytearray()
    mv = memoryview(rgb)
    for y in range(height):
        raw.append(0)
        off = y * stride
        raw.extend(mv[off : off + stride])
    idat = zlib.compress(bytes(raw), level=4)
    return sig + _png_chunk(b"IHDR", ihdr) + _png_chunk(b"IDAT", idat) + _png_chunk(b"IEND", b"")


def encode_binary_pcd_xyz(points: list[tuple[float, float, float]]) -> bytes:
    """Encode finite (x, y, z) points into standard uncompressed binary `.pcd`."""
    n = len(points)
    header = (
        "# .PCD v0.7 - Point Cloud Data file format\n"
        "VERSION 0.7\n"
        "FIELDS x y z\n"
        "SIZE 4 4 4\n"
        "TYPE F F F\n"
        "COUNT 1 1 1\n"
        f"WIDTH {n}\n"
        "HEIGHT 1\n"
        "VIEWPOINT 0 0 0 1 0 0 0\n"
        f"POINTS {n}\n"
        "DATA binary\n"
    ).encode("ascii")
    buf = bytearray(header)
    pack = struct.Struct("<fff").pack
    for x, y, z in points:
        buf.extend(pack(float(x), float(y), float(z)))
    return bytes(buf)


@dataclass
class ScanFrame:
    t_s: float
    pose_x: float
    pose_y: float
    pose_yaw: float
    # World-frame 3D hit points for this scan tick
    world_pts: list[tuple[float, float, float]] = field(default_factory=list)


# ---------------------------------------------------------------------------
# Lightweight CDR Decoders for ROS 2 .db3 bags (Odometry, PoseStamped, LaserScan, PointCloud2)
# ---------------------------------------------------------------------------

class _CdrReader:
    def __init__(self, data: bytes) -> None:
        if len(data) < 4:
            raise ValueError("CDR payload too short")
        # Bytes 0..1: encapsulation kind (0x00 0x01 = CDR_LE, 0x00 0x00 = CDR_BE)
        self.le = data[1] == 1
        self.endian = "<" if self.le else ">"
        self.buf = memoryview(data)[4:]
        self.pos = 0

    def align(self, n: int) -> None:
        rem = self.pos % n
        if rem:
            self.pos += n - rem

    def read_u32(self) -> int:
        self.align(4)
        v = struct.unpack_from(self.endian + "I", self.buf, self.pos)[0]
        self.pos += 4
        return int(v)

    def read_i32(self) -> int:
        self.align(4)
        v = struct.unpack_from(self.endian + "i", self.buf, self.pos)[0]
        self.pos += 4
        return int(v)

    def read_f32(self) -> float:
        self.align(4)
        v = struct.unpack_from(self.endian + "f", self.buf, self.pos)[0]
        self.pos += 4
        return float(v)

    def read_f64(self) -> float:
        self.align(8)
        v = struct.unpack_from(self.endian + "d", self.buf, self.pos)[0]
        self.pos += 8
        return float(v)

    def read_u8(self) -> int:
        v = self.buf[self.pos]
        self.pos += 1
        return int(v)

    def read_string(self) -> str:
        length = self.read_u32()
        raw = bytes(self.buf[self.pos : self.pos + length])
        self.pos += length
        return raw.rstrip(b"\x00").decode("utf-8", errors="ignore")

    def skip_header(self) -> float:
        sec = self.read_i32()
        nsec = self.read_u32()
        _frame = self.read_string()
        return float(sec) + float(nsec) * 1e-9


def _decode_odom_or_pose(raw: bytes, is_odom: bool) -> tuple[float, float, float, float] | None:
    try:
        r = _CdrReader(raw)
        t_s = r.skip_header()
        if is_odom:
            _child = r.read_string()
        x = r.read_f64()
        y = r.read_f64()
        _z = r.read_f64()
        qx = r.read_f64()
        qy = r.read_f64()
        qz = r.read_f64()
        qw = r.read_f64()
        yaw = math.atan2(2.0 * (qw * qz + qx * qy), 1.0 - 2.0 * (qy * qy + qz * qz))
        if all(math.isfinite(v) for v in (x, y, yaw)):
            return t_s, x, y, yaw
    except Exception:
        return None
    return None


def _decode_laserscan_local(raw: bytes) -> tuple[float, list[tuple[float, float, float]]] | None:
    try:
        r = _CdrReader(raw)
        t_s = r.skip_header()
        ang_min = r.read_f32()
        _ang_max = r.read_f32()
        ang_inc = r.read_f32()
        _time_inc = r.read_f32()
        _scan_t = r.read_f32()
        r_min = max(0.05, r.read_f32())
        r_max = min(60.0, r.read_f32())
        n_ranges = r.read_u32()
        if n_ranges <= 0 or n_ranges > 20000:
            return None
        r.align(4)
        fmt = r.endian + f"{n_ranges}f"
        ranges = struct.unpack_from(fmt, r.buf, r.pos)
        pts: list[tuple[float, float, float]] = []
        step = max(1, n_ranges // 360)
        for i in range(0, n_ranges, step):
            dist = ranges[i]
            if math.isfinite(dist) and r_min <= dist <= r_max:
                ang = ang_min + i * ang_inc
                pts.append((dist * math.cos(ang), dist * math.sin(ang), 0.35))
        return t_s, pts
    except Exception:
        return None


def _decode_pointcloud2_local(raw: bytes, max_pts: int = 1200) -> tuple[float, list[tuple[float, float, float]]] | None:
    try:
        r = _CdrReader(raw)
        t_s = r.skip_header()
        height = r.read_u32()
        width = r.read_u32()
        n_fields = r.read_u32()
        offsets: dict[str, tuple[int, int]] = {}
        for _ in range(n_fields):
            fname = r.read_string()
            foff = r.read_u32()
            fdt = r.read_u8()
            _fcnt = r.read_u32()
            offsets[fname.lower()] = (foff, fdt)
        if "x" not in offsets or "y" not in offsets or "z" not in offsets:
            return None
        is_big = bool(r.read_u8())
        point_step = r.read_u32()
        _row_step = r.read_u32()
        data_len = r.read_u32()
        if point_step < 12 or data_len < point_step:
            return None
        payload = bytes(r.buf[r.pos : r.pos + data_len])
        n_total = min(height * width, data_len // point_step)
        if n_total <= 0:
            return None
        stride = max(1, n_total // max_pts)
        p_end = ">" if is_big else "<"
        ox, _ = offsets["x"]
        oy, _ = offsets["y"]
        oz, _ = offsets["z"]
        pts: list[tuple[float, float, float]] = []
        for i in range(0, n_total, stride):
            base = i * point_step
            x = struct.unpack_from(p_end + "f", payload, base + ox)[0]
            y = struct.unpack_from(p_end + "f", payload, base + oy)[0]
            z = struct.unpack_from(p_end + "f", payload, base + oz)[0]
            if math.isfinite(x) and math.isfinite(y) and math.isfinite(z) and (x * x + y * y) <= 1600.0:
                pts.append((float(x), float(y), float(z)))
        return t_s, pts
    except Exception:
        return None


def load_frames_from_ros2_db3(db_path: Path, max_frames: int = 240) -> tuple[list[ScanFrame], dict[str, Any]]:
    """Extract time-ordered SLAM scan frames from a ROS 2 `.db3` SQLite bag."""
    con = sqlite3.connect(f"file:{db_path}?mode=ro", uri=True)
    try:
        cur = con.cursor()
        topics = {int(tid): (str(name), str(ttype)) for tid, name, ttype in cur.execute("SELECT id, name, type FROM topics")}
        odom_tids = {tid for tid, (_, tt) in topics.items() if "Odometry" in tt or "PoseStamped" in tt}
        scan_tids = {tid for tid, (_, tt) in topics.items() if "LaserScan" in tt or "PointCloud2" in tt}
        if not scan_tids:
            raise ValueError(f"Bag 中未检测到 LaserScan 或 PointCloud2 话题（可用话题: {[v[0] for v in topics.values()]}）")

        poses: list[tuple[float, float, float, float]] = []
        if odom_tids:
            placeholders = ",".join("?" for _ in odom_tids)
            for tid, ts_ns, raw in cur.execute(
                f"SELECT topic_id, timestamp, data FROM messages WHERE topic_id IN ({placeholders}) ORDER BY timestamp ASC",
                tuple(odom_tids),
            ):
                is_odom = "Odometry" in topics[tid][1]
                dec = _decode_odom_or_pose(raw, is_odom=is_odom)
                if dec is not None:
                    poses.append((float(ts_ns) * 1e-9, dec[1], dec[2], dec[3]))

        placeholders = ",".join("?" for _ in scan_tids)
        scan_rows = cur.execute(
            f"SELECT topic_id, timestamp, data FROM messages WHERE topic_id IN ({placeholders}) ORDER BY timestamp ASC",
            tuple(scan_tids),
        ).fetchall()
    finally:
        con.close()

    if not scan_rows:
        raise ValueError("Bag 中 LiDAR/LaserScan 话题无有效消息帧")

    step = max(1, len(scan_rows) // max_frames)
    sampled = scan_rows[::step]
    t0_ns = int(sampled[0][1])
    frames: list[ScanFrame] = []
    pose_idx = 0

    for tid, ts_ns, raw in sampled:
        t_abs = float(ts_ns) * 1e-9
        t_rel = max(0.0, float(ts_ns - t0_ns) * 1e-9)
        while pose_idx + 1 < len(poses) and poses[pose_idx + 1][0] <= t_abs:
            pose_idx += 1
        if poses:
            _, px, py, pyaw = poses[pose_idx]
        else:
            px, py, pyaw = 0.0, 0.0, 0.0

        ttype = topics[tid][1]
        dec_scan = _decode_laserscan_local(raw) if "LaserScan" in ttype else _decode_pointcloud2_local(raw)
        if dec_scan is None:
            continue
        _, local_pts = dec_scan
        c, s = math.cos(pyaw), math.sin(pyaw)
        wpts = [(px + c * lx - s * ly, py + s * lx + c * ly, lz) for lx, ly, lz in local_pts]
        frames.append(ScanFrame(t_s=t_rel, pose_x=px, pose_y=py, pose_yaw=pyaw, world_pts=wpts))

    if not frames:
        raise ValueError("未能从 Bag 中解码出有效 LiDAR 扫描点")
    return frames, {"format": "ros2_db3", "topics": [v[0] for v in topics.values()], "raw_scans": len(scan_rows)}


def load_frames_from_pcd_sweep(pcd_path: Path, n_frames: int = 90) -> tuple[list[ScanFrame], dict[str, Any]]:
    """Build a realistic progressive LiDAR SLAM exploration replay from any `.pcd` map/scan."""
    parsed = parse_pcd_xyz(pcd_path.read_bytes(), max_sample_points=140_000)
    xs, ys, zs = parsed["xs"], parsed["ys"], parsed["zs"]
    if not xs:
        raise ValueError("PCD 无有效点云")

    min_x, max_x = min(xs), max(xs)
    min_y, max_y = min(ys), max(ys)
    span_x = max(1.0, max_x - min_x)
    span_y = max(1.0, max_y - min_y)
    # Sort points along primary spatial axis so progressive SLAM sweeps smoothly across the environment
    use_x = span_x >= span_y
    n = len(xs)
    order = sorted(range(n), key=(lambda i: xs[i]) if use_x else (lambda i: ys[i]))
    chunk_sz = max(1, n // max(10, n_frames))
    duration_s = 30.0  # nominal 30s 1x SLAM run (3.75s at 8x, 60s at 0.5x)

    frames: list[ScanFrame] = []
    prev_px, prev_py = 0.0, 0.0
    total_chunks = max(1, (n + chunk_sz - 1) // chunk_sz)
    for ci in range(total_chunks):
        idxs = order[ci * chunk_sz : (ci + 1) * chunk_sz]
        if not idxs:
            continue
        pts = [(xs[i], ys[i], zs[i]) for i in idxs]
        # Robot sensor pose tracks local chunk centroid (smoothly sweeping corridor)
        px = sum(p[0] for p in pts) / len(pts)
        py = sum(p[1] for p in pts) / len(pts)
        yaw = math.atan2(py - prev_py, px - prev_px) if ci > 0 else 0.0
        prev_px, prev_py = px, py
        t_s = (ci / max(1, total_chunks - 1)) * duration_s
        frames.append(ScanFrame(t_s=t_s, pose_x=px, pose_y=py, pose_yaw=yaw, world_pts=pts))

    return frames, {
        "format": "pcd_slam_replay",
        "point_count": parsed["point_count"],
        "sampled_count": parsed["sampled_count"],
    }


def _load_frames_auto(source_path: Path) -> tuple[list[ScanFrame], dict[str, Any]]:
    ext = source_path.suffix.lower()
    if source_path.is_dir():
        db3s = sorted(source_path.glob("*.db3"))
        if db3s:
            return load_frames_from_ros2_db3(db3s[0])
        pcds = sorted(source_path.glob("*.pcd"))
        if pcds:
            return load_frames_from_pcd_sweep(pcds[0])
        raise ValueError(f"目录 {source_path.name} 中未找到 .db3 或 .pcd 文件")
    if ext == ".db3":
        return load_frames_from_ros2_db3(source_path)
    if ext == ".pcd":
        return load_frames_from_pcd_sweep(source_path)
    if ext == ".mcap":
        # Lightweight check: if mcap lacks PointCloud2/LaserScan schema, explain clearly
        head = source_path.read_bytes()[:262144]
        if b"PointCloud2" not in head and b"LaserScan" not in head:
            raise ValueError(
                "该 .mcap 文件未包含 LaserScan/PointCloud2 激光雷达话题（可能是机械臂采数 MCAP）；请上传含雷达话题的 ROS 2 .db3 / .mcap 或选择下方 .pcd 点云集进行建图。"
            )
        raise ValueError("当前轻量解析器优先支持 ROS 2 .db3 与 .pcd；请使用 .db3 或先将雷达 .mcap 转为 .db3/.pcd")
    raise ValueError(f"不支持的建图源格式 '{ext}'（支持 .db3 / .pcd / .mcap）")


class BagSlamEngine:
    """Thread-safe adjustable-speed progressive Bag-to-SLAM mapping runner."""

    def __init__(self, frontend_dir: Path, data_dir: Path, maps: MapRegistry) -> None:
        self.frontend_dir = frontend_dir
        self.data_dir = data_dir
        self.bags_dir = data_dir / "bags"
        self.bags_dir.mkdir(parents=True, exist_ok=True)
        self.maps = maps

        self._lock = threading.RLock()
        self._stop_evt = threading.Event()
        self._pause_evt = threading.Event()
        self._worker: threading.Thread | None = None

        self._state = "idle"  # idle | loading | running | paused | completed | error
        self._source_path = ""
        self._source_name = ""
        self._source_format = ""
        self._speed = 1.0
        self._resolution = 0.05
        self._z_min = 0.15
        self._z_max = 2.10
        self._frames_done = 0
        self._frames_total = 0
        self._sim_time_s = 0.0
        self._sim_duration_s = 0.0
        self._points_accumulated = 0
        self._current_pose = {"x": 0.0, "y": 0.0, "yaw": 0.0}
        self._trajectory: list[tuple[float, float]] = []
        self._last_error = ""

        # Live occupancy grid state
        self._grid_w = 0
        self._grid_h = 0
        self._origin_x = 0.0
        self._origin_y = 0.0
        self._grid_gray = bytearray()
        self._preview_png = b""
        self._accum_pts: list[tuple[float, float, float]] = []

    def list_sources(self) -> list[dict[str, Any]]:
        """Discover available ROS 2 bags (.db3/.mcap) and LiDAR .pcd datasets on host."""
        items: list[dict[str, Any]] = []
        seen: set[str] = set()

        def _add(p: Path, category: str) -> None:
            try:
                rp = str(p.resolve())
            except Exception:
                return
            if rp in seen or not p.exists():
                return
            seen.add(rp)
            sz_mb = round(p.stat().st_size / (1024 * 1024), 2) if p.is_file() else 0.0
            items.append(
                {
                    "id": p.stem,
                    "name": p.name,
                    "path": rp,
                    "format": p.suffix.lower().lstrip(".") or "ros2_bag_dir",
                    "category": category,
                    "size_mb": sz_mb,
                }
            )

        # 1. User-uploaded bags
        for ext in ("*.db3", "*.mcap", "*.pcd"):
            for p in sorted(self.bags_dir.glob(ext)):
                _add(p, "uploaded")

        # 2. Built-in project LiDAR PCDs
        builtin_maps_dir = self.frontend_dir / "assets" / "maps"
        if builtin_maps_dir.exists():
            for p in sorted(builtin_maps_dir.rglob("*.pcd")):
                _add(p, "builtin_lidar")

        # 3. Lab SLAM maps / bags on omah (if present on host)
        for extra_dir, cat in (
            (Path("/home/omah/Work/motrixsim_slam_nav_lab/maps"), "lab_slam_maps"),
            (Path("/home/omah/Work/motrixsim_slam_nav_lab/results"), "lab_slam_results"),
        ):
            if extra_dir.exists():
                for ext in ("*.db3", "*.pcd"):
                    for p in sorted(extra_dir.rglob(ext)):
                        if p.name.endswith("_ground.pcd") or p.name.endswith("_obstacle.pcd"):
                            continue
                        _add(p, cat)

        return items[:60]

    def save_uploaded_bag(self, filename: str, raw_bytes: bytes) -> dict[str, Any]:
        if not raw_bytes:
            raise ValueError("上传文件为空")
        safe_name = Path(filename or "upload.db3").name
        ext = Path(safe_name).suffix.lower()
        if ext not in (".db3", ".mcap", ".pcd"):
            raise ValueError(f"仅支持上传 .db3 (ROS 2 Bag) / .mcap / .pcd 文件，收到 '{ext}'")
        out_path = self.bags_dir / safe_name
        out_path.write_bytes(raw_bytes)
        return {
            "ok": True,
            "name": safe_name,
            "path": str(out_path.resolve()),
            "format": ext.lstrip("."),
            "size_mb": round(len(raw_bytes) / (1024 * 1024), 2),
        }

    def start(
        self,
        source_path: str,
        speed: float = 1.0,
        resolution: float = 0.05,
        z_min: float = 0.15,
        z_max: float = 2.10,
    ) -> dict[str, Any]:
        src = Path(source_path).expanduser().resolve()
        if not src.exists():
            raise ValueError(f"建图数据源不存在: {source_path}")
        # Path containment guard: only allow known roots (data/bags, frontend/assets/maps, /home/omah/Work)
        allowed_roots = [
            self.bags_dir.resolve(),
            (self.frontend_dir / "assets" / "maps").resolve(),
            Path("/home/omah/Work").resolve(),
        ]
        if not any(str(src).startswith(str(root)) for root in allowed_roots):
            raise ValueError("安全限制：仅允许加载工作区、data/bags 或实验室地图目录下的 Bag/PCD 文件")

        self.stop()
        self._stop_evt.clear()
        self._pause_evt.clear()
        with self._lock:
            self._state = "loading"
            self._source_path = str(src)
            self._source_name = src.name
            self._source_format = src.suffix.lower().lstrip(".") or "dir"
            self._speed = max(0.25, min(10.0, float(speed)))
            self._resolution = max(0.02, min(0.5, float(resolution)))
            self._z_min = float(z_min)
            self._z_max = float(z_max)
            self._frames_done = 0
            self._frames_total = 0
            self._sim_time_s = 0.0
            self._sim_duration_s = 0.0
            self._points_accumulated = 0
            self._trajectory = []
            self._accum_pts = []
            self._last_error = ""
            self._preview_png = b""

        t = threading.Thread(target=self._run_worker, args=(src,), name="bag-slam-worker", daemon=True)
        self._worker = t
        t.start()
        return self.status()

    def set_speed(self, speed: float) -> dict[str, Any]:
        with self._lock:
            self._speed = max(0.25, min(10.0, float(speed)))
        return self.status()

    def pause(self) -> dict[str, Any]:
        with self._lock:
            if self._state == "running":
                self._pause_evt.set()
                self._state = "paused"
        return self.status()

    def resume(self) -> dict[str, Any]:
        with self._lock:
            if self._state == "paused":
                self._pause_evt.clear()
                self._state = "running"
        return self.status()

    def stop(self) -> dict[str, Any]:
        self._stop_evt.set()
        self._pause_evt.clear()
        w = self._worker
        if w is not None and w.is_alive():
            w.join(timeout=2.0)
        self._worker = None
        with self._lock:
            if self._state in ("loading", "running", "paused"):
                self._state = "idle"
        return self.status()

    def status(self) -> dict[str, Any]:
        with self._lock:
            pct = round((self._frames_done / max(1, self._frames_total)) * 100.0, 1) if self._frames_total else 0.0
            return {
                "ok": True,
                "state": self._state,
                "source_name": self._source_name,
                "source_path": self._source_path,
                "source_format": self._source_format,
                "speed": self._speed,
                "resolution": self._resolution,
                "z_min": self._z_min,
                "z_max": self._z_max,
                "progress_pct": pct,
                "frames_done": self._frames_done,
                "frames_total": self._frames_total,
                "sim_time_s": round(self._sim_time_s, 2),
                "sim_duration_s": round(self._sim_duration_s, 2),
                "points_accumulated": self._points_accumulated,
                "grid_width": self._grid_w,
                "grid_height": self._grid_h,
                "origin": [round(self._origin_x, 3), round(self._origin_y, 3), 0.0],
                "current_pose": dict(self._current_pose),
                "has_preview": bool(self._preview_png),
                "last_error": self._last_error,
            }

    def get_preview_png(self) -> bytes:
        with self._lock:
            return self._preview_png

    def save_to_registry(self, map_name: str = "", map_id: str = "") -> dict[str, Any]:
        with self._lock:
            if not self._grid_gray or self._grid_w <= 0 or self._grid_h <= 0:
                raise ValueError("尚未生成有效 SLAM 栅格地图，请先运行 Bag 建图")
            pts = list(self._accum_pts)
            res = self._resolution
            ox, oy = self._origin_x, self._origin_y
            stem = Path(self._source_name or "bag_slam").stem
            display_name = (map_name or f"Bag-SLAM: {stem} ({self._resolution}m)").strip()[:80]
            # Keep raw occupancy grayscale (205 unknown, 254 free, 0 occupied) cleanly for Nav2
            gray_png = encode_png_gray(self._grid_w, self._grid_h, self._grid_gray)

        # If we have accumulated 3D points, import as `.pcd` so MapRegistry stores BOTH 3D cloud + sliced 2D map!
        if len(pts) >= 32:
            # Cap saved PCD at 120k points for snappy 3D browser rendering
            stride = max(1, len(pts) // 120_000)
            pcd_bytes = encode_binary_pcd_xyz(pts[::stride])
            return self.maps.import_upload(
                raw_bytes=pcd_bytes,
                filename=f"{stem}_slam.pcd",
                name=display_name,
                map_id=map_id,
                resolution=res,
                origin_x=ox,
                origin_y=oy,
                z_min=self._z_min,
                z_max=self._z_max,
                robot_tags=["r1pro"],
            )
        return self.maps.import_upload(
            raw_bytes=gray_png,
            filename=f"{stem}_slam.png",
            name=display_name,
            map_id=map_id,
            resolution=res,
            origin_x=ox,
            origin_y=oy,
            robot_tags=["r1pro"],
        )

    # ---- Worker Implementation ----

    def _run_worker(self, src: Path) -> None:
        try:
            frames, meta = _load_frames_auto(src)
        except Exception as exc:
            with self._lock:
                self._state = "error"
                self._last_error = str(exc)
            return

        # Compute global bounds across frames so live PNG has stable world framing
        all_xs: list[float] = []
        all_ys: list[float] = []
        for fr in frames:
            all_xs.append(fr.pose_x)
            all_ys.append(fr.pose_y)
            for x, y, _ in fr.world_pts[:: max(1, len(fr.world_pts) // 80)]:
                all_xs.append(x)
                all_ys.append(y)

        pad_m = 1.5
        min_x = min(all_xs) - pad_m
        max_x = max(all_xs) + pad_m
        min_y = min(all_ys) - pad_m
        max_y = max(all_ys) + pad_m

        res = self._resolution
        gw = max(64, int(math.ceil((max_x - min_x) / res)))
        gh = max(64, int(math.ceil((max_y - min_y) / res)))
        # Keep live preview snappy (max 900px side)
        if max(gw, gh) > 900:
            scale = max(gw, gh) / 900.0
            res = round(res * scale, 4)
            gw = max(64, int(math.ceil((max_x - min_x) / res)))
            gh = max(64, int(math.ceil((max_y - min_y) / res)))

        grid = bytearray([205]) * (gw * gh)
        duration = frames[-1].t_s if frames else 0.0

        with self._lock:
            self._state = "running"
            self._source_format = str(meta.get("format") or self._source_format)
            self._resolution = res
            self._grid_w = gw
            self._grid_h = gh
            self._origin_x = min_x
            self._origin_y = min_y
            self._grid_gray = grid
            self._frames_total = len(frames)
            self._sim_duration_s = duration

        prev_sim_t = frames[0].t_s if frames else 0.0
        for idx, fr in enumerate(frames):
            if self._stop_evt.is_set():
                return
            while self._pause_evt.is_set() and not self._stop_evt.is_set():
                time.sleep(0.05)
            if self._stop_evt.is_set():
                return

            # Pace according to adjustable speed multiplier (dynamically read every frame!)
            dt_sim = max(0.0, fr.t_s - prev_sim_t)
            prev_sim_t = fr.t_s
            if idx > 0 and dt_sim > 0.0:
                speed = max(0.25, self._speed)
                wait_s = min(0.8, dt_sim / speed)
                if wait_s > 0.005:
                    self._stop_evt.wait(timeout=wait_s)
                    if self._stop_evt.is_set():
                        return

            # Update occupancy grid: carve free rays from sensor pose -> obstacle hit
            sx = int((fr.pose_x - min_x) / res)
            sy = gh - 1 - int((fr.pose_y - min_y) / res)
            z_lo, z_hi = self._z_min, self._z_max
            new_3d: list[tuple[float, float, float]] = []

            for wx, wy, wz in fr.world_pts:
                new_3d.append((wx, wy, wz))
                gx = int((wx - min_x) / res)
                gy = gh - 1 - int((wy - min_y) / res)
                if not (0 <= gx < gw and 0 <= gy < gh):
                    continue
                is_obs = z_lo <= wz <= z_hi
                # Fast coarse ray-carving (4 intermediate free samples per hit)
                if 0 <= sx < gw and 0 <= sy < gh:
                    for frac in (0.2, 0.45, 0.7, 0.88):
                        rx = int(sx + (gx - sx) * frac)
                        ry = int(sy + (gy - sy) * frac)
                        if 0 <= rx < gw and 0 <= ry < gh:
                            off = ry * gw + rx
                            if grid[off] == 205:
                                grid[off] = 254
                off_end = gy * gw + gx
                if is_obs:
                    grid[off_end] = 0
                elif grid[off_end] == 205:
                    grid[off_end] = 254

            # Render crisp RGB preview PNG (throttle to every frame or ~12fps max)
            traj_snapshot = self._trajectory + [(fr.pose_x, fr.pose_y)]
            preview = self._render_preview_rgb(grid, gw, gh, min_x, min_y, res, traj_snapshot)

            with self._lock:
                self._frames_done = idx + 1
                self._sim_time_s = fr.t_s
                self._current_pose = {"x": round(fr.pose_x, 3), "y": round(fr.pose_y, 3), "yaw": round(fr.pose_yaw, 3)}
                self._trajectory.append((fr.pose_x, fr.pose_y))
                self._accum_pts.extend(new_3d)
                self._points_accumulated = len(self._accum_pts)
                self._preview_png = preview

        with self._lock:
            if not self._stop_evt.is_set():
                self._state = "completed"

    @staticmethod
    def _render_preview_rgb(
        grid: bytearray,
        gw: int,
        gh: int,
        origin_x: float,
        origin_y: float,
        res: float,
        traj: list[tuple[float, float]],
    ) -> bytes:
        rgb = bytearray(gw * gh * 3)
        # Map grayscale 205 -> slate-bg (30,41,59), 254 -> light free (241,245,249), 0 -> sharp dark wall (15,23,42)
        for i, val in enumerate(grid):
            o = i * 3
            if val == 254:
                rgb[o] = 241
                rgb[o + 1] = 245
                rgb[o + 2] = 249
            elif val == 0:
                rgb[o] = 15
                rgb[o + 1] = 23
                rgb[o + 2] = 42
            else:
                rgb[o] = 36
                rgb[o + 1] = 49
                rgb[o + 2] = 68

        def _dot(px: int, py: int, r: int, col: tuple[int, int, int]) -> None:
            cr, cg, cb = col
            for dy in range(-r, r + 1):
                ny = py + dy
                if 0 <= ny < gh:
                    row = ny * gw
                    for dx in range(-r, r + 1):
                        nx = px + dx
                        if 0 <= nx < gw and dx * dx + dy * dy <= r * r:
                            o = (row + nx) * 3
                            rgb[o] = cr
                            rgb[o + 1] = cg
                            rgb[o + 2] = cb

        # Cyan SLAM trajectory
        for tx, ty in traj:
            gx = int((tx - origin_x) / res)
            gy = gh - 1 - int((ty - origin_y) / res)
            _dot(gx, gy, 2, (14, 165, 233))
        # Coral-red live robot pose marker
        if traj:
            lx, ly = traj[-1]
            _dot(int((lx - origin_x) / res), gh - 1 - int((ly - origin_y) / res), 4, (244, 63, 94))
        return encode_png_rgb(gw, gh, rgb)
