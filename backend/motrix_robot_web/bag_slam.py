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

import base64
import json
import math
import os
import sqlite3
import struct
import subprocess
import threading
import time
import zlib
from dataclasses import dataclass, field
from pathlib import Path
from typing import Any

from .map_registry import MapRegistry, encode_png_gray, parse_pcd_xyz

# Engines that stream through the native C++17 Robust-SLAM LIO runner (live_status.json + live_cloud.bin)
LIO_ENGINES = ("robust_slam_lio", "motrixsim_lio")
DEFAULT_MOTRIXSIM_LAB_ROOT = "/home/omah/Work/motrixsim_slam_nav_lab"
DEFAULT_MOTRIXSIM_PYTHON = "/home/omah/Work/motrixsim_slam_nav_lab/.venv_1_0/bin/python"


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
    parsed = parse_pcd_xyz(pcd_path.read_bytes(), max_sample_points=75_000)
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

        # Scheme 2: Real Robust-SLAM C++17 15D ESKF LIO subprocess state
        self._engine_mode = "python_raycast"  # python_raycast | robust_slam_lio
        self._lio_proc: subprocess.Popen[bytes] | None = None
        self._lio_out_dir: Path | None = None
        self._lio_config_path: str = ""
        self._lio_meta: dict[str, Any] = {}
        self._lio_live_xyz: bytearray = bytearray()
        self._lio_live_labels: bytearray = bytearray()
        self._lio_live_traj: list[list[float]] = []
        self._lio_live_count: int = 0
        self._lio_live_rev: int = 0
        self._lio_last_png_ts: float = 0.0
        self._lio_live_bounds: dict[str, float] = {}

        # Mode A/B: MotrixSim 1.0 live simulated mapping (sim worker | LIO runner pipeline)
        self._sim_proc: subprocess.Popen[bytes] | None = None
        self._sim_meta: dict[str, Any] = {}
        self._sim_gt_traj: list[list[float]] = []
        self._sim_plan_path: list[list[float]] | None = None
        self._sim_ctrl: dict[str, Any] = {}
        self._sim_scenes_cache: tuple[float, dict[str, Any]] | None = None
        self._sim_db3_path: str = ""
        self._sim_scene: str = ""
        self._hard_stop = False

    # ---- MotrixSim 1.0 simulated mapping helpers ----

    @property
    def repo_root(self) -> Path:
        return self.frontend_dir.parent

    def _sim_lab_root(self) -> Path:
        return Path(os.environ.get("MOTRIXSIM_LAB_ROOT", "").strip() or DEFAULT_MOTRIXSIM_LAB_ROOT)

    def _find_sim_python(self) -> Path | None:
        cand = Path(os.environ.get("MOTRIXSIM_PYTHON", "").strip() or DEFAULT_MOTRIXSIM_PYTHON)
        try:
            if cand.is_file() and os.access(cand, os.X_OK):
                return cand
        except OSError:
            pass
        return None

    def _sim_worker_script(self) -> Path:
        return self.repo_root / "scripts" / "motrixsim_slam_sim_worker.py"

    def _sim_profile_path(self) -> str:
        p = self.repo_root / "config" / "slam_profiles" / "motrixsim_r1pro_mid360.yaml"
        return str(p.resolve()) if p.is_file() else ""

    def list_sim_scenes(self, force: bool = False) -> dict[str, Any]:
        """List MotrixSim 1.0 scenes + environment readiness (python env, LIO runner, worker script)."""
        now = time.monotonic()
        if not force and self._sim_scenes_cache and now - self._sim_scenes_cache[0] < 60.0:
            return dict(self._sim_scenes_cache[1])
        script = self._sim_worker_script()
        sim_py = self._find_sim_python()
        runner = self._find_lio_runner_bin()
        lab_root = self._sim_lab_root()
        scenes: list[dict[str, Any]] = []
        reason = ""
        if script.is_file():
            try:
                import sys as _sys

                out = subprocess.run(
                    [_sys.executable, str(script), "--list-scenes", "--lab-root", str(lab_root)],
                    capture_output=True,
                    timeout=10,
                    check=False,
                )
                scenes = list(json.loads(out.stdout.decode("utf-8", errors="ignore") or "{}").get("scenes") or [])
            except Exception as exc:  # pragma: no cover - defensive
                reason = f"场景列表获取失败: {exc}"
        else:
            reason = "缺少 scripts/motrixsim_slam_sim_worker.py"
        if not reason:
            if sim_py is None:
                reason = f"未找到 MotrixSim 1.0 Python 环境 ({os.environ.get('MOTRIXSIM_PYTHON') or DEFAULT_MOTRIXSIM_PYTHON})"
            elif runner is None:
                reason = "未找到 robust_lio_bag_runner 可执行文件 (bin/robust_lio_bag_runner)"
            elif not any(s.get("available") for s in scenes):
                reason = f"MotrixSim 实验室场景资源不可用 ({lab_root})"
        res = {
            "ok": True,
            "available": not reason,
            "reason": reason,
            "lab_root": str(lab_root),
            "python": str(sim_py) if sim_py else "",
            "profile": self._sim_profile_path(),
            "scenes": scenes,
        }
        self._sim_scenes_cache = (now, res)
        return dict(res)

    def list_profiles(self) -> list[dict[str, Any]]:
        """Discover external Robust-SLAM hardware YAML profiles (zero hardcoded robot params in C++)."""
        dirs = []
        env_dir = os.environ.get("ROBUST_SLAM_CONFIG_DIR", "").strip()
        if env_dir:
            dirs.append(Path(env_dir))
        dirs.extend([
            self.data_dir / "slam_profiles",
            self.repo_root / "config" / "slam_profiles",
            Path("/home/omah/Work/robust_slam/bringup/config"),
        ])
        profiles: list[dict[str, Any]] = []
        seen: set[str] = set()
        for d in dirs:
            if not d.is_dir():
                continue
            for p in sorted(d.glob("*.yaml")):
                rp = str(p.resolve())
                if rp in seen:
                    continue
                try:
                    txt = p.read_text(encoding="utf-8", errors="ignore")
                except OSError:
                    continue
                if "lidar_topic" not in txt and "lidar2base_" not in txt and "robust_slam_engine" not in txt:
                    continue
                seen.add(rp)
                lidar_t = ""
                imu_t = ""
                desc = p.stem
                for line in txt.splitlines()[:45]:
                    s = line.strip()
                    if s.startswith("#") and desc == p.stem and len(s) > 3:
                        desc = s.lstrip("# ").strip()[:72]
                    if s.startswith("lidar_topic:"):
                        lidar_t = s.split(":", 1)[1].split("#", 1)[0].strip().strip("\"'")
                    elif s.startswith("imu_topic:"):
                        imu_t = s.split(":", 1)[1].split("#", 1)[0].strip().strip("\"'")
                profiles.append({
                    "id": p.stem,
                    "name": p.name,
                    "label": f"{p.name} ({desc})",
                    "path": rp,
                    "lidar_topic": lidar_t,
                    "imu_topic": imu_t,
                })
        return profiles

    def _auto_select_profile_for_db3(self, src: Path, requested_profile: str = "") -> str:
        profiles = self.list_profiles()
        if requested_profile and requested_profile not in ("auto", "default", "generic"):
            cand = Path(requested_profile).expanduser().resolve()
            allowed_cfg_roots = [
                (self.data_dir / "slam_profiles").resolve(),
                (self.repo_root / "config" / "slam_profiles").resolve(),
                Path("/home/omah/Work/robust_slam/bringup/config").resolve(),
            ]
            if cand.is_file() and any(str(cand).startswith(str(r)) for r in allowed_cfg_roots):
                return str(cand)
        if not profiles or src.suffix.lower() != ".db3":
            return ""
        try:
            con = sqlite3.connect(f"file:{src}?mode=ro", uri=True)
            bag_topics = {str(r[0] or "") for r in con.execute("SELECT name FROM topics").fetchall()}
            con.close()
        except Exception:
            return ""
        # Prefer exact lidar_topic + imu_topic match (e.g. r1pro_mid360.yaml for /hdas/lidar_chassis_left + /livox/imu)
        best_path = ""
        best_score = 0
        for prof in profiles:
            score = 0
            if prof["lidar_topic"] and prof["lidar_topic"] in bag_topics:
                score += 10
            if prof["imu_topic"] and prof["imu_topic"] in bag_topics:
                score += 5
            if prof["name"] == "r1pro_mid360.yaml":
                score += 1  # prefer canonical production profile over baseline/agile variants on tie
            if score > best_score:
                best_score = score
                best_path = prof["path"]
        return best_path if best_score >= 10 else ""

    def _find_lio_runner_bin(self) -> Path | None:
        env_bin = os.environ.get("ROBUST_LIO_RUNNER_BIN", "").strip()
        candidates = []
        if env_bin:
            candidates.append(Path(env_bin))
        repo_root = self.frontend_dir.parent
        candidates.append(repo_root / "bin" / "robust_lio_bag_runner")
        candidates.append(Path("/home/omah/Work/motrix_robot_web/bin/robust_lio_bag_runner"))
        for cand in candidates:
            try:
                if cand.is_file() and os.access(cand, os.X_OK):
                    return cand
            except OSError:
                continue
        return None

    @staticmethod
    def _db3_has_lidar_and_imu(src: Path) -> bool:
        if src.suffix.lower() != ".db3" or not src.is_file():
            return False
        try:
            con = sqlite3.connect(f"file:{src}?mode=ro", uri=True)
            rows = con.execute("SELECT type FROM topics").fetchall()
            con.close()
            types = [str(r[0] or "") for r in rows]
            has_pc2 = any("PointCloud2" in t for t in types)
            has_imu = any("Imu" in t for t in types)
            return has_pc2 and has_imu
        except Exception:
            return False

    def _write_lio_control(self, *, speed: float | None = None, paused: bool | None = None, stop: bool = False) -> None:
        out_dir = self._lio_out_dir
        if not out_dir:
            return
        ctrl_path = out_dir / "control.json"
        with self._lock:
            payload = {
                "speed": float(speed if speed is not None else self._speed),
                "paused": bool(paused if paused is not None else (self._state == "paused")),
                "stop": bool(stop),
            }
            if self._engine_mode == "motrixsim_lio":
                payload.update(self._sim_ctrl)
        try:
            tmp = out_dir / "control.json.tmp"
            tmp.write_text(json.dumps(payload), encoding="utf-8")
            tmp.replace(ctrl_path)
        except OSError:
            pass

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

    def _parse_yaml_profile_params(self, path_str: str) -> dict[str, Any]:
        out: dict[str, Any] = {}
        if not path_str:
            return out
        p = Path(path_str)
        if not p.is_file():
            return out
        try:
            for raw_line in p.read_text(encoding="utf-8", errors="ignore").splitlines():
                line = raw_line.split("#", 1)[0].strip()
                if ":" not in line:
                    continue
                k, v = line.split(":", 1)
                k = k.strip()
                v = v.strip().strip("\"'")
                if not k or not v:
                    continue
                low = v.lower()
                if low in ("true", "false"):
                    out[k] = low == "true"
                else:
                    try:
                        out[k] = float(v)
                    except ValueError:
                        out[k] = v
        except OSError:
            pass
        return out

    def inspect_source(self, source_path: str, profile_path: str = "auto") -> dict[str, Any]:
        """Small-Point-SLAM style Step-2 bag inspector: returns summary, sensors, and editable extrinsics."""
        src = Path(source_path).expanduser().resolve()
        if not src.exists():
            raise ValueError(f"建图数据源不存在: {source_path}")
        allowed_roots = [
            self.bags_dir.resolve(),
            (self.frontend_dir / "assets" / "maps").resolve(),
            Path("/home/omah/Work").resolve(),
        ]
        if not any(str(src).startswith(str(root)) for root in allowed_roots):
            raise ValueError("安全限制：仅允许检查工作区、data/bags 或实验室地图目录下的 Bag/PCD 文件")

        ext = src.suffix.lower().lstrip(".") or "dir"
        size_mb = round(src.stat().st_size / (1024 * 1024), 2) if src.is_file() else 0.0
        sensors: list[dict[str, Any]] = []
        msg_count = 0
        duration_s = 0.0
        matched_cfg = ""

        if ext == "db3":
            con = sqlite3.connect(f"file:{src}?mode=ro", uri=True)
            cur = con.cursor()
            topic_rows = cur.execute("SELECT id, name, type FROM topics").fetchall()
            row_t = cur.execute("SELECT COUNT(*), MIN(timestamp), MAX(timestamp) FROM messages").fetchone()
            if row_t:
                msg_count = int(row_t[0] or 0)
                if row_t[1] is not None and row_t[2] is not None:
                    duration_s = round(max(0.0, (int(row_t[2]) - int(row_t[1])) * 1e-9), 2)

            def _read_fid(blob: bytes) -> str:
                if not blob or len(blob) < 20:
                    return ""
                try:
                    n = struct.unpack_from("<I", blob, 12)[0]
                    if n <= 1 or 16 + n > len(blob):
                        return ""
                    return blob[16 : 16 + n - 1].decode("utf-8", errors="ignore")
                except Exception:
                    return ""

            lidar_fid = ""
            raw_topics = []
            for tid, name, typ in topic_rows:
                cnt = int(cur.execute("SELECT COUNT(*) FROM messages WHERE topic_id=?", (tid,)).fetchone()[0] or 0)
                sample = cur.execute("SELECT data FROM messages WHERE topic_id=? LIMIT 1", (tid,)).fetchone()
                fid = _read_fid(sample[0]) if sample and sample[0] else ""
                kind = "other"
                if "PointCloud2" in typ or "LaserScan" in typ:
                    kind = "lidar"
                    if not lidar_fid and fid:
                        lidar_fid = fid
                elif "Imu" in typ:
                    kind = "imu"
                elif "Odometry" in typ or "PoseStamped" in typ:
                    kind = "odom"
                raw_topics.append({"topic": name, "ros_type": typ, "kind": kind, "count": cnt, "frame_id": fid})
            con.close()

            matched_cfg = self._auto_select_profile_for_db3(src, profile_path)
            yp = self._parse_yaml_profile_params(matched_cfg)
            rad2deg = 180.0 / math.pi
            lidar_ext = {
                "x": round(float(yp.get("lidar2base_x", 0.0)), 4),
                "y": round(float(yp.get("lidar2base_y", 0.0)), 4),
                "z": round(float(yp.get("lidar2base_z", 0.0)), 4),
                "roll_deg": round(float(yp.get("lidar2base_roll", 0.0)) * rad2deg, 2),
                "pitch_deg": round(float(yp.get("lidar2base_pitch", 0.0)) * rad2deg, 2),
                "yaw_deg": round(float(yp.get("lidar2base_yaw", 0.0)) * rad2deg, 2),
            }
            imu_ext = {
                "x": round(float(yp.get("imu2base_x", lidar_ext["x"])), 4),
                "y": round(float(yp.get("imu2base_y", lidar_ext["y"])), 4),
                "z": round(float(yp.get("imu2base_z", lidar_ext["z"])), 4),
                "roll_deg": round(float(yp.get("imu2base_roll", 0.0)) * rad2deg, 2),
                "pitch_deg": round(float(yp.get("imu2base_pitch", 0.0)) * rad2deg, 2),
                "yaw_deg": round(float(yp.get("imu2base_yaw", 0.0)) * rad2deg, 2),
            }

            pref_lidar = str(yp.get("lidar_topic") or "")
            pref_imu = str(yp.get("imu_topic") or "")
            active_lidar_chosen = False
            active_imu_chosen = False
            for rt in raw_topics:
                if rt["kind"] not in ("lidar", "imu", "odom") or rt["count"] <= 0:
                    continue
                is_active = False
                if rt["kind"] == "lidar" and not active_lidar_chosen:
                    if (pref_lidar and rt["topic"] == pref_lidar) or not pref_lidar:
                        is_active = True
                        active_lidar_chosen = True
                elif rt["kind"] == "imu" and not active_imu_chosen:
                    if (pref_imu and rt["topic"] == pref_imu) or (lidar_fid and rt["frame_id"] == lidar_fid):
                        is_active = True
                        active_imu_chosen = True
                sensors.append({
                    **rt,
                    "enabled": is_active or rt["kind"] == "odom",
                    "active": is_active,
                    "extrinsics": lidar_ext if rt["kind"] == "lidar" else (imu_ext if rt["kind"] == "imu" else None),
                    "acc_scale": ("9.81" if yp.get("imu_acc_in_g", True) else "1.0") if rt["kind"] == "imu" else None,
                })
            # Fallback pick first lidar/imu if none matched preferred name
            if not active_lidar_chosen:
                for s in sensors:
                    if s["kind"] == "lidar":
                        s["active"] = s["enabled"] = True
                        break
            if not active_imu_chosen:
                for s in sensors:
                    if s["kind"] == "imu":
                        s["active"] = s["enabled"] = True
                        break

            return {
                "ok": True,
                "summary": {
                    "name": src.name,
                    "path": str(src),
                    "format": "ROS 2 SQLite (.db3)",
                    "size_mb": size_mb,
                    "message_count": msg_count,
                    "duration_s": duration_s,
                    "engine": "robust_slam_lio" if self._find_lio_runner_bin() and any(s["kind"] == "imu" for s in sensors) else "python_raycast",
                },
                "matched_profile": {
                    "name": Path(matched_cfg).name if matched_cfg else "generic_default",
                    "path": matched_cfg or "generic",
                    "max_range": float(yp.get("max_range", 30.0)),
                    "enable_floor_z_prior": bool(yp.get("enable_floor_z_prior", True)),
                    "imu_acc_scale": "auto",
                    "lidar_extrinsics": lidar_ext,
                    "imu_extrinsics": imu_ext,
                },
                "sensors": sensors,
            }

        return {
            "ok": True,
            "summary": {
                "name": src.name,
                "path": str(src),
                "format": f"LiDAR PointCloud (.{ext})",
                "size_mb": size_mb,
                "message_count": 90,
                "duration_s": 30.0,
                "engine": "python_raycast",
            },
            "matched_profile": {
                "name": "pcd_sweep",
                "path": "generic",
                "max_range": 30.0,
                "enable_floor_z_prior": False,
                "imu_acc_scale": "auto",
                "lidar_extrinsics": {"x": 0, "y": 0, "z": 0, "roll_deg": 0, "pitch_deg": 0, "yaw_deg": 0},
                "imu_extrinsics": {"x": 0, "y": 0, "z": 0, "roll_deg": 0, "pitch_deg": 0, "yaw_deg": 0},
            },
            "sensors": [{"topic": src.name, "ros_type": "sensor_msgs/PCD", "kind": "lidar", "count": 90, "frame_id": "map", "enabled": True, "active": True}],
        }

    def start(
        self,
        source_path: str,
        speed: float = 1.0,
        resolution: float = 0.05,
        z_min: float = 0.15,
        z_max: float = 2.10,
        profile_path: str = "auto",
        sensor_overrides: dict[str, Any] | None = None,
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

        self.stop(hard=True)
        self._stop_evt.clear()
        self._pause_evt.clear()
        self._reset_run_state(str(src), src.name, src.suffix.lower().lstrip(".") or "dir", speed, resolution, z_min, z_max)

        # Scheme 2: Auto-dispatch LiDAR+IMU ROS 2 .db3 bags to native Robust-SLAM C++ LIO!
        runner_bin = self._find_lio_runner_bin()
        if runner_bin is not None and self._db3_has_lidar_and_imu(src):
            run_dir = self.data_dir / "bag_slam_runs" / f"lio_{int(time.time() * 1000)}"
            run_dir.mkdir(parents=True, exist_ok=True)
            resolved_cfg = self._auto_select_profile_for_db3(src, profile_path)
            with self._lock:
                self._engine_mode = "robust_slam_lio"
                self._lio_out_dir = run_dir
                self._lio_config_path = resolved_cfg
            self._write_lio_control(speed=self._speed, paused=False, stop=False)
            t = threading.Thread(
                target=self._run_lio_subprocess_worker,
                args=(runner_bin, src, run_dir, resolved_cfg, dict(sensor_overrides or {})),
                name="bag-slam-lio-worker",
                daemon=True,
            )
            self._worker = t
            t.start()
            return self.status()

        t = threading.Thread(target=self._run_worker, args=(src,), name="bag-slam-worker", daemon=True)
        self._worker = t
        t.start()
        return self.status()

    def _reset_run_state(
        self,
        source_path: str,
        source_name: str,
        source_format: str,
        speed: float,
        resolution: float,
        z_min: float = 0.15,
        z_max: float = 2.10,
    ) -> None:
        with self._lock:
            self._state = "loading"
            self._source_path = source_path
            self._source_name = source_name
            self._source_format = source_format
            self._speed = max(0.25, min(16.0, float(speed)))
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
            self._engine_mode = "python_raycast"
            self._lio_meta = {}
            self._lio_live_xyz = bytearray()
            self._lio_live_labels = bytearray()
            self._lio_live_traj = []
            self._lio_live_count = 0
            self._lio_live_rev = 0
            self._lio_last_png_ts = 0.0
            self._lio_live_bounds = {}
            self._sim_meta = {}
            self._sim_gt_traj = []
            self._sim_plan_path = None
            self._sim_ctrl = {}
            self._sim_db3_path = ""
            self._sim_scene = ""
            self._hard_stop = False

    # ---- Mode A + B: MotrixSim 1.0 live simulated mapping ----

    def start_sim(
        self,
        scene: str,
        drive_mode: str = "auto",
        speed: float = 2.0,
        resolution: float = 0.05,
        max_time_s: float = 900.0,
        record_db3: bool = True,
        auto_finish: bool = True,
        profile_path: str = "auto",
        render: bool = True,
        render_camera: str = "follow",
        render_fps: float = 30.0,
        planner: str = "robust_nav",
        nav_controller: str = "holonomic_mpc",
        nav_pose: str = "slam",
    ) -> dict[str, Any]:
        info = self.list_sim_scenes()
        if not info.get("available"):
            raise ValueError(f"MotrixSim 1.0 仿真建图不可用: {info.get('reason') or '环境未就绪'}")
        scenes = {s.get("id"): s for s in info.get("scenes") or []}
        sc = scenes.get(scene)
        if sc is None or not sc.get("available"):
            raise ValueError(f"未知或不可用的 MotrixSim 场景: {scene}")
        drive = drive_mode if drive_mode in ("auto", "manual") else "auto"
        sim_py = self._find_sim_python()
        runner = self._find_lio_runner_bin()
        if sim_py is None or runner is None:
            raise ValueError("MotrixSim Python 环境或 robust_lio_bag_runner 缺失")
        cfg = ""
        if profile_path and profile_path not in ("auto", "default", "generic"):
            cfg = self._auto_select_profile_for_db3(Path("/nonexistent.db3"), profile_path)
        cfg = cfg or self._sim_profile_path()
        if not cfg:
            raise ValueError("缺少仿真 SLAM 配置 config/slam_profiles/motrixsim_r1pro_mid360.yaml")

        self.stop(hard=True)
        self._stop_evt.clear()
        self._pause_evt.clear()
        max_t = max(20.0, min(3600.0, float(max_time_s)))
        render_note = ""
        if render:
            free_mib = self._gpu_free_mib()
            if free_mib is not None and free_mib < 1200:
                render = False
                render_note = f"GPU 可用显存仅 {free_mib} MiB (<1200)，已自动关闭 MotrixSim 实时渲染，仅运行纯物理 LiDAR"
        cam_mode = render_camera if render_camera in ("follow", "front", "top", "side") else "follow"
        self._reset_run_state(f"motrixsim://{scene}", f"motrixsim_{scene}", "motrixsim", speed, resolution)
        ts_tag = time.strftime("%Y%m%d_%H%M%S")
        run_dir = self.data_dir / "bag_slam_runs" / f"sim_{scene}_{int(time.time() * 1000)}"
        run_dir.mkdir(parents=True, exist_ok=True)
        db3_path = self.bags_dir / f"motrixsim_{scene}_{ts_tag}.db3" if record_db3 else None
        with self._lock:
            self._engine_mode = "motrixsim_lio"
            self._lio_out_dir = run_dir
            self._lio_config_path = cfg
            self._sim_scene = scene
            self._sim_db3_path = str(db3_path) if db3_path else ""
            self._sim_ctrl = {
                "drive_mode": drive,
                "teleop": {},
                "auto_finish": bool(auto_finish),
                "render_enabled": bool(render),
                "render_cam": cam_mode,
                "render_fps": max(2.0, min(30.0, float(render_fps or 30.0))),
            }
            self._frames_total = int(max_t * 10)
            self._sim_duration_s = max_t
            self._sim_meta = {
                "scene": scene,
                "scene_label": sc.get("label", scene),
                "drive_mode": drive,
                "phase": "loading",
                "render": {
                    "requested": bool(render),
                    "ok": False,
                    "enabled": bool(render),
                    "camera": cam_mode,
                    "frames": 0,
                    "fps": 0.0,
                    "error": render_note,
                },
            }
        self._write_lio_control(speed=self._speed, paused=False, stop=False)

        worker_cmd = [
            str(sim_py), "-u", str(self._sim_worker_script()),
            "--scene", scene,
            "--lab-root", str(self._sim_lab_root()),
            "--out-dir", str(run_dir),
            "--control-file", str(run_dir / "control.json"),
            "--drive", drive,
            "--speed", f"{self._speed:.2f}",
            "--max-time", f"{max_t:.1f}",
            "--backend-dir", str(self.repo_root / "backend"),
        ]
        if db3_path is not None:
            worker_cmd.extend(["--record-db3", str(db3_path)])
        if not auto_finish:
            worker_cmd.append("--no-auto-finish")
        if render:
            worker_cmd.extend(["--render", "--render-camera", cam_mode, "--render-fps", f"{self._sim_ctrl['render_fps']:.1f}"])
        planner_v = planner if planner in ("robust_nav", "builtin") else "robust_nav"
        ctrl_v = nav_controller if nav_controller in ("holonomic_mpc", "mppi", "mpc", "pure_pursuit_ff") else "holonomic_mpc"
        pose_v = nav_pose if nav_pose in ("slam", "gt") else "slam"
        worker_cmd.extend(["--planner", planner_v, "--nav-controller", ctrl_v, "--nav-pose", pose_v])
        with self._lock:
            self._sim_meta["nav"] = {"planner": planner_v, "controller": ctrl_v, "pose_source": pose_v}
        runner_cmd = [
            str(runner), "-", str(run_dir),
            "--config", cfg,
            "--voxel", f"{max(0.05, self._resolution):.3f}",
            "--loop", "1",
            "--duration", f"{max_t:.1f}",
            "--control-file", str(run_dir / "control.json"),
        ]
        t = threading.Thread(
            target=self._run_sim_pipeline_worker,
            args=(worker_cmd, runner_cmd, run_dir),
            name="motrixsim-slam-worker",
            daemon=True,
        )
        self._worker = t
        t.start()
        return self.status()

    @staticmethod
    def _gpu_free_mib() -> int | None:
        try:
            out = subprocess.run(
                ["nvidia-smi", "--query-gpu=memory.free", "--format=csv,noheader,nounits"],
                capture_output=True,
                timeout=4,
                check=False,
            )
            vals = [int(v.strip()) for v in out.stdout.decode(errors="ignore").splitlines() if v.strip().isdigit()]
            return max(vals) if vals else None
        except Exception:
            return None

    def sim_set_render(self, enabled: bool | None = None, camera: str | None = None, fps: float | None = None) -> dict[str, Any]:
        with self._lock:
            if self._engine_mode != "motrixsim_lio":
                raise ValueError("当前未运行 MotrixSim 仿真建图")
            if enabled is not None:
                self._sim_ctrl["render_enabled"] = bool(enabled)
            if camera in ("follow", "front", "top", "side"):
                self._sim_ctrl["render_cam"] = camera
            if fps is not None:
                self._sim_ctrl["render_fps"] = max(2.0, min(30.0, float(fps)))
        self._write_lio_control()
        return self.status()

    def get_sim_render_frame(self, if_none_match: str = "") -> tuple[bytes, str, bool]:
        """Return (jpeg_bytes, etag, not_modified) for the latest MotrixSim 1.0 PBR render frame."""
        with self._lock:
            out_dir = self._lio_out_dir if self._engine_mode == "motrixsim_lio" else None
        if out_dir is None:
            return b"", "", False
        p = out_dir / "render.jpg"
        try:
            st = p.stat()
            etag = f'"{st.st_mtime_ns}-{st.st_size}"'
            if if_none_match and if_none_match.strip() == etag:
                return b"", etag, True
            return p.read_bytes(), etag, False
        except OSError:
            return b"", "", False

    def get_sim_render_jpeg(self) -> bytes:
        jpg, _etag, _nm = self.get_sim_render_frame()
        return jpg

    def sim_set_drive_mode(self, mode: str) -> dict[str, Any]:
        if mode not in ("auto", "manual"):
            raise ValueError("drive_mode 仅支持 auto / manual")
        with self._lock:
            if self._engine_mode != "motrixsim_lio":
                raise ValueError("当前未运行 MotrixSim 仿真建图")
            self._sim_ctrl["drive_mode"] = mode
            self._sim_ctrl["teleop"] = {}
        self._write_lio_control()
        return self.status()

    def sim_teleop(self, vx: float, vy: float, wz: float) -> dict[str, Any]:
        """Dead-man teleop for the simulated R1 Pro (expires after 0.6 s inside the worker)."""
        with self._lock:
            if self._engine_mode != "motrixsim_lio" or self._state not in ("loading", "running", "paused"):
                raise ValueError("当前未运行 MotrixSim 仿真建图")
            moving = abs(vx) > 1e-3 or abs(vy) > 1e-3 or abs(wz) > 1e-3
            takeover = moving and self._sim_ctrl.get("drive_mode") != "manual"
            if takeover:
                self._sim_ctrl["drive_mode"] = "manual"  # human takeover from the autopilot
            self._sim_ctrl["teleop"] = {
                "vx": max(-0.6, min(0.8, float(vx))),
                "vy": max(-0.5, min(0.5, float(vy))),
                "wz": max(-1.0, min(1.0, float(wz))),
                "ts": time.time(),
            }
            mode_now = self._sim_ctrl.get("drive_mode")
        self._write_lio_control()
        return {"ok": True, "drive_mode": mode_now, "takeover": takeover}

    def _ingest_sim_status(self, out_dir: Path) -> None:
        p = out_dir / "sim_status.json"
        if not p.is_file():
            return
        try:
            d = json.loads(p.read_text(encoding="utf-8"))
        except Exception:
            return
        if not isinstance(d, dict):
            return
        traj = d.pop("gt_trajectory", None)
        plan = d.pop("plan_path", None)
        with self._lock:
            self._sim_meta.update(d)
            if isinstance(traj, list):
                self._sim_gt_traj = traj
            self._sim_plan_path = plan if isinstance(plan, list) else None
            err = str(d.get("error") or "")
            if err and not self._last_error:
                self._last_error = err

    def _run_sim_pipeline_worker(self, worker_cmd: list[str], runner_cmd: list[str], out_dir: Path) -> None:
        wlog = open(out_dir / "worker.log", "wb")
        rlog = open(out_dir / "runner.log", "wb")
        try:
            p_worker = subprocess.Popen(worker_cmd, stdout=subprocess.PIPE, stderr=wlog, stdin=subprocess.DEVNULL)
            p_runner = subprocess.Popen(runner_cmd, stdin=p_worker.stdout, stdout=rlog, stderr=subprocess.STDOUT)
            if p_worker.stdout is not None:
                p_worker.stdout.close()  # runner owns the read end; worker gets EPIPE if the runner exits
        except Exception as exc:
            with self._lock:
                self._state = "error"
                self._last_error = f"启动 MotrixSim 仿真建图失败: {exc}"
            wlog.close()
            rlog.close()
            return
        self._sim_proc = p_worker
        self._lio_proc = p_runner

        while p_runner.poll() is None:
            if self._hard_stop:
                break
            self._ingest_sim_status(out_dir)
            self._ingest_lio_artifacts(out_dir)
            time.sleep(0.22)

        if self._hard_stop:
            for p in (p_worker, p_runner):
                if p.poll() is None:
                    p.terminate()
            for p in (p_worker, p_runner):
                try:
                    p.wait(timeout=2.0)
                except subprocess.TimeoutExpired:
                    p.kill()
        else:
            try:
                p_worker.wait(timeout=8.0)
            except subprocess.TimeoutExpired:
                p_worker.terminate()
                try:
                    p_worker.wait(timeout=2.0)
                except subprocess.TimeoutExpired:
                    p_worker.kill()
        wlog.close()
        rlog.close()
        self._ingest_sim_status(out_dir)
        self._ingest_lio_artifacts(out_dir)
        rc = p_runner.returncode
        self._sim_proc = None
        self._lio_proc = None
        with self._lock:
            final_pcd = str(self._lio_meta.get("final_pcd_path") or "")
            if self._hard_stop:
                if self._state not in ("completed", "error"):
                    self._state = "idle"
            elif final_pcd and Path(final_pcd).is_file():
                self._state = "completed"
            elif rc == 0 and self._lio_live_count > 0:
                self._state = "completed"
            else:
                self._state = "error"
                if not self._last_error:
                    try:
                        tail = (out_dir / "worker.log").read_text(encoding="utf-8", errors="ignore").strip().splitlines()[-3:]
                    except OSError:
                        tail = []
                    self._last_error = f"MotrixSim 仿真建图异常退出 (runner code={rc}) {' | '.join(tail)}"[:400]
            if self._sim_db3_path and Path(self._sim_db3_path).is_file():
                db3 = dict(self._sim_meta.get("db3") or {})
                db3["path"] = self._sim_db3_path
                db3["name"] = Path(self._sim_db3_path).name
                db3["size_mb"] = round(Path(self._sim_db3_path).stat().st_size / 1048576.0, 1)
                db3["ready"] = True
                self._sim_meta["db3"] = db3

    def set_speed(self, speed: float) -> dict[str, Any]:
        with self._lock:
            self._speed = max(0.25, min(16.0, float(speed)))
            is_lio = self._engine_mode in LIO_ENGINES
            spd = self._speed
        if is_lio:
            self._write_lio_control(speed=spd)
        return self.status()

    def pause(self) -> dict[str, Any]:
        with self._lock:
            is_lio = self._engine_mode in LIO_ENGINES
            if self._state == "running":
                self._pause_evt.set()
                self._state = "paused"
        if is_lio:
            self._write_lio_control(paused=True)
        return self.status()

    def resume(self) -> dict[str, Any]:
        with self._lock:
            is_lio = self._engine_mode in LIO_ENGINES
            if self._state == "paused":
                self._pause_evt.clear()
                self._state = "running"
        if is_lio:
            self._write_lio_control(paused=False)
        return self.status()

    def stop(self, hard: bool = False) -> dict[str, Any]:
        # MotrixSim mode: a normal stop means "finish mapping" -> worker ends the stream, the LIO runner
        # runs final PGO + HD map export in the background (state=finalizing -> completed).
        if self._engine_mode == "motrixsim_lio" and not hard:
            with self._lock:
                active = self._state in ("loading", "running", "paused")
                if active:
                    self._state = "finalizing"
            if active:
                self._write_lio_control(paused=False, stop=True)
            return self.status()
        self._stop_evt.set()
        self._pause_evt.clear()
        if self._engine_mode in LIO_ENGINES:
            self._write_lio_control(paused=False, stop=True)
        if self._engine_mode == "motrixsim_lio":
            self._hard_stop = True
            sp = self._sim_proc
            if sp is not None and sp.poll() is None:
                sp.terminate()
        proc = self._lio_proc
        if proc is not None and proc.poll() is None:
            try:
                proc.wait(timeout=2.5)
            except subprocess.TimeoutExpired:
                proc.terminate()
                try:
                    proc.wait(timeout=1.5)
                except subprocess.TimeoutExpired:
                    proc.kill()
        self._sim_proc = None
        self._lio_proc = None
        w = self._worker
        if w is not None and w.is_alive():
            w.join(timeout=2.5)
        self._worker = None
        with self._lock:
            if self._state in ("loading", "running", "paused", "finalizing"):
                self._state = "idle"
        return self.status()

    def status(self) -> dict[str, Any]:
        with self._lock:
            pct = round((self._frames_done / max(1, self._frames_total)) * 100.0, 1) if self._frames_total else 0.0
            meta = dict(self._lio_meta)
            has_cloud = bool(self._lio_live_count > 0 or len(self._accum_pts) > 0)
            return {
                "ok": True,
                "state": self._state,
                "engine": self._engine_mode,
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
                "has_live_cloud": has_cloud,
                "keyframes": int(meta.get("keyframes", 0)),
                "loops": int(meta.get("loops", 0)),
                "median_ms": float(meta.get("median_ms", 0.0)),
                "path_m": float(meta.get("path_m", 0.0)),
                "imu_unit": str(meta.get("imu_unit", "")),
                "config_profile": str(meta.get("config_profile") or (Path(self._lio_config_path).name if self._lio_config_path else "")),
                "lidar_topic": str(meta.get("lidar_topic", "")),
                "imu_topic": str(meta.get("imu_topic", "")),
                "last_error": self._last_error,
                "source_kind": str(meta.get("source_kind", "")),
                "gt_ate": {
                    "samples": int(meta.get("gt_samples", 0) or 0),
                    "mean_m": meta.get("gt_ate_mean_m"),
                    "rmse_m": meta.get("gt_ate_rmse_m"),
                    "max_m": meta.get("gt_ate_max_m"),
                    "cur_m": meta.get("gt_err_cur_m"),
                    "final_rmse_m": meta.get("gt_final_rmse_m"),
                    "final_max_m": meta.get("gt_final_max_m"),
                } if int(meta.get("gt_samples", 0) or 0) > 0 else None,
                "sim": ({
                    **self._sim_meta,
                    "drive_mode": self._sim_ctrl.get("drive_mode", self._sim_meta.get("drive_mode")),
                    "render_cam": self._sim_ctrl.get("render_cam"),
                    "render_fps": self._sim_ctrl.get("render_fps"),
                    "render_enabled": self._sim_ctrl.get("render_enabled"),
                } if self._engine_mode == "motrixsim_lio" else None),
            }

    def get_preview_png(self) -> bytes:
        with self._lock:
            return self._preview_png

    def get_download_pcd(self) -> tuple[str, bytes]:
        """Return (filename, pcd_bytes) for one-click PCD map download (Small Point SLAM style)."""
        with self._lock:
            stem = Path(self._source_name or "bag_slam").stem
            final_pcd_str = str(self._lio_meta.get("final_pcd_path") or "")
            lio_cnt = self._lio_live_count
            lio_xyz = bytes(self._lio_live_xyz)
            pts = list(self._accum_pts)

        if final_pcd_str:
            fp = Path(final_pcd_str)
            if fp.is_file() and fp.stat().st_size > 128:
                return f"{stem}-hd-map.pcd", fp.read_bytes()
        if lio_cnt >= 16 and len(lio_xyz) >= lio_cnt * 12:
            pts_live = [struct.unpack_from("<3f", lio_xyz, i * 12) for i in range(lio_cnt)]
            return f"{stem}-live-map.pcd", encode_binary_pcd_xyz(pts_live)
        if len(pts) >= 16:
            return f"{stem}-map.pcd", encode_binary_pcd_xyz(pts)
        raise ValueError("尚未生成可下载的 3D 点云，请先运行 Bag 建图")

    def get_live_cloud(self, max_points: int = 450000, since: int = 0, rev: int = -1) -> dict[str, Any]:
        """Return incremental delta ('append') or full ('replace') base64 Float32 3D point cloud + 3D trajectory."""
        cap = max(1000, min(480000, int(max_points)))
        since_idx = max(0, int(since))
        req_rev = int(rev)
        with self._lock:
            st = self.status()
            sim_extra: dict[str, Any] = {}
            if self._engine_mode == "motrixsim_lio":
                sim_extra = {
                    "gt_trajectory": [[p[0], p[1], 0.0] for p in self._sim_gt_traj[-4000:] if isinstance(p, list) and len(p) >= 2],
                    "plan_path": self._sim_plan_path,
                    "sim_goal": self._sim_meta.get("goal"),
                    "sim": st.get("sim"),
                    "gt_ate": st.get("gt_ate"),
                }
            if self._engine_mode in LIO_ENGINES and self._lio_live_count > 0:
                n = min(self._lio_live_count, cap)
                cur_rev = self._lio_live_rev
                traj = list(self._lio_live_traj)
                bounds = dict(self._lio_live_bounds)
                if req_rev == cur_rev and 0 < since_idx <= n:
                    delta_n = n - since_idx
                    xyz_slice = bytes(self._lio_live_xyz[since_idx * 12 : n * 12]) if delta_n > 0 else b""
                    lbl_slice = bytes(self._lio_live_labels[since_idx : n]) if delta_n > 0 else b""
                    return {
                        "ok": True,
                        "mode": "append",
                        "revision": cur_rev,
                        "start_index": since_idx,
                        "count": delta_n,
                        "total_count": n,
                        "total_accumulated": st["points_accumulated"],
                        "engine": self._engine_mode,
                        "state": st["state"],
                        "progress_pct": st["progress_pct"],
                        "xyz_b64": base64.b64encode(xyz_slice).decode("ascii") if delta_n > 0 else "",
                        "labels_b64": base64.b64encode(lbl_slice).decode("ascii") if delta_n > 0 else "",
                        "trajectory": traj,
                        "current_pose": st["current_pose"],
                        "bounds": bounds,
                        "keyframes": st["keyframes"],
                        "loops": st["loops"],
                        "median_ms": st["median_ms"],
                        "path_m": st["path_m"],
                        **sim_extra,
                    }
                xyz_raw = bytes(self._lio_live_xyz[: n * 12])
                lbl_raw = bytes(self._lio_live_labels[: n])
                return {
                    "ok": True,
                    "mode": "replace",
                    "revision": cur_rev,
                    "start_index": 0,
                    "count": n,
                    "total_count": n,
                    "total_accumulated": st["points_accumulated"],
                    "engine": self._engine_mode,
                    "state": st["state"],
                    "progress_pct": st["progress_pct"],
                    "xyz_b64": base64.b64encode(xyz_raw).decode("ascii"),
                    "labels_b64": base64.b64encode(lbl_raw).decode("ascii"),
                    "trajectory": traj,
                    "current_pose": st["current_pose"],
                    "bounds": bounds,
                    "keyframes": st["keyframes"],
                    "loops": st["loops"],
                    "median_ms": st["median_ms"],
                    "path_m": st["path_m"],
                    **sim_extra,
                }

            pts = list(self._accum_pts)
            traj2d = list(self._trajectory)

        if not pts:
            return {
                "ok": True,
                "mode": "replace",
                "revision": 0,
                "start_index": 0,
                "count": 0,
                "total_count": 0,
                "total_accumulated": 0,
                "engine": st["engine"],
                "state": st["state"],
                "progress_pct": st["progress_pct"],
                "xyz_b64": "",
                "labels_b64": "",
                "trajectory": [[x, y, 0.25] for (x, y) in traj2d],
                "current_pose": st["current_pose"],
                "bounds": {"minX": -5.0, "maxX": 5.0, "minY": -5.0, "maxY": 5.0, "minZ": -0.5, "maxZ": 2.5},
                "keyframes": st["keyframes"],
                "loops": st["loops"],
                "median_ms": st["median_ms"],
                "path_m": st["path_m"],
                **sim_extra,
            }

        stride = max(1, len(pts) // cap)
        sampled = pts[::stride]
        xyz_buf = bytearray(len(sampled) * 12)
        lbl_buf = bytearray(len(sampled))
        min_x = min_y = min_z = 1e9
        max_x = max_y = max_z = -1e9
        for i, (px, py, pz) in enumerate(sampled):
            struct.pack_into("<3f", xyz_buf, i * 12, px, py, pz)
            lbl_buf[i] = 0 if pz < 0.15 else (2 if pz > 2.2 else 1)
            if px < min_x: min_x = px
            if px > max_x: max_x = px
            if py < min_y: min_y = py
            if py > max_y: max_y = py
            if pz < min_z: min_z = pz
            if pz > max_z: max_z = pz
        return {
            "ok": True,
            "mode": "replace",
            "revision": 1,
            "start_index": 0,
            "count": len(sampled),
            "total_count": len(sampled),
            "total_accumulated": len(pts),
            "engine": st["engine"],
            "state": st["state"],
            "progress_pct": st["progress_pct"],
            "xyz_b64": base64.b64encode(bytes(xyz_buf)).decode("ascii"),
            "labels_b64": base64.b64encode(bytes(lbl_buf)).decode("ascii"),
            "trajectory": [[x, y, 0.25] for (x, y) in traj2d],
            "current_pose": st["current_pose"],
            "bounds": {
                "minX": round(min_x, 3), "maxX": round(max_x, 3),
                "minY": round(min_y, 3), "maxY": round(max_y, 3),
                "minZ": round(min_z, 3), "maxZ": round(max_z, 3),
            },
            "keyframes": st["keyframes"],
            "loops": st["loops"],
            "median_ms": st["median_ms"],
            "path_m": st["path_m"],
        }

    def save_to_registry(self, map_name: str = "", map_id: str = "") -> dict[str, Any]:
        with self._lock:
            engine_mode = self._engine_mode
            stem = Path(self._source_name or "bag_slam").stem
            res = self._resolution
            is_sim = engine_mode == "motrixsim_lio"
            default_name = f"MotrixSim 仿真建图: {self._sim_scene} ({res}m)" if is_sim else f"Bag-SLAM: {stem} ({res}m)"
            display_name = (map_name or default_name).strip()[:80]
            final_pcd_str = str(self._lio_meta.get("final_pcd_path") or "")
            lio_xyz = self._lio_live_xyz
            lio_cnt = self._lio_live_count
            ox, oy = self._origin_x, self._origin_y
            z_min, z_max = self._z_min, self._z_max

        if engine_mode in LIO_ENGINES:
            tags = ["r1pro", "motrixsim"] if is_sim else ["r1pro"]
            final_pcd = Path(final_pcd_str) if final_pcd_str else None
            if final_pcd is not None and final_pcd.is_file() and final_pcd.stat().st_size > 128:
                return self.maps.import_upload(
                    raw_bytes=final_pcd.read_bytes(),
                    filename=f"{stem}_lio_hd.pcd",
                    name=display_name,
                    map_id=map_id,
                    resolution=res,
                    z_min=z_min,
                    z_max=z_max,
                    robot_tags=tags,
                )
            if lio_cnt >= 32 and len(lio_xyz) >= lio_cnt * 12:
                pts_live: list[tuple[float, float, float]] = []
                for i in range(lio_cnt):
                    pts_live.append(struct.unpack_from("<3f", lio_xyz, i * 12))
                pcd_bytes = encode_binary_pcd_xyz(pts_live)
                return self.maps.import_upload(
                    raw_bytes=pcd_bytes,
                    filename=f"{stem}_lio_live.pcd",
                    name=display_name,
                    map_id=map_id,
                    resolution=res,
                    z_min=z_min,
                    z_max=z_max,
                    robot_tags=tags,
                )
            raise ValueError("Robust-SLAM LIO 尚未累积足够 3D 点云，请等待建图推进几秒后再固化")

        with self._lock:
            if not self._grid_gray or self._grid_w <= 0 or self._grid_h <= 0:
                raise ValueError("尚未生成有效 SLAM 栅格地图，请先运行 Bag 建图")
            pts = list(self._accum_pts)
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
                z_min=z_min,
                z_max=z_max,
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

    # ---- Scheme 2: Real Robust-SLAM C++ LIO Subprocess Worker ----

    def _ingest_lio_artifacts(self, out_dir: Path) -> None:
        status_path = out_dir / "live_status.json"
        cloud_path = out_dir / "live_cloud.bin"

        if status_path.is_file():
            try:
                st_data = json.loads(status_path.read_text(encoding="utf-8"))
                with self._lock:
                    self._frames_done = int(st_data.get("frames_done") or 0)
                    self._frames_total = int(st_data.get("frames_total") or 0)
                    self._sim_time_s = float(st_data.get("sim_time_s") or 0.0)
                    self._sim_duration_s = float(st_data.get("sim_duration_s") or 0.0)
                    self._points_accumulated = int(st_data.get("points_accumulated") or 0)
                    cp = st_data.get("current_pose")
                    if isinstance(cp, dict):
                        self._current_pose = {
                            "x": round(float(cp.get("x") or 0.0), 4),
                            "y": round(float(cp.get("y") or 0.0), 4),
                            "z": round(float(cp.get("z") or 0.0), 4),
                            "yaw": round(float(cp.get("yaw") or 0.0), 4),
                        }
                    self._lio_meta = {
                        "keyframes": int(st_data.get("keyframes") or 0),
                        "loops": int(st_data.get("loops") or 0),
                        "median_ms": float(st_data.get("median_ms") or 0.0),
                        "path_m": float(st_data.get("path_m") or 0.0),
                        "imu_unit": str(st_data.get("imu_unit") or ""),
                        "config_profile": str(st_data.get("config_profile") or ""),
                        "lidar_topic": str(st_data.get("lidar_topic") or ""),
                        "imu_topic": str(st_data.get("imu_topic") or ""),
                        "final_pcd_path": str(st_data.get("final_pcd_path") or ""),
                        "source_kind": str(st_data.get("source_kind") or ""),
                        "gt_samples": int(st_data.get("gt_samples") or 0),
                        "gt_ate_mean_m": st_data.get("gt_ate_mean_m"),
                        "gt_ate_rmse_m": st_data.get("gt_ate_rmse_m"),
                        "gt_ate_max_m": st_data.get("gt_ate_max_m"),
                        "gt_err_cur_m": st_data.get("gt_err_cur_m"),
                        "gt_final_rmse_m": st_data.get("gt_final_rmse_m") if (st_data.get("gt_final_rmse_m") or -1) >= 0 else None,
                        "gt_final_max_m": st_data.get("gt_final_max_m") if (st_data.get("gt_final_max_m") or -1) >= 0 else None,
                    }
                    err = str(st_data.get("error") or "")
                    if err:
                        self._last_error = err
                    raw_state = str(st_data.get("state") or "")
                    if self._engine_mode == "motrixsim_lio":
                        # The live simulator owns pause/finalize semantics; completion is decided after the
                        # runner exits (it reports `stopped` when the user finishes the run early).
                        if raw_state == "error":
                            self._state = "error"
                        elif raw_state == "running" and self._state == "loading":
                            self._state = "running"
                    elif raw_state in ("loading", "running", "paused", "completed", "error"):
                        self._state = raw_state
            except Exception:
                pass

        if cloud_path.is_file():
            try:
                raw = cloud_path.read_bytes()
                if len(raw) >= 16:
                    magic, rev, n_pts, n_traj = struct.unpack_from("<4I", raw, 0)
                    if magic == 0x324D4C53:
                        hdr_sz = 16
                    else:
                        rev = 1
                        n_pts, n_traj = magic, rev
                        hdr_sz = 8
                    expected = hdr_sz + n_pts * 16 + n_traj * 16
                    if len(raw) >= expected and n_pts > 0:
                        with self._lock:
                            same_rev = (rev == self._lio_live_rev) and (n_pts >= self._lio_live_count)
                            prev_n = self._lio_live_count if same_rev else 0
                            if same_rev and self._lio_live_bounds:
                                min_x = self._lio_live_bounds["minX"]
                                max_x = self._lio_live_bounds["maxX"]
                                min_y = self._lio_live_bounds["minY"]
                                max_y = self._lio_live_bounds["maxY"]
                                min_z = self._lio_live_bounds["minZ"]
                                max_z = self._lio_live_bounds["maxZ"]
                            else:
                                min_x = min_y = min_z = 1e9
                                max_x = max_y = max_z = -1e9

                        delta_n = n_pts - prev_n
                        if delta_n > 0:
                            add_xyz = bytearray(delta_n * 12)
                            add_lbl = bytearray(delta_n)
                            off = hdr_sz + prev_n * 16
                            for i in range(delta_n):
                                px, py, pz, lbl = struct.unpack_from("<4f", raw, off)
                                off += 16
                                struct.pack_into("<3f", add_xyz, i * 12, px, py, pz)
                                add_lbl[i] = 0 if lbl < 0.5 else (2 if lbl > 1.5 else 1)
                                if px < min_x: min_x = px
                                if px > max_x: max_x = px
                                if py < min_y: min_y = py
                                if py > max_y: max_y = py
                                if pz < min_z: min_z = pz
                                if pz > max_z: max_z = pz
                        else:
                            add_xyz = bytearray()
                            add_lbl = bytearray()

                        traj: list[list[float]] = []
                        t_off = hdr_sz + n_pts * 16
                        for _ in range(n_traj):
                            tx, ty, tz, _tyaw = struct.unpack_from("<4f", raw, t_off)
                            t_off += 16
                            traj.append([round(tx, 3), round(ty, 3), round(tz, 3)])

                        with self._lock:
                            if same_rev:
                                self._lio_live_xyz.extend(add_xyz)
                                self._lio_live_labels.extend(add_lbl)
                            else:
                                self._lio_live_xyz = add_xyz
                                self._lio_live_labels = add_lbl
                                self._lio_live_rev = rev
                            self._lio_live_count = n_pts
                            self._lio_live_traj = traj
                            self._lio_live_bounds = {
                                "minX": round(min_x, 3), "maxX": round(max_x, 3),
                                "minY": round(min_y, 3), "maxY": round(max_y, 3),
                                "minZ": round(min_z, 3), "maxZ": round(max_z, 3),
                            }
                            now_mono = time.monotonic()
                            need_png = (now_mono - self._lio_last_png_ts) >= 0.65 or not self._preview_png
                            if need_png:
                                self._lio_last_png_ts = now_mono
                                xyz_snap = bytes(self._lio_live_xyz)
                                lbl_snap = bytes(self._lio_live_labels)
                        if need_png:
                            preview_png, gw, gh, ox, oy = self._render_lio_topdown_png(
                                xyz_snap, lbl_snap, n_pts, traj, min_x, max_x, min_y, max_y
                            )
                            if preview_png:
                                with self._lock:
                                    self._preview_png = preview_png
                                    self._grid_w = gw
                                    self._grid_h = gh
                                    self._origin_x = ox
                                    self._origin_y = oy
            except Exception:
                pass

    @staticmethod
    def _render_lio_topdown_png(
        xyz_buf: bytearray,
        lbl_buf: bytearray,
        n_pts: int,
        traj: list[list[float]],
        min_x: float,
        max_x: float,
        min_y: float,
        max_y: float,
    ) -> tuple[bytes, int, int, float, float]:
        span_x = max(4.0, (max_x - min_x) + 2.0)
        span_y = max(4.0, (max_y - min_y) + 2.0)
        ox = min_x - 1.0
        oy = min_y - 1.0
        max_dim = 420
        res = max(0.05, max(span_x, span_y) / max_dim)
        w = max(64, min(max_dim, int(math.ceil(span_x / res))))
        h = max(64, min(max_dim, int(math.ceil(span_y / res))))
        rgb = bytearray(w * h * 3)
        # Dark studio slate background
        for i in range(0, len(rgb), 3):
            rgb[i] = 15
            rgb[i + 1] = 23
            rgb[i + 2] = 42

        inv_res = 1.0 / res
        step = max(1, n_pts // 28000)
        for i in range(0, n_pts, step):
            px, py, _pz = struct.unpack_from("<3f", xyz_buf, i * 12)
            gx = int((px - ox) * inv_res)
            gy = int((py - oy) * inv_res)
            if 0 <= gx < w and 0 <= gy < h:
                ry = h - 1 - gy
                off = (ry * w + gx) * 3
                lbl = lbl_buf[i]
                if lbl == 1:  # obstacle wall -> bright cyan/white
                    rgb[off] = 56
                    rgb[off + 1] = 220
                    rgb[off + 2] = 248
                elif lbl == 0:  # ground -> muted teal-slate
                    if rgb[off] < 45:
                        rgb[off] = 36
                        rgb[off + 1] = 74
                        rgb[off + 2] = 92

        # Draw LIO trajectory in warm amber-red + current robot dot in bright green
        for idx, pt in enumerate(traj):
            gx = int((pt[0] - ox) * inv_res)
            gy = int((pt[1] - oy) * inv_res)
            if 1 <= gx < w - 1 and 1 <= gy < h - 1:
                ry = h - 1 - gy
                is_last = idx == len(traj) - 1
                col = (52, 211, 153) if is_last else (251, 146, 60)
                r = 3 if is_last else 1
                for dy in range(-r, r + 1):
                    for dx in range(-r, r + 1):
                        nx, ny = gx + dx, ry + dy
                        if 0 <= nx < w and 0 <= ny < h:
                            o = (ny * w + nx) * 3
                            rgb[o], rgb[o + 1], rgb[o + 2] = col

        return encode_png_rgb(w, h, rgb), w, h, ox, oy

    def _run_lio_subprocess_worker(
        self,
        runner_bin: Path,
        src: Path,
        out_dir: Path,
        config_path: str = "",
        sensor_overrides: dict[str, Any] | None = None,
    ) -> None:
        cmd = [
            str(runner_bin),
            str(src),
            str(out_dir),
            "--speed",
            f"{self._speed:.2f}",
            "--voxel",
            f"{max(0.05, self._resolution):.3f}",
            "--loop",
            "1",
            "--control-file",
            str(out_dir / "control.json"),
        ]
        if config_path:
            cmd.extend(["--config", config_path])
        ov = sensor_overrides or {}
        if ov.get("lidar_topic"):
            cmd.extend(["--lidar-topic", str(ov["lidar_topic"])])
        if ov.get("imu_topic"):
            cmd.extend(["--imu-topic", str(ov["imu_topic"])])
        if isinstance(ov.get("lidar_extrinsics"), dict):
            le = ov["lidar_extrinsics"]
            cmd.extend([
                "--lidar-extrinsic",
                f"{float(le.get('x', 0)):.5f},{float(le.get('y', 0)):.5f},{float(le.get('z', 0)):.5f},"
                f"{float(le.get('roll_deg', 0)):.3f},{float(le.get('pitch_deg', 0)):.3f},{float(le.get('yaw_deg', 0)):.3f}",
            ])
        if isinstance(ov.get("imu_extrinsics"), dict):
            ie = ov["imu_extrinsics"]
            cmd.extend([
                "--imu-extrinsic",
                f"{float(ie.get('x', 0)):.5f},{float(ie.get('y', 0)):.5f},{float(ie.get('z', 0)):.5f},"
                f"{float(ie.get('roll_deg', 0)):.3f},{float(ie.get('pitch_deg', 0)):.3f},{float(ie.get('yaw_deg', 0)):.3f}",
            ])
        if ov.get("imu_acc_scale") in ("g", "9.81", "mps2", "1.0", "1"):
            cmd.extend(["--imu-acc-scale", str(ov["imu_acc_scale"])])
        if ov.get("max_range") is not None:
            cmd.extend(["--max-range", f"{float(ov['max_range']):.2f}"])
        if ov.get("enable_floor_z_prior") is not None:
            cmd.extend(["--floor-z-prior", "1" if ov["enable_floor_z_prior"] else "0"])
        try:
            proc = subprocess.Popen(
                cmd,
                stdout=subprocess.PIPE,
                stderr=subprocess.STDOUT,
            )
            self._lio_proc = proc
        except Exception as exc:
            with self._lock:
                self._state = "error"
                self._last_error = f"启动 Robust-SLAM LIO 失败: {exc}"
            return

        while proc.poll() is None:
            if self._stop_evt.is_set():
                self._write_lio_control(paused=False, stop=True)
            self._ingest_lio_artifacts(out_dir)
            time.sleep(0.22)

        # Final ingest after exit
        self._ingest_lio_artifacts(out_dir)
        rc = proc.returncode
        self._lio_proc = None
        with self._lock:
            if self._stop_evt.is_set():
                if self._state not in ("completed", "error"):
                    self._state = "idle"
            elif rc != 0 and self._state != "error":
                self._state = "error"
                if not self._last_error:
                    self._last_error = f"Robust-SLAM LIO 进程异常退出 (code={rc})"
            elif self._state in ("loading", "running", "paused"):
                self._state = "completed"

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
