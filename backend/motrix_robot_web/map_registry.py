"""Unified Map Asset Registry, Point-Cloud-to-Nav2 Slicer & Robot-Scene Binding.

Zero-heavy-dependency (pure Python stdlib + PyYAML) map management layer:
1. Pure-Python 8-bit grayscale PNG encoder & P2/P5 PGM decoder
2. ASCII & Binary `.pcd` point-cloud parser + auto-ground-calibrated 2D Nav2 occupancy slicer
3. Non-destructive MapEditOverlay baker (fuses virtual walls & erase strokes into deployable PNG)
4. Persistent `data/maps/` registry + per-robot active-map scene bindings (`robot_bindings.json`)
5. Complete Nav2 + Robust-Nav `.zip` deployment bundle generator
"""

from __future__ import annotations

import io
import json
import math
import re
import shutil
import struct
import zipfile
import zlib
from datetime import datetime, timezone
from pathlib import Path
from typing import Any

import yaml

from .robust_nav_bridge import (
    _decode_png_luma,
    road_network_to_yaml,
    zones_to_yaml,
)
from .schemas import MapEditOverlay


def utc_iso() -> str:
    return datetime.now(timezone.utc).strftime("%Y-%m-%dT%H:%M:%SZ")

BUILTIN_MAP_IDS = {
    "fast_slam_20260914",
    "mx_map",
    "r1pro_20260918",
    "parking_hd_1f",
    "parking_hd_2f",
    "parking_hd_3f",
}

ALLOWED_SERVE_FILES = {"map.png", "map.yaml", "cloud.pcd", "edited_map.png", "edited_map.yaml"}
_MAP_ID_RE = re.compile(r"^[a-z0-9][a-z0-9_-]{1,55}$")


# ---------------------------------------------------------------------------
# Pure-Python PNG / PGM Codecs
# ---------------------------------------------------------------------------

def _png_chunk(tag: bytes, payload: bytes) -> bytes:
    crc = zlib.crc32(tag + payload) & 0xFFFFFFFF
    return struct.pack(">I", len(payload)) + tag + payload + struct.pack(">I", crc)


def encode_png_gray(width: int, height: int, pixels: bytes | bytearray) -> bytes:
    """Encode an 8-bit grayscale image (width * height bytes) into a standard PNG."""
    if width <= 0 or height <= 0 or len(pixels) != width * height:
        raise ValueError(f"Invalid grayscale buffer: {width}x{height}, len={len(pixels)}")
    sig = b"\x89PNG\r\n\x1a\n"
    ihdr = struct.pack(">IIBBBBB", width, height, 8, 0, 0, 0, 0)
    raw = bytearray()
    mv = memoryview(pixels)
    for y in range(height):
        raw.append(0)  # Filter type 0 (None)
        row_start = y * width
        raw.extend(mv[row_start : row_start + width])
    idat = zlib.compress(bytes(raw), level=6)
    return sig + _png_chunk(b"IHDR", ihdr) + _png_chunk(b"IDAT", idat) + _png_chunk(b"IEND", b"")


def read_png_dimensions(raw: bytes) -> tuple[int, int]:
    """Read (width, height) from PNG IHDR without external libraries."""
    if len(raw) < 24 or raw[:8] != b"\x89PNG\r\n\x1a\n" or raw[12:16] != b"IHDR":
        raise ValueError("不是有效的 PNG 图像文件")
    w, h = struct.unpack(">II", raw[16:24])
    if w <= 0 or h <= 0 or w > 16384 or h > 16384:
        raise ValueError(f"PNG 尺寸超出允许范围: {w}x{h}")
    return int(w), int(h)


def decode_pgm_to_gray(raw: bytes) -> tuple[int, int, bytes]:
    """Decode ROS binary (P5) or ASCII (P2) PGM occupancy grid to 8-bit grayscale bytes."""
    n = len(raw)
    pos = 0

    def next_token() -> bytes:
        nonlocal pos
        while pos < n:
            b = raw[pos]
            if b in b" \t\r\n":
                pos += 1
            elif b == ord("#"):
                nl = raw.find(b"\n", pos)
                pos = n if nl < 0 else nl + 1
            else:
                break
        start = pos
        while pos < n and raw[pos] not in b" \t\r\n#":
            pos += 1
        return raw[start:pos]

    magic = next_token()
    if magic not in (b"P5", b"P2"):
        raise ValueError(f"不支持的 PGM 格式头: {magic!r}（仅支持 P5/P2）")
    w = int(next_token())
    h = int(next_token())
    maxval = int(next_token())
    if w <= 0 or h <= 0 or maxval <= 0 or w > 16384 or h > 16384:
        raise ValueError(f"无效 PGM 头部参数: {w}x{h}, maxval={maxval}")

    if magic == b"P5":
        # Exactly one whitespace byte separates maxval from raster bytes
        if pos < n and raw[pos] in b" \t\r\n":
            pos += 1
        if maxval < 256:
            need = w * h
            body = raw[pos : pos + need]
            if len(body) < need:
                raise ValueError(f"P5 PGM 像素数据不完整 ({len(body)} < {need})")
            if maxval == 255:
                return w, h, bytes(body)
            return w, h, bytes(int(v * 255 // maxval) for v in body)
        need = w * h * 2
        body = raw[pos : pos + need]
        if len(body) < need:
            raise ValueError("16-bit P5 PGM 像素数据不完整")
        out = bytearray(w * h)
        for i in range(w * h):
            v16 = (body[2 * i] << 8) | body[2 * i + 1]
            out[i] = min(255, int(v16 * 255 // maxval))
        return w, h, bytes(out)

    # P2 ASCII PGM
    vals: list[int] = []
    need = w * h
    while len(vals) < need:
        tok = next_token()
        if not tok:
            break
        v = int(tok)
        vals.append(min(255, int(v * 255 // maxval)) if maxval != 255 else max(0, min(255, v)))
    if len(vals) < need:
        raise ValueError(f"P2 PGM 像素数不足 ({len(vals)} < {need})")
    return w, h, bytes(vals)


def parse_ros_map_yaml(yaml_text: str) -> dict[str, Any]:
    """Parse a standard ROS 2 / Nav2 map YAML text into normalized metadata."""
    loaded = yaml.safe_load(yaml_text) or {}
    if not isinstance(loaded, dict):
        raise ValueError("map.yaml 顶层必须为 YAML 键值对象")
    res = float(loaded.get("resolution", 0.05))
    if not math.isfinite(res) or res <= 0.001 or res > 2.0:
        raise ValueError(f"无效地图分辨率 resolution={res}")
    origin = loaded.get("origin") or [0.0, 0.0, 0.0]
    if not isinstance(origin, (list, tuple)) or len(origin) < 2:
        raise ValueError("map.yaml origin 必须包含 [x, y, yaw]")
    ox = float(origin[0])
    oy = float(origin[1])
    oyaw = float(origin[2]) if len(origin) >= 3 else 0.0
    return {
        "image": str(loaded.get("image") or "map.png"),
        "resolution": round(res, 6),
        "origin": [round(ox, 4), round(oy, 4), round(oyaw, 4)],
        "occupied_thresh": float(loaded.get("occupied_thresh", 0.65)),
        "free_thresh": float(loaded.get("free_thresh", 0.25)),
        "negate": int(loaded.get("negate", 0) or 0),
    }


def format_ros_map_yaml(image_filename: str, meta: dict[str, Any]) -> str:
    """Serialize standard ROS 2 / Nav2 map_server YAML."""
    origin = meta.get("origin") or [0.0, 0.0, 0.0]
    ox = float(origin[0])
    oy = float(origin[1])
    oyaw = float(origin[2]) if len(origin) >= 3 else 0.0
    res = float(meta.get("resolution", 0.05))
    occ = float(meta.get("occupied_thresh", 0.65))
    free = float(meta.get("free_thresh", 0.25))
    neg = int(meta.get("negate", 0) or 0)
    return (
        f"image: {image_filename}\n"
        f"mode: trinary\n"
        f"resolution: {res:.6g}\n"
        f"origin: [{ox:.4f}, {oy:.4f}, {oyaw:.4f}]\n"
        f"negate: {neg}\n"
        f"occupied_thresh: {occ:.2f}\n"
        f"free_thresh: {free:.2f}\n"
    )


# ---------------------------------------------------------------------------
# Pure-Python `.pcd` Parser & 3D -> 2D Nav2 Occupancy Slicer
# ---------------------------------------------------------------------------

def _pcd_field_fmt(ftype: str, fsize: int) -> str:
    if ftype == "F":
        return "d" if fsize == 8 else "f"
    if ftype == "I":
        return {1: "b", 2: "h", 4: "i", 8: "q"}.get(fsize, "i")
    if ftype == "U":
        return {1: "B", 2: "H", 4: "I", 8: "Q"}.get(fsize, "I")
    return "f"


def parse_pcd_xyz(pcd_bytes: bytes, max_sample_points: int = 350_000) -> dict[str, Any]:
    """Parse ASCII or Binary `.pcd` bytes and return sampled finite (x, y, z) tuples + header stats."""
    marker = b"\nDATA "
    idx = pcd_bytes.find(marker)
    if idx < 0:
        if pcd_bytes.startswith(b"DATA "):
            idx = -1
        else:
            raise ValueError("无效 PCD 文件：未找到 DATA 头部标记")
    line_end = pcd_bytes.find(b"\n", idx + 1)
    if line_end < 0:
        raise ValueError("无效 PCD 文件：DATA 行不完整")
    header_text = pcd_bytes[:line_end].decode("ascii", errors="ignore")
    body = pcd_bytes[line_end + 1 :]

    fields: list[str] = []
    sizes: list[int] = []
    types: list[str] = []
    counts: list[int] = []
    points_declared = 0
    data_mode = "ascii"

    for raw_line in header_text.splitlines():
        line = raw_line.strip()
        if not line or line.startswith("#"):
            continue
        parts = line.split()
        key = parts[0].upper()
        if key == "FIELDS":
            fields = [p.lower() for p in parts[1:]]
        elif key == "SIZE":
            sizes = [int(p) for p in parts[1:]]
        elif key == "TYPE":
            types = [p.upper() for p in parts[1:]]
        elif key == "COUNT":
            counts = [int(p) for p in parts[1:]]
        elif key == "POINTS":
            points_declared = int(parts[1])
        elif key == "WIDTH" and points_declared == 0:
            points_declared = int(parts[1])
        elif key == "DATA":
            data_mode = parts[1].lower()

    if "x" not in fields or "y" not in fields or "z" not in fields:
        raise ValueError(f"PCD 缺少 x/y/z 字段（实际字段: {fields}）")
    if not counts:
        counts = [1] * len(fields)
    if not sizes:
        sizes = [4] * len(fields)
    if not types:
        types = ["F"] * len(fields)

    ix, iy, iz = fields.index("x"), fields.index("y"), fields.index("z")
    xs: list[float] = []
    ys: list[float] = []
    zs: list[float] = []
    total_valid = 0

    if data_mode == "ascii":
        lines = body.decode("ascii", errors="ignore").splitlines()
        n_lines = len(lines)
        stride = max(1, n_lines // max_sample_points)
        min_cols = max(ix, iy, iz) + 1
        for i in range(0, n_lines, stride):
            cols = lines[i].split()
            if len(cols) < min_cols:
                continue
            try:
                x = float(cols[ix])
                y = float(cols[iy])
                z = float(cols[iz])
            except ValueError:
                continue
            if math.isfinite(x) and math.isfinite(y) and math.isfinite(z):
                xs.append(x)
                ys.append(y)
                zs.append(z)
                total_valid += 1
        point_count = points_declared or n_lines
    elif data_mode == "binary":
        offsets: list[int] = []
        off = 0
        for s, c in zip(sizes, counts):
            offsets.append(off)
            off += s * c
        point_step = off
        if point_step <= 0:
            raise ValueError("PCD binary 点步长为 0")
        n_pts = min(points_declared, len(body) // point_step) if points_declared > 0 else len(body) // point_step
        stride = max(1, n_pts // max_sample_points)
        ox, oy, oz = offsets[ix], offsets[iy], offsets[iz]
        fx = "<" + _pcd_field_fmt(types[ix], sizes[ix])
        fy = "<" + _pcd_field_fmt(types[iy], sizes[iy])
        fz = "<" + _pcd_field_fmt(types[iz], sizes[iz])
        unpack_x = struct.Struct(fx).unpack_from
        unpack_y = struct.Struct(fy).unpack_from
        unpack_z = struct.Struct(fz).unpack_from
        fast_xyz = (
            ix == 0
            and iy == 1
            and iz == 2
            and ox == 0
            and oy == 4
            and oz == 8
            and types[0] == types[1] == types[2] == "F"
            and sizes[0] == sizes[1] == sizes[2] == 4
        )
        mv = memoryview(body)
        if fast_xyz:
            unpack_3f = struct.Struct("<fff").unpack_from
            for i in range(0, n_pts, stride):
                x, y, z = unpack_3f(mv, i * point_step)
                if math.isfinite(x) and math.isfinite(y) and math.isfinite(z):
                    xs.append(x)
                    ys.append(y)
                    zs.append(z)
                    total_valid += 1
        else:
            for i in range(0, n_pts, stride):
                base = i * point_step
                x = float(unpack_x(mv, base + ox)[0])
                y = float(unpack_y(mv, base + oy)[0])
                z = float(unpack_z(mv, base + oz)[0])
                if math.isfinite(x) and math.isfinite(y) and math.isfinite(z):
                    xs.append(x)
                    ys.append(y)
                    zs.append(z)
                    total_valid += 1
        point_count = points_declared or n_pts
    else:
        raise ValueError(
            f"暂不支持 PCD 数据模式 '{data_mode}'（支持 standard binary 与 ascii；请先转为 uncompressed binary PCD）"
        )

    if total_valid < 8:
        raise ValueError(f"PCD 有效有限点数量过少 ({total_valid} 点)，无法切片生成 2D 栅格")

    return {
        "xs": xs,
        "ys": ys,
        "zs": zs,
        "sampled_count": total_valid,
        "point_count": int(point_count),
        "data_mode": data_mode,
    }


def slice_pcd_to_nav2_grid(
    pcd_bytes: bytes,
    resolution: float = 0.05,
    z_min: float = 0.18,
    z_max: float = 1.90,
    pad_m: float = 0.8,
) -> dict[str, Any]:
    """Slice a 3D `.pcd` map into a clean ROS 2 / Nav2 2D occupancy PNG + YAML metadata."""
    res = max(0.02, min(0.50, float(resolution)))
    z_lo_rel = max(-0.5, min(2.0, float(z_min)))
    z_hi_rel = max(z_lo_rel + 0.15, min(6.0, float(z_max)))

    parsed = parse_pcd_xyz(pcd_bytes)
    xs: list[float] = parsed["xs"]
    ys: list[float] = parsed["ys"]
    zs: list[float] = parsed["zs"]

    min_x, max_x = min(xs), max(xs)
    min_y, max_y = min(ys), max(ys)

    # Auto-calibrate ground elevation from 8th percentile of Z (handles tilted/shifted SLAM frames)
    z_sorted = sorted(zs)
    z_ground = z_sorted[max(0, min(len(z_sorted) - 1, int(len(z_sorted) * 0.08)))]
    ground_top = z_ground + z_lo_rel
    obs_top = z_ground + z_hi_rel

    span_x = max(1.0, (max_x - min_x) + 2.0 * pad_m)
    span_y = max(1.0, (max_y - min_y) + 2.0 * pad_m)
    # Keep grid <= 2000px per axis for crisp UI performance and fast ESDF computation
    max_dim = 2000
    if span_x / res > max_dim or span_y / res > max_dim:
        res = round(max(span_x, span_y) / max_dim, 4)

    origin_x = round(min_x - pad_m, 4)
    origin_y = round(min_y - pad_m, 4)
    width = max(16, int(math.ceil(span_x / res)))
    height = max(16, int(math.ceil(span_y / res)))
    inv_res = 1.0 / res

    ground_hits = bytearray(width * height)
    obs_hits = bytearray(width * height)
    for x, y, z in zip(xs, ys, zs):
        gx = int((x - origin_x) * inv_res)
        gy = int((y - origin_y) * inv_res)
        if gx < 0 or gx >= width or gy < 0 or gy >= height:
            continue
        # Image row 0 is top (max Y), matching standard ROS map_server convention
        idx = (height - 1 - gy) * width + gx
        if z <= ground_top:
            if ground_hits[idx] < 250:
                ground_hits[idx] += 1
        elif z <= obs_top:
            if obs_hits[idx] < 250:
                obs_hits[idx] += 1

    # Minimum obstacle hit threshold: 2 hits for dense SLAM clouds (>50k), 1 hit for sparse clouds
    obs_min_hits = 2 if parsed["sampled_count"] > 50_000 else 1

    # Compose standard Nav2 trinary PNG: 0 = occupied, 254 = free, 205 = unknown
    pixels = bytearray([205]) * (width * height)
    for i in range(width * height):
        if obs_hits[i] >= obs_min_hits:
            pixels[i] = 0
        elif ground_hits[i] > 0:
            pixels[i] = 254

    # 1-pass free-space gap closing (fills 1-pixel LiDAR scanline gaps on floors without eroding walls)
    closed = bytearray(pixels)
    for y in range(1, height - 1):
        row = y * width
        for x in range(1, width - 1):
            i = row + x
            if pixels[i] != 205:
                continue
            free_nbrs = (
                (1 if pixels[i - 1] == 254 else 0)
                + (1 if pixels[i + 1] == 254 else 0)
                + (1 if pixels[i - width] == 254 else 0)
                + (1 if pixels[i + width] == 254 else 0)
            )
            if free_nbrs >= 2:
                closed[i] = 254

    png_bytes = encode_png_gray(width, height, closed)
    yaml_meta = {
        "resolution": round(res, 5),
        "origin": [origin_x, origin_y, 0.0],
        "width": width,
        "height": height,
        "occupied_thresh": 0.65,
        "free_thresh": 0.25,
        "negate": 0,
    }
    return {
        "png_bytes": png_bytes,
        "yaml_meta": yaml_meta,
        "yaml_text": format_ros_map_yaml("map.png", yaml_meta),
        "point_count": parsed["point_count"],
        "sampled_count": parsed["sampled_count"],
        "z_ground_m": round(z_ground, 3),
        "slice_band_m": [round(ground_top, 3), round(obs_top, 3)],
        "bounds_xy_m": [round(min_x, 2), round(max_x, 2), round(min_y, 2), round(max_y, 2)],
    }


def render_edited_nav2_png(
    base_png_path: Path,
    yaml_meta: dict[str, Any],
    edits: MapEditOverlay | None,
) -> bytes:
    """Fuse non-destructive virtual walls & noise-erase strokes onto a base PNG for Nav2 deployment."""
    raw = base_png_path.read_bytes()
    if edits is None or (not edits.virtual_walls and not edits.erase_strokes):
        return raw
    decoded = _decode_png_luma(base_png_path)
    if decoded is None:
        return raw
    w, h, luma = decoded
    buf = bytearray(luma)
    res = max(1e-4, float(yaml_meta.get("resolution", 0.05)))
    origin = yaml_meta.get("origin") or [0.0, 0.0, 0.0]
    ox, oy = float(origin[0]), float(origin[1])

    def world_to_px(wx: float, wy: float) -> tuple[float, float]:
        px = (wx - ox) / res
        py = h - (wy - oy) / res
        return px, py

    def stamp_disk(cx: float, cy: float, radius_px: float, val: int) -> None:
        r = max(1, int(math.ceil(radius_px)))
        ix0, iy0 = int(round(cx)), int(round(cy))
        r2 = radius_px * radius_px
        for dy in range(-r, r + 1):
            yy = iy0 + dy
            if yy < 0 or yy >= h:
                continue
            row = yy * w
            for dx in range(-r, r + 1):
                xx = ix0 + dx
                if xx < 0 or xx >= w:
                    continue
                if dx * dx + dy * dy <= r2 + 0.5:
                    buf[row + xx] = val

    def draw_segment(x1: float, y1: float, x2: float, y2: float, width_m: float, val: int) -> None:
        px1, py1 = world_to_px(x1, y1)
        px2, py2 = world_to_px(x2, y2)
        dist = math.hypot(px2 - px1, py2 - py1)
        steps = max(1, int(math.ceil(dist * 1.5)))
        rad_px = max(1.0, (width_m * 0.5) / res)
        for s in range(steps + 1):
            t = s / steps
            stamp_disk(px1 + (px2 - px1) * t, py1 + (py2 - py1) * t, rad_px, val)

    # Apply erase strokes first (free = 254), then virtual walls on top (occupied = 0)
    for st in edits.erase_strokes:
        pts = st.points or []
        rad_px = max(1.0, float(st.radius_m) / res)
        for i, pt in enumerate(pts):
            if len(pt) < 2:
                continue
            px, py = world_to_px(float(pt[0]), float(pt[1]))
            stamp_disk(px, py, rad_px, 254)
            if i > 0 and len(pts[i - 1]) >= 2:
                draw_segment(float(pts[i - 1][0]), float(pts[i - 1][1]), float(pt[0]), float(pt[1]), float(st.radius_m) * 2.0, 254)

    for wall in edits.virtual_walls:
        thick = float(getattr(wall, "thickness_m", getattr(wall, "width_m", 0.16)))
        draw_segment(float(wall.x1), float(wall.y1), float(wall.x2), float(wall.y2), max(res, thick), 0)

    return encode_png_gray(w, h, buf)


# ---------------------------------------------------------------------------
# Unified Persistent Map Registry & Per-Robot Scene Bindings
# ---------------------------------------------------------------------------

class MapRegistry:
    """Manages built-in + user-uploaded 2D/3D maps and per-robot active-map scene bindings."""

    def __init__(self, frontend_dir: Path, data_dir: Path) -> None:
        self.frontend_dir = frontend_dir
        self.maps_dir = data_dir / "maps"
        self.maps_dir.mkdir(parents=True, exist_ok=True)
        self.registry_file = self.maps_dir / "registry.json"
        self.bindings_file = self.maps_dir / "robot_bindings.json"
        self.custom_maps: dict[str, dict[str, Any]] = {}
        self.robot_bindings: dict[str, dict[str, Any]] = {}
        self._load()

    def _load(self) -> None:
        if self.registry_file.exists():
            try:
                raw = json.loads(self.registry_file.read_text(encoding="utf-8"))
                items = raw.get("maps") if isinstance(raw, dict) else raw
                if isinstance(items, list):
                    for m in items:
                        if isinstance(m, dict) and m.get("id"):
                            mid = str(m["id"])
                            if (self.maps_dir / mid / "map.png").exists():
                                self.custom_maps[mid] = m
            except Exception:
                self.custom_maps = {}
        if self.bindings_file.exists():
            try:
                raw = json.loads(self.bindings_file.read_text(encoding="utf-8"))
                if isinstance(raw, dict):
                    self.robot_bindings = raw.get("bindings") if isinstance(raw.get("bindings"), dict) else raw
            except Exception:
                self.robot_bindings = {}

    def _save_registry(self) -> None:
        payload = {"version": 1, "maps": list(self.custom_maps.values())}
        self.registry_file.write_text(json.dumps(payload, ensure_ascii=False, indent=2), encoding="utf-8")

    def _save_bindings(self) -> None:
        payload = {"version": 1, "bindings": self.robot_bindings}
        self.bindings_file.write_text(json.dumps(payload, ensure_ascii=False, indent=2), encoding="utf-8")

    def _slugify_map_id(self, raw_id: str, fallback_name: str) -> str:
        cand = re.sub(r"[^a-z0-9_-]+", "_", (raw_id or fallback_name or "custom_map").strip().lower()).strip("_-")
        if not cand or len(cand) < 2:
            cand = "custom_map"
        if not cand[0].isalnum():
            cand = f"m_{cand}"
        cand = cand[:44]
        base = cand
        idx = 2
        while cand in BUILTIN_MAP_IDS or cand in self.custom_maps:
            cand = f"{base}_{idx}"
            idx += 1
        return cand

    def builtin_maps(self) -> list[dict[str, Any]]:
        fast_slam_map = {
            "id": "fast_slam_20260914",
            "name": "R1 Pro Fast-SLAM Plus 高精地图 (bag_20260914 · 0.05m/pix + 98.1万点 3D 点云)",
            "kind": "recorded_slam_map",
            "is_custom": False,
            "robot_tags": [],
            "image_url": "/assets/maps/fast_slam_20260914/bag_20260914_map.png",
            "yaml_url": "/assets/maps/fast_slam_20260914/bag_20260914_map.yaml",
            "yaml": {"resolution": 0.05, "origin": [-14.8, -29.1, 0.0], "width": 709, "height": 755},
            "pointcloud": {
                "available": True,
                "live": False,
                "source": "recorded_lidar_pcd",
                "pcd_url": "/assets/maps/fast_slam_20260914/virtual_machine_map.pcd",
                "point_count": 981005,
                "frame": "map",
                "label": "真实 R1 Pro Fast-SLAM Plus 高密建图点云 (virtual_machine_map.pcd · 981,005 点 · 离线静态地图，非实时扫描)",
            },
        }
        mx_map = {
            "id": "mx_map",
            "name": "R1 Pro pc10 Web 现场 2D 地图 (mx_map · 0.05m/pix)",
            "kind": "occupancy_grid",
            "is_custom": False,
            "robot_tags": [],
            "image_url": "/assets/mx_map.png",
            "yaml_url": "/assets/mx_map.yaml",
            "yaml": {"resolution": 0.05, "origin": [-9.19, -7.85, 0.0], "width": 321, "height": 349},
            "pointcloud": {
                "available": True,
                "live": False,
                "source": "mock_from_occupancy",
                "pcd_url": None,
                "frame": "map",
                "label": "Mock 示例点云，由本地 2D 占用栅格生成，不是真实激光雷达或现场采集。",
            },
        }
        robust_slam_map = {
            "id": "r1pro_20260918",
            "name": "R1 Pro Robust-SLAM 压缩对照图 (r1pro_20260918 · 0.15m/pix + 21.5万点)",
            "kind": "recorded_slam_map",
            "is_custom": False,
            "robot_tags": [],
            "image_url": "/assets/maps/r1pro_20260918/r1pro_map.png",
            "yaml_url": "/assets/maps/r1pro_20260918/r1pro_map.yaml",
            "yaml": {"resolution": 0.15, "origin": [-28.05, -21.75, 0.0], "width": 274, "height": 317},
            "pointcloud": {
                "available": True,
                "live": False,
                "source": "recorded_lidar_pcd",
                "pcd_url": "/assets/maps/r1pro_20260918/r1pro_map.pcd",
                "point_count": 215046,
                "area_m2": 1404.0,
                "frame": "map",
                "label": "真实 R1 Pro Robust-SLAM 压缩建图点云 (r1pro_20260918 · 215,046 点 · 离线静态地图，非实时扫描)",
            },
        }
        parking_maps: list[dict[str, Any]] = []
        parking_dir = self.frontend_dir / "assets" / "maps" / "parking_hd"
        for fid, fname, w, h, ox, oy in (
            (1, "1F 入口大厅", 2576, 3355, -18.5, -141.05),
            (2, "2F 主车库层", 1597, 1567, 22.8, -57.95),
            (3, "3F 螺旋坡道层", 1451, 1580, 29.85, -58.35),
        ):
            if (parking_dir / f"floor_{fid}_hd.png").exists():
                parking_maps.append(
                    {
                        "id": f"parking_hd_{fid}f",
                        "name": f"7层地库 Cartographer 级高清分层图 ({fname} · 0.05m/pix)",
                        "kind": "hd_floor_map",
                        "is_custom": False,
                        "robot_tags": [],
                        "floor_id": fid,
                        "image_url": f"/assets/maps/parking_hd/floor_{fid}_hd.png",
                        "yaml_url": f"/assets/maps/parking_hd/floor_{fid}_hd.yaml",
                        "yaml": {"resolution": 0.05, "origin": [ox, oy, 0.0], "width": w, "height": h},
                        "pointcloud": {
                            "available": True,
                            "live": False,
                            "source": "mock_from_occupancy",
                            "pcd_url": None,
                            "frame": "map",
                            "label": f"Cartographer 级 0.05m 高清分层底图 ({fname}) · 支持一键载入 3D 骨架路网",
                        },
                    }
                )
        return [fast_slam_map, mx_map, robust_slam_map, *parking_maps]

    def _serialize_custom_entry(self, m: dict[str, Any]) -> dict[str, Any]:
        mid = str(m["id"])
        has_pcd = bool(m.get("has_pcd")) and (self.maps_dir / mid / "cloud.pcd").exists()
        pts = int(m.get("point_count") or 0)
        ym = dict(m.get("yaml") or {})
        return {
            "id": mid,
            "name": str(m.get("name") or mid),
            "kind": str(m.get("kind") or ("custom_pcd_map" if has_pcd else "custom_occupancy_grid")),
            "is_custom": True,
            "robot_tags": list(m.get("robot_tags") or []),
            "created_at": str(m.get("created_at") or ""),
            "image_url": f"/api/navigation/maps/{mid}/files/map.png",
            "yaml_url": f"/api/navigation/maps/{mid}/files/map.yaml",
            "yaml": ym,
            "pointcloud": {
                "available": True,
                "live": False,
                "source": "recorded_lidar_pcd" if has_pcd else "mock_from_occupancy",
                "pcd_url": f"/api/navigation/maps/{mid}/files/cloud.pcd" if has_pcd else None,
                "point_count": pts if has_pcd else 0,
                "frame": "map",
                "label": (
                    f"自定义导入 3D 点云地图 ({mid} · {pts:,} 点 · 自动切片 {ym.get('resolution', 0.05)}m/pix 栅格)"
                    if has_pcd
                    else f"自定义导入 2D 占用栅格 ({mid} · {ym.get('resolution', 0.05)}m/pix)"
                ),
            },
        }

    def list_maps_for_robot(
        self,
        robot_id: str,
        robot_type: str,
        is_custom_robot: bool = False,
        extra_maps: list[dict[str, Any]] | None = None,
    ) -> tuple[list[dict[str, Any]], str]:
        """Return (maps_list, default_map_id) scoped to robot capabilities & persisted scene bindings."""
        custom_entries = [
            self._serialize_custom_entry(m)
            for m in self.custom_maps.values()
            if not m.get("robot_tags")
            or robot_id in m.get("robot_tags", [])
            or robot_type in m.get("robot_tags", [])
        ]
        # Newest custom maps first so newly imported scenes are immediately visible
        custom_entries.sort(key=lambda x: x.get("created_at") or "", reverse=True)

        if is_custom_robot:
            base = [dict(em, is_custom=False) for em in (extra_maps or [])]
            maps = [*custom_entries, *base]
            fallback_default = maps[0]["id"] if maps else ""
        else:
            maps = [*custom_entries, *self.builtin_maps()]
            fallback_default = "fast_slam_20260914"

        saved_mid = str((self.robot_bindings.get(robot_id) or {}).get("active_map_id") or "").strip()
        valid_ids = {m["id"] for m in maps}
        default_id = saved_mid if saved_mid in valid_ids else fallback_default
        return maps, default_id

    def get_map_entry(self, map_id: str) -> dict[str, Any] | None:
        mid = str(map_id or "").strip()
        if mid in self.custom_maps:
            return self._serialize_custom_entry(self.custom_maps[mid])
        for b in self.builtin_maps():
            if b["id"] == mid:
                return b
        return None

    def resolve_map_disk_assets(self, map_id: str) -> tuple[Path, dict[str, Any], Path | None]:
        """Resolve (png_path, yaml_meta, optional_pcd_path) for ESDF computation & Nav2 deployment."""
        mid = str(map_id or "fast_slam_20260914").strip()
        if mid in self.custom_maps:
            entry = self.custom_maps[mid]
            d = self.maps_dir / mid
            png_p = d / "map.png"
            pcd_p = d / "cloud.pcd"
            if png_p.exists():
                return png_p, dict(entry.get("yaml") or {}), (pcd_p if pcd_p.exists() else None)

        builtin_disk: dict[str, tuple[Path, dict[str, Any], Path | None]] = {
            "fast_slam_20260914": (
                self.frontend_dir / "assets/maps/fast_slam_20260914/bag_20260914_map.png",
                {"resolution": 0.05, "origin": [-14.8, -29.1, 0.0], "width": 709, "height": 755},
                self.frontend_dir / "assets/maps/fast_slam_20260914/virtual_machine_map.pcd",
            ),
            "mx_map": (
                self.frontend_dir / "assets/mx_map.png",
                {"resolution": 0.05, "origin": [-9.19, -7.85, 0.0], "width": 321, "height": 349},
                None,
            ),
            "r1pro_20260918": (
                self.frontend_dir / "assets/maps/r1pro_20260918/r1pro_map.png",
                {"resolution": 0.15, "origin": [-28.05, -21.75, 0.0], "width": 274, "height": 317},
                self.frontend_dir / "assets/maps/r1pro_20260918/r1pro_map.pcd",
            ),
            "parking_hd_1f": (
                self.frontend_dir / "assets/maps/parking_hd/floor_1_hd.png",
                {"resolution": 0.05, "origin": [-18.5, -141.05, 0.0], "width": 2576, "height": 3355},
                None,
            ),
            "parking_hd_2f": (
                self.frontend_dir / "assets/maps/parking_hd/floor_2_hd.png",
                {"resolution": 0.05, "origin": [22.8, -57.95, 0.0], "width": 1597, "height": 1567},
                None,
            ),
            "parking_hd_3f": (
                self.frontend_dir / "assets/maps/parking_hd/floor_3_hd.png",
                {"resolution": 0.05, "origin": [29.85, -58.35, 0.0], "width": 1451, "height": 1580},
                None,
            ),
        }
        return builtin_disk.get(mid, builtin_disk["fast_slam_20260914"])

    def get_custom_file_path(self, map_id: str, filename: str) -> Path | None:
        mid = str(map_id or "").strip()
        fname = str(filename or "").strip()
        if fname not in ALLOWED_SERVE_FILES or not _MAP_ID_RE.match(mid):
            return None
        p = (self.maps_dir / mid / fname).resolve()
        if not str(p).startswith(str(self.maps_dir.resolve())) or not p.is_file():
            return None
        return p

    def set_robot_active_map(self, robot_id: str, map_id: str) -> dict[str, Any]:
        rid = str(robot_id or "").strip()
        mid = str(map_id or "").strip()
        if not rid or not mid:
            raise ValueError("robot_id 与 map_id 均不能为空")
        entry = {
            "robot_id": rid,
            "active_map_id": mid,
            "updated_at": utc_iso(),
        }
        self.robot_bindings[rid] = entry
        self._save_bindings()
        return entry

    def get_robot_binding(self, robot_id: str) -> dict[str, Any]:
        return dict(self.robot_bindings.get(robot_id) or {})

    # ---- Zero-Code Importers ----

    def import_upload(
        self,
        raw_bytes: bytes,
        filename: str,
        name: str = "",
        map_id: str = "",
        resolution: float = 0.05,
        origin_x: float = 0.0,
        origin_y: float = 0.0,
        z_min: float = 0.18,
        z_max: float = 1.90,
        robot_tags: list[str] | None = None,
    ) -> dict[str, Any]:
        """Import a `.pcd`, `.png`, `.pgm`, or `.zip` (grid + yaml + optional pcd) into persistent MapRegistry."""
        if not raw_bytes:
            raise ValueError("上传文件内容为空")
        fname = str(filename or "upload.pcd").strip()
        ext = Path(fname).suffix.lower()
        stem = Path(fname).stem or "custom_map"
        display_name = str(name or stem).strip()[:80]
        mid = self._slugify_map_id(map_id, stem)
        tags = [t.strip() for t in (robot_tags or []) if t and t.strip()]

        png_bytes: bytes | None = None
        yaml_meta: dict[str, Any] | None = None
        pcd_bytes: bytes | None = None
        point_count = 0
        slice_info: dict[str, Any] = {}

        if ext == ".pcd":
            sliced = slice_pcd_to_nav2_grid(raw_bytes, resolution=resolution, z_min=z_min, z_max=z_max)
            png_bytes = sliced["png_bytes"]
            yaml_meta = sliced["yaml_meta"]
            pcd_bytes = raw_bytes
            point_count = sliced["point_count"]
            slice_info = {
                "z_ground_m": sliced["z_ground_m"],
                "slice_band_m": sliced["slice_band_m"],
                "bounds_xy_m": sliced["bounds_xy_m"],
            }
        elif ext in (".png", ".pgm"):
            if ext == ".pgm":
                w, h, gray = decode_pgm_to_gray(raw_bytes)
                png_bytes = encode_png_gray(w, h, gray)
            else:
                w, h = read_png_dimensions(raw_bytes)
                png_bytes = raw_bytes
            yaml_meta = {
                "resolution": round(max(0.005, min(2.0, float(resolution))), 6),
                "origin": [round(float(origin_x), 4), round(float(origin_y), 4), 0.0],
                "width": w,
                "height": h,
                "occupied_thresh": 0.65,
                "free_thresh": 0.25,
                "negate": 0,
            }
        elif ext == ".zip":
            try:
                zf = zipfile.ZipFile(io.BytesIO(raw_bytes))
            except zipfile.BadZipFile as exc:
                raise ValueError("无效的 ZIP 地图压缩包") from exc
            with zf:
                yaml_raw: str | None = None
                img_raw: tuple[str, bytes] | None = None
                for info in zf.infolist():
                    if info.is_dir() or "__MACOSX" in info.filename:
                        continue
                    bn = Path(info.filename).name
                    if bn.startswith("._"):
                        continue
                    sub_ext = Path(bn).suffix.lower()
                    if sub_ext == ".pcd" and pcd_bytes is None:
                        pcd_bytes = zf.read(info)
                    elif sub_ext in (".yaml", ".yml") and yaml_raw is None and "road" not in bn.lower() and "zone" not in bn.lower():
                        yaml_raw = zf.read(info).decode("utf-8", errors="ignore")
                    elif sub_ext in (".png", ".pgm") and img_raw is None:
                        img_raw = (sub_ext, zf.read(info))

                if img_raw is not None:
                    sub_ext, ibytes = img_raw
                    if sub_ext == ".pgm":
                        w, h, gray = decode_pgm_to_gray(ibytes)
                        png_bytes = encode_png_gray(w, h, gray)
                    else:
                        w, h = read_png_dimensions(ibytes)
                        png_bytes = ibytes
                    if yaml_raw:
                        parsed_y = parse_ros_map_yaml(yaml_raw)
                        yaml_meta = {**parsed_y, "width": w, "height": h}
                    else:
                        yaml_meta = {
                            "resolution": round(max(0.005, min(2.0, float(resolution))), 6),
                            "origin": [round(float(origin_x), 4), round(float(origin_y), 4), 0.0],
                            "width": w,
                            "height": h,
                            "occupied_thresh": 0.65,
                            "free_thresh": 0.25,
                            "negate": 0,
                        }
                    if pcd_bytes is not None:
                        try:
                            point_count = parse_pcd_xyz(pcd_bytes, max_sample_points=1000)["point_count"]
                        except Exception:
                            point_count = 0
                elif pcd_bytes is not None:
                    sliced = slice_pcd_to_nav2_grid(pcd_bytes, resolution=resolution, z_min=z_min, z_max=z_max)
                    png_bytes = sliced["png_bytes"]
                    yaml_meta = sliced["yaml_meta"]
                    point_count = sliced["point_count"]
                    slice_info = {
                        "z_ground_m": sliced["z_ground_m"],
                        "slice_band_m": sliced["slice_band_m"],
                        "bounds_xy_m": sliced["bounds_xy_m"],
                    }
                else:
                    raise ValueError("ZIP 包内未找到 .pcd、.png 或 .pgm 地图文件")
        else:
            raise ValueError(f"不支持的地图文件扩展名 '{ext}'（支持 .pcd / .zip / .png / .pgm）")

        assert png_bytes is not None and yaml_meta is not None
        out_dir = self.maps_dir / mid
        out_dir.mkdir(parents=True, exist_ok=True)
        (out_dir / "map.png").write_bytes(png_bytes)
        (out_dir / "map.yaml").write_text(format_ros_map_yaml("map.png", yaml_meta), encoding="utf-8")
        if pcd_bytes is not None:
            (out_dir / "cloud.pcd").write_bytes(pcd_bytes)

        record = {
            "id": mid,
            "name": display_name,
            "kind": "custom_pcd_map" if pcd_bytes is not None else "custom_occupancy_grid",
            "has_pcd": pcd_bytes is not None,
            "point_count": point_count,
            "robot_tags": tags,
            "yaml": yaml_meta,
            "slice_info": slice_info,
            "created_at": utc_iso(),
        }
        self.custom_maps[mid] = record
        self._save_registry()
        return {
            "ok": True,
            "map": self._serialize_custom_entry(record),
            "slice_info": slice_info,
        }

    def save_live_map_snapshot(
        self,
        png_bytes: bytes,
        yaml_meta: dict[str, Any],
        name: str = "",
        map_id: str = "",
        robot_tags: list[str] | None = None,
    ) -> dict[str, Any]:
        """Persist a live ROS 2 `/map` PNG + metadata snapshot permanently into MapRegistry."""
        w, h = read_png_dimensions(png_bytes)
        ym = {
            "resolution": round(float(yaml_meta.get("resolution", 0.05)), 6),
            "origin": list(yaml_meta.get("origin") or [0.0, 0.0, 0.0])[:3],
            "width": w,
            "height": h,
            "occupied_thresh": float(yaml_meta.get("occupied_thresh", 0.65)),
            "free_thresh": float(yaml_meta.get("free_thresh", 0.25)),
            "negate": int(yaml_meta.get("negate", 0) or 0),
        }
        if len(ym["origin"]) < 3:
            ym["origin"] = [*ym["origin"], 0.0][:3]
        ts_tag = utc_iso().replace(":", "").replace("-", "").replace("T", "_")[:15]
        mid = self._slugify_map_id(map_id, f"live_map_{ts_tag}")
        display_name = str(name or f"实机固化地图 ({mid} · {w}x{h} · {ym['resolution']}m/pix)").strip()[:80]
        out_dir = self.maps_dir / mid
        out_dir.mkdir(parents=True, exist_ok=True)
        (out_dir / "map.png").write_bytes(png_bytes)
        (out_dir / "map.yaml").write_text(format_ros_map_yaml("map.png", ym), encoding="utf-8")
        record = {
            "id": mid,
            "name": display_name,
            "kind": "saved_live_map",
            "has_pcd": False,
            "point_count": 0,
            "robot_tags": [t.strip() for t in (robot_tags or []) if t and t.strip()],
            "yaml": ym,
            "created_at": utc_iso(),
        }
        self.custom_maps[mid] = record
        self._save_registry()
        return {"ok": True, "map": self._serialize_custom_entry(record)}

    def update_custom_map(self, map_id: str, name: str | None = None, robot_tags: list[str] | None = None) -> dict[str, Any]:
        mid = str(map_id or "").strip()
        if mid in BUILTIN_MAP_IDS:
            raise ValueError(f"内置地图 '{mid}' 不可修改元数据")
        if mid not in self.custom_maps:
            raise KeyError(f"未找到自定义地图: {mid}")
        rec = self.custom_maps[mid]
        if name is not None and str(name).strip():
            rec["name"] = str(name).strip()[:80]
        if robot_tags is not None:
            rec["robot_tags"] = [str(t).strip() for t in robot_tags if str(t).strip()]
        self._save_registry()
        return {"ok": True, "map": self._serialize_custom_entry(rec)}

    def delete_custom_map(self, map_id: str) -> bool:
        mid = str(map_id or "").strip()
        if mid in BUILTIN_MAP_IDS:
            raise ValueError(f"内置地图 '{mid}' 受保护，不可删除")
        if mid not in self.custom_maps:
            return False
        del self.custom_maps[mid]
        d = self.maps_dir / mid
        if d.exists():
            shutil.rmtree(d, ignore_errors=True)
        changed_bindings = False
        for rid, b in list(self.robot_bindings.items()):
            if b.get("active_map_id") == mid:
                del self.robot_bindings[rid]
                changed_bindings = True
        self._save_registry()
        if changed_bindings:
            self._save_bindings()
        return True

    def materialize_deploy_files(
        self,
        map_id: str,
        edits: MapEditOverlay | None,
        road_network: dict[str, Any],
        zones: list[dict[str, Any]],
    ) -> dict[str, Any]:
        """Bake virtual walls & erase strokes into a clean Nav2 + Robust-Nav deploy directory."""
        png_p, ym, pcd_p = self.resolve_map_disk_assets(map_id)
        deploy_dir = self.maps_dir / "_deploy" / re.sub(r"[^a-z0-9_-]+", "_", str(map_id).lower())
        deploy_dir.mkdir(parents=True, exist_ok=True)

        baked_png = render_edited_nav2_png(png_p, ym, edits)
        out_png = deploy_dir / "map.png"
        out_yaml = deploy_dir / "map.yaml"
        out_rn = deploy_dir / "road_network.yaml"
        out_zones = deploy_dir / "zones.yaml"

        out_png.write_bytes(baked_png)
        yaml_txt = format_ros_map_yaml("map.png", ym)
        out_yaml.write_text(yaml_txt, encoding="utf-8")
        rn_txt = road_network_to_yaml(road_network)
        z_txt = zones_to_yaml(zones)
        out_rn.write_text(rn_txt, encoding="utf-8")
        out_zones.write_text(z_txt, encoding="utf-8")

        return {
            "map_id": map_id,
            "deploy_dir": str(deploy_dir),
            "map_png_path": str(out_png),
            "map_yaml_path": str(out_yaml),
            "road_network_yaml_path": str(out_rn),
            "zones_yaml_path": str(out_zones),
            "pcd_path": str(pcd_p) if pcd_p and pcd_p.exists() else "",
            "baked_png_bytes": baked_png,
            "map_yaml_text": yaml_txt,
            "road_network_yaml": rn_txt,
            "zones_yaml": z_txt,
            "yaml_meta": ym,
        }

    def export_map_bundle_zip(
        self,
        map_id: str,
        edits: MapEditOverlay | None,
        road_network: dict[str, Any],
        zones: list[dict[str, Any]],
        waypoints: list[dict[str, Any]],
    ) -> bytes:
        """Export a complete Nav2 + Robust-Nav ready-to-deploy `.zip` map bundle."""
        mat = self.materialize_deploy_files(map_id, edits, road_network, zones)
        buf = io.BytesIO()
        apply_sh = (
            "#!/usr/bin/env bash\n"
            "set -euo pipefail\n"
            'MAP_DIR="$(cd "$(dirname "$0")" && pwd)"\n'
            'echo "Loading Nav2 2D map from $MAP_DIR/map.yaml ..."\n'
            'ros2 service call /map_server/load_map nav2_msgs/srv/LoadMap "{map_url: \'$MAP_DIR/map.yaml\'}"\n'
            'echo "Done. If you also replaced the 3D localization PCD, trigger localization spin while stationary."\n'
        )
        with zipfile.ZipFile(buf, "w", zipfile.ZIP_DEFLATED) as zf:
            zf.writestr(f"{map_id}/map.png", mat["baked_png_bytes"])
            zf.writestr(f"{map_id}/map.yaml", mat["map_yaml_text"])
            zf.writestr(f"{map_id}/road_network.yaml", mat["road_network_yaml"])
            zf.writestr(f"{map_id}/zones.yaml", mat["zones_yaml"])
            zf.writestr(f"{map_id}/waypoints.json", json.dumps(waypoints, ensure_ascii=False, indent=2))
            zf.writestr(f"{map_id}/apply_to_nav2.sh", apply_sh)
            if mat["pcd_path"]:
                zf.write(mat["pcd_path"], arcname=f"{map_id}/cloud.pcd")
        return buf.getvalue()
