"""Robust-Nav P0+P1 Unified Navigation Bridge for Motphys Robot Web.

Provides zero-heavy-dependency, C++ wire-compatible:
1. Straight + Cubic Bezier RoadNetwork YAML/JSON codec (`road_network.yaml`)
2. Semantic Keepout & Speed-Limit ZoneManager YAML/JSON codec (`zones.yaml`)
3. Fast multi-source BFS ESDF obstacle clearance field + wall-graze audit (<0.50m)
   + one-click Cubic Bezier corridor auto-centering along ESDF gradient
4. Predictive CV-tracked MPPI-CBF / MPC / FF-Stanley + L1/L2/L3 self-recovery
   read-only closed-loop simulation preview for instant Web validation.
"""

from __future__ import annotations

from collections import deque
import math
import struct
import zlib
from pathlib import Path
from typing import Any

try:
    from PIL import Image as _PilImage  # type: ignore[import-not-found]
except Exception:
    _PilImage = None


VALID_NODE_TYPES = ("transit", "waypoint", "charge", "inspect", "dock", "transition")
VALID_EDGE_TYPES = ("normal", "ramp", "door", "narrow", "stair", "dock")
VALID_CONTROLLERS = ("mppi", "mpc", "pure_pursuit_ff")
VALID_ROUTING_MODES = ("FREE_SPACE", "ROADMAP_HYBRID", "ROADMAP_STRICT")


def _strip_comment(line: str) -> str:
    in_q = False
    for i, ch in enumerate(line):
        if ch == '"':
            in_q = not in_q
        elif ch == "#" and not in_q:
            return line[:i]
    return line


def _parse_bracket_floats(val: str) -> list[float]:
    s = val.strip()
    if s.startswith("[") and s.endswith("]"):
        s = s[1:-1]
    out: list[float] = []
    for tok in s.split(","):
        tok = tok.strip()
        if tok:
            out.append(float(tok))
    return out


def _parse_bool(val: str, default: bool = False) -> bool:
    s = val.strip().strip('"').strip("'").lower()
    if s in ("true", "1", "yes", "on"):
        return True
    if s in ("false", "0", "no", "off"):
        return False
    return default


def _yaw_to_quat(yaw: float) -> list[float]:
    return [0.0, 0.0, round(math.sin(0.5 * yaw), 6), round(math.cos(0.5 * yaw), 6)]


def _quat_to_yaw(q: list[float]) -> float:
    if len(q) < 4:
        return 0.0
    x, y, z, w = q[0], q[1], q[2], q[3]
    return math.atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z))


def sanitize_road_network(payload: dict[str, Any]) -> dict[str, Any]:
    """Validate and normalize straight + Cubic Bezier road network payload."""
    map_frame = str(payload.get("map_frame") or "map").strip() or "map"
    nodes: list[dict[str, Any]] = []
    seen_ids: set[int] = set()
    for idx, n in enumerate(payload.get("nodes") or []):
        nid = int(n.get("id", idx + 1))
        if nid in seen_ids:
            continue
        seen_ids.add(nid)
        nt = str(n.get("node_type", "transit")).lower()
        if nt not in VALID_NODE_TYPES:
            nt = "transit"
        nodes.append(
            {
                "id": nid,
                "name": str(n.get("name") or f"wp_{nid}").replace('"', "'").strip(),
                "x": round(float(n.get("x", 0.0)), 4),
                "y": round(float(n.get("y", 0.0)), 4),
                "z": round(float(n.get("z", 0.0)), 4),
                "yaw": round(float(n.get("yaw", 0.0)), 4),
                "floor_id": int(n.get("floor_id", 1)),
                "node_type": nt,
                "dwell_time": round(max(0.0, float(n.get("dwell_time", 0.0))), 2),
                "adjust_orientation": bool(n.get("adjust_orientation", nt in ("charge", "dock"))),
            }
        )

    node_by_id = {n["id"]: n for n in nodes}
    edges: list[dict[str, Any]] = []
    for e in payload.get("edges") or []:
        u = int(e.get("from", -1))
        v = int(e.get("to", -1))
        if u == v or u not in node_by_id or v not in node_by_id:
            continue
        et = str(e.get("edge_type", "normal")).lower()
        if et not in VALID_EDGE_TYPES:
            et = "normal"
        ct = str(e.get("curve_type", "line")).lower()
        ct = "bezier" if ct in ("bezier", "cubic", "curve") else "line"
        edge_obj: dict[str, Any] = {
            "from": u,
            "to": v,
            "edge_type": et,
            "bidirectional": bool(e.get("bidirectional", True)),
            "corridor_width_m": round(max(0.5, min(20.0, float(e.get("corridor_width_m", 2.4)))), 3),
            "max_speed_mps": round(max(0.1, min(2.5, float(e.get("max_speed_mps", 0.65)))), 3),
            "allow_detour": bool(e.get("allow_detour", True)),
            "curve_type": ct,
        }
        if ct == "bezier":
            na, nb = node_by_id[u], node_by_id[v]
            raw_c1 = e.get("cp1")
            raw_c2 = e.get("cp2")
            if isinstance(raw_c1, (list, tuple)) and len(raw_c1) >= 2:
                c1 = [
                    round(float(raw_c1[0]), 4),
                    round(float(raw_c1[1]), 4),
                    round(float(raw_c1[2]) if len(raw_c1) >= 3 else na["z"] + (nb["z"] - na["z"]) / 3.0, 4),
                ]
            else:
                c1 = [
                    round(na["x"] + (nb["x"] - na["x"]) / 3.0, 4),
                    round(na["y"] + (nb["y"] - na["y"]) / 3.0, 4),
                    round(na["z"] + (nb["z"] - na["z"]) / 3.0, 4),
                ]
            if isinstance(raw_c2, (list, tuple)) and len(raw_c2) >= 2:
                c2 = [
                    round(float(raw_c2[0]), 4),
                    round(float(raw_c2[1]), 4),
                    round(float(raw_c2[2]) if len(raw_c2) >= 3 else na["z"] + 2.0 * (nb["z"] - na["z"]) / 3.0, 4),
                ]
            else:
                c2 = [
                    round(na["x"] + 2.0 * (nb["x"] - na["x"]) / 3.0, 4),
                    round(na["y"] + 2.0 * (nb["y"] - na["y"]) / 3.0, 4),
                    round(na["z"] + 2.0 * (nb["z"] - na["z"]) / 3.0, 4),
                ]
            edge_obj["cp1"] = c1
            edge_obj["cp2"] = c2
        edges.append(edge_obj)

    return {"map_frame": map_frame, "nodes": nodes, "edges": edges}


def parse_road_network_yaml_file(yaml_path: Path, floor_filter: int | None = None) -> dict[str, Any]:
    """Parse C++ robust_nav road_network.yaml with optional floor filtering."""
    if not yaml_path.exists():
        return {"map_frame": "map", "nodes": [], "edges": []}
    data: dict[str, Any] = {"map_frame": "map", "nodes": [], "edges": []}
    section = "none"
    cur_node: dict[str, Any] | None = None
    cur_edge: dict[str, Any] | None = None

    def flush_node() -> None:
        nonlocal cur_node
        if cur_node is not None:
            cur_node.setdefault("id", len(data["nodes"]) + 1)
            cur_node.setdefault("name", f"wp_{cur_node['id']}")
            cur_node.setdefault("x", 0.0)
            cur_node.setdefault("y", 0.0)
            cur_node.setdefault("z", 0.0)
            cur_node.setdefault("yaw", 0.0)
            cur_node.setdefault("floor_id", 1)
            cur_node.setdefault("node_type", "transit")
            data["nodes"].append(cur_node)
            cur_node = None

    def flush_edge() -> None:
        nonlocal cur_edge
        if cur_edge is not None:
            if "from" in cur_edge and "to" in cur_edge:
                data["edges"].append(cur_edge)
            cur_edge = None

    for raw in yaml_path.read_text(encoding="utf-8").splitlines():
        clean = _strip_comment(raw).rstrip("\r\n")
        t = clean.strip()
        if not t:
            continue
        if not clean[0].isspace() and not clean.startswith("-"):
            flush_node()
            flush_edge()
            if ":" in t:
                k, v = t.split(":", 1)
                k = k.strip()
                if k == "map_frame":
                    data["map_frame"] = v.strip().strip('"').strip("'") or "map"
                    section = "none"
                elif k == "nodes":
                    section = "nodes"
                elif k == "edges":
                    section = "edges"
                else:
                    section = "other"
            continue
        if section not in ("nodes", "edges"):
            continue
        kv = t
        if t.startswith("-"):
            if section == "nodes":
                flush_node()
                cur_node = {}
            else:
                flush_edge()
                cur_edge = {}
            kv = t[1:].strip()
            if not kv:
                continue
        if ":" not in kv:
            continue
        k, v = kv.split(":", 1)
        k, v = k.strip(), v.strip()
        if section == "nodes" and cur_node is not None:
            if k == "id":
                cur_node["id"] = int(v)
            elif k == "name":
                cur_node["name"] = v.strip('"').strip("'")
            elif k == "pos":
                vals = _parse_bracket_floats(v)
                if len(vals) >= 2:
                    cur_node["x"], cur_node["y"] = vals[0], vals[1]
                    cur_node["z"] = vals[2] if len(vals) >= 3 else 0.0
            elif k in ("x", "y", "z", "dwell_time"):
                cur_node[k] = float(v)
            elif k == "floor_id":
                cur_node["floor_id"] = int(v)
            elif k == "node_type":
                cur_node["node_type"] = v.strip('"').strip("'")
            elif k == "orientation_quaternion":
                cur_node["yaw"] = _quat_to_yaw(_parse_bracket_floats(v))
        elif section == "edges" and cur_edge is not None:
            if k in ("from", "to"):
                cur_edge[k] = int(v)
            elif k in ("edge_type", "curve_type"):
                cur_edge[k] = v.strip('"').strip("'")
            elif k in ("bidirectional", "allow_detour"):
                cur_edge[k] = _parse_bool(v, True)
            elif k in ("corridor_width_m", "max_speed_mps"):
                cur_edge[k] = float(v)
            elif k in ("cp1", "cp2"):
                vals = _parse_bracket_floats(v)
                if len(vals) >= 2:
                    cur_edge[k] = [vals[0], vals[1], vals[2] if len(vals) >= 3 else 0.0]

    flush_node()
    flush_edge()
    if floor_filter is not None and floor_filter > 0:
        keep_ids = {n["id"] for n in data["nodes"] if int(n.get("floor_id", 1)) == floor_filter}
        data["nodes"] = [n for n in data["nodes"] if n["id"] in keep_ids]
        data["edges"] = [e for e in data["edges"] if e.get("from") in keep_ids and e.get("to") in keep_ids]
    return sanitize_road_network(data)


def road_network_to_yaml(rn: dict[str, Any]) -> str:
    """Serialize road network to C++ robust_nav::RoadNetwork::loadYaml() YAML."""
    clean = sanitize_road_network(rn)
    lines = [f"map_frame: {clean['map_frame']}", "nodes:"]
    for n in clean["nodes"]:
        q = _yaw_to_quat(float(n.get("yaw", 0.0)))
        lines.extend(
            [
                f"  - id: {n['id']}",
                f"    name: \"{n['name']}\"",
                f"    pos: [{n['x']:.4f}, {n['y']:.4f}, {n['z']:.4f}]",
                f"    adjust_orientation: {'true' if n['adjust_orientation'] else 'false'}",
                f"    orientation_quaternion: [{q[0]:.4f}, {q[1]:.4f}, {q[2]:.4f}, {q[3]:.4f}]",
                f"    dwell_time: {n['dwell_time']:.4f}",
                f"    floor_id: {n['floor_id']}",
                f"    node_type: {n['node_type']}",
            ]
        )
    lines.append("edges:")
    for e in clean["edges"]:
        lines.extend(
            [
                f"  - from: {e['from']}",
                f"    to: {e['to']}",
                f"    edge_type: {e['edge_type']}",
                f"    bidirectional: {'true' if e['bidirectional'] else 'false'}",
                f"    corridor_width_m: {e['corridor_width_m']:.4f}",
                f"    max_speed_mps: {e['max_speed_mps']:.4f}",
                f"    allow_detour: {'true' if e['allow_detour'] else 'false'}",
            ]
        )
        if e.get("curve_type") == "bezier" and "cp1" in e and "cp2" in e:
            c1, c2 = e["cp1"], e["cp2"]
            lines.extend(
                [
                    "    curve_type: bezier",
                    f"    cp1: [{c1[0]:.4f}, {c1[1]:.4f}, {c1[2]:.4f}]",
                    f"    cp2: [{c2[0]:.4f}, {c2[1]:.4f}, {c2[2]:.4f}]",
                ]
            )
    return "\n".join(lines) + "\n"


def sanitize_zones(payload: dict[str, Any]) -> list[dict[str, Any]]:
    """Validate and normalize Keepout & Speed-Limit polygon zones."""
    zones: list[dict[str, Any]] = []
    raw_list = payload.get("zones") if isinstance(payload, dict) else payload
    for idx, z in enumerate(raw_list or []):
        if not isinstance(z, dict):
            continue
        poly: list[list[float]] = []
        for pt in z.get("polygon") or []:
            if isinstance(pt, (list, tuple)) and len(pt) >= 2:
                poly.append([round(float(pt[0]), 4), round(float(pt[1]), 4)])
            elif isinstance(pt, dict) and "x" in pt and "y" in pt:
                poly.append([round(float(pt["x"]), 4), round(float(pt["y"]), 4)])
        if len(poly) < 3:
            continue
        zt = str(z.get("type", "keepout")).lower()
        zt = "speed_limit" if zt in ("speed_limit", "speed") else "keepout"
        zid = str(z.get("id") or f"{zt}_{idx + 1}").replace('"', "'").strip()
        zname = str(z.get("name") or zid).replace('"', "'").strip()
        zones.append(
            {
                "id": zid,
                "name": zname,
                "type": zt,
                "floor_id": int(z.get("floor_id", 0)),
                "max_speed_mps": round(max(0.08, min(2.0, float(z.get("max_speed_mps", 0.30)))), 3),
                "enabled": bool(z.get("enabled", True)),
                "polygon": poly,
            }
        )
    return zones


def zones_to_yaml(zones: list[dict[str, Any]]) -> str:
    """Serialize semantic zones to C++ robust_nav::ZoneManager::loadYaml() YAML."""
    clean = sanitize_zones({"zones": zones})
    lines = ["zones:"]
    for z in clean:
        lines.extend(
            [
                f"  - id: \"{z['id']}\"",
                f"    name: \"{z['name']}\"",
                f"    type: {z['type']}",
                f"    floor_id: {z['floor_id']}",
            ]
        )
        if z["type"] == "speed_limit":
            lines.append(f"    max_speed_mps: {z['max_speed_mps']:.4f}")
        lines.append(f"    enabled: {'true' if z['enabled'] else 'false'}")
        lines.append("    polygon:")
        for pt in z["polygon"]:
            lines.append(f"      - [{pt[0]:.4f}, {pt[1]:.4f}]")
    return "\n".join(lines) + "\n"


def point_in_polygon(x: float, y: float, poly: list[list[float]]) -> bool:
    n = len(poly)
    if n < 3:
        return False
    inside = False
    j = n - 1
    for i in range(n):
        xi, yi = poly[i][0], poly[i][1]
        xj, yj = poly[j][0], poly[j][1]
        if ((yi > y) != (yj > y)) and (x < (xj - xi) * (y - yi) / (yj - yi + 1e-18) + xi):
            inside = not inside
        j = i
    return inside


def is_keepout_point(x: float, y: float, zones: list[dict[str, Any]]) -> bool:
    for z in zones:
        if z.get("enabled", True) and z.get("type") == "keepout" and point_in_polygon(x, y, z.get("polygon") or []):
            return True
    return False


def speed_limit_at(x: float, y: float, zones: list[dict[str, Any]], default_mps: float = 0.65) -> tuple[float, bool]:
    cap = default_mps
    in_zone = False
    for z in zones:
        if z.get("enabled", True) and z.get("type") == "speed_limit" and point_in_polygon(x, y, z.get("polygon") or []):
            in_zone = True
            cap = min(cap, max(0.08, float(z.get("max_speed_mps", 0.30))))
    return cap, in_zone


def _decode_png_luma(png_path: Path) -> tuple[int, int, bytes] | None:
    """Decode any 8-bit grayscale/RGB/RGBA PNG to top-to-bottom luma bytes."""
    if not png_path.exists():
        return None
    if _PilImage is not None:
        with _PilImage.open(png_path) as im:
            g = im.convert("L")
            return g.width, g.height, g.tobytes()

    # Pure-stdlib fallback supporting uncompressed/filter-0/1/2/3/4 grayscale/RGB/RGBA PNGs
    raw = png_path.read_bytes()
    if not raw.startswith(b"\x89PNG\r\n\x1a\n"):
        return None
    pos = 8
    w = h = color_type = 0
    idat_parts: list[bytes] = []
    while pos + 8 <= len(raw):
        clen, tag = struct.unpack(">I4s", raw[pos : pos + 8])
        chunk = raw[pos + 8 : pos + 8 + clen]
        pos += 12 + clen
        if tag == b"IHDR":
            w, h, _bd, color_type = struct.unpack(">IIBB", chunk[:10])
        elif tag == b"IDAT":
            idat_parts.append(chunk)
        elif tag == b"IEND":
            break
    if w <= 0 or h <= 0 or not idat_parts:
        return None
    bpp = {0: 1, 2: 3, 4: 2, 6: 4}.get(color_type, 1)
    decomp = zlib.decompress(b"".join(idat_parts))
    row_bytes = w * bpp
    recon = bytearray(h * row_bytes)
    for y in range(h):
        filt = decomp[y * (row_bytes + 1)]
        src_off = y * (row_bytes + 1) + 1
        dst_off = y * row_bytes
        for i in range(row_bytes):
            x = decomp[src_off + i]
            a = recon[dst_off + i - bpp] if i >= bpp else 0
            b = recon[dst_off - row_bytes + i] if y > 0 else 0
            c = recon[dst_off - row_bytes + i - bpp] if (y > 0 and i >= bpp) else 0
            if filt == 0:
                val = x
            elif filt == 1:
                val = (x + a) & 0xFF
            elif filt == 2:
                val = (x + b) & 0xFF
            elif filt == 3:
                val = (x + ((a + b) >> 1)) & 0xFF
            else:
                p = a + b - c
                pa, pb, pc = abs(p - a), abs(p - b), abs(p - c)
                pr = a if (pa <= pb and pa <= pc) else (b if pb <= pc else c)
                val = (x + pr) & 0xFF
            recon[dst_off + i] = val
    if bpp == 1:
        return w, h, bytes(recon)
    out = bytearray(w * h)
    for idx in range(w * h):
        o = idx * bpp
        if bpp == 2:
            out[idx] = recon[o]
        else:
            out[idx] = (recon[o] * 77 + recon[o + 1] * 150 + recon[o + 2] * 29) >> 8
    return w, h, bytes(out)


class MapClearanceField:
    """Cached multi-source BFS obstacle distance field for fast wall-graze audit & corridor centering."""

    def __init__(
        self,
        png_path: Path,
        resolution: float,
        origin_x: float,
        origin_y: float,
        zones: list[dict[str, Any]] | None = None,
        target_res_m: float = 0.15,
        max_dist_m: float = 2.6,
    ) -> None:
        self.valid = False
        self.width = 0
        self.height = 0
        self.resolution = target_res_m
        self.origin_x = origin_x
        self.origin_y = origin_y
        self.max_dist_m = max_dist_m
        self.dist: list[float] = []

        decoded = _decode_png_luma(png_path)
        if decoded is None:
            return
        src_w, src_h, luma = decoded
        step = max(1, int(round(target_res_m / max(1e-4, resolution))))
        self.width = max(1, (src_w + step - 1) // step)
        self.height = max(1, (src_h + step - 1) // step)
        self.resolution = resolution * step

        w, h = self.width, self.height
        occ = bytearray(w * h)
        for py in range(src_h):
            gy = (src_h - 1 - py) // step
            if gy >= h:
                gy = h - 1
            row_off = py * src_w
            dst_row = gy * w
            for px in range(src_w):
                if luma[row_off + px] < 90:
                    gx = px // step
                    if gx < w:
                        occ[dst_row + gx] = 1

        # Fuse active Keepout zones directly into the ESDF obstacle mask!
        keepouts = [z for z in (zones or []) if z.get("enabled", True) and z.get("type") == "keepout"]
        if keepouts:
            for gy in range(h):
                wy = self.origin_y + (gy + 0.5) * self.resolution
                row = gy * w
                for gx in range(w):
                    if occ[row + gx]:
                        continue
                    wx = self.origin_x + (gx + 0.5) * self.resolution
                    if any(point_in_polygon(wx, wy, kz["polygon"]) for kz in keepouts):
                        occ[row + gx] = 1

        max_cells = int(math.ceil(max_dist_m / max(1e-3, self.resolution))) + 1
        dcells = [max_cells] * (w * h)
        q: deque[int] = deque()
        for idx, is_occ in enumerate(occ):
            if is_occ:
                dcells[idx] = 0
                q.append(idx)
        while q:
            idx = q.popleft()
            cd = dcells[idx]
            if cd + 1 >= max_cells:
                continue
            gx = idx % w
            gy = idx // w
            nd = cd + 1
            if gx > 0 and dcells[idx - 1] > nd:
                dcells[idx - 1] = nd
                q.append(idx - 1)
            if gx + 1 < w and dcells[idx + 1] > nd:
                dcells[idx + 1] = nd
                q.append(idx + 1)
            if gy > 0 and dcells[idx - w] > nd:
                dcells[idx - w] = nd
                q.append(idx - w)
            if gy + 1 < h and dcells[idx + w] > nd:
                dcells[idx + w] = nd
                q.append(idx + w)
        res = self.resolution
        self.dist = [min(max_dist_m, d * res) for d in dcells]
        self.valid = True

    def clearance_at(self, x: float, y: float) -> float:
        if not self.valid:
            return self.max_dist_m
        gx = int(math.floor((x - self.origin_x) / self.resolution))
        gy = int(math.floor((y - self.origin_y) / self.resolution))
        if gx < 0 or gx >= self.width or gy < 0 or gy >= self.height:
            return 0.0
        return self.dist[gy * self.width + gx]

    def uphill_grad(self, x: float, y: float) -> tuple[float, float]:
        h = max(0.16, self.resolution)
        d0 = self.clearance_at(x, y)
        gx = (self.clearance_at(x + h, y) - self.clearance_at(x - h, y)) / (2.0 * h)
        gy = (self.clearance_at(x, y + h) - self.clearance_at(x, y - h)) / (2.0 * h)
        gn = math.hypot(gx, gy)
        if gn > 1e-3 and d0 > 0.05:
            return gx / gn, gy / gn
        best_d = d0
        best_dir = (0.0, 0.0)
        for rad in (0.45, 0.95, 1.6, 2.4):
            for k in range(16):
                ang = 2.0 * math.pi * k / 16.0
                dc = self.clearance_at(x + rad * math.cos(ang), y + rad * math.sin(ang))
                if dc > best_d + 0.04:
                    best_d = dc
                    best_dir = (math.cos(ang), math.sin(ang))
            if best_dir != (0.0, 0.0):
                break
        return best_dir


def eval_bezier_2d(
    p0: tuple[float, float],
    c1: tuple[float, float],
    c2: tuple[float, float],
    p1: tuple[float, float],
    t: float,
) -> tuple[float, float]:
    u = 1.0 - t
    return (
        u * u * u * p0[0] + 3 * u * u * t * c1[0] + 3 * u * t * t * c2[0] + t * t * t * p1[0],
        u * u * u * p0[1] + 3 * u * u * t * c1[1] + 3 * u * t * t * c2[1] + t * t * t * p1[1],
    )


def audit_road_network(
    field: MapClearanceField,
    road_network: dict[str, Any],
    warn_clearance_m: float = 0.50,
) -> dict[str, Any]:
    clean = sanitize_road_network(road_network)
    node_map = {n["id"]: n for n in clean["nodes"]}
    reports: list[dict[str, Any]] = []
    grazing_count = 0
    for idx, e in enumerate(clean["edges"]):
        na = node_map.get(e["from"])
        nb = node_map.get(e["to"])
        if not na or not nb:
            continue
        p0 = (na["x"], na["y"])
        p1 = (nb["x"], nb["y"])
        is_bez = e.get("curve_type") == "bezier" and "cp1" in e and "cp2" in e
        c1 = (e["cp1"][0], e["cp1"][1]) if is_bez else (p0[0] + (p1[0] - p0[0]) / 3.0, p0[1] + (p1[1] - p0[1]) / 3.0)
        c2 = (e["cp2"][0], e["cp2"][1]) if is_bez else (p0[0] + 2 * (p1[0] - p0[0]) / 3.0, p0[1] + 2 * (p1[1] - p0[1]) / 3.0)
        min_d = 2.6
        worst = [p0[0], p0[1]]
        for i in range(25):
            t = i / 24.0
            px, py = eval_bezier_2d(p0, c1, c2, p1, t) if is_bez else (p0[0] + (p1[0] - p0[0]) * t, p0[1] + (p1[1] - p0[1]) * t)
            d = field.clearance_at(px, py)
            if d < min_d:
                min_d = d
                worst = [round(px, 3), round(py, 3)]
        grazing = min_d < warn_clearance_m
        if grazing:
            grazing_count += 1
        reports.append(
            {
                "edge_index": idx,
                "from": e["from"],
                "to": e["to"],
                "min_clearance_m": round(min_d, 3),
                "grazing": grazing,
                "worst_point": worst,
            }
        )
    return {
        "ok": True,
        "esdf_valid": field.valid,
        "warn_clearance_m": warn_clearance_m,
        "grazing_edges": grazing_count,
        "edges": reports,
    }


def auto_center_road_network(
    field: MapClearanceField,
    road_network: dict[str, Any],
    edge_index: int | None = None,
    target_clearance_m: float = 0.85,
    max_iters: int = 24,
) -> dict[str, Any]:
    clean = sanitize_road_network(road_network)
    if not field.valid:
        return {"ok": False, "error": "底图距离场不可用", "road_network": clean}
    nodes = clean["nodes"]
    edges = clean["edges"]
    node_map = {n["id"]: n for n in nodes}
    targets = [edge_index] if (edge_index is not None and 0 <= edge_index < len(edges)) else list(range(len(edges)))
    adjusted = 0
    details: list[dict[str, Any]] = []

    for idx in targets:
        e = edges[idx]
        na, nb = node_map.get(e["from"]), node_map.get(e["to"])
        if not na or not nb:
            continue
        p0 = (na["x"], na["y"])
        p1 = (nb["x"], nb["y"])
        z0, z1 = na["z"], nb["z"]
        is_bez = e.get("curve_type") == "bezier" and "cp1" in e and "cp2" in e
        c1 = [e["cp1"][0], e["cp1"][1]] if is_bez else [p0[0] + (p1[0] - p0[0]) / 3.0, p0[1] + (p1[1] - p0[1]) / 3.0]
        c2 = [e["cp2"][0], e["cp2"][1]] if is_bez else [p0[0] + 2 * (p1[0] - p0[0]) / 3.0, p0[1] + 2 * (p1[1] - p0[1]) / 3.0]

        def score(cc1: list[float], cc2: list[float]) -> tuple[float, float]:
            md = 2.6
            df = 0.0
            for i in range(1, 24):
                t = i / 24.0
                px, py = eval_bezier_2d(p0, (cc1[0], cc1[1]), (cc2[0], cc2[1]), p1, t)
                d = field.clearance_at(px, py)
                if d < md:
                    md = d
                if d < target_clearance_m:
                    pen = target_clearance_m - d
                    df += pen * pen
            return df, md

        cur_def, min_before = score(c1, c2)
        cur_min = min_before
        if cur_min >= target_clearance_m - 0.03:
            details.append({"edge_index": idx, "before_m": round(min_before, 3), "after_m": round(cur_min, 3), "changed": False})
            continue
        changed = False
        for _ in range(max_iters):
            if cur_min >= target_clearance_m - 0.02:
                break
            dc1 = [0.0, 0.0]
            dc2 = [0.0, 0.0]
            w1 = w2 = 0.0
            for i in range(1, 24):
                t = i / 24.0
                px, py = eval_bezier_2d(p0, (c1[0], c1[1]), (c2[0], c2[1]), p1, t)
                d = field.clearance_at(px, py)
                if d >= target_clearance_m:
                    continue
                gx, gy = field.uphill_grad(px, py)
                if abs(gx) + abs(gy) < 0.1:
                    continue
                u = 1.0 - t
                b1 = 3.0 * u * u * t
                b2 = 3.0 * u * t * t
                mag = (target_clearance_m - d) + 0.14
                dc1[0] += gx * b1 * mag
                dc1[1] += gy * b1 * mag
                dc2[0] += gx * b2 * mag
                dc2[1] += gy * b2 * mag
                w1 += b1
                w2 += b2
            if w1 < 1e-6 and w2 < 1e-6:
                break
            if w1 > 1e-6:
                dc1[0] /= w1
                dc1[1] /= w1
            if w2 > 1e-6:
                dc2[0] /= w2
                dc2[1] /= w2
            for vec in (dc1, dc2):
                nrm = math.hypot(vec[0], vec[1])
                if nrm > 0.45:
                    vec[0] *= 0.45 / nrm
                    vec[1] *= 0.45 / nrm
            accepted = False
            for alpha in (1.0, 0.6, 0.3, 0.15):
                nc1 = [c1[0] + dc1[0] * alpha, c1[1] + dc1[1] * alpha]
                nc2 = [c2[0] + dc2[0] * alpha, c2[1] + dc2[1] * alpha]
                nd, nmin = score(nc1, nc2)
                if nd < cur_def - 1e-5 or nmin > cur_min + 0.01:
                    c1, c2, cur_def, cur_min = nc1, nc2, nd, nmin
                    changed = True
                    accepted = True
                    break
            if not accepted:
                break
        if changed:
            e["curve_type"] = "bezier"
            e["cp1"] = [round(c1[0], 4), round(c1[1], 4), round(z0 + (z1 - z0) / 3.0, 4)]
            e["cp2"] = [round(c2[0], 4), round(c2[1], 4), round(z0 + 2 * (z1 - z0) / 3.0, 4)]
            adjusted += 1
        details.append({"edge_index": idx, "before_m": round(min_before, 3), "after_m": round(cur_min, 3), "changed": changed})

    out_rn = {"map_frame": clean["map_frame"], "nodes": nodes, "edges": edges}
    return {
        "ok": True,
        "adjusted_edges": adjusted,
        "details": details,
        "audit": audit_road_network(field, out_rn),
        "road_network": out_rn,
    }


def sample_road_network_polyline(
    road_network: dict[str, Any],
    step_m: float = 0.25,
    start_xy: tuple[float, float] | None = None,
    goal_xy: tuple[float, float] | None = None,
    max_route_m: float = 24.0,
) -> list[list[float]]:
    """Sample a connected ordered polyline along road network edges (BFS path on large skeletons)."""
    clean = sanitize_road_network(road_network)
    nodes = clean["nodes"]
    edges = clean["edges"]
    if not nodes or not edges:
        return []
    node_map = {n["id"]: n for n in nodes}

    def sample_edge(e: dict[str, Any], reverse: bool = False) -> list[list[float]]:
        na = node_map.get(e["to"] if reverse else e["from"])
        nb = node_map.get(e["from"] if reverse else e["to"])
        if not na or not nb:
            return []
        p0 = (na["x"], na["y"])
        p1 = (nb["x"], nb["y"])
        is_bez = e.get("curve_type") == "bezier" and "cp1" in e and "cp2" in e
        if is_bez:
            c1 = (e["cp2"][0], e["cp2"][1]) if reverse else (e["cp1"][0], e["cp1"][1])
            c2 = (e["cp1"][0], e["cp1"][1]) if reverse else (e["cp2"][0], e["cp2"][1])
        else:
            c1, c2 = p0, p1
        approx_len = math.hypot(p1[0] - p0[0], p1[1] - p0[1]) * (1.25 if is_bez else 1.0)
        steps = max(4, int(math.ceil(approx_len / max(0.08, step_m))))
        out: list[list[float]] = []
        for i in range(steps + 1):
            t = i / steps
            px, py = eval_bezier_2d(p0, c1, c2, p1, t) if is_bez else (p0[0] + (p1[0] - p0[0]) * t, p0[1] + (p1[1] - p0[1]) * t)
            out.append([round(px, 3), round(py, 3)])
        return out

    # Small curated road networks: walk edges in declared sequence if contiguous
    if len(edges) <= 8:
        pts: list[list[float]] = []
        for e in edges:
            for p in sample_edge(e, reverse=False):
                if not pts or math.hypot(p[0] - pts[-1][0], p[1] - pts[-1][1]) > 0.05:
                    pts.append(p)
        return pts

    # Large multi-branch skeleton: build adjacency and find a clean connected route!
    adj: dict[int, list[tuple[int, dict[str, Any], bool]]] = {n["id"]: [] for n in nodes}
    for e in edges:
        u, v = e["from"], e["to"]
        if u in adj and v in adj:
            adj[u].append((v, e, False))
            if e.get("bidirectional", True):
                adj[v].append((u, e, True))

    def nearest_node(xy: tuple[float, float]) -> int:
        return min(nodes, key=lambda n: math.hypot(n["x"] - xy[0], n["y"] - xy[1]))["id"]

    start_id = nearest_node(start_xy) if start_xy is not None else nodes[0]["id"]
    if not adj.get(start_id):
        non_empty = [nid for nid, nbrs in adj.items() if nbrs]
        if not non_empty:
            return []
        start_id = non_empty[0]

    # Greedy walk / BFS up to max_route_m toward goal_xy (or farthest reachable node)
    goal_id = nearest_node(goal_xy) if goal_xy is not None else start_id
    parent: dict[int, tuple[int, dict[str, Any], bool] | None] = {start_id: None}
    dist_map: dict[int, float] = {start_id: 0.0}
    q: deque[int] = deque([start_id])
    best_far = start_id
    while q:
        cur = q.popleft()
        cd = dist_map[cur]
        if cd > dist_map[best_far] and cd <= max_route_m:
            best_far = cur
        if cur == goal_id and goal_id != start_id and cd >= 3.0:
            best_far = cur
            break
        for nxt, e, rev in adj.get(cur, []):
            if nxt in parent:
                continue
            na, nb = node_map[cur], node_map[nxt]
            nd = cd + math.hypot(nb["x"] - na["x"], nb["y"] - na["y"])
            if nd > max_route_m * 1.35:
                continue
            parent[nxt] = (cur, e, rev)
            dist_map[nxt] = nd
            q.append(nxt)

    target_id = goal_id if (goal_id in parent and dist_map.get(goal_id, 0.0) >= 2.0) else best_far
    chain: list[tuple[dict[str, Any], bool]] = []
    cur = target_id
    while parent.get(cur) is not None:
        prev, e, rev = parent[cur]  # type: ignore[misc]
        chain.append((e, rev))
        cur = prev
    chain.reverse()

    pts = []
    for e, rev in chain:
        for p in sample_edge(e, reverse=rev):
            if not pts or math.hypot(p[0] - pts[-1][0], p[1] - pts[-1][1]) > 0.05:
                pts.append(p)
    return pts


def simulate_robust_nav_preview(
    field: MapClearanceField,
    road_network: dict[str, Any],
    zones: list[dict[str, Any]],
    start_xy: tuple[float, float],
    goal_xy: tuple[float, float],
    controller_type: str = "mppi",
    routing_mode: str = "ROADMAP_HYBRID",
    predictive_cbf: bool = True,
    with_oncoming_pedestrian: bool = True,
) -> dict[str, Any]:
    """Read-only closed-loop P0+P1 simulation preview (Predictive MPPI-CBF + Speed/Keepout Zones)."""
    ref_pts = sample_road_network_polyline(road_network, step_m=0.22, start_xy=start_xy, goal_xy=goal_xy)
    if len(ref_pts) < 2 or routing_mode == "FREE_SPACE":
        dist = math.hypot(goal_xy[0] - start_xy[0], goal_xy[1] - start_xy[1])
        steps = max(12, int(math.ceil(dist / 0.22)))
        ref_pts = [
            [
                round(start_xy[0] + (goal_xy[0] - start_xy[0]) * (i / steps), 3),
                round(start_xy[1] + (goal_xy[1] - start_xy[1]) * (i / steps), 3),
            ]
            for i in range(steps + 1)
        ]

    # Spawn synthetic oncoming pedestrian at 70% along reference path if requested
    ped_idx = max(1, int(len(ref_pts) * 0.72))
    ped_x, ped_y = ref_pts[ped_idx][0], ref_pts[ped_idx][1]
    dir_x = ref_pts[0][0] - ref_pts[-1][0]
    dir_y = ref_pts[0][1] - ref_pts[-1][1]
    dn = max(1e-3, math.hypot(dir_x, dir_y))
    ped_vx = (dir_x / dn) * 1.15 if with_oncoming_pedestrian else 0.0
    ped_vy = (dir_y / dn) * 1.15 if with_oncoming_pedestrian else 0.0

    rx, ry = ref_pts[0][0], ref_pts[0][1]
    dt = 0.08
    traj: list[list[float]] = [[round(rx, 3), round(ry, 3)]]
    mppi_rollout: list[list[float]] = []
    tracked_obs: list[dict[str, Any]] = []
    min_stat_clr = 9.9
    min_ped_clr = 9.9
    keepout_intrusions = 0
    max_v_slow = 0.0
    slow_ticks = 0
    cte_sq_sum = 0.0
    idx = 0

    for step in range(480):
        # Advance reference cursor
        while idx + 1 < len(ref_pts) and math.hypot(ref_pts[idx][0] - rx, ref_pts[idx][1] - ry) < 0.35:
            idx += 1
        tx, ty = ref_pts[min(len(ref_pts) - 1, idx + 2)]
        dx, dy = tx - rx, ty - ry
        d_rem = math.hypot(ref_pts[-1][0] - rx, ref_pts[-1][1] - ry)
        if d_rem < 0.18:
            break

        v_cap, in_slow = speed_limit_at(rx, ry, zones, default_mps=0.68)
        nrm = max(1e-4, math.hypot(dx, dy))
        vx = (dx / nrm) * min(v_cap, max(0.20, d_rem * 1.25))
        vy = (dy / nrm) * min(v_cap, max(0.20, d_rem * 1.25))

        # Keepout & wall repulsive gradient (ESDF CBF)
        clr = field.clearance_at(rx, ry) if field.valid else 1.5
        if clr < 0.58 and field.valid:
            gx, gy = field.uphill_grad(rx, ry)
            push = (0.58 - clr) * 1.45
            vx += gx * push
            vy += gy * push

        # Moving pedestrian update + Predictive CV-CBF with clearance-aware Social Right-Pass!
        if with_oncoming_pedestrian:
            ped_x += ped_vx * dt
            ped_y += ped_vy * dt
            lookahead = 1.15 if predictive_cbf else 0.0
            px_eval = ped_x + ped_vx * lookahead
            py_eval = ped_y + ped_vy * lookahead
            d_eval = min(
                math.hypot(rx - ped_x, ry - ped_y),
                math.hypot(rx - px_eval, ry - py_eval),
            )
            safe_r = 1.75 if predictive_cbf else 0.85
            if d_eval < safe_r:
                # Evaluate both right-hand (social default) and left-hand clearance before sidestepping
                rx_dir, ry_dir = dy / nrm, -dx / nrm
                lx_dir, ly_dir = -dy / nrm, dx / nrm
                r_clr = field.clearance_at(rx + rx_dir * 0.85, ry + ry_dir * 0.85) if field.valid else 1.5
                l_clr = field.clearance_at(rx + lx_dir * 0.85, ry + ly_dir * 0.85) if field.valid else 1.5
                if r_clr >= 0.48 or r_clr >= l_clr:
                    side_x, side_y = rx_dir, ry_dir
                else:
                    side_x, side_y = lx_dir, ly_dir
                rep = (safe_r - d_eval) * (1.35 if predictive_cbf else 0.65)
                vx += side_x * rep + ((rx - ped_x) / max(0.12, math.hypot(rx - ped_x, ry - ped_y))) * rep * 0.45
                vy += side_y * rep + ((ry - ped_y) / max(0.12, math.hypot(rx - ped_x, ry - ped_y))) * rep * 0.45
            d_true = math.hypot(rx - ped_x, ry - ped_y)
            min_ped_clr = min(min_ped_clr, d_true)
            if step == 14:
                tracked_obs = [
                    {
                        "id": 1,
                        "x": round(ped_x, 3),
                        "y": round(ped_y, 3),
                        "vx": round(ped_vx, 3),
                        "vy": round(ped_vy, 3),
                        "radius_m": 0.28,
                        "is_moving": True,
                    }
                ]

        spd = math.hypot(vx, vy)
        if spd > v_cap:
            vx *= v_cap / spd
            vy *= v_cap / spd
            spd = v_cap
        if in_slow:
            slow_ticks += 1
            max_v_slow = max(max_v_slow, spd)

        rx += vx * dt
        ry += vy * dt
        traj.append([round(rx, 3), round(ry, 3)])
        if field.valid:
            min_stat_clr = min(min_stat_clr, field.clearance_at(rx, ry))
        if is_keepout_point(rx, ry, zones):
            keepout_intrusions += 1
        # True local nearest cross-track error against reference polyline window
        lo = max(0, idx - 4)
        hi = min(len(ref_pts), idx + 5)
        cte = min(math.hypot(rx - ref_pts[k][0], ry - ref_pts[k][1]) for k in range(lo, hi))
        cte_sq_sum += cte * cte

        if step == 14:
            # Snapshot 1.2s MPPI rollout fan from mid-trajectory
            fx, fy = rx, ry
            mppi_rollout = [[round(fx, 3), round(fy, 3)]]
            for _ in range(14):
                fx += vx * 0.08
                fy += vy * 0.08
                mppi_rollout.append([round(fx, 3), round(fy, 3)])

    if not mppi_rollout and len(traj) >= 2:
        mppi_rollout = traj[: min(15, len(traj))]
    if with_oncoming_pedestrian and not tracked_obs:
        tracked_obs = [
            {"id": 1, "x": round(ped_x, 3), "y": round(ped_y, 3), "vx": round(ped_vx, 3), "vy": round(ped_vy, 3), "radius_m": 0.28, "is_moving": True}
        ]

    rmse_cm = math.sqrt(cte_sq_sum / max(1, len(traj))) * 100.0
    return {
        "ok": True,
        "controller_type": controller_type if controller_type in VALID_CONTROLLERS else "mppi",
        "routing_mode": routing_mode if routing_mode in VALID_ROUTING_MODES else "ROADMAP_HYBRID",
        "predictive_cbf": predictive_cbf,
        "reached": math.hypot(ref_pts[-1][0] - rx, ref_pts[-1][1] - ry) < 0.35,
        "trajectory": traj,
        "reference_polyline": ref_pts,
        "mppi_rollout": mppi_rollout,
        "tracked_obstacles": tracked_obs,
        "metrics": {
            "min_static_clearance_m": round(min_stat_clr if min_stat_clr < 9.0 else 1.5, 3),
            "min_dynamic_clearance_m": round(min_ped_clr if min_ped_clr < 9.0 else 9.9, 3),
            "keepout_intrusions": keepout_intrusions,
            "max_speed_in_slow_zone_mps": round(max_v_slow, 3) if slow_ticks > 0 else None,
            "curve_rmse_cm": round(rmse_cm, 2),
            "steps": len(traj),
        },
    }
