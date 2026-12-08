#!/usr/bin/env python3
"""MotrixSim Photorealistic PBR Read-Only Digital-Twin Mirror Viewer (Scheme B).

Subscribes strictly read-only to `motrix_robot_web`'s `/ws/motrix?robot_id=...`
WebSocket mirror bridge and synchronizes a real MotrixSim Vulkan PBR scene
(`mx.forward_kinematic` + single persistent `RenderApp`) in real time.

Features:
  - Photorealistic 1280x720 PBR Arena (ACES + SSGI + KTX2 Studio IBL + 2048px Shadows)
    using calibrated `tableroom_mx.xml` + `piper_mx.xml` + `piper_left_mx.xml` when available,
    with clean fallback to `frontend/assets/urdf/piper_dual_d405/robot.urdf`.
  - Live selectable scenes / PBR tabletop themes (`white_lab`, `light_oak`, `dark_walnut`,
    `linen_mat`, `plaid_mat`, `urdf_dark`) via clean process re-exec (zero Vulkan context leak).
  - Live selectable camera views (`iso`, `front`, `side`, `top`, `cam_head`, `cam_right_wrist`,
    `cam_left_wrist`).
  - Strictly read-only: NEVER sends write commands over `/ws/motrix`.
"""

from __future__ import annotations

import argparse
import asyncio
import gc
import io
import json
import math
import os
import signal
import sys
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
from typing import Any

import numpy as np
from PIL import Image

try:
    import websockets
except ImportError as exc:
    raise SystemExit("Missing dependency `websockets`. Run inside a Python env with motrixsim + websockets.") from exc

import motrixsim as mx
from motrixsim import msd
from motrixsim.render import RenderApp, RenderSettings

REPO_ROOT = Path(__file__).resolve().parent.parent
DEFAULT_URDF_MODEL = REPO_ROOT / "frontend/assets/urdf/piper_dual_d405/robot.urdf"
DEFAULT_PBR_REPO = Path("/home/omah/Work/piper_motrixsim_sim2real")

PBR_THEMES = {
    "light_oak": "浅橡木 PBR 实验室",
    "white_lab": "白色标准 PBR 实验室",
    "dark_walnut": "深胡桃木 PBR 实验室",
    "linen_mat": "亚麻桌垫 PBR 实验室",
    "plaid_mat": "格子桌垫 PBR 实验室",
    "urdf_dark": "纯双臂 URDF 暗色工作室",
}

URDF_CAMERA_PRESETS: dict[str, dict[str, Any]] = {
    "iso": {"lookat": [0.06, 0.0, 0.24], "distance": 1.02, "elevation": -24.0, "azimuth": 132.0},
    "front": {"lookat": [0.06, 0.0, 0.24], "distance": 0.96, "elevation": -14.0, "azimuth": 180.0},
    "side": {"lookat": [0.04, 0.0, 0.24], "distance": 1.00, "elevation": -16.0, "azimuth": 90.0},
    "top": {"lookat": [0.06, 0.0, 0.22], "distance": 1.05, "elevation": -76.0, "azimuth": 180.0},
}


def build_pbr_camera_presets(mid: np.ndarray) -> dict[str, dict[str, Any]]:
    mx_, my_, mz_ = float(mid[0]), float(mid[1]), float(mid[2])
    return {
        "iso": {"lookat": [mx_ + 0.22, my_, mz_ + 0.16], "distance": 1.08, "elevation": -28.0, "azimuth": 152.0},
        "front": {"lookat": [mx_ + 0.22, my_, mz_ + 0.16], "distance": 1.04, "elevation": -22.0, "azimuth": 180.0},
        "side": {"lookat": [mx_ + 0.20, my_, mz_ + 0.16], "distance": 1.05, "elevation": -24.0, "azimuth": 118.0},
        "top": {"lookat": [mx_ + 0.22, my_, mz_ + 0.14], "distance": 1.12, "elevation": -76.0, "azimuth": 180.0},
    }


def _load_pbr_dual_piper_model(pbr_repo: Path, theme: str) -> tuple[Any, dict[str, dict[str, Any]], bool]:
    """Assemble calibrated Photorealistic MotrixSim PBR Dual-Piper Arena via `msd`."""
    assets_dir = pbr_repo / "assets"
    room_xml = assets_dir / "rooms/piper_pbr_arena/tableroom_mx.xml"
    right_xml = assets_dir / "robots/piper_d405/piper_mx.xml"
    left_xml = assets_dir / "robots/piper_left_d405/piper_left_mx.xml"
    if not (room_xml.exists() and right_xml.exists() and left_xml.exists()):
        return mx.load_model(str(DEFAULT_URDF_MODEL)), dict(URDF_CAMERA_PRESETS), False

    if str(pbr_repo) not in sys.path:
        sys.path.insert(0, str(pbr_repo))
    from sim_core.motrixsim_scene import (  # type: ignore
        _set_msd_tabletop_material,
        _wxyz_to_xyzw,
        load_calibrated_rig,
    )

    calib_dir = pbr_repo / "calibration"
    frames_candidates = sorted(calib_dir.glob("*frames*.json")) if calib_dir.exists() else []
    if not frames_candidates:
        return mx.load_model(str(DEFAULT_URDF_MODEL)), dict(URDF_CAMERA_PRESETS), False

    rig = load_calibrated_rig(frames_candidates[0])
    world = msd.from_file(str(room_xml))
    world.name = f"piper_pbr_mirror_{theme}"

    # Disable washed-out default headlight so KTX2 Studio IBL + SSGI + Shadows shine cleanly
    vis = world.visual
    hl = vis.head_light
    hl.luminous_power = 0.0
    vis.head_light = hl
    world.visual = vis

    mat_name = f"pbr_table_{theme}" if theme in ("white_lab", "light_oak", "dark_walnut", "linen_mat", "plaid_mat") else "pbr_table_light_oak"
    _set_msd_tabletop_material(world, mat_name)

    right_w = msd.from_file(str(right_xml))
    world.attach(
        right_w,
        other_translation=[float(x) for x in rig.right_base_pos],
        other_rotation=[0.0, 0.0, 0.0, 1.0],
    )
    left_w = msd.from_file(str(left_xml))
    world.attach(
        left_w,
        other_translation=[float(x) for x in rig.left_base_pos],
        other_rotation=_wxyz_to_xyzw(rig.left_base_quat_wxyz),
        other_prefix="left_",
    )
    model = world.build()
    mid = 0.5 * (np.asarray(rig.right_base_pos, dtype=float) + np.asarray(rig.left_base_pos, dtype=float))
    return model, build_pbr_camera_presets(mid), True


def map_web_joints_to_motrix(web_joints: dict[str, float], model_joint_names: set[str]) -> dict[str, float]:
    """Map canonical `motrix_robot_web` joint names to MotrixSim PBR MJCF or URDF joint names."""
    mapped: dict[str, float] = {}
    for k, raw in web_joints.items():
        try:
            v = float(raw)
        except (TypeError, ValueError):
            continue
        if not math.isfinite(v):
            continue
        if k in model_joint_names:
            mapped[k] = v
            continue
        for side in ("left", "right"):
            prefix = f"{side}_j"
            if k.startswith(prefix) and k[len(prefix) :].isdigit():
                idx = k[len(prefix) :]
                cand = f"{side}_joint{idx}"
                if cand in model_joint_names:
                    mapped[cand] = v
                elif side == "right" and f"joint{idx}" in model_joint_names:
                    mapped[f"joint{idx}"] = v
            elif k == f"{side}_gripper":
                stroke = max(0.0, min(0.035, v * 0.035 if v > 0.08 else v))
                g1 = f"{side}_gripper_joint1"
                g2 = f"{side}_gripper_joint2"
                if g1 in model_joint_names:
                    mapped[g1] = stroke
                if g2 in model_joint_names:
                    mapped[g2] = -stroke
                if side == "right":
                    if "gripper_joint1" in model_joint_names:
                        mapped["gripper_joint1"] = stroke
                    if "gripper_joint2" in model_joint_names:
                        mapped["gripper_joint2"] = -stroke
                    if "joint7" in model_joint_names:
                        mapped["joint7"] = stroke
                    if "joint8" in model_joint_names:
                        mapped["joint8"] = -stroke
    return mapped


class MirrorState:
    def __init__(self, scene_name: str, is_pbr: bool, cam_presets: dict[str, dict[str, Any]], mjcf_cams: list[str]) -> None:
        self.lock = threading.Lock()
        self.stop_event = threading.Event()
        self.reload_scene: str | None = None
        self.scene_name = scene_name
        self.is_pbr = is_pbr
        self.cam_presets = cam_presets
        self.mjcf_cams = mjcf_cams
        self.ws_connected = False
        self.ws_url = ""
        self.robot_id = ""
        self.mode = ""
        self.ws_rx_count = 0
        self.ws_hz = 0.0
        self._last_ws_ts = 0.0
        self.target_joints: dict[str, float] = {}
        self.rendered_joints: dict[str, float] = {}
        self.latest_jpeg: bytes = b""
        self.frame_seq = 0
        self.render_fps = 0.0
        self.camera_preset = "iso"
        self.active_mjcf_cam: str | None = None
        self.camera_dirty = True
        self.camera_params: dict[str, Any] = dict(cam_presets["iso"])
        self.active_stream_clients = 0
        self.last_viewer_ts = 0.0
        self.frame_cond = threading.Condition(self.lock)

    def touch_viewer(self) -> None:
        with self.lock:
            self.last_viewer_ts = time.monotonic()

    def should_render(self) -> bool:
        with self.lock:
            if self.frame_seq < 1:
                return True
            if self.active_stream_clients > 0:
                return True
            return (time.monotonic() - self.last_viewer_ts) < 10.0

    def update_from_ws(self, robot_id: str, mode: str, joints: dict[str, float]) -> None:
        now = time.monotonic()
        with self.lock:
            if self._last_ws_ts > 0 and (now - self._last_ws_ts) > 1e-3:
                inst = min(60.0, 1.0 / (now - self._last_ws_ts))
                self.ws_hz = round(0.92 * self.ws_hz + 0.08 * inst, 1) if self.ws_hz > 0 else round(inst, 1)
            self._last_ws_ts = now
            self.robot_id = robot_id
            self.mode = mode
            self.ws_rx_count += 1
            self.target_joints = dict(joints)

    def publish_frame(self, jpeg_bytes: bytes, fps: float) -> None:
        with self.frame_cond:
            self.latest_jpeg = jpeg_bytes
            self.frame_seq += 1
            self.render_fps = round(fps, 1)
            self.frame_cond.notify_all()

    def set_camera_preset(self, preset: str) -> dict[str, Any]:
        with self.lock:
            # Support direct MJCF cameras (cam_head / cam_right_wrist / left_cam_left_wrist)
            cam_alias = {"cam_left_wrist": "left_cam_left_wrist"}.get(preset, preset)
            if cam_alias in self.mjcf_cams:
                self.camera_preset = preset
                self.active_mjcf_cam = cam_alias
                self.camera_dirty = True
                return {"mjcf_camera": cam_alias}
            key = preset if preset in self.cam_presets else "iso"
            self.camera_preset = key
            self.active_mjcf_cam = None
            self.camera_params = dict(self.cam_presets[key])
            self.camera_dirty = True
            return dict(self.camera_params)

    def set_camera_orbit(self, distance: float | None, elevation: float | None, azimuth: float | None) -> dict[str, Any]:
        with self.lock:
            self.active_mjcf_cam = None
            if distance is not None:
                self.camera_params["distance"] = max(0.35, min(3.5, float(distance)))
            if elevation is not None:
                self.camera_params["elevation"] = max(-89.0, min(10.0, float(elevation)))
            if azimuth is not None:
                self.camera_params["azimuth"] = float(azimuth) % 360.0
            self.camera_preset = "custom"
            self.camera_dirty = True
            return dict(self.camera_params)

    def request_scene_reload(self, next_scene: str) -> bool:
        if next_scene not in PBR_THEMES:
            return False
        with self.frame_cond:
            self.reload_scene = next_scene
            self.stop_event.set()
            self.frame_cond.notify_all()
        return True

    def status_dict(self) -> dict[str, Any]:
        with self.lock:
            return {
                "ok": True,
                "read_only": True,
                "scene": self.scene_name,
                "pbr_enabled": self.is_pbr,
                "available_scenes": PBR_THEMES,
                "mjcf_cameras": list(self.mjcf_cams),
                "ws_connected": self.ws_connected,
                "ws_url": self.ws_url,
                "robot_id": self.robot_id,
                "mode": self.mode,
                "ws_rx_count": self.ws_rx_count,
                "ws_hz": self.ws_hz,
                "frames_rendered": self.frame_seq,
                "render_fps": self.render_fps,
                "active_viewers": self.active_stream_clients,
                "camera_preset": self.camera_preset,
                "camera": dict(self.camera_params),
                "joint_count": len(self.target_joints),
            }


def _ws_thread_entry(state: MirrorState, ws_url: str, model_joint_names: set[str]) -> None:
    async def _runner() -> None:
        state.ws_url = ws_url
        backoff = 0.5
        while not state.stop_event.is_set():
            try:
                async with websockets.connect(ws_url, ping_interval=10, ping_timeout=10, proxy=None) as ws:
                    with state.lock:
                        state.ws_connected = True
                    backoff = 0.5
                    print(f"[MotrixMirror] Connected read-only to {ws_url}", flush=True)
                    while not state.stop_event.is_set():
                        try:
                            raw = await asyncio.wait_for(ws.recv(), timeout=1.0)
                        except asyncio.TimeoutError:
                            await ws.send(json.dumps({"type": "ping"}))
                            continue
                        try:
                            msg = json.loads(raw)
                        except Exception:
                            continue
                        if not isinstance(msg, dict):
                            continue
                        if msg.get("type") == "mirror_pose" and isinstance(msg.get("joints"), dict):
                            mapped = map_web_joints_to_motrix(msg["joints"], model_joint_names)
                            state.update_from_ws(
                                str(msg.get("robot_id") or ""),
                                str(msg.get("mode") or ""),
                                mapped,
                            )
            except Exception as exc:
                with state.lock:
                    state.ws_connected = False
                if not state.stop_event.is_set():
                    print(f"[MotrixMirror] WS disconnected ({exc}); retrying in {backoff:.1f}s...", flush=True)
                    time.sleep(backoff)
                    backoff = min(3.0, backoff * 1.5)

    asyncio.run(_runner())


class _ReusableThreadingHTTPServer(ThreadingHTTPServer):
    allow_reuse_address = True
    daemon_threads = True


def _start_mjpeg_server(state: MirrorState, host: str, port: int) -> _ReusableThreadingHTTPServer:
    class Handler(BaseHTTPRequestHandler):
        def log_message(self, format: str, *args: Any) -> None:
            return

        def _cors(self) -> None:
            self.send_header("Access-Control-Allow-Origin", "*")
            self.send_header("Access-Control-Allow-Methods", "GET, POST, OPTIONS")
            self.send_header("Access-Control-Allow-Headers", "Content-Type")

        def do_OPTIONS(self) -> None:
            self.send_response(204)
            self._cors()
            self.end_headers()

        def do_GET(self) -> None:
            path = self.path.split("?", 1)[0]
            if path == "/status":
                body = json.dumps(state.status_dict(), ensure_ascii=False).encode("utf-8")
                self.send_response(200)
                self._cors()
                self.send_header("Content-Type", "application/json; charset=utf-8")
                self.send_header("Cache-Control", "no-store")
                self.end_headers()
                self.wfile.write(body)
                return

            if path == "/snapshot.jpg":
                state.touch_viewer()
                with state.lock:
                    jpg = state.latest_jpeg
                if not jpg:
                    self.send_response(503)
                    self._cors()
                    self.end_headers()
                    return
                self.send_response(200)
                self._cors()
                self.send_header("Content-Type", "image/jpeg")
                self.send_header("Cache-Control", "no-store")
                self.end_headers()
                self.wfile.write(jpg)
                return

            if path == "/stream.mjpeg":
                self.send_response(200)
                self._cors()
                self.send_header("Content-Type", "multipart/x-mixed-replace; boundary=frame")
                self.send_header("Cache-Control", "no-store, no-cache, must-revalidate")
                self.end_headers()
                last_seq = -1
                with state.lock:
                    state.active_stream_clients += 1
                    state.last_viewer_ts = time.monotonic()
                try:
                    while not state.stop_event.is_set():
                        with state.frame_cond:
                            if state.frame_seq == last_seq:
                                state.frame_cond.wait(timeout=0.5)
                            jpg = state.latest_jpeg
                            seq = state.frame_seq
                        if not jpg or seq == last_seq:
                            continue
                        last_seq = seq
                        header = (
                            b"--frame\r\n"
                            b"Content-Type: image/jpeg\r\n"
                            + f"Content-Length: {len(jpg)}\r\n\r\n".encode("ascii")
                        )
                        self.wfile.write(header + jpg + b"\r\n")
                        self.wfile.flush()
                except (BrokenPipeError, ConnectionResetError, OSError):
                    return
                finally:
                    with state.lock:
                        state.active_stream_clients = max(0, state.active_stream_clients - 1)
                        state.last_viewer_ts = time.monotonic()
                return

            opts = "".join(
                f"<option value='{k}' {'selected' if k == state.scene_name else ''}>{v}</option>"
                for k, v in PBR_THEMES.items()
            )
            html_page = (
                "<!doctype html><html><head><meta charset='utf-8'><title>MotrixSim PBR Digital Twin</title>"
                "<style>body{margin:0;background:#0b1220;color:#e2e8f0;font-family:system-ui;display:flex;flex-direction:column;align-items:center;padding:16px;}"
                "img{max-width:100%;border-radius:10px;border:1px solid #334155;}button,select{background:#1e293b;color:#e2e8f0;border:1px solid #475569;border-radius:6px;padding:6px 10px;cursor:pointer;margin:4px;}"
                "button:hover{background:#0284c7;}</style></head><body>"
                "<h3>MotrixSim Vulkan PBR 720p 实时数字孪生镜像 (Read-Only)</h3>"
                "<div>"
                f"<select id='sc' onchange=\"fetch('/scene',{{method:'POST',headers:{{'Content-Type':'application/json'}},body:JSON.stringify({{scene:this.value}})}}).then(()=>setTimeout(()=>location.reload(),2200))\">{opts}</select>"
                "<button onclick=\"fetch('/camera',{method:'POST',headers:{'Content-Type':'application/json'},body:JSON.stringify({preset:'iso'})})\">等轴 ISO</button>"
                "<button onclick=\"fetch('/camera',{method:'POST',headers:{'Content-Type':'application/json'},body:JSON.stringify({preset:'front'})})\">正面 Front</button>"
                "<button onclick=\"fetch('/camera',{method:'POST',headers:{'Content-Type':'application/json'},body:JSON.stringify({preset:'side'})})\">侧面 Side</button>"
                "<button onclick=\"fetch('/camera',{method:'POST',headers:{'Content-Type':'application/json'},body:JSON.stringify({preset:'top'})})\">俯视 Top</button>"
                "<button onclick=\"fetch('/camera',{method:'POST',headers:{'Content-Type':'application/json'},body:JSON.stringify({preset:'cam_head'})})\">头顶相机</button>"
                "<button onclick=\"fetch('/camera',{method:'POST',headers:{'Content-Type':'application/json'},body:JSON.stringify({preset:'cam_right_wrist'})})\">右腕相机</button>"
                "</div><img src='/stream.mjpeg' alt='MotrixSim PBR Live Stream'/></body></html>"
            ).encode("utf-8")
            self.send_response(200)
            self._cors()
            self.send_header("Content-Type", "text/html; charset=utf-8")
            self.end_headers()
            self.wfile.write(html_page)

        def do_POST(self) -> None:
            path = self.path.split("?", 1)[0]
            length = int(self.headers.get("Content-Length", "0") or 0)
            raw = self.rfile.read(min(length, 8192)) if length > 0 else b"{}"
            try:
                body = json.loads(raw.decode("utf-8"))
            except Exception:
                body = {}
            if path == "/camera":
                state.touch_viewer()
                if isinstance(body, dict) and body.get("preset"):
                    cam = state.set_camera_preset(str(body["preset"]))
                else:
                    cam = state.set_camera_orbit(
                        body.get("distance") if isinstance(body, dict) else None,
                        body.get("elevation") if isinstance(body, dict) else None,
                        body.get("azimuth") if isinstance(body, dict) else None,
                    )
                resp = json.dumps({"ok": True, "camera": cam}).encode("utf-8")
                self.send_response(200)
                self._cors()
                self.send_header("Content-Type", "application/json")
                self.end_headers()
                self.wfile.write(resp)
                return
            if path == "/scene":
                next_scene = str((body or {}).get("scene") or "light_oak")
                ok = next_scene in PBR_THEMES
                resp = json.dumps({"ok": ok, "reloading": ok, "scene": next_scene}).encode("utf-8")
                self.send_response(200 if ok else 400)
                self._cors()
                self.send_header("Content-Type", "application/json")
                self.send_header("Content-Length", str(len(resp)))
                self.end_headers()
                self.wfile.write(resp)
                self.wfile.flush()
                if ok:
                    # Trigger reload slightly after HTTP 200 flushes so browser fetch never drops
                    threading.Timer(0.06, state.request_scene_reload, args=(next_scene,)).start()
                return
            self.send_response(404)
            self._cors()
            self.end_headers()

    httpd = _ReusableThreadingHTTPServer((host, port), Handler)
    t = threading.Thread(target=httpd.serve_forever, name="motrix-mjpeg-http", daemon=True)
    t.start()
    return httpd


def main() -> None:
    parser = argparse.ArgumentParser(description="MotrixSim Photorealistic PBR Read-Only Mirror Viewer (Scheme B)")
    parser.add_argument("--ws-url", default="ws://127.0.0.1:8096/ws/motrix?robot_id=piper-edge-live")
    parser.add_argument("--model", default="", help="Optional explicit URDF/MJCF path (overrides --scene PBR arena)")
    parser.add_argument("--pbr-repo", default=str(DEFAULT_PBR_REPO), help="Path to piper_motrixsim_sim2real PBR assets repo")
    parser.add_argument("--scene", default="light_oak", choices=list(PBR_THEMES.keys()), help="PBR tabletop scene or urdf_dark")
    parser.add_argument("--gui", action="store_true", help="Launch interactive native Vulkan GUI window")
    parser.add_argument("--stream-host", default="0.0.0.0")
    parser.add_argument("--stream-port", type=int, default=8098)
    parser.add_argument("--width", type=int, default=1280)
    parser.add_argument("--height", type=int, default=720)
    parser.add_argument("--fps", type=float, default=15.0)
    parser.add_argument("--jpeg-quality", type=int, default=92)
    parser.add_argument("--performance", action="store_true")
    args = parser.parse_args()

    if args.model:
        model = mx.load_model(str(Path(args.model).expanduser().resolve()))
        cam_presets = dict(URDF_CAMERA_PRESETS)
        is_pbr = False
        scene_name = "custom"
    elif args.scene == "urdf_dark":
        model = mx.load_model(str(DEFAULT_URDF_MODEL))
        cam_presets = dict(URDF_CAMERA_PRESETS)
        is_pbr = False
        scene_name = "urdf_dark"
    else:
        model, cam_presets, is_pbr = _load_pbr_dual_piper_model(Path(args.pbr_repo), args.scene)
        scene_name = args.scene if is_pbr else "urdf_dark"

    data = mx.SceneData(model)
    mx.forward_kinematic(model, data)

    joint_by_name = {j.name: j for j in model.joints}
    model_joint_names = set(joint_by_name.keys())
    cam_by_name = {c.name: c for c in getattr(model, "cameras", [])}
    print(
        f"[MotrixMirror] Scene={scene_name} (PBR={is_pbr}) | {len(joint_by_name)} joints | cameras={list(cam_by_name.keys())}",
        flush=True,
    )

    state = MirrorState(scene_name=scene_name, is_pbr=is_pbr, cam_presets=cam_presets, mjcf_cams=list(cam_by_name.keys()))

    def _sig_handler(_signum: int, _frame: Any) -> None:
        state.stop_event.set()

    signal.signal(signal.SIGINT, _sig_handler)
    signal.signal(signal.SIGTERM, _sig_handler)

    ws_thread = threading.Thread(
        target=_ws_thread_entry,
        args=(state, args.ws_url, model_joint_names),
        name="motrix-ws-sub",
        daemon=True,
    )
    ws_thread.start()

    httpd: _ReusableThreadingHTTPServer | None = None
    headless = not args.gui
    if headless and args.stream_port > 0:
        httpd = _start_mjpeg_server(state, args.stream_host, args.stream_port)
        print(
            f"[MotrixMirror] 720p PBR MJPEG stream ready at http://{args.stream_host}:{args.stream_port}/stream.mjpeg",
            flush=True,
        )

    settings = RenderSettings.performance() if args.performance else RenderSettings.quality()
    if is_pbr and not args.performance:
        settings.enable_ssgi = True
        settings.enable_shadow = True
        settings.enable_oit = True
        settings.simplify_render_mesh = False

    target_dt = 1.0 / max(5.0, min(60.0, float(args.fps)))
    smooth_tau = 0.042

    with RenderApp(headless=headless, log_level="WARN") as render:
        if headless:
            model.cameras.set_system_render_target("image", int(args.width), int(args.height))
            for cam in cam_by_name.values():
                try:
                    cam.set_render_target("image", int(args.width), int(args.height))
                except Exception:
                    pass
        render.launch(model, render_settings=settings)
        render.set_main_camera(None)
        render.opt.set_group_vis(3, False)

        last_t = time.monotonic()
        fps_ema = float(args.fps)
        render_count = 0
        while not state.stop_event.is_set():
            # Demand-driven rendering: 0% CPU & zero Vulkan memory churn when no browser is viewing
            if headless and httpd is not None and not state.should_render():
                state.stop_event.wait(timeout=0.15)
                last_t = time.monotonic()
                continue

            t0 = time.monotonic()
            dt = max(0.001, min(0.1, t0 - last_t))
            last_t = t0

            with state.lock:
                targets = dict(state.target_joints)
                cam_dirty = state.camera_dirty
                cam_p = dict(state.camera_params)
                mjcf_cam_name = state.active_mjcf_cam
                if cam_dirty:
                    state.camera_dirty = False

            if cam_dirty:
                if mjcf_cam_name and mjcf_cam_name in cam_by_name:
                    render.set_main_camera(cam_by_name[mjcf_cam_name])
                else:
                    render.set_main_camera(None)
                    render.system_camera.set_view(
                        lookat=cam_p["lookat"],
                        distance=cam_p["distance"],
                        elevation=cam_p["elevation"],
                        azimuth=cam_p["azimuth"],
                    )

            if targets:
                alpha = 1.0 - math.exp(-dt / smooth_tau)
                for jname, goal in targets.items():
                    jobj = joint_by_name.get(jname)
                    if jobj is None:
                        continue
                    cur = state.rendered_joints.get(jname)
                    nxt = goal if cur is None else (goal if abs(goal - cur) < 3e-4 else cur + (goal - cur) * alpha)
                    state.rendered_joints[jname] = nxt
                    jobj.set_dof_pos(data, [nxt])
                mx.forward_kinematic(model, data)

            render.sync(data, wait=True)

            if headless and httpd is not None:
                active_cam = cam_by_name.get(mjcf_cam_name) if mjcf_cam_name else None
                task = active_cam.capture() if active_cam is not None else render.system_camera.capture()
                while task.state == "pending" and not state.stop_event.is_set():
                    render.sync(data, wait=True)
                if task.state != "pending":
                    img_obj = task.take_image()
                    if img_obj is not None:
                        rgb = np.asarray(img_obj.pixels)[..., :3]
                        buf = io.BytesIO()
                        Image.fromarray(rgb, mode="RGB").save(buf, format="JPEG", quality=int(args.jpeg_quality))
                        frame_dt = max(1e-3, time.monotonic() - t0)
                        fps_ema = 0.85 * fps_ema + 0.15 * min(60.0, 1.0 / frame_dt)
                        state.publish_frame(buf.getvalue(), fps_ema)
                        render_count += 1
                        if render_count % 180 == 0:
                            gc.collect()

            elapsed = time.monotonic() - t0
            sleep_s = target_dt - elapsed
            if sleep_s > 0.002:
                state.stop_event.wait(timeout=sleep_s)

    if httpd is not None:
        httpd.shutdown()
        httpd.server_close()

    # Clean process re-exec on scene switch (zero Vulkan memory leak per MotrixSim Redline #5)
    if state.reload_scene:
        next_argv = [sys.executable, str(Path(__file__).resolve())]
        skip_next = False
        has_scene = False
        for a in sys.argv[1:]:
            if skip_next:
                skip_next = False
                continue
            if a == "--scene":
                skip_next = True
                continue
            if a.startswith("--scene="):
                continue
            next_argv.append(a)
        next_argv.extend(["--scene", state.reload_scene])
        print(f"[MotrixMirror] Cleanly reloading scene -> {state.reload_scene}", flush=True)
        os.execv(sys.executable, next_argv)

    print("[MotrixMirror] Stopped cleanly.", flush=True)


if __name__ == "__main__":
    main()
