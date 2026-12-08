#!/usr/bin/env python3
"""MotrixSim Read-Only Digital-Twin Mirror Viewer (Scheme B).

Subscribes strictly read-only to `motrix_robot_web`'s `/ws/motrix?robot_id=...`
WebSocket mirror bridge and synchronizes a real MotrixSim Vulkan PBR scene
(`mx.forward_kinematic` + single persistent `RenderApp`) in real time.

Safety invariants:
  - Strictly read-only: NEVER sends control/write commands back over `/ws/motrix`.
  - Zero hardware drivers loaded (no CAN, no pyAgxArm, no rclpy).
  - Single persistent `RenderApp` lifecycle (never leaks Vulkan contexts).

Modes:
  1. Headless Vulkan PBR + MJPEG Web Stream (default, viewable from any browser / embedded in Loop UI):
       python scripts/motrixsim_mirror_viewer.py \\
           --ws-url ws://127.0.0.1:8096/ws/motrix?robot_id=piper-edge-live \\
           --headless --stream-port 8098
  2. Native interactive MotrixSim Desktop GUI (on local/omah monitor):
       WAYLAND_DISPLAY=wayland-1 python scripts/motrixsim_mirror_viewer.py \\
           --ws-url ws://127.0.0.1:8096/ws/motrix?robot_id=piper-edge-live \\
           --gui
"""

from __future__ import annotations

import argparse
import asyncio
import io
import json
import math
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
from motrixsim.render import RenderApp, RenderSettings

REPO_ROOT = Path(__file__).resolve().parent.parent
DEFAULT_MODEL = REPO_ROOT / "frontend/assets/urdf/piper_dual_d405/robot.urdf"

CAMERA_PRESETS: dict[str, dict[str, Any]] = {
    "iso": {"lookat": [0.06, 0.0, 0.24], "distance": 1.05, "elevation": -24.0, "azimuth": 132.0},
    "front": {"lookat": [0.06, 0.0, 0.24], "distance": 0.98, "elevation": -14.0, "azimuth": 180.0},
    "side": {"lookat": [0.04, 0.0, 0.24], "distance": 1.02, "elevation": -16.0, "azimuth": 90.0},
    "top": {"lookat": [0.06, 0.0, 0.22], "distance": 1.08, "elevation": -76.0, "azimuth": 180.0},
}


def map_web_joints_to_motrix(web_joints: dict[str, float], model_joint_names: set[str]) -> dict[str, float]:
    """Map canonical `motrix_robot_web` joint names to MotrixSim URDF/MJCF joint names."""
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
        # Piper Dual-Arm canonical mapping: left_j1..6 -> left_joint1..6, left_gripper -> left_gripper_joint1/2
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
                # Normalized gripper [0..1] -> +/-0.035 m prismatic finger travel (or direct meters if <= 0.08)
                stroke = max(0.0, min(0.035, v * 0.035 if v > 0.08 else v))
                g1 = f"{side}_gripper_joint1"
                g2 = f"{side}_gripper_joint2"
                if g1 in model_joint_names:
                    mapped[g1] = stroke
                if g2 in model_joint_names:
                    mapped[g2] = -stroke
                if side == "right" and "joint7" in model_joint_names:
                    mapped["joint7"] = stroke
                if side == "right" and "joint8" in model_joint_names:
                    mapped["joint8"] = -stroke
    return mapped


class MirrorState:
    """Thread-safe shared state between WebSocket subscriber, MotrixSim renderer, and MJPEG server."""

    def __init__(self) -> None:
        self.lock = threading.Lock()
        self.stop_event = threading.Event()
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
        self.camera_dirty = True
        self.camera_params: dict[str, Any] = dict(CAMERA_PRESETS["iso"])
        self.frame_cond = threading.Condition(self.lock)

    def update_from_ws(self, robot_id: str, mode: str, joints: dict[str, float]) -> None:
        now = time.monotonic()
        with self.lock:
            if self._last_ws_ts > 0 and (now - self._last_ws_ts) > 1e-3:
                inst = min(60.0, 1.0 / (now - self._last_ws_ts))
                self.ws_hz = round(0.9 * self.ws_hz + 0.1 * inst, 1) if self.ws_hz > 0 else round(inst, 1)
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
        key = preset if preset in CAMERA_PRESETS else "iso"
        with self.lock:
            self.camera_preset = key
            self.camera_params = dict(CAMERA_PRESETS[key])
            self.camera_dirty = True
            return dict(self.camera_params)

    def set_camera_orbit(self, distance: float | None, elevation: float | None, azimuth: float | None) -> dict[str, Any]:
        with self.lock:
            if distance is not None:
                self.camera_params["distance"] = max(0.35, min(3.5, float(distance)))
            if elevation is not None:
                self.camera_params["elevation"] = max(-89.0, min(10.0, float(elevation)))
            if azimuth is not None:
                self.camera_params["azimuth"] = float(azimuth) % 360.0
            self.camera_preset = "custom"
            self.camera_dirty = True
            return dict(self.camera_params)

    def status_dict(self) -> dict[str, Any]:
        with self.lock:
            return {
                "ok": True,
                "read_only": True,
                "ws_connected": self.ws_connected,
                "ws_url": self.ws_url,
                "robot_id": self.robot_id,
                "mode": self.mode,
                "ws_rx_count": self.ws_rx_count,
                "ws_hz": self.ws_hz,
                "frames_rendered": self.frame_seq,
                "render_fps": self.render_fps,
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


def _start_mjpeg_server(state: MirrorState, host: str, port: int) -> ThreadingHTTPServer:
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
                return

            html_page = (
                "<!doctype html><html><head><meta charset='utf-8'><title>MotrixSim Digital Twin Mirror</title>"
                "<style>body{margin:0;background:#0b1220;color:#e2e8f0;font-family:system-ui;display:flex;flex-direction:column;align-items:center;padding:16px;}"
                "img{max-width:100%;border-radius:10px;border:1px solid #334155;}button{background:#1e293b;color:#e2e8f0;border:1px solid #475569;border-radius:6px;padding:6px 12px;cursor:pointer;margin:4px;}"
                "button:hover{background:#0284c7;}</style></head><body>"
                "<h3>MotrixSim Vulkan PBR 实时数字孪生镜像 (Read-Only)</h3>"
                "<div>"
                "<button onclick=\"fetch('/camera',{method:'POST',headers:{'Content-Type':'application/json'},body:JSON.stringify({preset:'iso'})})\">等轴 ISO</button>"
                "<button onclick=\"fetch('/camera',{method:'POST',headers:{'Content-Type':'application/json'},body:JSON.stringify({preset:'front'})})\">正面 Front</button>"
                "<button onclick=\"fetch('/camera',{method:'POST',headers:{'Content-Type':'application/json'},body:JSON.stringify({preset:'side'})})\">侧面 Side</button>"
                "<button onclick=\"fetch('/camera',{method:'POST',headers:{'Content-Type':'application/json'},body:JSON.stringify({preset:'top'})})\">俯视 Top</button>"
                "</div><img src='/stream.mjpeg' alt='MotrixSim Live Stream'/></body></html>"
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
            self.send_response(404)
            self._cors()
            self.end_headers()

    httpd = ThreadingHTTPServer((host, port), Handler)
    t = threading.Thread(target=httpd.serve_forever, name="motrix-mjpeg-http", daemon=True)
    t.start()
    return httpd


def main() -> None:
    parser = argparse.ArgumentParser(description="MotrixSim Read-Only Digital-Twin Mirror Viewer (Scheme B)")
    parser.add_argument(
        "--ws-url",
        default="ws://127.0.0.1:8096/ws/motrix?robot_id=piper-edge-live",
        help="motrix_robot_web read-only /ws/motrix WebSocket URL",
    )
    parser.add_argument(
        "--model",
        default=str(DEFAULT_MODEL),
        help="Path to URDF or MJCF XML robot model for MotrixSim",
    )
    parser.add_argument("--gui", action="store_true", help="Launch interactive native Vulkan GUI window instead of headless stream")
    parser.add_argument("--stream-host", default="0.0.0.0", help="Bind host for headless MJPEG stream server")
    parser.add_argument("--stream-port", type=int, default=8098, help="Port for headless MJPEG stream server (0 to disable)")
    parser.add_argument("--width", type=int, default=800, help="Offscreen render width")
    parser.add_argument("--height", type=int, default=450, help="Offscreen render height")
    parser.add_argument("--fps", type=float, default=24.0, help="Target render/stream FPS")
    parser.add_argument("--jpeg-quality", type=int, default=80, help="MJPEG quality (50-95)")
    parser.add_argument("--performance", action="store_true", help="Use RenderSettings.performance() instead of quality()")
    args = parser.parse_args()

    model_path = Path(args.model).expanduser().resolve()
    if not model_path.exists():
        raise SystemExit(f"Model file not found: {model_path}")

    print(f"[MotrixMirror] Loading model into MotrixSim: {model_path}", flush=True)
    model = mx.load_model(str(model_path))
    data = mx.SceneData(model)
    mx.forward_kinematic(model, data)

    joint_by_name = {j.name: j for j in model.joints}
    model_joint_names = set(joint_by_name.keys())
    print(f"[MotrixMirror] Loaded {len(joint_by_name)} joints: {sorted(model_joint_names)}", flush=True)

    state = MirrorState()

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

    httpd: ThreadingHTTPServer | None = None
    headless = not args.gui
    if headless and args.stream_port > 0:
        httpd = _start_mjpeg_server(state, args.stream_host, args.stream_port)
        print(
            f"[MotrixMirror] Headless Vulkan PBR MJPEG stream listening on http://{args.stream_host}:{args.stream_port}/stream.mjpeg",
            flush=True,
        )

    settings = RenderSettings.performance() if args.performance else RenderSettings.quality()
    target_dt = 1.0 / max(5.0, min(60.0, float(args.fps)))
    smooth_tau = 0.045  # smooth 60/24fps tracking with minimal lag

    with RenderApp(headless=headless, log_level="WARN") as render:
        if headless:
            model.cameras.set_system_render_target("image", int(args.width), int(args.height))
        render.launch(model, render_settings=settings)
        render.set_main_camera(None)
        render.opt.set_group_vis(3, False)

        last_t = time.monotonic()
        fps_ema = float(args.fps)
        while not state.stop_event.is_set():
            t0 = time.monotonic()
            dt = max(0.001, min(0.1, t0 - last_t))
            last_t = t0

            with state.lock:
                targets = dict(state.target_joints)
                cam_dirty = state.camera_dirty
                cam_p = dict(state.camera_params)
                if cam_dirty:
                    state.camera_dirty = False

            if cam_dirty:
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
                task = render.system_camera.capture()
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

            elapsed = time.monotonic() - t0
            sleep_s = target_dt - elapsed
            if sleep_s > 0.002:
                state.stop_event.wait(timeout=sleep_s)

    if httpd is not None:
        httpd.shutdown()
    print("[MotrixMirror] Stopped cleanly.", flush=True)


if __name__ == "__main__":
    main()
