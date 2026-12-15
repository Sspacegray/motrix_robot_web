#!/usr/bin/env python3
"""Open two desktop windows: MotrixSim render, and the live SLAM map. No browser."""

from __future__ import annotations

import json
import os
import struct
import subprocess
import time
from pathlib import Path

import numpy as np
from PIL import Image, ImageDraw

ROOT = Path(__file__).resolve().parent.parent
PY = os.environ.get("MOTRIXSIM_PYTHON", "/home/omah/Work/motrixsim_slam_nav_lab/.venv_1_0/bin/python")
LAB = os.environ.get("MOTRIXSIM_LAB_ROOT", "/home/omah/Work/motrixsim_slam_nav_lab")
W, H = 1920, 1080
MAGIC = 0x324D4C53


def desktop_env() -> dict[str, str]:
    env = os.environ.copy()
    env.setdefault("XDG_RUNTIME_DIR", f"/run/user/{os.getuid()}")
    env.setdefault("WAYLAND_DISPLAY", "wayland-1")
    env.setdefault("SDL_VIDEODRIVER", "wayland")
    return env


def start_ffplay(title: str, env: dict[str, str], left: int) -> subprocess.Popen:
    # Source frames stay 1920x1080. The window is half width so the map sits beside the sim.
    return subprocess.Popen(
        [
            "ffplay", "-loglevel", "error", "-nostats", "-fflags", "nobuffer",
            "-flags", "low_delay", "-window_title", title,
            "-left", str(left), "-top", "40",
            "-x", "960", "-y", "540", "-f", "mjpeg", "-i", "pipe:0",
        ],
        stdin=subprocess.PIPE,
        env=env,
    )


def slam_jpeg(path: Path) -> bytes | None:
    try:
        blob = path.read_bytes()
    except OSError:
        return None
    if len(blob) < 16:
        return None
    magic, _rev, n_pts, n_traj = struct.unpack_from("<4I", blob, 0)
    if magic != MAGIC:
        return None
    need = 16 + (n_pts + n_traj) * 16
    if len(blob) < need or n_pts == 0:
        return None
    pts = np.frombuffer(blob, dtype=np.float32, count=n_pts * 4, offset=16).reshape(-1, 4)
    traj_off = 16 + n_pts * 16
    traj = np.frombuffer(blob, dtype=np.float32, count=n_traj * 4, offset=traj_off).reshape(-1, 4) if n_traj else None
    step = max(1, len(pts) // 80000)
    pts = pts[::step]
    xy = pts[:, :2]
    lo = xy.min(axis=0)
    hi = xy.max(axis=0)
    span = np.maximum(hi - lo, 1.0)
    px = np.clip(((xy[:, 0] - lo[0]) / span[0] * (W - 20) + 10).astype(np.int32), 0, W - 1)
    py = np.clip(((hi[1] - xy[:, 1]) / span[1] * (H - 20) + 10).astype(np.int32), 0, H - 1)
    img = np.zeros((H, W, 3), dtype=np.uint8)
    img[:] = (8, 13, 26)
    labels = pts[:, 3].astype(np.int32)
    colors = {0: (80, 90, 100), 1: (220, 230, 240), 2: (40, 50, 70)}
    for lab, color in colors.items():
        m = labels == lab
        img[py[m], px[m]] = color
    im = Image.fromarray(img, mode="RGB")
    dr = ImageDraw.Draw(im)
    if traj is not None and len(traj) >= 2:
        tx = np.clip(((traj[:, 0] - lo[0]) / span[0] * (W - 20) + 10).astype(np.int32), 0, W - 1)
        ty = np.clip(((hi[1] - traj[:, 1]) / span[1] * (H - 20) + 10).astype(np.int32), 0, H - 1)
        dr.line(list(zip(tx.tolist(), ty.tolist())), fill=(52, 211, 153), width=2)
    dr.text((8, 8), "SLAM", fill=(167, 243, 208))
    buf = __import__("io").BytesIO()
    im.save(buf, format="JPEG", quality=80)
    return buf.getvalue()


def main() -> int:
    import argparse

    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--scene", default="office_0914")
    ap.add_argument("--max-time", type=float, default=180)
    ap.add_argument("--speed", type=float, default=1)
    ap.add_argument("--camera", choices=("follow", "front", "top", "side"), default="follow",
                    help="follow=追尾 front=正面 top=俯视 side=侧视")
    args = ap.parse_args()

    run = Path(f"/tmp/simslam-desk.{os.getpid()}")
    run.mkdir(parents=True, exist_ok=True)
    (run / "control.json").write_text(
        json.dumps({
            "speed": args.speed, "paused": False, "stop": False,
            "drive_mode": "auto", "auto_finish": True, "render_cam": args.camera,
        }),
        encoding="utf-8",
    )
    worker = subprocess.Popen(
        [
            PY, "-u", str(ROOT / "scripts" / "motrixsim_slam_sim_worker.py"),
            "--scene", args.scene, "--lab-root", LAB, "--out-dir", str(run),
            "--control-file", str(run / "control.json"), "--drive", "auto",
            "--speed", str(args.speed), "--max-time", str(args.max_time),
            "--render", "--render-camera", args.camera,
            "--render-width", str(W), "--render-height", str(H), "--render-fps", "60",
            "--planner", "robust_nav", "--nav-controller", "holonomic_mpc", "--nav-pose", "slam",
            "--backend-dir", str(ROOT / "backend"),
        ],
        stdout=subprocess.PIPE,
        stderr=open(run / "worker.log", "w"),
    )
    runner = subprocess.Popen(
        [
            str(ROOT / "bin" / "robust_lio_bag_runner"), "-", str(run),
            "--config", str(ROOT / "config" / "slam_profiles" / "motrixsim_r1pro_mid360.yaml"),
            "--voxel", "0.05", "--loop", "1", "--duration", str(args.max_time),
            "--control-file", str(run / "control.json"),
        ],
        stdin=worker.stdout,
        stdout=open(run / "runner.log", "w"),
        stderr=subprocess.STDOUT,
    )
    env = desktop_env()
    sim = start_ffplay("MotrixSim", env, 40)
    slam = start_ffplay("SLAM map", env, 1020)
    print(f"run {run}", flush=True)
    jpg = run / "render.jpg"
    cloud = run / "live_cloud.bin"
    last_sim = last_slam = 0
    blank = Image.new("RGB", (W, H), (8, 13, 26))
    hold = __import__("io").BytesIO()
    blank.save(hold, format="JPEG", quality=70)
    slam_buf = hold.getvalue()
    try:
        while worker.poll() is None and runner.poll() is None:
            try:
                st = jpg.stat()
                if st.st_mtime_ns != last_sim and st.st_size > 1000:
                    data = jpg.read_bytes()
                    if data[:2] == b"\xff\xd8" and data[-2:] == b"\xff\xd9":
                        sim.stdin.write(data)
                        sim.stdin.flush()
                        last_sim = st.st_mtime_ns
            except FileNotFoundError:
                pass
            except (OSError, BrokenPipeError):
                break
            try:
                st = cloud.stat()
                if st.st_mtime_ns != last_slam:
                    frame = slam_jpeg(cloud)
                    if frame:
                        slam_buf = frame
                        last_slam = st.st_mtime_ns
            except OSError:
                pass
            try:
                slam.stdin.write(slam_buf)
                slam.stdin.flush()
            except (OSError, BrokenPipeError):
                break
            time.sleep(0.05)
    finally:
        for p in (sim, slam, worker, runner):
            if p.poll() is None:
                p.terminate()
        print(f"logs {run}/worker.log", flush=True)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
