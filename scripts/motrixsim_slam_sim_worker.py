#!/usr/bin/env python3
"""MotrixSim 1.0 live simulated-mapping worker for motrix_robot_web (Mode A + Mode B).

Runs a headless (zero-VRAM, no RenderApp) MotrixSim 1.0 physics scene with a Galaxea R1 Pro
carrying a simulated Livox Mid-360 (`msd.LidarSensor`) + 200 Hz IMU (`msd.FrameSensor`), drives
it either by an autonomous frontier-exploration autopilot or by live Web teleop, and:

  * Mode A: streams IMU + LiDAR (+ ground truth) over stdout using the `RSS1` binary protocol into
    `robust_lio_bag_runner -` (the exact same C++17 Robust-SLAM LIO / PGO / live voxel map used for
    real ROS 2 bags; all robot parameters come from the external YAML profile, never from code).
  * Mode B: optionally records the very same sensor stream into a standard ROS 2 `.db3` bag
    (`/sim/lidar_points` PointCloud2, `/sim/imu` Imu, `/sim/ground_truth` Odometry) that can be
    replayed later through the normal Web Bag-SLAM flow.

The autopilot uses simulator ground truth *only for driving* (exploration + obstacle avoidance);
the SLAM map/trajectory is estimated independently by the LIO runner and compared against
ground truth (live ATE) for evaluation.

Usage:
  python motrixsim_slam_sim_worker.py --list-scenes
  python motrixsim_slam_sim_worker.py --scene office_0914 --out-dir RUN --control-file RUN/control.json \
      [--drive auto|manual] [--speed 2] [--max-time 900] [--record-db3 bag.db3] | robust_lio_bag_runner - RUN ...

All human-readable logs go to stderr; stdout carries only the binary sensor stream.
"""

from __future__ import annotations

import argparse
import json
import math
import os
import struct
import sys
import time
from pathlib import Path

DEFAULT_LAB_ROOT = "/home/omah/Work/motrixsim_slam_nav_lab"

SCENES: dict[str, dict] = {
    "office_0914": {
        "label": "真实办公室数字孪生 · fast_slam_20260914（约 44×50 m，多房间+环形走廊）",
        "kind": "real_map",
        "arg": "fast_slam_20260914",
        "requires": ["maps/fast_slam_20260914"],
        "default": True,
    },
    "office_0918": {
        "label": "真实办公区数字孪生 · r1pro_20260918（工位+走廊）",
        "kind": "real_map",
        "arg": "r1pro_20260918",
        "requires": ["maps/r1pro_20260918"],
    },
    "nvidia_factory": {
        "label": "NVIDIA Isaac 仓储工厂（货架/工位/通道）",
        "kind": "factory",
        "requires": ["sim_lab/nvidia_factory_scene.py"],
    },
    "parking_2f": {
        "label": "地下车库 2F（45×38 m 弧形车道+立柱）",
        "kind": "parking",
        "arg": "2f",
        "requires": ["maps/parking_v3_hba_best/floor_2_hd.pgm"],
    },
    "parking_1f": {
        "label": "车库 1F 广场与主干道（110×140 m 大场景，建议手动或长时自主）",
        "kind": "parking",
        "arg": "1f",
        "requires": ["maps/parking_v3_hba_best/floor_1_hd.pgm"],
    },
}


def list_scenes(lab_root: Path) -> list[dict]:
    out = []
    for sid, sc in SCENES.items():
        ok = all((lab_root / r).exists() for r in sc.get("requires", []))
        out.append({"id": sid, "label": sc["label"], "kind": sc["kind"], "available": bool(ok), "default": bool(sc.get("default"))})
    return out


def log(msg: str) -> None:
    sys.stderr.write(f"[sim-worker] {msg}\n")
    sys.stderr.flush()


# ---------------------------------------------------------------------------
# Stdout isolation: native libs may print to fd 1, which would corrupt the binary stream.
# ---------------------------------------------------------------------------

def _isolate_stdout() -> "os.FileIO":
    stream_fd = os.dup(1)
    os.dup2(2, 1)  # anything writing to fd 1 now lands on stderr
    sys.stdout = sys.stderr
    return os.fdopen(stream_fd, "wb", buffering=1 << 20)


class SensorStream:
    """RSS1 binary record writer feeding `robust_lio_bag_runner -`."""

    def __init__(self, fh) -> None:
        self.fh = fh
        self.broken = False
        self._write(b"RSS1")

    def _write(self, data: bytes) -> None:
        if self.broken:
            return
        try:
            self.fh.write(data)
        except (BrokenPipeError, OSError):
            self.broken = True

    def meta(self, duration_hint_s: float) -> None:
        self._write(struct.pack("<Bd", 3, float(duration_hint_s)))

    def imu(self, t: float, gyro, acc) -> None:
        self._write(struct.pack("<B7d", 1, t, gyro[0], gyro[1], gyro[2], acc[0], acc[1], acc[2]))

    def scan(self, t: float, gt4, rows_f32_bytes: bytes, n: int) -> None:
        self._write(struct.pack("<Bd4fI", 2, t, gt4[0], gt4[1], gt4[2], gt4[3], n) + rows_f32_bytes)

    def wheel(self, t: float, vx: float, vy: float, wz: float) -> None:
        self._write(struct.pack("<B4d", 4, t, vx, vy, wz))

    def flush(self) -> None:
        if self.broken:
            return
        try:
            self.fh.flush()
        except (BrokenPipeError, OSError):
            self.broken = True

    def end(self) -> None:
        self._write(struct.pack("<B", 9))
        self.flush()
        try:
            self.fh.close()
        except OSError:
            pass


def _atomic_json(path: Path, payload: dict) -> None:
    tmp = path.with_suffix(path.suffix + ".tmp")
    try:
        tmp.write_text(json.dumps(payload, ensure_ascii=False), encoding="utf-8")
        tmp.replace(path)
    except OSError:
        pass


def _wrap(a: float) -> float:
    return (a + math.pi) % (2.0 * math.pi) - math.pi


def detect_lidar_stride4(raw_flat, ref_pos, min_dist: float = 0.14) -> bool:
    """Return True if raw_flat uses MotrixSim 1.0 [dist, wx, wy, wz] layout, False for [wx, wy, wz]."""
    n = len(raw_flat)
    if n < 40 or (n % 4) != 0:
        return False
    rx, ry, rz = float(ref_pos[0]), float(ref_pos[1]), float(ref_pos[2])
    n4 = n // 4
    step = max(1, n4 // 256)
    errs: list[float] = []
    for k in range(0, n4, step):
        i = 4 * k
        d = float(raw_flat[i])
        if not (min_dist < d < 100.0):
            continue
        x, y, z = float(raw_flat[i + 1]), float(raw_flat[i + 2]), float(raw_flat[i + 3])
        if not (math.isfinite(x) and math.isfinite(y) and math.isfinite(z)):
            continue
        errs.append(abs(math.sqrt((x - rx) ** 2 + (y - ry) ** 2 + (z - rz) ** 2) - d))
    if not errs:
        return False
    errs.sort()
    return errs[len(errs) // 2] < 0.15


def parse_lidar_world_pts(raw_flat, ref_pos, stride4: bool | None = None, min_dist: float = 0.14):
    """Parse MotrixSim 1.0 LidarSensor ([dist, wx, wy, wz]) and 0.10.x ([wx, wy, wz]).

    Returns (pts_w_Nx3, detected_stride4_bool). Auto-detection verifies geometric distance
    consistency `|norm(xyz - ref_pos) - dist|` so both 4-float and 3-float layouts work for
    any beam count without hardcoding 5760.
    """
    s4 = detect_lidar_stride4(raw_flat, ref_pos, min_dist=min_dist) if stride4 is None else bool(stride4)
    try:
        import numpy as np
    except ImportError:
        out: list[tuple[float, float, float]] = []
        if s4:
            for i in range(0, len(raw_flat) - 3, 4):
                d = float(raw_flat[i])
                if min_dist < d < 100.0:
                    x, y, z = float(raw_flat[i + 1]), float(raw_flat[i + 2]), float(raw_flat[i + 3])
                    if math.isfinite(x) and math.isfinite(y) and math.isfinite(z):
                        out.append((x, y, z))
        else:
            for i in range(0, len(raw_flat) - 2, 3):
                x, y, z = float(raw_flat[i]), float(raw_flat[i + 1]), float(raw_flat[i + 2])
                if math.isfinite(x) and math.isfinite(y) and math.isfinite(z) and math.sqrt(x * x + y * y + z * z) > min_dist:
                    out.append((x, y, z))
        return out, s4

    arr1 = np.asarray(raw_flat, dtype=np.float64).ravel()
    if s4:
        a4 = arr1.reshape(-1, 4)
        ok = (a4[:, 0] > min_dist) & (a4[:, 0] < 100.0) & np.isfinite(a4).all(axis=1)
        return a4[ok, 1:4], True
    a3 = arr1.reshape(-1, 3)
    ok = (np.linalg.norm(a3, axis=1) > min_dist) & np.isfinite(a3).all(axis=1)
    return a3[ok], False


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--list-scenes", action="store_true")
    ap.add_argument("--lab-root", default=os.environ.get("MOTRIXSIM_LAB_ROOT", DEFAULT_LAB_ROOT))
    ap.add_argument("--scene", default="office_0914")
    ap.add_argument("--out-dir", default="")
    ap.add_argument("--control-file", default="")
    ap.add_argument("--drive", choices=("auto", "manual"), default="auto")
    ap.add_argument("--speed", type=float, default=2.0)
    ap.add_argument("--max-time", type=float, default=900.0, help="Max simulated seconds")
    ap.add_argument("--record-db3", default="", help="Optional ROS 2 .db3 output path (Mode B)")
    ap.add_argument("--lidar-pattern", default="mid360_rosette",
                    help="mid360_rosette (dense 12k non-repetitive Livox Mid-360), mid360_32ring, or mid360_24ring")
    ap.add_argument("--explore-range", type=float, default=4.0,
                    help="Close-range mapping radius (m): cells only count as mapped for exploration within this range, while nav free-space still reaches 12 m")
    ap.add_argument("--planner", choices=("robust_nav", "builtin"), default="robust_nav",
                    help="robust_nav = real C++ NavPipeline (global planner + holonomic MPC/MPPI + safety); builtin = simple Python follower")
    ap.add_argument("--nav-controller", choices=("holonomic_mpc", "mppi", "mpc", "pure_pursuit_ff"), default="holonomic_mpc")
    ap.add_argument("--nav-pose", choices=("slam", "gt"), default="slam",
                    help="Navigation localization: SLAM pose (LIO runner + wheel odom dead-reckoning) or simulator ground truth")
    ap.add_argument("--no-auto-finish", action="store_true", help="Do not end the run after exploration + return home")
    ap.add_argument("--render", action="store_true", help="Enable live MotrixSim 1.0 Vulkan PBR render frames (render.jpg)")
    ap.add_argument("--render-window", action="store_true", help="Open native MotrixSim 1.0 Vulkan GPU window (60+ Hz, zero readback)")
    ap.add_argument("--render-camera", choices=("follow", "hero", "front", "side", "crane", "follow_low", "showcase", "top"), default="hero")
    ap.add_argument("--render-width", type=int, default=960)
    ap.add_argument("--render-height", type=int, default=540)
    ap.add_argument("--render-fps", type=float, default=20.0)
    ap.add_argument("--render-quality", choices=("auto", "quality", "balanced", "performance"), default="auto",
                    help="PBR preset: quality (shadow+SSAO+SSGI), balanced (shadow+full mesh), performance")
    ap.add_argument("--record-mp4", default="", help="Write broadcast H.264 1080p60 MP4 (NVENC HQ or libx264 fallback)")
    ap.add_argument("--record-mode", choices=("deterministic", "realtime"), default="deterministic",
                    help="deterministic locks every output frame to exact sim clock (0 drops, 0 dups); realtime uses wall clock")
    ap.add_argument("--record-layout", choices=("pip", "split", "clean"), default="pip",
                    help="pip = 1080p PBR + top-right SLAM card; split = side-by-side PBR+SLAM; clean = raw PBR only")
    ap.add_argument("--video-speed", type=float, default=1.0,
                    help="Playback speed multiplier for deterministic recording (1.0 = exact real-time, 2.0 = smooth 2x)")
    ap.add_argument("--render-encoder", choices=("auto", "nvenc", "libx264"), default="auto")
    ap.add_argument("--video-qp", type=int, default=18, help="NVENC constqp quality (lower=higher quality, default 18)")
    ap.add_argument("--backend-dir", default=str(Path(__file__).resolve().parent.parent / "backend"))
    args = ap.parse_args()
    if args.render_window:
        args.render = True
    det_record = bool(args.record_mp4 and args.render and not args.render_window and args.record_mode == "deterministic")
    out_video_w = int(args.render_width)
    out_video_h = int(args.render_height)
    split_sim_w = (int(round(out_video_w * 0.615)) // 2) * 2
    cam_render_w = split_sim_w if (args.record_mp4 and args.record_layout == "split") else out_video_w
    cam_render_h = out_video_h

    lab_root = Path(args.lab_root)
    if args.list_scenes:
        print(json.dumps({"lab_root": str(lab_root), "scenes": list_scenes(lab_root)}, ensure_ascii=False))
        return 0

    if args.scene not in SCENES:
        log(f"unknown scene {args.scene}")
        return 2
    out_dir = Path(args.out_dir or ".").resolve()
    out_dir.mkdir(parents=True, exist_ok=True)
    ctrl_path = Path(args.control_file) if args.control_file else out_dir / "control.json"
    status_path = out_dir / "sim_status.json"

    stream_fh = _isolate_stdout()
    stream = SensorStream(stream_fh)

    # Graceful SIGTERM/SIGINT: finish the stream + close the .db3 cleanly instead of dying mid-write
    import signal

    term_flag = {"stop": False}

    def _on_term(_sig, _frm) -> None:
        term_flag["stop"] = True

    signal.signal(signal.SIGTERM, _on_term)
    signal.signal(signal.SIGINT, _on_term)

    status: dict = {
        "state": "loading",
        "scene": args.scene,
        "scene_label": SCENES[args.scene]["label"],
        "drive_mode": args.drive,
        "phase": "loading",
        "sim_time_s": 0.0,
        "rt_factor": 0.0,
        "speed": args.speed,
        "error": "",
    }
    _atomic_json(status_path, status)

    # ---- Heavy imports after stdout isolation ----
    try:
        import numpy as np
        from scipy import ndimage
        from scipy.sparse import csr_matrix
        from scipy.sparse.csgraph import dijkstra
        from scipy.spatial.transform import Rotation as Rot

        sys.path.insert(0, str(lab_root))
        sys.path.insert(0, args.backend_dir)
        import motrixsim as mx
        from sim_lab.wbc_controller import R1ProWBC
        from motrix_robot_web.ros2_db3_writer import Ros2Db3Writer, encode_imu, encode_odometry, encode_pointcloud2
    except Exception as exc:  # pragma: no cover - environment dependent
        status.update(state="error", error=f"MotrixSim 1.0 环境导入失败: {exc}")
        _atomic_json(status_path, status)
        log(status["error"])
        stream.end()
        return 3

    # ---- Build scene (pre-configure MotrixSim 1.0 msd.SystemCamera render_target when --render is active) ----
    t_build = time.time()
    sc_def = SCENES[args.scene]
    from motrixsim import msd as _msd

    _orig_from_file = _msd.from_file

    def _from_file_headless(*fa, **fkw):
        w = _orig_from_file(*fa, **fkw)
        if args.render and not args.render_window and hasattr(w, "system_camera") and hasattr(_msd, "RenderTarget"):
            scam = w.system_camera
            scam.render_target = _msd.RenderTarget.Image
            scam.resolution = [int(cam_render_w), int(cam_render_h)]
            w.system_camera = scam
        return w

    if args.render and not args.render_window:
        _msd.from_file = _from_file_headless
    try:
        if sc_def["kind"] == "real_map":
            from sim_lab.real_map_scene import build_real_map_r1pro_scene

            scene = build_real_map_r1pro_scene(
                sc_def["arg"], lidar_pattern=args.lidar_pattern, out_xml_path=out_dir / "scene.xml"
            )
        elif sc_def["kind"] == "factory":
            from sim_lab.nvidia_factory_scene import build_nvidia_factory_scene

            scene = build_nvidia_factory_scene(
                enable_rgbd_depth=False,
                enable_dynamic_obs=False,
                headless_render=bool(args.render and not args.render_window),
                system_cam_res=(int(cam_render_w), int(cam_render_h)),
                xml_name=f"scene_web_slam_factory_{os.getpid()}.xml",
            )
        else:
            from sim_lab.parking_garage_scene import build_parking_garage_scene

            scene = build_parking_garage_scene(sc_def["arg"])
    except Exception as exc:
        status.update(state="error", error=f"构建 MotrixSim 场景失败: {exc}")
        _atomic_json(status_path, status)
        log(status["error"])
        stream.end()
        return 4
    finally:
        _msd.from_file = _orig_from_file

    model = scene.model
    data = mx.SceneData(model)
    dt = 0.005
    try:
        dt = float(model.options.timestep)
    except Exception:
        pass
    sx, sy, syaw = scene.spawn_xy_yaw
    log(f"scene {args.scene} built in {time.time() - t_build:.1f}s, spawn=({sx:.2f},{sy:.2f},{syaw:.2f}), dt={dt}")

    base_body = model.get_body("base_link")
    imu_site = model.get_site("mid360_body_site")

    # ---- Scene geofence: keep the autonomous explorer inside the scene footprint ----
    # (The physics floor plane extends far beyond buildings; outside there is only flat ground,
    #  which is LiDAR-degenerate and not part of the mapping task.)
    fence = {"kind": "none"}
    try:
        if sc_def["kind"] == "real_map" and getattr(scene, "map_img_path", None):
            import yaml as _yaml
            from PIL import Image as _Image

            img = np.asarray(_Image.open(scene.map_img_path).convert("L"))[::-1, :]
            meta = _yaml.safe_load(open(scene.map_yaml_path))
            fres = float(meta["resolution"])
            walls_mask = ndimage.binary_dilation(img < 100, iterations=max(1, int(round(0.18 / fres))))
            known = (img < 100) | (img > 220)
            known = ndimage.binary_dilation(known, iterations=max(1, int(round(0.8 / fres))))
            known = ndimage.binary_fill_holes(known)
            fence = {"kind": "mask", "mask": known, "walls": walls_mask, "res": fres, "ox": float(meta["origin"][0]), "oy": float(meta["origin"][1])}
        elif sc_def["kind"] == "parking" and getattr(scene, "active_bbox", None):
            fence = {"kind": "bbox", "bbox": tuple(float(v) for v in scene.active_bbox)}
        elif sc_def["kind"] == "factory" and getattr(scene, "bounds_xy", None):
            fence = {"kind": "bbox", "bbox": tuple(float(v) for v in scene.bounds_xy)}
    except Exception as exc:
        log(f"geofence unavailable: {exc}")
        fence = {"kind": "none"}
    log(f"geofence: {fence['kind']}" + (f" bbox={fence['bbox']}" if fence["kind"] == "bbox" else ""))

    def inside_fence(wx, wy):
        """Vectorized: boolean array (same shape as wx) for world points inside the scene footprint."""
        if fence["kind"] == "bbox":
            x0, x1, y0, y1 = fence["bbox"]
            m = 0.4
            return (wx >= x0 + m) & (wx <= x1 - m) & (wy >= y0 + m) & (wy <= y1 - m)
        if fence["kind"] == "mask":
            mk = fence["mask"]
            ci = np.floor((wy - fence["oy"]) / fence["res"]).astype(np.int64)
            cj = np.floor((wx - fence["ox"]) / fence["res"]).astype(np.int64)
            ok = (ci >= 0) & (ci < mk.shape[0]) & (cj >= 0) & (cj < mk.shape[1])
            out = np.zeros(np.shape(wx), dtype=bool)
            out[ok] = mk[ci[ok], cj[ok]]
            return out
        return np.ones(np.shape(wx), dtype=bool)

    # ---- Contact accounting (robot collision geoms vs. environment) ----
    gnames = list(model.geom_names)
    robot_kw = ("link", "collision", "wheel", "gripper", "torso", "arm", "base", "head", "camera", "lidar", "imu", "d405", "finger", "hand", "steer", "chassis", "leg")
    floor_kw = ("floor", "ground", "plane", "slab")
    robot_col = [i for i, n in enumerate(gnames) if "collision" in n and "wheel" not in n]
    env_geoms = {
        i for i, n in enumerate(gnames)
        if n and not any(k in n.lower() for k in robot_kw) and not any(k in n.lower() for k in floor_kw)
    }

    # ---- Whole-body controller (base velocity tracking, arms tucked) ----
    wbc = R1ProWBC(model)
    left_q = np.array([0.22, 0.06, 0.0, -1.28, 0.0, 0.15, 0.0])
    right_q = np.array([0.22, -0.06, 0.0, -1.28, 0.0, 0.15, 0.0])
    act_override: list[tuple[object, float]] = []
    for act in model.actuators:
        n = act.name
        try:
            if "left_arm" in n:
                j = int(n.split("left_arm_joint")[1].split("_")[0]) - 1
                if j < 7:
                    act_override.append((act, float(left_q[j])))
            elif "right_arm" in n:
                j = int(n.split("right_arm_joint")[1].split("_")[0]) - 1
                if j < 7:
                    act_override.append((act, float(right_q[j])))
            elif "torso" in n:
                act_override.append((act, 0.0))
            elif "gripper" in n:
                act_override.append((act, 0.0))
        except (IndexError, ValueError):
            continue
    actuators = list(model.actuators)

    def apply_ctrl(ctrl_arr) -> None:
        for i, act in enumerate(actuators):
            act.set_ctrl(data, float(ctrl_arr[i]))
        for act, q in act_override:
            act.set_ctrl(data, q)

    zero_ctrl = np.zeros(len(actuators), dtype=np.float64)
    for _ in range(120):
        apply_ctrl(zero_ctrl)
        mx.step(model, data)

    # ---- Optional live MotrixSim 1.0 Vulkan PBR render (one persistent headless RenderApp) ----
    from contextlib import ExitStack
    import gc as _gc

    render_stack = ExitStack()
    rapp = None
    slam_widget = None
    compositor = None
    scene_short_titles = {
        "office_0914": "Office Digital Twin",
        "nvidia_factory": "Industrial Factory",
        "parking_2f": "Underground Garage 2F",
        "parking_1f": "Underground Garage 1F",
    }
    render_info: dict = {"requested": bool(args.render), "ok": False, "enabled": bool(args.render), "frames": 0, "fps": 0.0,
                         "camera": args.render_camera, "size": [out_video_w, out_video_h], "error": ""}
    render_path = out_dir / "render.jpg"
    if args.render:
        try:
            from motrixsim.render import Color as _MxColor, Layout as _MxLayout, RenderApp, RenderSettings

            if not args.render_window and hasattr(model.cameras, "set_system_render_target"):
                model.cameras.set_system_render_target("image", cam_render_w, cam_render_h)
            rapp = render_stack.enter_context(RenderApp(headless=not args.render_window, log_level="WARN"))

            q_choice = args.render_quality
            if q_choice == "auto":
                if det_record:
                    q_choice = "quality"
                elif args.render_window or float(args.render_fps) >= 50:
                    q_choice = "balanced"
                else:
                    q_choice = "quality"
            try:
                if q_choice == "quality":
                    rsettings = RenderSettings.quality()
                elif q_choice == "balanced":
                    rsettings = RenderSettings.performance()
                    rsettings.enable_shadow = True
                    rsettings.simplify_render_mesh = False
                else:
                    rsettings = RenderSettings.performance()
            except Exception:
                rsettings = RenderSettings()

            rapp.launch(model, render_settings=rsettings)
            rapp.opt.set_group_vis(3, False)  # hide collision shells
            try:
                rapp.opt.set_lidar_point_vis(True)  # show the simulated Mid-360 returns in the PBR view
            except Exception:
                pass
            render_info["ok"] = True
            render_info["quality"] = q_choice
            mode_tag = "native Vulkan window" if args.render_window else ("deterministic 60Hz" if det_record else "headless Vulkan PBR")
            log(f"RenderApp ready ({cam_render_w}x{cam_render_h} -> {out_video_w}x{out_video_h} @ {args.render_fps:g} fps, {q_choice}, {mode_tag})")

            # Load broadcast SLAM compositor (used for MP4 recording and native window SLAM widget)
            if args.record_mp4 or args.render_window:
                sys.path.insert(0, str(Path(__file__).resolve().parent))
                from video_compositor import SlamOverlayRenderer

                compositor = SlamOverlayRenderer(
                    out_dir=out_dir,
                    out_width=out_video_w,
                    out_height=out_video_h,
                    layout=args.record_layout if args.record_mp4 else "pip",
                    scene_title=scene_short_titles.get(args.scene, args.scene),
                    split_sim_width=split_sim_w,
                )
                if args.render_window and hasattr(rapp, "widgets") and hasattr(rapp.widgets, "create_image_widget"):
                    try:
                        init_card = compositor.render_slam_card(480, 360, force=True)
                        mx_img = rapp.create_image(init_card, is_srgb=True, keep_in_cpu=False)
                        slam_widget = rapp.widgets.create_image_widget(
                            mx_img,
                            layout=_MxLayout(right=24, top=24, width=480, height=360),
                        )
                    except Exception as w_exc:
                        log(f"native SLAM overlay widget skipped: {w_exc}")
                        slam_widget = None
        except Exception as exc:
            render_info.update(ok=False, error=f"RenderApp 启动失败: {exc}")
            log(render_info["error"])
            rapp = None
            _MxColor = None
    else:
        _MxColor = None
    render_last_wall = 0.0
    render_fps_ema = 0.0
    gt_world_traj: list[tuple[float, float]] = []
    render_info["target_fps"] = float(args.render_fps)

    # ---- Off-loop encoder: blocking lossless queue for deterministic MP4, latest-frame-wins for live JPEG ----
    import queue as _queue
    import threading as _threading

    enc_q: "_queue.Queue" = _queue.Queue(maxsize=8 if det_record else 1)
    enc_stop = _threading.Event()
    enc_times: list[float] = []
    ff_nv = None
    if args.record_mp4 and rapp is not None and not args.render_window:
        sys.path.insert(0, str(Path(__file__).resolve().parent))
        from video_compositor import open_broadcast_ffmpeg

        out_mp4 = Path(args.record_mp4)
        ff_nv, enc_desc = open_broadcast_ffmpeg(
            out_mp4=out_mp4,
            width=out_video_w,
            height=out_video_h,
            fps=float(args.render_fps),
            encoder=args.render_encoder,
            qp=int(args.video_qp),
            pix_fmt_in="rgba",
        )
        log(f"Broadcast recording ({enc_desc}, layout={args.record_layout}, mode={args.record_mode}, speed={args.video_speed:g}x) -> {out_mp4}")

    def _note_encoded() -> None:
        now_e = time.monotonic()
        enc_times.append(now_e)
        while enc_times and now_e - enc_times[0] > 2.0:
            enc_times.pop(0)
        render_info["frames"] += 1
        if len(enc_times) >= 2:
            render_info["fps"] = round((len(enc_times) - 1) / max(1e-3, enc_times[-1] - enc_times[0]), 1)

    fps_badge = f"{out_video_h}p {int(round(args.render_fps))}Hz" + (f" ({args.video_speed:g}x)" if abs(args.video_speed - 1.0) > 1e-3 else "")

    def _encoder_loop() -> None:
        from PIL import Image as _Img, ImageDraw as _Draw
        import io as _io

        while True:
            try:
                item = enc_q.get(timeout=0.25)
            except _queue.Empty:
                if enc_stop.is_set():
                    break
                continue
            if item is None:
                break
            frame_arr, sim_t_i, phase_i, hud = item
            try:
                if ff_nv is not None:
                    if compositor is not None:
                        out_rgba = compositor.composite(frame_arr, sim_t_i, phase_i, fps_badge)
                    else:
                        out_rgba = frame_arr
                    ff_nv.stdin.write(memoryview(out_rgba))
                    _note_encoded()
                    continue
                rgb = frame_arr[..., :3]
                im = _Img.fromarray(rgb, mode="RGB")
                dr = _Draw.Draw(im)
                # Bottom HUD strip so Web UI's top badges & camera switcher never overlap
                dr.rectangle([0, im.height - 22, im.width, im.height], fill=(8, 13, 26))
                dr.text((8, im.height - 17), hud, fill=(167, 243, 208))
                buf = _io.BytesIO()
                im.save(buf, format="JPEG", quality=80)
                tmp = render_path.with_suffix(".jpg.tmp")
                tmp.write_bytes(buf.getvalue())
                tmp.replace(render_path)
                _note_encoded()
            except Exception as exc:  # pragma: no cover - defensive
                render_info["error"] = f"编码异常: {exc}"
        if ff_nv is not None and ff_nv.stdin is not None:
            try:
                ff_nv.stdin.flush()
                ff_nv.stdin.close()
            except Exception:
                pass

    enc_thread = _threading.Thread(target=_encoder_loop, name="render-encoder", daemon=True)
    if rapp is not None and not args.render_window:
        enc_thread.start()

    # In-flight captures: (task, sim_t, phase_lbl, hud, t_req)
    render_pending: list[tuple[object, float, str, str, float]] = []
    render_req_wall = [0.0]
    cam_smooth: dict[str, float | bool] = {
        "init": False, "x": 0.0, "y": 0.0, "yaw": 0.0,
        "az": 0.0, "elev": -21.0, "dist_h": 3.0, "dist": 3.2,
    }
    last_widget_update = [0.0]

    def _ray_free_dist(cx: float, cy: float, az_rad: float, max_r: float = 3.8) -> float:
        """Capsule ray-cast along camera sightline (-cos(az), -sin(az)); returns exact wall-free horizontal distance."""
        wm = fence.get("walls")
        if wm is None:
            return max_r
        fres = float(fence["res"])
        fox = float(fence["ox"])
        foy = float(fence["oy"])
        h_wm, w_wm = wm.shape
        dx = -math.cos(az_rad)
        dy = -math.sin(az_rad)
        px = -dy
        py = dx
        step_r = 0.07
        n_steps = int(math.ceil((max_r - 0.30) / step_r))
        for si in range(n_steps + 1):
            r = 0.30 + si * step_r
            bx = cx + dx * r
            by = cy + dy * r
            # 3-point lateral capsule probe (+/- 0.24 m) prevents wall corners poking into wide-angle frame edges
            for lat in (-0.24, 0.0, 0.24):
                wx = bx + px * lat
                wy = by + py * lat
                ci = int(math.floor((wy - foy) / fres))
                cj = int(math.floor((wx - fox) / fres))
                if 0 <= ci < h_wm and 0 <= cj < w_wm and wm[ci, cj]:
                    return max(1.15, r - 0.24)
        return max_r

    def _select_hero_azimuth(cx: float, cy: float, ryaw: float, cur_az: float, mode: str = "hero") -> float:
        """Pick an unobstructed front/side 3/4 camera azimuth around the robot with smooth temporal continuity."""
        best_az = cur_az
        best_score = -1e9
        for k in range(36):
            off = -math.pi + k * (2.0 * math.pi / 36.0)
            cand = math.atan2(math.sin(ryaw + off), math.cos(ryaw + off))
            d_free = _ray_free_dist(cx, cy, cand, max_r=3.8)
            # Dominant clearance score: strongly require >= 2.5 m so the full robot (head to wheels) fits cleanly
            s_clear = min(d_free, 3.4) / 3.4
            if d_free < 2.55:
                s_clear -= 3.2 * (2.55 - d_free)
            if d_free < 2.05:
                s_clear -= 5.0 * (2.05 - d_free)

            # Viewing angle preference: rel=pi is straight front, rel=0 is straight back
            rel = abs(off)
            if mode == "front":
                s_angle = 0.65 * math.exp(-((rel - math.radians(162.0)) / math.radians(42.0)) ** 2)
            elif mode == "side":
                s_angle = 0.65 * math.exp(-((rel - math.radians(110.0)) / math.radians(38.0)) ** 2)
            else:
                # Balanced front-3/4 & side-3/4 hero view (shows face, dual arms, torso, chassis clearly)
                s_angle = 0.60 * math.exp(-((rel - math.radians(138.0)) / math.radians(56.0)) ** 2)

            # Temporal continuity: strong when current view has ample room, relaxed when escaping a tight wall
            d_cur = abs(math.atan2(math.sin(cand - cur_az), math.cos(cand - cur_az)))
            cur_room = _ray_free_dist(cx, cy, cur_az, max_r=3.6)
            cont_w = 0.36 if cur_room >= 2.45 else 0.14
            s_cont = cont_w * math.cos(d_cur)

            score = 1.90 * s_clear + s_angle + s_cont
            if score > best_score:
                best_score = score
                best_az = cand
        return best_az

    def _wall_clearance_elev(cx: float, cy: float, az_rad: float, base_elev: float, base_dist: float) -> tuple[float, float]:
        """Compute crane elevation & distance for explicit overhead crane mode."""
        d_free = _ray_free_dist(cx, cy, az_rad, max_r=base_dist * math.cos(math.radians(-base_elev)) + 0.6)
        if d_free >= base_dist * math.cos(math.radians(-base_elev)):
            return base_elev, base_dist
        req_elev = max(-76.0, min(base_elev, -math.degrees(math.atan2(2.35, max(0.35, d_free))) - 7.0))
        lift = max(0.0, (base_elev - req_elev) / 36.0)
        return req_elev, base_dist + 1.3 * min(1.0, lift)

    def _submit_frame(img_obj, sim_t_i: float, phase_i: str, hud: str, blocking: bool = False) -> None:
        rgba = np.array(np.asarray(img_obj.pixels), dtype=np.uint8, copy=True, order="C")
        if blocking:
            enc_q.put((rgba, sim_t_i, phase_i, hud))
            return
        try:
            enc_q.put_nowait((rgba, sim_t_i, phase_i, hud))
        except _queue.Full:
            try:
                enc_q.get_nowait()  # drop the stale frame, keep the newest
            except _queue.Empty:
                pass
            try:
                enc_q.put_nowait((rgba, sim_t_i, phase_i, hud))
            except _queue.Full:
                pass

    def _update_camera_and_gizmos(rx: float, ry: float, ryaw: float, dt_cam: float, sim_t_i: float, cur_path=None, cur_goal=None) -> None:
        cam = render_info.get("camera", "hero")
        if not cam_smooth["init"]:
            cam_smooth["init"] = True
            cam_smooth["x"] = rx
            cam_smooth["y"] = ry
            cam_smooth["yaw"] = ryaw
            init_mode = cam if cam in ("front", "side") else "hero"
            az0 = _select_hero_azimuth(rx, ry, ryaw, ryaw + math.radians(138.0), mode=init_mode)
            cam_smooth["az"] = az0
            d0 = min(3.15, max(1.55, _ray_free_dist(rx, ry, az0, max_r=3.6)))
            cam_smooth["dist_h"] = d0
            cam_smooth["elev"] = -21.0
            e_c, d_c = _wall_clearance_elev(rx, ry, ryaw, -42.0, 4.5)
            cam_smooth["dist"] = d_c
        else:
            a_pos = 1.0 - math.exp(-max(1e-3, dt_cam) / 0.14)
            a_yaw = 1.0 - math.exp(-max(1e-3, dt_cam) / 0.45)
            cam_smooth["x"] = float(cam_smooth["x"]) + a_pos * (rx - float(cam_smooth["x"]))
            cam_smooth["y"] = float(cam_smooth["y"]) + a_pos * (ry - float(cam_smooth["y"]))
            dyaw = math.atan2(math.sin(ryaw - float(cam_smooth["yaw"])), math.cos(ryaw - float(cam_smooth["yaw"])))
            cam_smooth["yaw"] = float(cam_smooth["yaw"]) + a_yaw * dyaw

        cx = float(cam_smooth["x"])
        cy = float(cam_smooth["y"])
        cyaw = float(cam_smooth["yaw"])
        if cam == "top":
            rapp.system_camera.set_view(lookat=[cx, cy, 0.0], distance=20.0, elevation=-86.0, azimuth=math.degrees(cyaw))
        elif cam == "follow_low":
            rapp.system_camera.set_view(lookat=[cx, cy, 0.90], distance=5.0, elevation=-28.0, azimuth=math.degrees(cyaw))
        elif cam == "crane":
            t_elev, t_dist = _wall_clearance_elev(cx, cy, cyaw, -42.0, 4.5)
            tau_e = 0.14 if t_elev < float(cam_smooth["elev"]) else 0.85
            a_e = 1.0 - math.exp(-max(1e-3, dt_cam) / tau_e)
            cam_smooth["elev"] = float(cam_smooth["elev"]) + a_e * (t_elev - float(cam_smooth["elev"]))
            cam_smooth["dist"] = float(cam_smooth["dist"]) + a_e * (t_dist - float(cam_smooth["dist"]))
            rapp.system_camera.set_view(
                lookat=[cx, cy, 0.80],
                distance=float(cam_smooth["dist"]),
                elevation=float(cam_smooth["elev"]),
                azimuth=math.degrees(cyaw),
            )
        else:
            # 360-deg Sphere-Cast Spring-Arm Front/Side 3/4 Hero Follow Camera:
            # Stays strictly inside rooms/corridors at low cinematic angle (-19..-26 deg),
            # showing robot face, arms, torso & chassis with ZERO wall occlusion and NO overhead top-down jumps.
            hero_mode = cam if cam in ("front", "side") else "hero"
            cur_az = float(cam_smooth["az"])
            tgt_az = _select_hero_azimuth(cx, cy, ryaw, cur_az, mode=hero_mode)
            if cam == "showcase":
                tgt_az = math.atan2(
                    math.sin(tgt_az + math.radians(10.0 * math.sin(sim_t_i * 0.18))),
                    math.cos(tgt_az + math.radians(10.0 * math.sin(sim_t_i * 0.18))),
                )
            d_az = math.atan2(math.sin(tgt_az - cur_az), math.cos(tgt_az - cur_az))
            # Smooth gimbal orbit: faster escape if current sightline is getting tight, silky otherwise
            cur_clear = _ray_free_dist(cx, cy, cur_az, max_r=3.8)
            max_rate = math.radians(115.0 if cur_clear < 2.4 else 48.0) * max(1e-3, dt_cam)
            tau_az = 0.22 if cur_clear < 2.4 else 0.72
            step_az = (1.0 - math.exp(-max(1e-3, dt_cam) / tau_az)) * d_az
            step_az = max(-max_rate, min(max_rate, step_az))
            new_az = math.atan2(math.sin(cur_az + step_az), math.cos(cur_az + step_az))
            cam_smooth["az"] = new_az

            # Hard spring-arm collision clamp along ACTUAL smoothed azimuth (fast pull-in, gentle pull-out)
            d_actual = _ray_free_dist(cx, cy, new_az, max_r=3.8)
            tgt_dh = min(3.35, max(2.15, d_actual))
            if d_actual < 2.15:
                # Never clip behind a wall, but only pull closer than 2.15 if wall is genuinely right there
                tgt_dh = max(1.85, d_actual)
            cur_dh = float(cam_smooth["dist_h"])
            if tgt_dh < cur_dh:
                a_d = 1.0 - math.exp(-max(1e-3, dt_cam) / 0.08)
                new_dh = min(max(1.85, d_actual), cur_dh + a_d * (tgt_dh - cur_dh))
            else:
                a_d = 1.0 - math.exp(-max(1e-3, dt_cam) / 0.55)
                new_dh = cur_dh + a_d * (tgt_dh - cur_dh)
            new_dh = max(1.85, min(3.40, new_dh))
            cam_smooth["dist_h"] = new_dh

            # Stay in low cinematic hero elevation (-19 deg open, -26 deg close-up) with head-safe lookat height
            closeness = max(0.0, min(1.0, (2.75 - new_dh) / 0.90))
            tgt_elev = -19.5 - 7.5 * closeness
            a_el = 1.0 - math.exp(-max(1e-3, dt_cam) / 0.30)
            new_elev = float(cam_smooth["elev"]) + a_el * (tgt_elev - float(cam_smooth["elev"]))
            cam_smooth["elev"] = max(-29.0, min(-18.0, new_elev))

            dist_3d = new_dh / max(0.5, math.cos(math.radians(-float(cam_smooth["elev"]))))
            rapp.system_camera.set_view(
                lookat=[cx, cy, 0.96],
                distance=dist_3d,
                elevation=float(cam_smooth["elev"]),
                azimuth=math.degrees(new_az),
            )

        # Immediate-mode gizmos are re-submitted every render tick so they appear in captured frames
        if _MxColor is not None and hasattr(rapp, "gizmos"):
            try:
                g = rapp.gizmos
                if hasattr(g, "line_width"):
                    g.line_width = 3.0
                if cur_path is not None and len(cur_path) >= 2:
                    c_plan = _MxColor.rgb(0.15, 0.92, 0.42)
                    step_p = max(1, len(cur_path) // 40)
                    for pi in range(0, len(cur_path) - step_p, step_p):
                        g.draw_line([float(cur_path[pi][0]), float(cur_path[pi][1]), 0.08],
                                    [float(cur_path[pi + step_p][0]), float(cur_path[pi + step_p][1]), 0.08], c_plan)
                if len(gt_world_traj) >= 2:
                    c_gt = _MxColor.rgb(0.05, 0.82, 1.0)
                    step_g = max(1, len(gt_world_traj) // 120)
                    for gi in range(0, len(gt_world_traj) - step_g, step_g):
                        g.draw_line([gt_world_traj[gi][0], gt_world_traj[gi][1], 0.12],
                                    [gt_world_traj[gi + step_g][0], gt_world_traj[gi + step_g][1], 0.12], c_gt)
                if cur_goal is not None:
                    g.draw_sphere(0.18, [float(cur_goal[0]), float(cur_goal[1]), 0.22], _MxColor.rgb(0.20, 1.0, 0.45))
            except Exception:
                pass

    def render_frame(
        rx: float,
        ry: float,
        ryaw: float,
        hud: str,
        cur_path=None,
        cur_goal=None,
        force: bool = False,
        sim_t_i: float = 0.0,
        phase_i: str = "RUNNING",
        det_dt: float = 0.0,
    ) -> None:
        """Render one frame: deterministic 1:1 FIFO capture, native GPU window sync, or pipelined live capture."""
        nonlocal render_last_wall
        if rapp is None or (not force and not render_info["enabled"]):
            return
        now = time.monotonic()

        # ---- Branch 1: Deterministic simulation-clock-locked 60 Hz MP4 recording (0 drops, 0 duplicates) ----
        if det_record and not force:
            t0 = now
            try:
                _update_camera_and_gizmos(rx, ry, ryaw, det_dt if det_dt > 0 else 1.0 / max(1.0, float(args.render_fps)), sim_t_i, cur_path, cur_goal)
                rapp.sync(data, wait=True)
                render_pending.append((rapp.system_camera.capture(), sim_t_i, phase_i, hud, now))
                # Strictly drain in FIFO order so every frame maps 1:1 to exact sim timestamps
                while render_pending and render_pending[0][0].state != "pending":
                    task_0, st_0, ph_0, hud_0, _ = render_pending.pop(0)
                    if task_0.state == "done":
                        img_obj = task_0.take_image()
                        if img_obj is not None:
                            _submit_frame(img_obj, st_0, ph_0, hud_0, blocking=True)
                render_info["frame_ms"] = round((time.monotonic() - t0) * 1000.0, 1)
                render_last_wall = now
            except Exception as exc:
                render_info.update(ok=False, error=f"渲染异常: {exc}")
                log(render_info["error"])
            return

        tgt = max(2.0, min(120.0, float(render_info.get("target_fps", args.render_fps))))

        # ---- Branch 2: Native Vulkan GPU window (60+ Hz swapchain, zero GPU->CPU readback) ----
        if args.render_window:
            period = 1.0 / tgt
            if not force and now - render_last_wall < period:
                return
            t0 = now
            try:
                dt_cam = (now - render_last_wall) if render_last_wall > 0 else period
                _update_camera_and_gizmos(rx, ry, ryaw, min(0.2, dt_cam), sim_t_i, cur_path, cur_goal)
                if slam_widget is not None and compositor is not None and now - last_widget_update[0] >= 0.25:
                    prev_mtime = compositor._last_cloud_mtime
                    card = compositor.render_slam_card(480, 360)
                    if compositor._last_cloud_mtime != prev_mtime:
                        slam_widget.update(image=rapp.create_image(card, is_srgb=True, keep_in_cpu=False))
                    last_widget_update[0] = now
                rapp.sync(data, wait=False)
                _note_encoded()
                render_info["frame_ms"] = round((time.monotonic() - t0) * 1000.0, 1)
                render_last_wall = now
            except Exception as exc:
                render_info.update(ok=False, error=f"渲染异常: {exc}")
                log(render_info["error"])
            return

        # ---- Branch 3: Live headless pipelined capture (Web UI / realtime fallback) ----
        period = (1.0 if tgt >= 50.0 else 0.5) / tgt
        if not force and now - render_last_wall < period:
            return
        t0 = now
        try:
            dt_cam = (now - render_last_wall) if render_last_wall > 0 else period
            _update_camera_and_gizmos(rx, ry, ryaw, min(0.2, dt_cam), sim_t_i, cur_path, cur_goal)
            if force:
                rapp.sync(data, wait=True)
                task = rapp.system_camera.capture()
                guard = 0
                while task.state == "pending" and guard < 30:
                    rapp.sync(data, wait=True)
                    guard += 1
                if task.state != "pending":
                    img_obj = task.take_image()
                    if img_obj is not None:
                        _submit_frame(img_obj, sim_t_i, phase_i, hud, blocking=False)
            else:
                rapp.sync(data, wait=False)
                newest = None
                keep: list[tuple[object, float, str, str, float]] = []
                for task_i, st_i, ph_i, hud_i, treq_i in render_pending:
                    st = task_i.state
                    if st == "done":
                        img_obj = task_i.take_image()
                        if img_obj is not None:
                            newest = (img_obj, st_i, ph_i, hud_i)
                    elif st == "pending" and now - treq_i < 1.0:
                        keep.append((task_i, st_i, ph_i, hud_i, treq_i))
                render_pending[:] = keep
                if newest is not None:
                    _submit_frame(newest[0], newest[1], newest[2], newest[3], blocking=False)
                cap_period = (1.0 if tgt >= 50.0 else 0.92) / tgt
                if len(render_pending) < 3 and now - render_req_wall[0] >= cap_period:
                    render_pending.append((rapp.system_camera.capture(), sim_t_i, phase_i, hud, now))
                    render_req_wall[0] = now
            render_info["frame_ms"] = round((time.monotonic() - t0) * 1000.0, 1)
            render_last_wall = now
        except Exception as exc:  # keep mapping alive even if rendering fails
            render_info.update(ok=False, error=f"渲染异常: {exc}")
            log(render_info["error"])

    def base_pose():
        bp = base_body.get_pose(data)
        q = bp[3:7]
        yaw = math.atan2(2.0 * (q[3] * q[2] + q[0] * q[1]), 1.0 - 2.0 * (q[1] * q[1] + q[2] * q[2]))
        return float(bp[0]), float(bp[1]), float(bp[2]), yaw, q

    bx0, by0, bz0, byaw0, _ = base_pose()
    c0, s0 = math.cos(byaw0), math.sin(byaw0)

    def to_rel(x: float, y: float) -> tuple[float, float]:
        dx, dy = x - bx0, y - by0
        return c0 * dx + s0 * dy, -s0 * dx + c0 * dy

    # ---- Mode B: ROS 2 .db3 recorder ----
    rec = None
    rec_path = ""
    if args.record_db3:
        try:
            rec_path = str(Path(args.record_db3).resolve())
            rec = Ros2Db3Writer(rec_path)
            rec.add_topic("/sim/lidar_points", "sensor_msgs/msg/PointCloud2")
            rec.add_topic("/sim/imu", "sensor_msgs/msg/Imu")
            rec.add_topic("/sim/wheel_odom", "nav_msgs/msg/Odometry")
            rec.add_topic("/sim/ground_truth", "nav_msgs/msg/Odometry")
            log(f"recording ROS 2 bag -> {rec_path}")
        except Exception as exc:
            log(f"db3 recorder disabled: {exc}")
            rec = None

    # ---- Frontier-exploration occupancy grid (nav free-space out to 12 m; mapping coverage out to EXPLORE_RANGE) ----
    RES = 0.10
    NAV_FREE_RANGE = 12.0
    EXPLORE_RANGE = max(2.0, min(12.0, float(args.explore_range)))
    HALF = 90.0
    N = int(2 * HALF / RES)
    gox, goy = bx0 - HALF, by0 - HALF
    logodds = np.zeros((N, N), dtype=np.float32)
    hits = np.zeros((N, N), dtype=np.uint8)  # static scene: cells hit >= 2x stay occupied (no grazing-ray erosion)
    mapped = np.zeros((N, N), dtype=bool)  # close-range high-density mapping coverage (<= EXPLORE_RANGE)
    known_min = [N, N]
    known_max = [0, 0]

    def w2g(xy):
        return np.floor((xy[:, 0] - gox) / RES).astype(np.int32), np.floor((xy[:, 1] - goy) / RES).astype(np.int32)

    def integrate_scan(sensor_xyz, pts_w, floor_z: float, robot_xy) -> None:
        rel_z = pts_w[:, 2] - floor_z
        keep = rel_z < 2.05
        p = pts_w[keep]
        rz = rel_z[keep]
        if len(p) == 0:
            return
        d = p[:, :2] - sensor_xyz[None, :2]
        r = np.hypot(d[:, 0], d[:, 1])
        ok = (r > 0.3) & (r < 18.0)
        p, rz, d, r = p[ok], rz[ok], d[ok], r[ok]
        if len(p) == 0:
            return
        # Free-space rays (subsampled): nav free-space up to NAV_FREE_RANGE, mapping coverage up to EXPLORE_RANGE
        sel = np.arange(len(p))
        if len(sel) > 1100:
            sel = np.random.default_rng(len(p)).choice(len(p), 1100, replace=False)
        rr = r[sel]
        uu = d[sel] / rr[:, None]
        steps = np.arange(0.0, float(min(rr.max(), NAV_FREE_RANGE + 0.1)), RES * 0.9, dtype=np.float32)
        tt = steps[None, :]
        mask_nav = tt < np.minimum(rr[:, None] - 0.25, NAV_FREE_RANGE)
        fx = sensor_xyz[0] + uu[:, 0:1] * tt
        fy = sensor_xyz[1] + uu[:, 1:2] * tt
        gi = np.floor((fx[mask_nav] - gox) / RES).astype(np.int32)
        gj = np.floor((fy[mask_nav] - goy) / RES).astype(np.int32)
        inb = (gi >= 0) & (gi < N) & (gj >= 0) & (gj < N)
        if inb.any():
            flat = np.unique(gi[inb].astype(np.int64) * N + gj[inb])
            logodds.ravel()[flat] -= 0.40
        mask_map = mask_nav & (tt < EXPLORE_RANGE)
        if mask_map.any():
            mi = np.floor((fx[mask_map] - gox) / RES).astype(np.int32)
            mj = np.floor((fy[mask_map] - goy) / RES).astype(np.int32)
            inbm = (mi >= 0) & (mi < N) & (mj >= 0) & (mj < N)
            if inbm.any():
                mapped.ravel()[mi[inbm].astype(np.int64) * N + mj[inbm]] = True
        # Obstacle hits in robot clearance band
        ob = (rz > 0.14) & (rz < 1.9)
        if ob.any():
            oi, oj = w2g(p[ob])
            inb2 = (oi >= 0) & (oi < N) & (oj >= 0) & (oj < N)
            if inb2.any():
                flat2 = np.unique(oi[inb2].astype(np.int64) * N + oj[inb2])
                logodds.ravel()[flat2] += 1.10
                hv = hits.ravel()
                hv[flat2] = np.minimum(hv[flat2].astype(np.int32) + 1, 250).astype(np.uint8)
        # Robot footprint is free & mapped by definition (the LiDAR cannot see under itself)
        ri = int((robot_xy[0] - gox) / RES)
        rj = int((robot_xy[1] - goy) / RES)
        rad = 8
        i0, i1 = max(0, ri - rad), min(N, ri + rad + 1)
        j0, j1 = max(0, rj - rad), min(N, rj + rad + 1)
        ii, jj = np.mgrid[i0:i1, j0:j1]
        foot = (ii - ri) ** 2 + (jj - rj) ** 2 <= rad * rad
        sub = logodds[i0:i1, j0:j1]
        sub[foot] = np.minimum(sub[foot], -1.0)
        mapped[i0:i1, j0:j1][foot] = True
        np.clip(logodds, -3.0, 4.0, out=logodds)
        allg = np.concatenate([gi[inb], [ri]]) if inb.any() else np.array([ri])
        allh = np.concatenate([gj[inb], [rj]]) if inb.any() else np.array([rj])
        known_min[0] = min(known_min[0], int(allg.min()))
        known_min[1] = min(known_min[1], int(allh.min()))
        known_max[0] = max(known_max[0], int(allg.max()))
        known_max[1] = max(known_max[1], int(allh.max()))

    planner = {
        "dist": None,  # 0.1 m clearance field over crop
        "gx": None,
        "gy": None,
        "crop": (0, 0),
        "path": None,  # (K,2) world xy
        "goal": None,
        "frontiers": 0,
        "explored_m2": 0.0,
        "blacklist": [],
    }
    PR = 2  # planning cells = 2 x 0.1 m = 0.2 m
    R_SAFE = 0.45  # R1 Pro half-width 0.34 m + margin; lets the explorer pass 0.9 m office doors
    if args.planner == "robust_nav":
        R_SAFE = 0.48  # keep office doorways connected in explorer graph; nav_safe_goal + robust_nav enforce 0.55 m safety

    def clearance_at(x: float, y: float):
        dist = planner["dist"]
        if dist is None:
            return 9.0, 0.0, 0.0
        ci, cj = planner["crop"]
        i = int((x - gox) / RES) - ci
        j = int((y - goy) / RES) - cj
        if i < 0 or j < 0 or i >= dist.shape[0] or j >= dist.shape[1]:
            return 9.0, 0.0, 0.0
        gx = float(planner["gx"][i, j])
        gy = float(planner["gy"][i, j])
        nrm = math.hypot(gx, gy)
        if nrm > 1e-6:
            gx, gy = gx / nrm, gy / nrm
        return float(dist[i, j]), gx, gy

    def refresh_field():
        """Recompute the 0.1 m clearance field over the known crop. Returns (occ, free, i0, j0)."""
        pad = 12
        i0 = max(0, known_min[0] - pad)
        j0 = max(0, known_min[1] - pad)
        i1 = min(N, known_max[0] + pad)
        j1 = min(N, known_max[1] + pad)
        i0 -= (i0 % PR)
        j0 -= (j0 % PR)
        i1 = i0 + ((i1 - i0) // PR) * PR
        j1 = j0 + ((j1 - j0) // PR) * PR
        L = logodds[i0:i1, j0:j1]
        occ = (L > 0.6) | (hits[i0:i1, j0:j1] >= 2)
        free = (L < -0.3) & ~occ
        mp = mapped[i0:i1, j0:j1] & ~occ
        dist = ndimage.distance_transform_edt(~occ).astype(np.float32) * RES
        gxf, gyf = np.gradient(dist)
        planner.update(dist=dist, gx=gxf, gy=gyf, crop=(i0, j0))
        planner["explored_m2"] = float(mp.sum()) * RES * RES
        planner["last_occ"] = occ
        planner["last_free"] = free
        return occ, free, mp, dist, i0, j0

    def replan(robot_xy, mode: str):
        """mode: 'explore' (nearest frontier) or 'home'. Returns path (K,2) or None."""
        occ, free, mp, dist, i0, j0 = refresh_field()
        h, w = occ.shape[0] // PR, occ.shape[1] // PR
        if h < 3 or w < 3:
            return None
        occ_c = occ.reshape(h, PR, w, PR).any(axis=(1, 3))
        free_c = free.reshape(h, PR, w, PR).any(axis=(1, 3)) & ~occ_c
        # Close isolated 1-cell unknown ray gaps inside open corridors (same as push_nav_map)
        free_c = free_c | (ndimage.binary_closing(free_c, structure=np.ones((3, 3), bool)) & ~occ_c)
        map_c = mp.reshape(h, PR, w, PR).any(axis=(1, 3)) & ~occ_c
        cres = RES * PR
        if use_rnav:
            # Exact 0.2 m C-space clearance matching robust_nav (robot_radius 0.42 + safety_margin 0.13 = 0.55 m)
            dist_c = ndimage.distance_transform_edt(~occ_c).astype(np.float32) * cres
            trav = free_c & (dist_c >= 0.55)
        else:
            dist_c = dist.reshape(h, PR, w, PR).min(axis=(1, 3))
            trav = free_c & (dist_c >= R_SAFE)
        unmapped_c = (~occ_c) & (~map_c) & (dist_c >= 0.30)
        if fence["kind"] != "none":
            cci, ccj = np.mgrid[0:h, 0:w]
            cwx = gox + (i0 + cci * PR + PR / 2) * RES
            cwy = goy + (j0 + ccj * PR + PR / 2) * RES
            inf = inside_fence(cwx, cwy)
            trav &= inf
            unmapped_c &= inf
        ri = int((robot_xy[0] - gox) / RES - i0) // PR
        rj = int((robot_xy[1] - goy) / RES - j0) // PR
        if not (0 <= ri < h and 0 <= rj < w):
            return None
        # Let the robot escape if it is momentarily inside the safety margin (e.g. a controller hugged a wall):
        # open an escape corridor of free cells within ~1.2 m of the robot down to 0.22 m clearance
        ii, jj = np.mgrid[max(0, ri - 6):min(h, ri + 7), max(0, rj - 6):min(w, rj + 7)]
        near = free_c[ii, jj] & (dist_c[ii, jj] >= 0.22) & (((ii - ri) ** 2 + (jj - rj) ** 2) <= 36)
        trav[ii[near], jj[near]] = True
        trav[ri, rj] = True

        idx = -np.ones((h, w), dtype=np.int64)
        nodes = np.flatnonzero(trav.ravel())
        idx.ravel()[nodes] = np.arange(len(nodes))
        rows, cols, wts = [], [], []
        cost_c = 1.0 + 3.0 * np.clip(1.25 - dist_c, 0.0, None)
        for di, dj, ln in ((0, 1, 1.0), (1, 0, 1.0), (1, 1, 1.4142), (1, -1, 1.4142)):
            a_sl = (slice(0, h - di), slice(max(0, -dj), w - max(0, dj)))
            b_sl = (slice(di, h), slice(max(0, dj), w - max(0, -dj)))
            both = trav[a_sl] & trav[b_sl]
            ia = idx[a_sl][both]
            ib = idx[b_sl][both]
            ww = ln * cres * 0.5 * (cost_c[a_sl][both] + cost_c[b_sl][both])
            rows.append(ia)
            cols.append(ib)
            wts.append(ww)
        if not rows or sum(len(r) for r in rows) == 0:
            return None
        graph = csr_matrix((np.concatenate(wts), (np.concatenate(rows), np.concatenate(cols))), shape=(len(nodes), len(nodes)))
        src = int(idx[ri, rj])
        dists, pred = dijkstra(graph, directed=False, indices=src, return_predecessors=True)
        cost_grid = np.full((h, w), np.inf)
        cost_grid.ravel()[nodes] = dists

        target = None
        if mode == "explore":
            unmapped_d = ndimage.binary_dilation(unmapped_c, structure=np.ones((3, 3), bool))
            frontier = trav & map_c & unmapped_d & np.isfinite(cost_grid)
            lab, nlab = ndimage.label(frontier, structure=np.ones((3, 3), bool))
            planner["frontiers"] = int(nlab)
            cands = []
            if nlab > 0:
                sizes = ndimage.sum(frontier, lab, index=np.arange(1, nlab + 1))
                for k in range(1, nlab + 1):
                    if sizes[k - 1] < 3:
                        continue
                    cells = np.argwhere(lab == k)
                    cc = cost_grid[cells[:, 0], cells[:, 1]]
                    m = int(np.argmin(cc))
                    ci_, cj_ = cells[m]
                    wx = gox + (i0 + ci_ * PR + PR / 2) * RES
                    wy = goy + (j0 + cj_ * PR + PR / 2) * RES
                    if math.hypot(wx - robot_xy[0], wy - robot_xy[1]) < 1.0:
                        continue
                    if any(math.hypot(wx - bx, wy - by) < 1.2 for bx, by in planner["blacklist"]):
                        continue
                    # cluster cell nearest to the committed goal (for hysteresis)
                    cw = gox + (i0 + cells[:, 0] * PR + PR / 2) * RES
                    ch = goy + (j0 + cells[:, 1] * PR + PR / 2) * RES
                    score = float(cc[m]) - 0.06 * float(sizes[k - 1])
                    cands.append((score, int(ci_), int(cj_), wx, wy, cw, ch, float(cc[m])))
            best = None
            g_prev = planner.get("goal") if planner.get("goal_mode") == "explore" else None
            if g_prev is not None:
                # Goal commitment: keep pursuing the current frontier while it still exists, so the
                # explorer does not oscillate between two equally attractive frontiers.
                for cand in cands:
                    d = np.hypot(cand[5] - g_prev[0], cand[6] - g_prev[1])
                    if d.size and float(d.min()) < 1.5:
                        best = cand
                        break
            if best is None and cands:
                best = min(cands, key=lambda c: c[0])
            if best is None:
                planner["goal_mode"] = None
                return None
            if g_prev is None or math.hypot(best[3] - g_prev[0], best[4] - g_prev[1]) > 1.5:
                planner["goal_since"] = (t_sim, planner["explored_m2"], best[7])
            target = (best[1], best[2])
            planner["goal"] = (best[3], best[4])
            planner["goal_cost"] = best[7]
            planner["goal_mode"] = "explore"
        else:
            hi = int((bx0 - gox) / RES - i0) // PR
            hj = int((by0 - goy) / RES - j0) // PR
            if not (0 <= hi < h and 0 <= hj < w) or not np.isfinite(cost_grid[hi, hj]):
                # Nearest reachable cell to home
                fin = np.argwhere(np.isfinite(cost_grid))
                if len(fin) == 0:
                    return None
                dd = (fin[:, 0] - hi) ** 2 + (fin[:, 1] - hj) ** 2
                hi, hj = fin[int(np.argmin(dd))]
            target = (int(hi), int(hj))
            planner["goal"] = (bx0, by0)
            planner["goal_mode"] = "home"

        cells = []
        node = int(idx[target])
        guard = 0
        while node >= 0 and node != src and guard < 200000:
            cells.append(nodes[node])
            node = int(pred[node])
            guard += 1
        if node != src:
            return None
        cells.reverse()
        if not cells:
            return None
        ci_arr = np.array(cells) // w
        cj_arr = np.array(cells) % w
        pts = np.column_stack([
            gox + (i0 + ci_arr * PR + PR / 2) * RES,
            goy + (j0 + cj_arr * PR + PR / 2) * RES,
        ])
        pts = np.vstack([[robot_xy[0], robot_xy[1]], pts])
        # Clearance-monotone smoothing
        for _ in range(3):
            sm = pts.copy()
            for k in range(1, len(pts) - 1):
                cand = 0.25 * pts[k - 1] + 0.5 * pts[k] + 0.25 * pts[k + 1]
                if clearance_at(cand[0], cand[1])[0] >= min(0.6, clearance_at(pts[k][0], pts[k][1])[0]):
                    sm[k] = cand
            pts = sm
        return pts

    def follow(rx: float, ry: float, ryaw: float, path, cur_idx: int):
        n = len(path)
        win = path[cur_idx:min(n, cur_idx + 30)]
        dd = np.hypot(win[:, 0] - rx, win[:, 1] - ry)
        cur_idx = cur_idx + int(np.argmin(dd))
        wall_d, nx, ny = clearance_at(rx, ry)
        local_clr = min(wall_d, min(clearance_at(path[k][0], path[k][1])[0] for k in range(cur_idx, min(n, cur_idx + 8))))
        if local_clr < 0.65:
            la, vmax = 3, 0.30
        elif local_clr < 1.1:
            la, vmax = 4, 0.48
        else:
            la, vmax = 6, 0.65
        li = min(n - 1, cur_idx + la)
        tx, ty = path[li]
        cx, cy = path[cur_idx]
        dx, dy = tx - rx, ty - ry
        dla = math.hypot(dx, dy)
        ti = min(n - 1, cur_idx + 5)
        tdx, tdy = path[ti][0] - cx, path[ti][1] - cy
        des_yaw = math.atan2(tdy, tdx) if math.hypot(tdx, tdy) > 0.05 else math.atan2(dy, dx)
        yaw_err = _wrap(des_yaw - ryaw)
        turn_scale = 0.25 if abs(yaw_err) > 0.9 else max(0.35, 1.0 - 0.6 * abs(yaw_err) / 0.9)
        rem = float(np.sum(np.hypot(np.diff(path[cur_idx:, 0]), np.diff(path[cur_idx:, 1])))) if cur_idx < n - 1 else 0.0
        end_scale = min(1.0, max(0.3, rem / 1.0))
        speed = vmax * turn_scale * end_scale
        vxw = speed * dx / dla if dla > 1e-3 else 0.0
        vyw = speed * dy / dla if dla > 1e-3 else 0.0
        vxw += 0.9 * (cx - rx)
        vyw += 0.9 * (cy - ry)
        if wall_d < 0.50:
            pen = (0.50 - wall_d) / 0.14
            mag = float(np.clip(0.45 * pen, 0.0, 0.40))
            vxw += mag * nx
            vyw += mag * ny
        c, s = math.cos(ryaw), math.sin(ryaw)
        vx = float(np.clip(c * vxw + s * vyw, -0.40, 0.70))
        vy = float(np.clip(-s * vxw + c * vyw, -0.40, 0.40))
        wz = float(np.clip(1.5 * yaw_err, -0.80, 0.80))
        return vx, vy, wz, cur_idx, rem

    def shield(vx: float, vy: float, rx: float, ry: float, ryaw: float):
        """Teleop safety shield: remove velocity components pushing into nearby obstacles."""
        wall_d, nx, ny = clearance_at(rx, ry)
        if wall_d >= 0.65 or (nx == 0.0 and ny == 0.0):
            return vx, vy, wall_d
        c, s = math.cos(ryaw), math.sin(ryaw)
        vxw, vyw = c * vx - s * vy, s * vx + c * vy
        into = vxw * nx + vyw * ny  # negative => moving toward obstacle
        if into < 0.0:
            k = 1.0 if wall_d < 0.45 else (0.65 - wall_d) / 0.20
            vxw -= k * into * nx
            vyw -= k * into * ny
        if wall_d < 0.42:
            vxw += 0.15 * nx
            vyw += 0.15 * ny
        return c * vxw + s * vyw, -s * vxw + c * vyw, wall_d

    # ---- Control file ----
    ctrl = {"speed": float(args.speed), "paused": False, "stop": False, "drive_mode": args.drive, "teleop": {}, "auto_finish": not args.no_auto_finish}

    def read_ctrl() -> None:
        try:
            c = json.loads(ctrl_path.read_text(encoding="utf-8"))
        except Exception:
            return
        if isinstance(c, dict):
            if "speed" in c:
                try:
                    ctrl["speed"] = max(0.25, min(16.0, float(c["speed"])))
                except (TypeError, ValueError):
                    pass
            ctrl["paused"] = bool(c.get("paused", False))
            ctrl["stop"] = bool(c.get("stop", False))
            if c.get("drive_mode") in ("auto", "manual"):
                ctrl["drive_mode"] = c["drive_mode"]
            if isinstance(c.get("teleop"), dict):
                ctrl["teleop"] = c["teleop"]
            if "auto_finish" in c:
                ctrl["auto_finish"] = bool(c["auto_finish"])
            if "render_enabled" in c:
                render_info["enabled"] = bool(c["render_enabled"])
            if c.get("render_cam") in ("follow", "hero", "front", "side", "crane", "follow_low", "showcase", "top"):
                render_info["camera"] = c["render_cam"]
            if c.get("render_fps") is not None:
                try:
                    render_info["target_fps"] = max(2.0, min(120.0, float(c["render_fps"])))
                except (TypeError, ValueError):
                    pass

    # ---- Real robust_nav C++ NavPipeline (global planner + holonomic MPC / MPPI + safety supervisor) ----
    rnav = None
    nav_info: dict = {"planner": args.planner, "controller": args.nav_controller, "pose_source": args.nav_pose,
                      "ok": False, "error": "", "plans": 0, "plan_fail": 0, "goal_reached": 0}
    if args.planner == "robust_nav":
        try:
            from sim_lab.robust_cpp_bridge import RobustNavEngine

            rnav = RobustNavEngine(preset="recommended_v1.1", controller=args.nav_controller)
            nav_info["ok"] = True
            log(f"robust_nav NavPipeline ready (controller={args.nav_controller}, preset=recommended_v1.1, pose={args.nav_pose})")
        except Exception as exc:
            nav_info.update(ok=False, error=f"robust_nav 加载失败，回退内置规划: {exc}", planner="builtin")
            log(nav_info["error"])
            rnav = None
    use_rnav = rnav is not None

    # Mid-360 mounting in base_link (read from the scene, not hardcoded)
    _bp0 = base_body.get_pose(data)
    _sp0 = imu_site.get_pose(data)
    _Rb0 = Rot.from_quat(_bp0[3:7]).as_matrix()
    lidar_in_base = _Rb0.T @ (np.asarray(_sp0[:3]) - np.asarray(_bp0[:3]))

    # ---- Navigation pose estimator: SLAM (LIO runner live pose) + wheel-odometry dead-reckoning ----
    from collections import deque as _deque

    odom_state = [0.0, 0.0, 0.0]  # integrated noisy wheel odom (world-aligned at start pose)
    odom_hist: "_deque" = _deque(maxlen=600)
    slam_cache = {"t": -1.0, "x": 0.0, "y": 0.0, "yaw": 0.0, "read_wall": 0.0, "kf": 0}
    pose_err = {"n": 0, "sum": 0.0, "max": 0.0, "cur": 0.0}
    live_status_path = out_dir / "live_status.json"

    def _odom_at(t: float):
        best = None
        for item in reversed(odom_hist):
            if item[0] <= t + 1e-6:
                best = item
                break
        return best if best is not None else (odom_hist[0] if odom_hist else (0.0, 0.0, 0.0, 0.0))

    def _refresh_slam_pose() -> None:
        now_w = time.monotonic()
        if now_w - slam_cache["read_wall"] < 0.1:
            return
        slam_cache["read_wall"] = now_w
        try:
            d = json.loads(live_status_path.read_text(encoding="utf-8"))
        except Exception:
            return
        cp = d.get("current_pose") or {}
        ts = float(d.get("sim_time_s") or 0.0)
        if int(d.get("keyframes") or 0) <= 0 or ts <= 0.0 or ts <= slam_cache["t"]:
            return
        rxl, ryl, ryawl = float(cp.get("x", 0.0)), float(cp.get("y", 0.0)), float(cp.get("yaw", 0.0))
        # SLAM map frame == robot body frame at start -> world
        slam_cache.update(t=ts, x=bx0 + c0 * rxl - s0 * ryl, y=by0 + s0 * rxl + c0 * ryl, yaw=_wrap(ryawl + byaw0),
                          kf=int(d.get("keyframes") or 0))

    def est_pose(gt_x: float, gt_y: float, gt_yaw: float):
        """Pose used by navigation. 'gt' = simulator truth; 'slam' = latest LIO pose + wheel odom delta since then."""
        if args.nav_pose == "gt":
            return gt_x, gt_y, gt_yaw
        _refresh_slam_pose()
        ox, oy, oyaw = odom_state
        if slam_cache["t"] > 0.0:
            _, kx, ky, kyaw = _odom_at(slam_cache["t"])
            ck, sk = math.cos(kyaw), math.sin(kyaw)
            dxb = ck * (ox - kx) + sk * (oy - ky)
            dyb = -sk * (ox - kx) + ck * (oy - ky)
            dyaw = _wrap(oyaw - kyaw)
            cs, ss = math.cos(slam_cache["yaw"]), math.sin(slam_cache["yaw"])
            ex = slam_cache["x"] + cs * dxb - ss * dyb
            ey = slam_cache["y"] + ss * dxb + cs * dyb
            eyaw = _wrap(slam_cache["yaw"] + dyaw)
        else:
            # Before LIO initializes: pure wheel odometry from the known start pose
            ex = bx0 + c0 * ox - s0 * oy
            ey = by0 + s0 * ox + c0 * oy
            eyaw = _wrap(byaw0 + oyaw)
        e = math.hypot(ex - gt_x, ey - gt_y)
        pose_err["cur"] = e
        pose_err["sum"] += e
        pose_err["n"] += 1
        pose_err["max"] = max(pose_err["max"], e)
        return ex, ey, eyaw

    def push_nav_map() -> bool:
        """Feed the explorer's online occupancy (built from the estimated pose) to robust_nav as a 0.2 m grid."""
        occ = planner.get("last_occ")
        free = planner.get("last_free")
        if occ is None or free is None:
            return False
        i0, j0 = planner["crop"]
        h, w = occ.shape[0] // PR, occ.shape[1] // PR
        occ_c = occ[: h * PR, : w * PR].reshape(h, PR, w, PR).any(axis=(1, 3))
        free_c = free[: h * PR, : w * PR].reshape(h, PR, w, PR).any(axis=(1, 3)) & ~occ_c
        # Close isolated 1-cell ray-sampling unknown speckles inside open corridors (never clearing obstacles)
        free_c = free_c | (ndimage.binary_closing(free_c, structure=np.ones((3, 3), bool)) & ~occ_c)
        grid_xy = np.full((h, w), -1, dtype=np.int8)
        grid_xy[free_c] = 0
        grid_xy[occ_c] = 100
        cres = RES * PR
        # Exact distance to non-free (obstacle OR unknown) on the same 0.2 m grid handed to robust_nav
        planner["nav_dist"] = ndimage.distance_transform_edt(grid_xy == 0).astype(np.float32) * cres
        planner["nav_origin"] = (gox + i0 * RES, goy + j0 * RES)
        # explorer arrays are [x, y]; ROS OccupancyGrid is row-major [y, x]
        rnav.load_map_2d(np.ascontiguousarray(grid_xy.T), cres, gox + i0 * RES, goy + j0 * RES)
        return True

    def nav_safe_goal(path_pts, robot_xy, frontier_xy):
        """Match robust_nav's GROUND-mode inflation (~0.55 m around obstacles & unknown) on the exact 0.2 m
        grid just uploaded to robust_nav. Walks along the explorer path and picks the farthest safe goal
        before any narrow/unscanned pinch so the robot approaches doorways to clear them instead of failing."""
        nd = planner.get("nav_dist")
        org = planner.get("nav_origin")
        if nd is None or org is None or path_pts is None or len(path_pts) < 2:
            return frontier_xy
        cres = RES * PR
        ox_n, oy_n = org
        best = None
        best_loose = None
        for k, (px, py) in enumerate(path_pts):
            ci = int((px - ox_n) / cres)
            cj = int((py - oy_n) / cres)
            if ci < 0 or cj < 0 or ci >= nd.shape[0] or cj >= nd.shape[1]:
                break
            d = float(nd[ci, cj])
            # Stop at an unscanned/narrow pinch so we drive up to it and clear it with closer scans
            if k >= 4 and d < 0.55:
                break
            if d >= 0.65:
                best = (float(px), float(py))
            if d >= 0.56:
                best_loose = (float(px), float(py))
        cand = best or best_loose
        if cand is None or math.hypot(cand[0] - robot_xy[0], cand[1] - robot_xy[1]) < 0.6:
            return frontier_xy
        return cand

    # ---- Main loop ----
    stream.meta(float(args.max_time))
    lidar_every = max(1, int(round(0.1 / dt)))
    max_steps = int(args.max_time / dt)
    STATIC_INIT_S = 2.6
    t_sim = 0.0
    wall_anchor = time.monotonic()
    sim_anchor = 0.0
    last_speed = ctrl["speed"]
    last_ctrl_poll = 0.0
    last_status = 0.0
    wall_start = time.monotonic()
    phase = "static_init"
    done_t = 0.0
    path = None
    path_idx = 0
    last_plan_t = -10.0
    progress_ref = (bx0, by0, 0.0)
    cmd = (0.0, 0.0, 0.0)
    gt_traj: list[list[float]] = [[0.0, 0.0]]
    gt_world_traj.append((bx0, by0))
    frame_sim_dt = max(1e-4, float(args.video_speed)) / max(1.0, float(args.render_fps))
    next_video_t = 0.0
    if rapp is not None and not det_record:
        render_frame(bx0, by0, byaw0, f"MotrixSim 1.0  |  {args.scene}  |  t=   0.0s  |  IMU INIT  |  Mid-360 LiDAR + 200Hz IMU -> Robust-SLAM LIO", force=True, sim_t_i=0.0, phase_i="IMU INIT")
    path_len_gt = 0.0
    last_gt_xy = (bx0, by0)
    contact_events = 0
    last_contact_t = -10.0
    min_wall_d = 99.0
    scans = 0
    finished_reason = "max_time"
    status.update(state="running", phase=phase)
    # Simulated wheel encoders @ 50 Hz: calibrated swerve chassis odometry (0.2% scale + low encoder noise).
    wheel_every = max(1, int(round(0.02 / dt)))
    wheel_rng = np.random.default_rng(20261208)
    wheel_scale = 1.0 + 0.002
    wheel_prev = None
    nav_goal = None
    goal_fail: dict = {}
    empty_explore = 0
    home_fail = 0
    nav_every = max(1, int(round(0.02 / dt)))  # robust_nav control @ 50 Hz
    _Rl0 = Rot.from_quat(_sp0[3:7]).as_matrix()
    R_bl = _Rb0.T @ _Rl0  # lidar -> base rotation (from the scene)
    _lidar_stride4: list[bool | None] = [None]

    def extract_lidar_world_pts(raw_flat: np.ndarray, ref_pos: np.ndarray, min_dist: float = 0.14) -> np.ndarray:
        was_none = _lidar_stride4[0] is None
        pts, s4 = parse_lidar_world_pts(raw_flat, ref_pos, stride4=_lidar_stride4[0], min_dist=min_dist)
        if was_none:
            _lidar_stride4[0] = s4
            log(f"mid360_lidar layout: {'MotrixSim 1.0 [dist,x,y,z] x ' + str(raw_flat.size // 4) if s4 else '[x,y,z] x ' + str(raw_flat.size // 3)}")
        return pts

    def write_status(force: bool = False) -> None:
        nonlocal last_status
        now = time.monotonic()
        if not force and now - last_status < 0.45:
            return
        last_status = now
        rx, ry, _rz, ryaw, _q = base_pose()
        relx, rely = to_rel(rx, ry)
        goal = planner.get("goal")
        goal_rel = list(to_rel(goal[0], goal[1])) if goal else None
        path_rel = None
        if path is not None and phase in ("exploring", "returning_home"):
            pr = path[path_idx:][:: max(1, len(path[path_idx:]) // 60)]
            path_rel = [[round(a, 3), round(b, 3)] for a, b in (to_rel(p[0], p[1]) for p in pr)]
        wall_el = max(1e-6, now - wall_start)
        status.update(
            sim_time_s=round(t_sim, 2),
            rt_factor=round(t_sim / wall_el, 2),
            speed=ctrl["speed"],
            drive_mode=ctrl["drive_mode"],
            phase=phase,
            paused=ctrl["paused"],
            gt_pose={"x": round(relx, 3), "y": round(rely, 3), "yaw": round(_wrap(ryaw - byaw0), 4)},
            gt_world_pose={"x": round(rx, 3), "y": round(ry, 3), "yaw": round(ryaw, 4)},
            gt_path_m=round(path_len_gt, 2),
            gt_trajectory=gt_traj[-4000:],
            goal=goal_rel,
            plan_path=path_rel,
            frontiers=planner["frontiers"],
            explored_m2=round(planner["explored_m2"], 1),
            contacts=contact_events,
            min_wall_dist_m=round(min_wall_d, 3) if min_wall_d < 90 else None,
            scans=scans,
            stream_broken=stream.broken,
            render=dict(render_info),
            nav={**nav_info,
                 "pose_err_cur_m": round(pose_err["cur"], 3) if pose_err["n"] else None,
                 "pose_err_mean_m": round(pose_err["sum"] / pose_err["n"], 3) if pose_err["n"] else None,
                 "pose_err_max_m": round(pose_err["max"], 3) if pose_err["n"] else None,
                 "slam_pose_age_s": round(t_sim - slam_cache["t"], 2) if slam_cache["t"] > 0 else None},
            db3={
                "path": rec_path,
                "messages": rec.message_count if rec else 0,
                "size_mb": round(rec.bytes_written / 1048576.0, 1) if rec else 0.0,
                "duration_s": round(rec.duration_s, 1) if rec else 0.0,
            } if rec_path else None,
        )
        _atomic_json(status_path, status)

    try:
        for step in range(max_steps):
            now_w = time.monotonic()
            if term_flag["stop"]:
                finished_reason = "terminated"
                break
            if now_w - last_ctrl_poll > 0.05:
                read_ctrl()
                last_ctrl_poll = now_w
                if ctrl["stop"]:
                    finished_reason = "user_stop"
                    break
                while ctrl["paused"] and not ctrl["stop"]:
                    status.update(state="paused")
                    write_status(force=True)
                    stream.flush()
                    time.sleep(0.1)
                    read_ctrl()
                    wall_anchor, sim_anchor = time.monotonic(), t_sim
                if ctrl["stop"]:
                    finished_reason = "user_stop"
                    break
                status["state"] = "running"
                if abs(ctrl["speed"] - last_speed) > 1e-6:
                    wall_anchor, sim_anchor = time.monotonic(), t_sim
                    last_speed = ctrl["speed"]
            if stream.broken:
                finished_reason = "slam_runner_closed"
                break

            t_sim = step * dt
            rx, ry, rz, ryaw, rq = base_pose()

            # IMU @ 1/dt Hz in Mid-360 body frame (specific force incl. gravity, m/s^2)
            acc = np.asarray(model.get_sensor_value("mid360_imu_acc", data), dtype=np.float64)
            gyro = np.asarray(model.get_sensor_value("mid360_imu_gyro", data), dtype=np.float64)
            stream.imu(t_sim, gyro, acc)
            if rec is not None and step % 1 == 0:
                rec.write("/sim/imu", t_sim, encode_imu(t_sim, "sim_mid360", gyro, acc))

            # Wheel odometry @ 50 Hz (body frame, finite-difference of physics base pose + encoder noise)
            if step % wheel_every == 0:
                if wheel_prev is not None:
                    pdt = t_sim - wheel_prev[0]
                    if pdt > 1e-6:
                        dxw, dyw = (rx - wheel_prev[1]) / pdt, (ry - wheel_prev[2]) / pdt
                        cyw, syw = math.cos(ryaw), math.sin(ryaw)
                        wvx = (cyw * dxw + syw * dyw) * wheel_scale + float(wheel_rng.normal(0.0, 0.004))
                        wvy = (-syw * dxw + cyw * dyw) * wheel_scale + float(wheel_rng.normal(0.0, 0.004))
                        wwz = _wrap(ryaw - wheel_prev[3]) / pdt + float(wheel_rng.normal(0.0, 0.002))
                        stream.wheel(t_sim, wvx, wvy, wwz)
                        odom_state[2] = _wrap(odom_state[2] + wwz * pdt)
                        _co, _so = math.cos(odom_state[2]), math.sin(odom_state[2])
                        odom_state[0] += (_co * wvx - _so * wvy) * pdt
                        odom_state[1] += (_so * wvx + _co * wvy) * pdt
                        odom_hist.append((t_sim, odom_state[0], odom_state[1], odom_state[2]))
                        if rec is not None:
                            rec.write("/sim/wheel_odom", t_sim, encode_odometry(
                                t_sim, "odom", "base_link", (0.0, 0.0, 0.0), (0.0, 0.0, 0.0, 1.0), (wvx, wvy, 0.0), (0.0, 0.0, wwz)))
                wheel_prev = (t_sim, rx, ry, ryaw)

            # LiDAR @ 10 Hz
            if step % lidar_every == 0:
                site_pose = imu_site.get_pose(data)
                site_pos = np.asarray(site_pose[:3], dtype=np.float64)
                R_wl = Rot.from_quat(site_pose[3:7]).as_matrix()
                raw_flat = np.asarray(model.get_sensor_value("mid360_lidar", data), dtype=np.float64).ravel()
                pts_w = extract_lidar_world_pts(raw_flat, site_pos, min_dist=0.14)
                if len(pts_w) > 20:
                    # Drop fake infinite-plane floor returns outside the real building footprint
                    # (in the real upper-floor office, rays leaving exterior windows hit open air, not an 80m slab)
                    if fence["kind"] != "none":
                        is_floor = pts_w[:, 2] < 0.14
                        if np.any(is_floor):
                            in_bldg = inside_fence(pts_w[:, 0], pts_w[:, 1])
                            pts_w = pts_w[(~is_floor) | in_bldg]
                if len(pts_w) > 20:
                    pts_l = (pts_w - site_pos) @ R_wl
                    r_l = np.linalg.norm(pts_l, axis=1)
                    # Reject robot self-returns (<0.38m) and far grazing floor rays (>9m at floor level)
                    is_grazing_floor = (pts_w[:, 2] < 0.14) & (r_l > 9.0)
                    keep_l = (r_l > 0.38) & (r_l < 20.0) & (~is_grazing_floor)
                    pts_l = pts_l[keep_l]
                    pts_w = pts_w[keep_l]
                if len(pts_w) > 20:
                    rows = np.zeros((len(pts_l), 5), dtype=np.float32)
                    rows[:, :3] = pts_l
                    rows[:, 3] = np.clip(255.0 - 6.0 * np.linalg.norm(pts_l, axis=1), 10.0, 255.0)
                    rb = rows.tobytes()
                    relx, rely = to_rel(rx, ry)
                    gt4 = (relx, rely, rz - bz0, _wrap(ryaw - byaw0))
                    stream.scan(t_sim, gt4, rb, len(rows))
                    scans += 1
                    if rec is not None:
                        rec.write("/sim/lidar_points", t_sim, encode_pointcloud2(t_sim, "sim_mid360", rb, len(rows)))
                        rec.write("/sim/ground_truth", t_sim, encode_odometry(t_sim, "world", "base_link", (rx, ry, rz), tuple(float(v) for v in rq)))
                    if use_rnav:
                        ex_l, ey_l, eyaw_l = est_pose(rx, ry, ryaw)
                        ce, se = math.cos(eyaw_l), math.sin(eyaw_l)
                        p_b = pts_l @ R_bl.T + lidar_in_base
                        pts_nav = np.empty_like(p_b)
                        pts_nav[:, 0] = ex_l + ce * p_b[:, 0] - se * p_b[:, 1]
                        pts_nav[:, 1] = ey_l + se * p_b[:, 0] + ce * p_b[:, 1]
                        pts_nav[:, 2] = rz + p_b[:, 2]
                        org = np.array([ex_l + ce * lidar_in_base[0] - se * lidar_in_base[1],
                                        ey_l + se * lidar_in_base[0] + ce * lidar_in_base[1], rz + lidar_in_base[2]])
                        integrate_scan(org, pts_nav, rz, (ex_l, ey_l))
                        try:
                            rnav.update_raw_cloud(org, pts_nav.astype(np.float32), t_sim)
                        except Exception as exc:
                            nav_info["error"] = f"update_raw_cloud: {exc}"
                    else:
                        integrate_scan(site_pos, pts_w, rz, (rx, ry))
                if math.hypot(rx - last_gt_xy[0], ry - last_gt_xy[1]) > 0.2:
                    path_len_gt += math.hypot(rx - last_gt_xy[0], ry - last_gt_xy[1])
                    last_gt_xy = (rx, ry)
                    relx, rely = to_rel(rx, ry)
                    gt_traj.append([round(relx, 3), round(rely, 3)])
                    gt_world_traj.append((rx, ry))

            # ---- Drive policy ----
            mode = ctrl["drive_mode"]
            if t_sim < STATIC_INIT_S:
                phase = "static_init"
                cmd = (0.0, 0.0, 0.0)
            elif mode == "manual":
                if phase != "manual":
                    phase = "manual"
                    path = None
                if step % 4 == 0:
                    tel = ctrl.get("teleop") or {}
                    fresh = (time.time() - float(tel.get("ts", 0) or 0)) < 0.6
                    tvx = float(tel.get("vx", 0.0) or 0.0) if fresh else 0.0
                    tvy = float(tel.get("vy", 0.0) or 0.0) if fresh else 0.0
                    twz = float(tel.get("wz", 0.0) or 0.0) if fresh else 0.0
                    tvx = max(-0.6, min(0.8, tvx))
                    tvy = max(-0.5, min(0.5, tvy))
                    twz = max(-1.0, min(1.0, twz))
                    if step % 200 == 0:
                        refresh_field()  # keep the teleop safety shield's clearance field fresh (1 Hz sim)
                    svx, svy, _wd = shield(tvx, tvy, rx, ry, ryaw)
                    cmd = (svx, svy, twz)
            else:
                if phase in ("static_init", "manual"):
                    phase = "exploring"
                    path = None
                    nav_goal = None
                    progress_ref = (rx, ry, t_sim)
                if use_rnav:
                    ex, ey, eyaw = est_pose(rx, ry, ryaw)
                    need_plan = (nav_goal is None and t_sim - last_plan_t > 0.4) or (t_sim - last_plan_t) > 3.0
                    if phase in ("exploring", "returning_home") and need_plan and step % 4 == 0:
                        last_plan_t = t_sim
                        tgt = replan((ex, ey), "explore" if phase == "exploring" else "home")
                        if tgt is not None:
                            empty_explore = 0
                        elif phase == "exploring":
                            if planner["frontiers"] == 0 or nav_goal is None:
                                empty_explore += 1
                                if empty_explore >= 2:
                                    log(f"t={t_sim:.1f}s exploration complete ({planner['explored_m2']:.0f} m^2) -> robust_nav return home")
                                    phase = "returning_home"
                                    tgt = replan((ex, ey), "home")
                        if phase == "returning_home" and math.hypot(ex - bx0, ey - by0) < 0.65:
                            phase = "done"
                            done_t = t_sim
                            nav_goal = None
                            cmd = (0.0, 0.0, 0.0)
                            log(f"t={t_sim:.1f}s robust_nav already at home, GT path {path_len_gt:.1f} m")
                        elif tgt is not None and planner.get("goal"):
                            gx, gy = (bx0, by0) if phase == "returning_home" else planner["goal"]
                            fgx, fgy = gx, gy  # frontier goal (for blacklisting / commitment)
                            push_nav_map()
                            if phase == "exploring":
                                gx, gy = nav_safe_goal(tgt, (ex, ey), (gx, gy))
                            gyaw = byaw0 if phase == "returning_home" else math.atan2(gy - ey, gx - ex)
                            ok, pms, _npts = rnav.set_goal(ex, ey, 0.0, eyaw, gx, gy, 0.0, gyaw, t_sim)
                            if not ok and phase == "exploring" and len(tgt) >= 5:
                                # Fallback: try an intermediate waypoint along the explorer path to get closer & clear doorways
                                for frac in (0.65, 0.40):
                                    mx_, my_ = float(tgt[int(len(tgt) * frac), 0]), float(tgt[int(len(tgt) * frac), 1])
                                    if math.hypot(mx_ - ex, my_ - ey) < 0.7:
                                        continue
                                    ok, pms, _npts = rnav.set_goal(ex, ey, 0.0, eyaw, mx_, my_, 0.0, math.atan2(my_ - ey, mx_ - ex), t_sim)
                                    if ok:
                                        gx, gy = mx_, my_
                                        break
                            nav_info["plans"] += 1
                            if ok:
                                nav_goal = (gx, gy)
                                nav_info["plan_ms"] = round(pms, 1)
                                pl = rnav.get_plan()
                                path = np.asarray(pl[:, :2], dtype=np.float64) if len(pl) >= 2 else None
                                path_idx = 0
                            else:
                                nav_info["plan_fail"] += 1
                                nav_goal = None
                                if phase == "exploring":
                                    fk = (round(fgx, 1), round(fgy, 1))
                                    goal_fail[fk] = goal_fail.get(fk, 0) + 1
                                    if goal_fail[fk] >= 2:
                                        planner["blacklist"].append((fgx, fgy))
                                        planner["goal_mode"] = None
                                else:
                                    home_fail += 1
                                    if home_fail >= 6:
                                        log(f"t={t_sim:.1f}s robust_nav cannot reach home, finishing in place")
                                        phase = "done"
                                        done_t = t_sim
                        elif phase == "returning_home":
                            nav_goal = None
                            home_fail += 1
                            if home_fail >= 6:
                                log(f"t={t_sim:.1f}s no plannable route home, finishing in place")
                                phase = "done"
                                done_t = t_sim
                    if nav_goal is not None and step % nav_every == 0:
                        out = rnav.step(ex, ey, 0.0, 0.0, 0.0, eyaw, nav_every * dt, t_sim)
                        cmd = (float(out.vx), float(out.vy), float(out.wz))
                        nav_info.update(run_state=out.run_state, safety_action=out.safety_action, fallback=out.fallback_state,
                                        replans=out.replan_count, estops=out.estop_count,
                                        min_obs_m=round(out.min_obstacle_dist_m, 3) if out.min_obstacle_dist_m < 1e5 else None,
                                        solve_ms=round(out.control_solve_ms, 2), dist_to_goal_m=round(out.dist_to_goal_m, 2),
                                        cte_m=round(out.cross_track_error_m, 3))
                        if out.goal_reached:
                            nav_info["goal_reached"] += 1
                            nav_goal = None
                            cmd = (0.0, 0.0, 0.0)
                            if phase == "returning_home":
                                phase = "done"
                                done_t = t_sim
                                log(f"t={t_sim:.1f}s robust_nav returned home, GT path {path_len_gt:.1f} m")
                            else:
                                path = None
                    elif nav_goal is None and phase != "done":
                        cmd = (0.0, 0.0, 0.0)
                    if phase in ("exploring", "returning_home"):
                        if math.hypot(rx - progress_ref[0], ry - progress_ref[1]) > 0.5:
                            progress_ref = (rx, ry, t_sim)
                        elif t_sim - progress_ref[2] > 10.0:
                            g = planner.get("goal")
                            if g and phase == "exploring":
                                planner["blacklist"].append(g)
                                planner["goal_mode"] = None
                                log(f"t={t_sim:.1f}s robust_nav stuck -> blacklist goal ({g[0]:.1f},{g[1]:.1f})")
                            nav_goal = None
                            path = None
                            progress_ref = (rx, ry, t_sim)
                        gs = planner.get("goal_since")
                        if phase == "exploring" and gs and t_sim - gs[0] > 45.0:
                            cur_cost = float(planner.get("goal_cost", float("inf")))
                            no_gain = (planner["explored_m2"] - gs[1]) < 6.0
                            no_closer = cur_cost > (gs[2] - 4.0)
                            if no_gain and no_closer and planner.get("goal"):
                                g = planner["goal"]
                                planner["blacklist"].append(g)
                                planner["goal_mode"] = None
                                nav_goal = None
                                path = None
                                log(f"t={t_sim:.1f}s no exploration gain -> blacklist goal ({g[0]:.1f},{g[1]:.1f})")
                            planner["goal_since"] = (t_sim, planner["explored_m2"], min(gs[2], cur_cost))
                    if phase == "done":
                        cmd = (0.0, 0.0, 0.0)
                        if ctrl.get("auto_finish", True) and t_sim - done_t > 1.5:
                            finished_reason = "explored"
                            break
                else:
                    need_plan = path is None or (t_sim - last_plan_t) > 2.0
                    if phase in ("exploring", "returning_home") and need_plan and step % 4 == 0:
                        last_plan_t = t_sim
                        newp = replan((rx, ry), "explore" if phase == "exploring" else "home")
                        if newp is None and phase == "exploring":
                            if planner["frontiers"] == 0 or path is None:
                                log(f"t={t_sim:.1f}s exploration complete ({planner['explored_m2']:.0f} m^2) -> returning home")
                                phase = "returning_home"
                                newp = replan((rx, ry), "home")
                        if newp is not None:
                            path, path_idx = newp, 0
                        elif phase == "returning_home":
                            path = None
                    if phase in ("exploring", "returning_home") and path is not None and len(path) >= 2:
                        vx, vy, wz, path_idx, rem = follow(rx, ry, ryaw, path, path_idx)
                        cmd = (vx, vy, wz)
                        if rem < 0.35:
                            if phase == "returning_home":
                                phase = "done"
                                done_t = t_sim
                                cmd = (0.0, 0.0, 0.0)
                                log(f"t={t_sim:.1f}s returned home, GT path {path_len_gt:.1f} m")
                            else:
                                path = None
                        # Stuck detection
                        if math.hypot(rx - progress_ref[0], ry - progress_ref[1]) > 0.5:
                            progress_ref = (rx, ry, t_sim)
                        elif t_sim - progress_ref[2] > 8.0:
                            g = planner.get("goal")
                            if g and phase == "exploring":
                                planner["blacklist"].append(g)
                                planner["goal_mode"] = None
                                log(f"t={t_sim:.1f}s stuck -> blacklist goal ({g[0]:.1f},{g[1]:.1f})")
                            path = None
                            progress_ref = (rx, ry, t_sim)
                        # Information-gain watchdog: drop a frontier only if neither area grows nor path distance shrinks
                        gs = planner.get("goal_since")
                        if phase == "exploring" and gs and t_sim - gs[0] > 45.0:
                            cur_cost = float(planner.get("goal_cost", float("inf")))
                            no_gain = (planner["explored_m2"] - gs[1]) < 6.0
                            no_closer = cur_cost > (gs[2] - 4.0)
                            if no_gain and no_closer and planner.get("goal"):
                                g = planner["goal"]
                                planner["blacklist"].append(g)
                                planner["goal_mode"] = None
                                path = None
                                log(f"t={t_sim:.1f}s no exploration gain -> blacklist goal ({g[0]:.1f},{g[1]:.1f})")
                            planner["goal_since"] = (t_sim, planner["explored_m2"], min(gs[2], cur_cost))
                    elif phase == "done":
                        cmd = (0.0, 0.0, 0.0)
                        # Hold still ~1.5 s so the final scans settle, then end the run (auto-finish)
                        if ctrl.get("auto_finish", True) and t_sim - done_t > 1.5:
                            finished_reason = "explored"
                            break
                    else:
                        cmd = (0.0, 0.0, 0.0)

            ctrl_arr = wbc.step(data, nav_vx=cmd[0], nav_vy=cmd[1], nav_wz=cmd[2], dt=dt)
            apply_ctrl(ctrl_arr)
            mx.step(model, data)

            if step % 10 == 0 and t_sim > STATIC_INIT_S:
                wd = clearance_at(rx, ry)[0]
                min_wall_d = min(min_wall_d, wd)
                if robot_col and env_geoms:
                    try:
                        cq = model.get_contact_query(data)
                        hit = False
                        for rg in robot_col:
                            for cg in cq.contacting_geoms(rg):
                                if int(cg) in env_geoms:
                                    hit = True
                                    break
                            if hit:
                                break
                        if hit and t_sim - last_contact_t > 1.0:
                            contact_events += 1
                            last_contact_t = t_sim
                    except Exception:
                        pass

            # Real-time pacing (disabled in deterministic MP4 recording and speed >= 16)
            spd = ctrl["speed"]
            if not det_record and spd < 15.9 and step % 4 == 0:
                target_wall = wall_anchor + (t_sim - sim_anchor) / max(0.25, spd)
                lag = target_wall - time.monotonic()
                if lag > 0.002:
                    time.sleep(lag)
            if step % (20 if det_record else 40) == 0:
                stream.flush()
            if rapp is not None:
                if args.render_window and rapp.is_closed():
                    finished_reason = "window_closed"
                    break
                mode_lbl = {"static_init": "IMU INIT", "exploring": "AUTO EXPLORE", "returning_home": "RETURN HOME", "done": "DONE", "manual": "MANUAL TELEOP"}.get(phase, phase)
                cur_p = path[path_idx:] if (path is not None and phase in ("exploring", "returning_home")) else None
                cur_g = planner.get("goal") if phase in ("exploring", "returning_home") else None
                hud_txt = f"MotrixSim 1.0  |  {args.scene}  |  t={t_sim:6.1f}s  |  {mode_lbl}  |  Mid-360 LiDAR + 200Hz IMU -> Robust-SLAM LIO"
                if det_record:
                    if t_sim + 1e-9 >= next_video_t:
                        render_frame(rx, ry, ryaw, hud_txt, cur_path=cur_p, cur_goal=cur_g, sim_t_i=t_sim, phase_i=mode_lbl, det_dt=frame_sim_dt)
                        next_video_t += frame_sim_dt
                elif step % 2 == 0:
                    render_frame(rx, ry, ryaw, hud_txt, cur_path=cur_p, cur_goal=cur_g, sim_t_i=t_sim, phase_i=mode_lbl)
            write_status()
    except Exception as exc:  # pragma: no cover - runtime safety net
        import traceback

        traceback.print_exc()
        status["error"] = f"仿真循环异常: {exc}"
        finished_reason = "error"

    # Drain any remaining in-flight GPU capture before closing encoder / ffmpeg
    if det_record and rapp is not None and render_pending:
        drain_guard = 0
        while render_pending and drain_guard < 30:
            try:
                rapp.sync(data, wait=True)
            except Exception:
                break
            drain_guard += 1
            while render_pending and render_pending[0][0].state != "pending":
                task_0, st_0, ph_0, hud_0, _ = render_pending.pop(0)
                if task_0.state == "done":
                    img_obj = task_0.take_image()
                    if img_obj is not None:
                        _submit_frame(img_obj, st_0, ph_0, hud_0, blocking=True)

    stream.end()
    if enc_thread.is_alive():
        if det_record:
            enc_q.put(None)
        else:
            enc_stop.set()
            try:
                enc_q.put_nowait(None)
            except Exception:
                pass
        enc_thread.join(timeout=60.0)
    enc_stop.set()
    if ff_nv is not None:
        try:
            ff_nv.wait(timeout=120)
        except Exception as exc:
            log(f"FFmpeg close: {exc}")
    try:
        render_stack.close()
    except Exception as exc:
        log(f"RenderApp close: {exc}")
    if rec is not None:
        try:
            rec.close()
        except Exception as exc:
            log(f"db3 close failed: {exc}")
    phase = "finished"
    status.update(state="finished", finished_reason=finished_reason)
    write_status(force=True)
    log(f"finished: reason={finished_reason} sim={t_sim:.1f}s scans={scans} gt_path={path_len_gt:.1f}m contacts={contact_events}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
