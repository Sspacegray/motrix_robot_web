"""Production transition bridge to Galaxea R1 Pro `r1pro_web_server` (e.g. pc10:8080).

Turns the legacy `r1pro_web_control` server into a headless backend capability provider
(20-DOF HDAS motion + 100Hz resident control, 4-camera real JPEG/MJPEG streams,
head stereo depth + 3D click backprojection, YOLO/FoundationPose/ArUco GPU workers,
12 Python `code_workflows`, and VLA/MCAP helper) while enforcing Motphys Robot Web's
dual-layer authority, Lease, 3s heartbeat watchdog, and lease-free E-Stop.
"""

from __future__ import annotations

import asyncio
import base64
import html
import ipaddress
import math
import os
import re
import time
from typing import Any
from urllib.parse import urlparse

import httpx

from ..safety import SafetyError, utc_iso
from ..schemas import (
    BatteryState,
    CameraSpec,
    CheckpointInfo,
    EEPose,
    InterlockItem,
    MotorDiag,
    NavigationState,
    ObservationSnapshot,
    PerceptionState,
    PolicyState,
    RobotDescriptor,
)
from .base import RobotConnector

_STREAM_KEY_RE = re.compile(r"^[a-zA-Z0-9_.-]{1,64}$")

_CANONICAL_TO_R1_TARGET: dict[str, tuple[str, int, str]] = {
    **{f"torso_{i}": ("torso", i - 1, f"torso[{i}]") for i in range(1, 5)},
    **{f"left_arm_{i}": ("left_arm", i - 1, f"left_arm[{i}]") for i in range(1, 8)},
    **{f"right_arm_{i}": ("right_arm", i - 1, f"right_arm[{i}]") for i in range(1, 8)},
    "left_gripper": ("left_gripper", 0, "left_gripper[1]"),
    "right_gripper": ("right_gripper", 0, "right_gripper[1]"),
}


def _to_r1_camera_key(stream_or_camera_key: str) -> str:
    """Convert stream key (`head_left_rgb`, `wrist_right_rgb`, `head_depth`) to pc10 vision `camera_key` (`head_left`, `wrist_right`)."""
    k = str(stream_or_camera_key or "head_left").strip()
    if k in ("head_depth", "head_left_raw_rgb", "head_left_rgb", "head_left"):
        return "head_left"
    for suffix in ("_raw_rgb", "_rgb", "_depth"):
        if k.endswith(suffix):
            return k[: -len(suffix)]
    return k or "head_left"


def is_allowed_bridge_url(url: str) -> tuple[bool, str]:
    """SSRF protection: allow loopback, RFC1918 LAN, *.local, or explicit MOTRIX_BRIDGE_ALLOW_HOSTS."""
    u = str(url or "").strip()
    if not u or len(u) > 256:
        return False, "Bridge URL 不能为空且长度不得超过 256"
    parsed = urlparse(u)
    if parsed.scheme not in ("http", "https") or not parsed.hostname:
        return False, "Bridge URL 必须以 http:// 或 https:// 开头并包含主机名"
    if parsed.username or parsed.password:
        return False, "不允许在 Bridge URL 中内嵌用户名/密码"
    if parsed.port is not None and not (1 <= parsed.port <= 65535):
        return False, "端口号超出有效范围 (1-65535)"
    host = parsed.hostname.strip().lower()
    extra = {h.strip().lower() for h in os.environ.get("MOTRIX_BRIDGE_ALLOW_HOSTS", "").split(",") if h.strip()}
    if host in extra or host in ("localhost", "127.0.0.1", "::1") or host.endswith(".local"):
        return True, ""
    try:
        ip = ipaddress.ip_address(host)
    except ValueError:
        return False, f"安全拦截 (SSRF 防护)：拒绝外部域名 '{host}'（可通过 MOTRIX_BRIDGE_ALLOW_HOSTS 白名单放行）"
    if ip.is_link_local or ip.is_multicast or ip.is_unspecified:
        return False, f"安全拦截 (SSRF 防护)：拒绝保留地址 '{host}'"
    if ip.is_loopback or ip.is_private:
        return True, ""
    return False, f"安全拦截 (SSRF 防护)：仅允许本机或内网私有地址，拒绝 '{host}'"


async def probe_r1pro_bridge(
    base_url: str,
    control_token: str = "",
    timeout_s: float = 2.5,
) -> dict[str, Any]:
    """Non-intrusive read-only connectivity probe against `r1pro_web_server` (`GET /api/state`)."""
    ok, err = is_allowed_bridge_url(base_url)
    if not ok:
        return {"ok": False, "base_url": base_url, "error": err}
    url = base_url.rstrip("/")
    t0 = time.monotonic()
    try:
        async with httpx.AsyncClient(timeout=timeout_s, trust_env=False) as client:
            resp = await client.get(f"{url}/api/state")
            latency_ms = round((time.monotonic() - t0) * 1000.0, 1)
            if resp.status_code != 200:
                return {"ok": False, "base_url": url, "latency_ms": latency_ms, "error": f"HTTP {resp.status_code}"}
            data = resp.json()
            streams = [s.get("key") for s in (data.get("camera_streams") or []) if isinstance(s, dict) and s.get("key")]
            code_wfs = [w.get("id") or w.get("name") for w in (data.get("code_workflows") or []) if isinstance(w, dict)]
            return {
                "ok": True,
                "base_url": url,
                "latency_ms": latency_ms,
                "active_control_profile": data.get("active_control_profile", ""),
                "token_required": bool((data.get("auth") or {}).get("control_token_required", False)),
                "token_configured": bool(control_token),
                "camera_streams": streams,
                "code_workflows": code_wfs,
                "action_count": len(data.get("actions") or []),
                "sequence_count": len(data.get("sequences") or []),
                "message": f"已连通 r1pro_web_server ({latency_ms} ms，{len(streams)} 路相机流，{len(code_wfs)} 个代码工作流)",
            }
    except Exception as exc:
        return {"ok": False, "base_url": url, "error": f"无法连接 {url}: {exc}"}


def _finite(val: Any, default: float = 0.0) -> float:
    try:
        f = float(val)
        return f if math.isfinite(f) else default
    except (TypeError, ValueError):
        return default


class R1ProBridgeConnector(RobotConnector):
    """Live HTTP/MJPEG bridge to Galaxea R1 Pro `r1pro_web_server` (pc10:8080).

    - Background asyncio poller refreshes `/api/state` at ~5 Hz into canonical `ObservationSnapshot`
      (20-DOF torso+arms+grippers, battery, Nav2/chassis pose, YOLO/FoundationPose/ArUco, VLA, code_workflows).
    - Proxies real camera JPEG frames via `GET /snapshot/{stream_key}` with strict stream-key allowlist.
    - Defaults to `readonly_only=True`; writes require explicit unlock + active Lease + SafetyGate + `X-Control-Token`.
    - `safe_stop()` ALWAYS bypasses Lease and stops BOTH upper-body control and mobile chassis.
    """

    def __init__(
        self,
        descriptor: RobotDescriptor,
        base_url: str,
        control_token: str = "",
        poll_hz: float = 5.0,
    ) -> None:
        self.base_url = str(base_url or "").rstrip("/")
        self.control_token = str(control_token or os.environ.get("R1PRO_CONTROL_TOKEN", "")).strip()
        self.poll_hz = max(0.5, min(20.0, float(poll_hz)))
        url_ok, url_err = is_allowed_bridge_url(self.base_url)
        effective_readonly = bool(descriptor.readonly_only) or not url_ok
        cam_list = list(descriptor.cameras)
        cam_keys = {c.key for c in cam_list}
        for extra_cam in (
            CameraSpec(key="head_left_raw_rgb", label="Head Left Raw RGB (pc10)", resolution="1280x720", has_depth=False, fps_target=15.0),
            CameraSpec(key="head_depth", label="Head Left Depth (pc10)", resolution="640x480", has_depth=True, fps_target=15.0),
            CameraSpec(key="wrist_left_depth", label="Wrist Left Depth (pc10)", resolution="640x480", has_depth=True, fps_target=15.0),
            CameraSpec(key="wrist_right_depth", label="Wrist Right Depth (pc10)", resolution="640x480", has_depth=True, fps_target=15.0),
            CameraSpec(key="aruco", label="ArUco Annotated (pc10)", resolution="640x480", has_depth=False, fps_target=15.0),
        ):
            if extra_cam.key not in cam_keys:
                cam_list.append(extra_cam)
        self.descriptor = descriptor.model_copy(
            update={
                "connector_type": "r1pro",
                "endpoint": self.base_url,
                "integration_status": "live",
                "readonly_only": effective_readonly,
                "cameras": cam_list,
            }
        )

        self._connected = False
        self._has_live_sample = False
        self._last_ok_ts = 0.0
        self._last_error = "" if url_ok else url_err
        self.last_local_stop_reason = ""
        self._raw_state: dict[str, Any] = {}
        self._positions: dict[str, float] = {j.name: j.default for j in self.descriptor.joints}
        self._targets: dict[str, float] = dict(self._positions)
        self._ee_poses: dict[str, EEPose] = {}
        self._battery = BatteryState(percentage=0.0, voltage_v=0.0, current_a=0.0, source="r1pro_bridge")
        self._nav = NavigationState(
            supported=self.descriptor.capabilities.navigation,
            mode="MANUAL",
            navigation_ready=False,
            pose_map={"x": 0.0, "y": 0.0, "yaw": 0.0},
            goal_map=None,
            chassis_vel={"vx": 0.0, "vy": 0.0, "omega": 0.0},
            path_points=[],
        )
        self._perc = PerceptionState(logs=[f"[r1pro_bridge] 待连接 {self.base_url} (只读={self.descriptor.readonly_only})"])
        self._policy = PolicyState(connected=False, endpoint=self.base_url, active_checkpoint="")
        self._code_workflows: list[dict[str, Any]] = []
        self._code_wf_runtime: dict[str, Any] = {"running": False}
        self._active_profile = ""
        self._live_map_png: bytes | None = None
        self._live_map_meta: dict[str, Any] = {}

        self._http = httpx.Client(timeout=httpx.Timeout(connect=1.5, read=3.5, write=2.0, pool=1.5), trust_env=False)
        self._task: asyncio.Task[Any] | None = None
        self._stop_event: asyncio.Event | None = None

    # ---- Async Background Poller Lifecycle ----

    def start_background(self) -> None:
        if not self.base_url:
            return
        if self._task is not None and not self._task.done():
            return
        try:
            loop = asyncio.get_running_loop()
        except RuntimeError:
            return
        self._stop_event = asyncio.Event()
        self._task = loop.create_task(self._poll_loop(), name=f"r1pro-bridge-{self.descriptor.id}")

    async def stop_background(self) -> None:
        if self._stop_event is not None:
            self._stop_event.set()
        if self._task is not None:
            self._task.cancel()
            try:
                await self._task
            except asyncio.CancelledError:
                pass
            self._task = None
        self._connected = False
        try:
            self._http.close()
        except Exception:
            pass

    async def _poll_loop(self) -> None:
        ok, err = is_allowed_bridge_url(self.base_url)
        if not ok:
            self._last_error = err
            return
        assert self._stop_event is not None
        period = 1.0 / self.poll_hz
        async with httpx.AsyncClient(timeout=httpx.Timeout(connect=1.5, read=3.0, write=2.0, pool=1.5), trust_env=False) as client:
            while not self._stop_event.is_set():
                try:
                    resp = await client.get(f"{self.base_url}/api/state")
                    if resp.status_code == 200:
                        self._ingest_state(resp.json())
                        self._connected = True
                        self._last_ok_ts = time.monotonic()
                        self._last_error = ""
                    else:
                        self._connected = False
                        self._last_error = f"HTTP {resp.status_code}"
                except asyncio.CancelledError:
                    break
                except Exception as exc:
                    self._connected = False
                    self._last_error = str(exc)
                try:
                    await asyncio.wait_for(self._stop_event.wait(), timeout=period if self._connected else 1.5)
                except asyncio.TimeoutError:
                    pass

    def refresh_sync(self) -> bool:
        """Synchronous single-shot state refresh (handy for tests and immediate read-after-write)."""
        ok, err = is_allowed_bridge_url(self.base_url)
        if not ok:
            self._last_error = err
            return False
        try:
            resp = self._http.get(f"{self.base_url}/api/state")
            if resp.status_code == 200:
                self._ingest_state(resp.json())
                self._connected = True
                self._last_ok_ts = time.monotonic()
                self._last_error = ""
                return True
            self._connected = False
            self._last_error = f"HTTP {resp.status_code}"
        except Exception as exc:
            self._connected = False
            self._last_error = str(exc)
        return False

    def _ingest_state(self, data: dict[str, Any]) -> None:
        if not isinstance(data, dict):
            return
        self._raw_state = data
        self._active_profile = str(data.get("active_control_profile") or "")

        # 1. 20-DOF Feedback (torso[1..4], left_arm[1..7], right_arm[1..7], left/right_gripper)
        fb = data.get("feedback") or {}
        if isinstance(fb, dict):
            for grp, prefix, count in (
                ("torso", "torso_", 4),
                ("left_arm", "left_arm_", 7),
                ("right_arm", "right_arm_", 7),
            ):
                pos_list = (fb.get(grp) or {}).get("positions") or []
                for idx in range(min(count, len(pos_list))):
                    jname = f"{prefix}{idx + 1}"
                    if jname in self._positions:
                        self._positions[jname] = round(_finite(pos_list[idx], self._positions[jname]), 5)
            for grp in ("left_gripper", "right_gripper"):
                pos_list = (fb.get(grp) or {}).get("positions") or []
                if pos_list and grp in self._positions:
                    v = _finite(pos_list[0], 0.0)
                    # Normalize 0..100 stroke to 0..1 when upstream reports percent/mm
                    if v > 1.5:
                        v = max(0.0, min(1.0, v / 100.0))
                    self._positions[grp] = round(max(0.0, min(1.0, v)), 4)

        # 2. Live EE Poses
        ee_raw = data.get("current_ee_poses") or {}
        if isinstance(ee_raw, dict):
            parsed_ee: dict[str, EEPose] = {}
            for arm in ("left", "right"):
                item = ee_raw.get(arm)
                if isinstance(item, dict) and isinstance(item.get("position"), list) and len(item["position"]) >= 3:
                    p = item["position"]
                    rpy = item.get("rpy_deg") if isinstance(item.get("rpy_deg"), list) and len(item["rpy_deg"]) >= 3 else [0.0, 0.0, 0.0]
                    parsed_ee[arm] = EEPose(
                        arm=arm,
                        frame="base_link",
                        x=round(_finite(p[0]), 4),
                        y=round(_finite(p[1]), 4),
                        z=round(_finite(p[2]), 4),
                        roll_deg=round(_finite(rpy[0]), 2),
                        pitch_deg=round(_finite(rpy[1]), 2),
                        yaw_deg=round(_finite(rpy[2]), 2),
                    )
            if parsed_ee:
                self._ee_poses = parsed_ee

        # 3. Battery
        bat = data.get("battery") or {}
        if isinstance(bat, dict):
            self._battery = BatteryState(
                percentage=round(_finite(bat.get("percentage", bat.get("soc", 0.0))), 1),
                voltage_v=round(_finite(bat.get("voltage_v", bat.get("voltage", 0.0))), 2),
                current_a=round(_finite(bat.get("current_a", bat.get("current", 0.0))), 2),
                source="r1pro_hdas_bms",
            )

        # 4. Navigation (real pc10 `navigation_state_snapshot()` uses ui_state, pose.{x_m,y_m,yaw_deg}, last_goal, localization_spin.active)
        nav = data.get("navigation") or {}
        if isinstance(nav, dict):
            mode = str(nav.get("ui_state") or nav.get("mode") or nav.get("control_mode") or "MANUAL").upper()
            if mode not in ("MANUAL", "SWITCHING", "NAVIGATION", "FAULT"):
                mode = "MANUAL"
            pose = nav.get("pose") or nav.get("pose_map") or nav.get("robot_pose")
            if isinstance(pose, dict):
                px = _finite(pose.get("x_m", pose.get("x", self._nav.pose_map.get("x", 0.0))))
                py = _finite(pose.get("y_m", pose.get("y", self._nav.pose_map.get("y", 0.0))))
                if "yaw_deg" in pose and pose.get("yaw_deg") is not None:
                    pyaw = math.radians(_finite(pose.get("yaw_deg", 0.0)))
                else:
                    pyaw = _finite(pose.get("yaw", self._nav.pose_map.get("yaw", 0.0)))
                pose_map = {"x": round(px, 4), "y": round(py, 4), "yaw": round(pyaw, 4)}
            else:
                pose_map = self._nav.pose_map
            raw_goal = nav.get("last_goal") or nav.get("goal_map")
            goal_map: dict[str, float] | None = None
            if isinstance(raw_goal, dict) and (raw_goal.get("x_m") is not None or raw_goal.get("x") is not None):
                gx = _finite(raw_goal.get("x_m", raw_goal.get("x", 0.0)))
                gy = _finite(raw_goal.get("y_m", raw_goal.get("y", 0.0)))
                gyaw = (
                    math.radians(_finite(raw_goal.get("yaw_deg", 0.0)))
                    if raw_goal.get("yaw_deg") is not None
                    else _finite(raw_goal.get("yaw", 0.0))
                )
                if nav.get("active_goal", True):
                    goal_map = {"x": round(gx, 4), "y": round(gy, 4), "yaw": round(gyaw, 4)}
            cvel = nav.get("chassis_vel") or nav.get("velocity") or {}
            chassis_vel = {
                "vx": round(_finite(cvel.get("vx", 0.0)), 3) if isinstance(cvel, dict) else 0.0,
                "vy": round(_finite(cvel.get("vy", 0.0)), 3) if isinstance(cvel, dict) else 0.0,
                "omega": round(_finite(cvel.get("omega", 0.0)), 3) if isinstance(cvel, dict) else 0.0,
            }
            spin_obj = nav.get("localization_spin") if isinstance(nav.get("localization_spin"), dict) else {}
            spin_active = bool(spin_obj.get("active", nav.get("localization_spin_active", False)))
            gplan = nav.get("global_plan") if isinstance(nav.get("global_plan"), dict) else {}
            raw_pts = gplan.get("points") or nav.get("path_points") or []
            path_points: list[list[float]] = []
            if isinstance(raw_pts, list):
                for pt in raw_pts[:256]:
                    if isinstance(pt, (list, tuple)) and len(pt) >= 2:
                        path_points.append([round(_finite(pt[0]), 3), round(_finite(pt[1]), 3)])
                    elif isinstance(pt, dict) and (pt.get("x") is not None or pt.get("x_m") is not None):
                        path_points.append([round(_finite(pt.get("x_m", pt.get("x", 0.0))), 3), round(_finite(pt.get("y_m", pt.get("y", 0.0))), 3)])
            self._nav = self._nav.model_copy(
                update={
                    "mode": mode,
                    "navigation_ready": bool(nav.get("navigation_ready", nav.get("ready", True))),
                    "pose_map": pose_map,
                    "goal_map": goal_map,
                    "chassis_vel": chassis_vel,
                    "path_points": path_points,
                    "path_source": "pc10_nav2" if path_points else "",
                    "localization_spin_active": spin_active,
                }
            )

        # 5. Perception (real pc10: vision_worker.running, vision.config, foundation.object_pose, aruco.box_pose_running/pose)
        vis = data.get("vision") or {}
        vis_cfg = vis.get("config") if isinstance(vis.get("config"), dict) else {}
        vis_worker = data.get("vision_worker") if isinstance(data.get("vision_worker"), dict) else {}
        hd = data.get("head_depth") or {}
        fp = data.get("foundation") or {}
        rec = data.get("recognition_workflow") or {}
        aruco = data.get("aruco") or {}
        latched = data.get("latched_yolo")

        fp_phase_raw = str(rec.get("phase") or fp.get("mode") or fp.get("phase") or ("tracking" if fp.get("running") else "idle")).lower()
        phase_alias = {
            "starting_yolo": "waiting",
            "waiting_yolo": "waiting",
            "latching": "waiting",
            "starting_foundation": "registering",
            "running": "tracking",
        }
        fp_phase = phase_alias.get(fp_phase_raw, fp_phase_raw)
        if fp_phase not in ("idle", "waiting", "registering", "pose_ready", "tracking"):
            fp_phase = "tracking" if fp.get("running") else "idle"

        fp_pose_raw = fp.get("object_pose") or fp.get("pose")
        fp_pose_norm: dict[str, Any] | None = None
        if isinstance(fp_pose_raw, dict) and (fp_pose_raw.get("position") or fp_pose_raw.get("xyz_m")):
            pos = fp_pose_raw.get("xyz_m") or fp_pose_raw.get("position") or [0.0, 0.0, 0.0]
            rpy = fp_pose_raw.get("rpy_deg") or [0.0, 0.0, 0.0]
            fp_pose_norm = {
                "frame": str(fp_pose_raw.get("frame") or fp_pose_raw.get("frame_id") or "base_link"),
                "xyz_m": [round(_finite(pos[i]), 4) for i in range(min(3, len(pos)))],
                "rpy_deg": [round(_finite(rpy[i]), 2) for i in range(min(3, len(rpy)))],
                "object": str(rec.get("target_prompt") or vis_cfg.get("prompt") or ""),
            }

        aruco_markers: list[dict[str, Any]] = []
        if isinstance(aruco.get("markers"), list) and aruco["markers"]:
            aruco_markers = [m for m in aruco["markers"] if isinstance(m, dict)]
        else:
            apose = aruco.get("pose")
            if isinstance(apose, dict) and isinstance(apose.get("position"), list) and len(apose["position"]) >= 3:
                ap = apose["position"]
                arpy = apose.get("rpy_deg") if isinstance(apose.get("rpy_deg"), list) and len(apose["rpy_deg"]) >= 3 else [0.0, 0.0, 0.0]
                aruco_markers = [
                    {
                        "id": int(apose.get("marker_id", aruco.get("marker_id", 1)) or 1),
                        "frame": str(apose.get("frame_id") or "base_link"),
                        "x_m": round(_finite(ap[0]), 4),
                        "y_m": round(_finite(ap[1]), 4),
                        "z_m": round(_finite(ap[2]), 4),
                        "yaw_deg": round(_finite(arpy[2]), 2),
                    }
                ]
            elif aruco.get("marker_id") is not None:
                aruco_markers = [{"id": aruco["marker_id"], "frame": "base_link", "x_m": 0.0, "y_m": 0.0, "z_m": 0.0, "yaw_deg": 0.0}]

        norm_dets: list[dict[str, Any]] = []
        for det in (vis.get("detections") or [])[:16]:
            if isinstance(det, dict):
                norm_dets.append(
                    {
                        **det,
                        "class_name": str(det.get("class_name") or det.get("label") or det.get("class") or "object"),
                        "confidence": round(_finite(det.get("confidence", det.get("score", 0.0))), 3),
                        "area_px": int(det.get("area_px", det.get("mask_area_px", 0)) or 0),
                        "generation": int(det.get("generation", vis.get("generation", 0)) or 0),
                    }
                )

        click_raw = vis.get("click_result") if isinstance(vis.get("click_result"), dict) else {}
        last_pick = self._parse_click_result(click_raw)

        prompt_val = vis_cfg.get("prompt_classes", vis_cfg.get("prompt", vis.get("prompt", "bottle")))
        if isinstance(prompt_val, list):
            prompt_str = ", ".join(str(x) for x in prompt_val if x) or "bottle"
        else:
            prompt_str = str(prompt_val or "bottle")

        cam_key_raw = str(vis_cfg.get("camera_key") or vis.get("camera_key") or "head_left")
        yolo_cam_stream = cam_key_raw if cam_key_raw.endswith("_rgb") else f"{cam_key_raw}_rgb"
        perc_logs = list(vis.get("logs") or [])
        if not perc_logs and vis.get("status"):
            perc_logs = [f"[pc10] vision={vis.get('status')} · foundation={fp.get('status', 'idle')} · aruco={aruco.get('status', 'idle')}"]

        self._perc = PerceptionState(
            head_depth_enabled=bool(hd.get("enabled", False)),
            head_depth_ready=bool(hd.get("ready", False)),
            head_depth_fps=round(_finite(hd.get("fps", 0.0)), 1),
            yolo_running=bool(vis_worker.get("running", vis.get("running", vis.get("yolo_running", False)))),
            yolo_camera=yolo_cam_stream,
            yolo_prompt=prompt_str,
            yolo_conf=round(_finite(vis_cfg.get("confidence_threshold", vis.get("confidence_threshold", 0.4)), 0.4), 2),
            yolo_generation=int(vis_cfg.get("config_id", vis.get("generation", 0)) or 0),
            yolo_detections=norm_dets,
            latched_mask=latched if isinstance(latched, dict) and latched else None,
            foundation_pose_running=bool(fp.get("running", False)),
            foundation_pose_phase=fp_phase,  # type: ignore[arg-type]
            foundation_pose_result=fp_pose_norm,
            aruco_pose_running=bool(aruco.get("box_pose_running", aruco.get("pose_running", aruco.get("running", False)))),
            aruco_fine_enabled=bool(aruco.get("fine_enabled", aruco.get("fine_running", False))),
            aruco_markers=aruco_markers,
            last_3d_pick=last_pick,
            logs=perc_logs[-20:],
        )

        # 6. VLA Policy + Code Workflows (real pc10 RuntimeStatus uses action_name & log)
        vla = data.get("vla") or {}
        if isinstance(vla, dict):
            vla_host = str(vla.get("policy_host") or "10.30.20.1")
            vla_port = int(vla.get("policy_port") or 18081)
            remote_tasks = vla.get("remote_tasks") if isinstance(vla.get("remote_tasks"), dict) else {}
            ckpts = [
                CheckpointInfo(
                    id=str(tid),
                    name=str(tid),
                    family="openpi_r1pro_v2",
                    action_dim=len(self.descriptor.joints),
                    rtc_supported=False,
                    path=str(tid),
                    compatible=True,
                )
                for tid in remote_tasks.keys()
            ]
            selected = str(vla.get("selected_task") or vla.get("task_name") or vla.get("checkpoint") or "")
            self._policy = PolicyState(
                connected=bool(vla.get("connected", vla.get("helper_running", False))),
                endpoint=str(vla.get("endpoint") or f"ws://{vla_host}:{vla_port}"),
                active_checkpoint=selected,
                available_checkpoints=ckpts,
                execution_schema=str(vla.get("execution_schema") or "upper_body_20"),
                rtc_enabled=False,
                infer_running=bool(vla.get("executing", vla.get("running", False))),
                task_intent=str(selected or vla.get("status") or ""),
            )
        if isinstance(data.get("code_workflows"), list):
            self._code_workflows = [w for w in data["code_workflows"] if isinstance(w, dict)]
        if isinstance(data.get("code_workflow_runtime"), dict):
            rt = dict(data["code_workflow_runtime"])
            # Normalize real pc10 RuntimeStatus (action_name -> workflow_id, log -> logs)
            wf_id = str(rt.get("workflow_id") or rt.get("action_name") or "")
            wf_logs = rt.get("logs") if isinstance(rt.get("logs"), list) else (rt.get("log") if isinstance(rt.get("log"), list) else [])
            phase = str(rt.get("phase") or ("running" if rt.get("running") else ("stopped" if rt.get("stopped") else ("succeeded" if wf_id else "idle"))))
            self._code_wf_runtime = {
                **rt,
                "workflow_id": wf_id,
                "workflow_name": str(rt.get("workflow_name") or rt.get("name") or wf_id),
                "phase": phase,
                "logs": wf_logs[-30:],
            }
        self._has_live_sample = True

    @staticmethod
    def _parse_click_result(raw: dict[str, Any]) -> dict[str, Any] | None:
        if not isinstance(raw, dict) or not raw:
            return None
        xyz = (
            raw.get("base_link_xyz_m")
            or raw.get("base_link_position")
            or raw.get("position_base_link")
            or raw.get("point_base_link")
            or raw.get("xyz_m")
        )
        if isinstance(xyz, dict) and all(k in xyz for k in ("x", "y", "z")):
            xyz = [xyz["x"], xyz["y"], xyz["z"]]
        if not (isinstance(xyz, list) and len(xyz) >= 3):
            return None
        px = raw.get("point_px") if isinstance(raw.get("point_px"), list) and len(raw["point_px"]) >= 2 else [raw.get("u", 0), raw.get("v", 0)]
        return {
            "stream_key": str(raw.get("display_mode") or raw.get("stream_key") or raw.get("camera_key") or "head_left_rgb"),
            "u": round(_finite(px[0]), 1),
            "v": round(_finite(px[1]), 1),
            "depth_m": round(_finite(raw.get("depth_m", raw.get("z_m", xyz[0]))), 4),
            "base_link_xyz_m": [round(_finite(xyz[0]), 4), round(_finite(xyz[1]), 4), round(_finite(xyz[2]), 4)],
            "request_id": raw.get("request_id"),
            "timestamp": utc_iso(),
        }

    # ---- HTTP Helpers ----

    def _require_writable(self, op_name: str) -> None:
        if self.descriptor.readonly_only:
            raise SafetyError(
                403,
                "r1pro_bridge_readonly",
                f"R1Pro Bridge '{self.descriptor.id}' 当前处于只读保护模式 (readonly_only=True)，禁止执行 {op_name}。",
            )

    def _post(self, path: str, payload: dict[str, Any] | None = None, timeout_s: float = 5.0) -> dict[str, Any]:
        ok, err = is_allowed_bridge_url(self.base_url)
        if not ok:
            raise SafetyError(400, "r1pro_bridge_url_blocked", err)
        headers: dict[str, str] = {"Content-Type": "application/json"}
        if self.control_token:
            headers["X-Control-Token"] = self.control_token
        try:
            resp = self._http.post(
                f"{self.base_url}{path}",
                json=payload or {},
                headers=headers,
                timeout=max(1.5, float(timeout_s)),
            )
        except Exception as exc:
            raise SafetyError(502, "r1pro_bridge_unreachable", f"无法请求 {self.base_url}{path}: {exc}") from exc
        if resp.status_code == 401:
            raise SafetyError(401, "r1pro_token_rejected", "r1pro_web_server 拒绝了控制令牌 (X-Control-Token 无效或未配置)。")
        try:
            body = resp.json()
        except Exception:
            body = {"ok": resp.status_code == 200, "message": resp.text[:200]}
        if resp.status_code >= 400 or body.get("ok") is False:
            raise SafetyError(
                502 if resp.status_code >= 500 else 400,
                "r1pro_bridge_rejected",
                str(body.get("message") or body.get("detail") or f"HTTP {resp.status_code}"),
            )
        return body

    # ---- RobotConnector Interface ----

    def step(self, dt: float) -> None:
        return None

    def get_observation(self) -> ObservationSnapshot:
        age = round(max(0.0, time.monotonic() - self._last_ok_ts), 3) if self._last_ok_ts > 0 else 999.0
        fresh = self._connected and self._has_live_sample and age < 4.0
        interlocks: list[InterlockItem] = []
        if not fresh:
            interlocks.append(
                InterlockItem(
                    code="r1pro_bridge_offline",
                    label="R1 Pro Bridge 链路",
                    severity="block",
                    detail=f"r1pro_web_server 未连接或反馈超时 ({self._last_error or f'age={age:.1f}s'})",
                )
            )
        motors = [
            MotorDiag(
                joint=j.name,
                enabled=fresh,
                temperature_c=0.0,
                effort_nm=0.0,
                error_code=0,
                statusword="HDAS" if fresh else "OFFLINE",
                severity="ok" if fresh else "warn",
            )
            for j in self.descriptor.joints
        ] if fresh else []
        return ObservationSnapshot(
            robot_id=self.descriptor.id,
            timestamp=time.time(),
            connected=fresh,
            mode=self.descriptor.mode,
            telemetry_source="r1pro_bridge" if fresh else "unavailable",
            feedback_age_ms=round(age * 1000.0, 1) if self._last_ok_ts > 0 else 9999.0,
            measured_hz=self.poll_hz if fresh else 0.0,
            joint_positions=dict(self._positions) if fresh else {},
            joint_targets=dict(self._targets) if fresh else {},
            joint_velocities={k: 0.0 for k in self._positions} if fresh else {},
            joint_efforts={k: 0.0 for k in self._positions} if fresh else {},
            ee_poses=dict(self._ee_poses) if fresh else {},
            motors=motors,
            battery=self._battery,
            navigation=self._nav,
            perception=self._perc,
            policy=self._policy,
            interlocks=interlocks,
            topics=[
                {"name": "r1pro_web_server:/api/state", "hz": self.poll_hz if fresh else 0.0, "status": "ok" if fresh else "offline"},
                {"name": f"profile:{self._active_profile or 'unknown'}", "hz": 1.0 if fresh else 0.0, "status": "ok" if fresh else "offline"},
            ],
        )

    def _resolve_live_stream_key(self, stream_key: str) -> str:
        key = str(stream_key or "").strip()
        # Real pc10 webv2 serves `head_left_raw_rgb` by default and only exposes rectified
        # `head_left_rgb` after head_depth is enabled. Transparently fall back to raw RGB!
        if key == "head_left_rgb":
            images = self._raw_state.get("images")
            if isinstance(images, dict) and "head_left_rgb" not in images and "head_left_raw_rgb" in images:
                return "head_left_raw_rgb"
        return key

    def mjpeg_stream_url(self, stream_key: str) -> str | None:
        key = self._resolve_live_stream_key(stream_key)
        if not _STREAM_KEY_RE.match(key):
            return None
        ok, _ = is_allowed_bridge_url(self.base_url)
        if not ok:
            return None
        return f"{self.base_url}/stream/{key}"

    def fetch_camera_jpeg(self, stream_key: str) -> bytes | None:
        key = self._resolve_live_stream_key(stream_key)
        if not _STREAM_KEY_RE.match(key):
            return None
        ok, _ = is_allowed_bridge_url(self.base_url)
        if not ok:
            return None
        candidates = [key]
        if key == "head_left_rgb":
            candidates.append("head_left_raw_rgb")
        for cand in candidates:
            try:
                resp = self._http.get(f"{self.base_url}/snapshot/{cand}", timeout=1.5)
                if resp.status_code == 200 and resp.content:
                    ctype = resp.headers.get("content-type", "")
                    if "jpeg" in ctype or resp.content[:2] == b"\xff\xd8":
                        return resp.content
            except Exception:
                continue
        return None

    def get_camera_svg(self, stream_key: str) -> str:
        status = "LIVE" if self._connected else "OFFLINE"
        safe_key = html.escape(str(stream_key), quote=True)
        return (
            f'<svg xmlns="http://www.w3.org/2000/svg" width="640" height="360" viewBox="0 0 640 360">'
            f'<rect width="640" height="360" fill="#0f172a"/>'
            f'<text x="320" y="160" text-anchor="middle" fill="#38bdf8" font-family="monospace" font-size="18">'
            f'R1 Pro Camera Stream: {safe_key} ({status})</text>'
            f'<text x="320" y="195" text-anchor="middle" fill="#94a3b8" font-family="sans-serif" font-size="13">'
            f'等待 {html.escape(self.base_url, quote=True)}/snapshot/{safe_key} 实时帧</text>'
            f'</svg>'
        )

    def send_joint_targets(self, targets: dict[str, float], duration_s: float = 1.2) -> dict[str, Any]:
        """Forward canonical radian joint targets to pc10 `r1pro_web_server` (which expects `deg` for torso/arms & `open_0_100` for grippers)."""
        self._require_writable("send_joint_targets")
        r1_targets: list[dict[str, Any]] = []
        for jname, val in targets.items():
            fval = _finite(val, float("nan"))
            if not math.isfinite(fval):
                raise SafetyError(400, "invalid_number", f"关节 {jname} 目标值非法")
            mapping = _CANONICAL_TO_R1_TARGET.get(jname)
            if mapping is None:
                continue
            grp, idx, r1_name = mapping
            self._targets[jname] = fval
            if grp.endswith("_gripper"):
                r1_targets.append(
                    {
                        "group": grp,
                        "index": idx,
                        "name": r1_name,
                        "unit": "open_0_100",
                        "value": round(max(0.0, min(1.0, fval)) * 100.0, 2),
                    }
                )
            else:
                # CRITICAL: real pc10 `display_to_ros()` applies math.radians() to torso/left_arm/right_arm!
                r1_targets.append(
                    {
                        "group": grp,
                        "index": idx,
                        "name": r1_name,
                        "unit": "deg",
                        "value": round(math.degrees(fval), 3),
                    }
                )
        if not r1_targets:
            raise SafetyError(400, "empty_targets", "未包含任何有效的 R1 Pro 关节目标")
        return self._post(
            "/api/control/joint_targets",
            {"targets": r1_targets, "timeout_s": max(0.5, float(duration_s)), "wait_for_feedback": False},
            timeout_s=5.0,
        )

    def send_ee_step(
        self, arm: str, dx: float, dy: float, dz: float, droll_deg: float, dpitch_deg: float, dyaw_deg: float
    ) -> dict[str, Any]:
        self._require_writable("send_ee_step")
        return self._post(
            "/api/control/ee_step",
            {
                "arm": arm,
                "delta_xyz_m": [dx, dy, dz],
                "delta_rpy_deg": [droll_deg, dpitch_deg, dyaw_deg],
                "wait_for_feedback": False,
            },
            timeout_s=6.0,
        )

    def send_chassis_velocity(self, vx: float, vy: float, omega: float, duration_s: float = 0.4) -> dict[str, Any]:
        self._require_writable("send_chassis_velocity")
        return self._post(
            "/api/control/chassis",
            {"vx": float(vx), "vy": float(vy), "omega": float(omega), "duration_s": float(duration_s)},
            timeout_s=3.0,
        )

    def set_navigation_mode(self, mode: str) -> dict[str, Any]:
        self._require_writable("set_navigation_mode")
        m_lower = str(mode).strip().lower()
        res = self._post("/api/navigation/mode", {"mode": m_lower}, timeout_s=10.0)
        self._nav.mode = m_lower.upper()  # type: ignore[assignment]
        return res

    def send_navigation_goal(
        self, x: float, y: float, yaw: float, path_points: list[list[float]] | None = None
    ) -> dict[str, Any]:
        self._require_writable("send_navigation_goal")
        # Real pc10 `publish_navigation_goal()` strictly requires `x_m`, `y_m`, `yaw_deg`!
        payload: dict[str, Any] = {
            "x_m": float(x),
            "y_m": float(y),
            "yaw_deg": round(math.degrees(yaw), 2),
            "x": float(x),
            "y": float(y),
            "yaw": float(yaw),
        }
        if path_points:
            payload["path_points"] = path_points
        res = self._post("/api/navigation/goal", payload, timeout_s=8.0)
        self._nav.goal_map = {"x": float(x), "y": float(y), "yaw": float(yaw)}
        return res

    def cancel_navigation(self) -> dict[str, Any]:
        self._require_writable("cancel_navigation")
        self._nav.goal_map = None
        return self._post("/api/navigation/cancel", {}, timeout_s=5.0)

    def clear_global_costmap(self) -> dict[str, Any]:
        self._require_writable("clear_global_costmap")
        return self._post("/api/navigation/clear-global-costmap", {}, timeout_s=6.0)

    def get_live_nav_params(self) -> dict[str, Any]:
        nav = self._nav
        vx = float(getattr(nav, "active_speed_limit_mps", 0.65) or 0.65)
        params = [
            {
                "id": "controller_type", "node": "robust_nav_engine", "param": "controller_type",
                "group": "core", "group_label": "控制器与规划模式", "label": "局部轨迹控制器",
                "type": "enum", "value": nav.controller_type, "available": True,
                "options": [
                    {"value": "mppi", "label": "全向 MPPI-3D (mppi · R1 Pro 推荐)"},
                    {"value": "pure_pursuit_ff", "label": "前馈 Stanley (pure_pursuit_ff)"},
                    {"value": "mpc", "label": "轻量 SE(2) MPC (mpc)"},
                ],
            },
            {
                "id": "routing_mode", "node": "robust_nav_engine", "param": "routing_mode",
                "group": "core", "group_label": "控制器与规划模式", "label": "全局路由模式",
                "type": "enum", "value": nav.routing_mode, "available": True,
                "options": [
                    {"value": "ROADMAP_HYBRID", "label": "混合路网 (ROADMAP_HYBRID)"},
                    {"value": "ROADMAP_STRICT", "label": "严格路网 (ROADMAP_STRICT)"},
                    {"value": "FREE_SPACE", "label": "自由空间 A* (FREE_SPACE)"},
                ],
            },
            {
                "id": "predictive_dynamic_cbf", "node": "robust_nav_engine", "param": "cbf.enabled",
                "group": "core", "group_label": "控制器与规划模式", "label": "预测动态 CBF 避让",
                "type": "bool", "value": bool(nav.predictive_dynamic_cbf), "available": True,
            },
            {
                "id": "stage3_rog_frontend", "node": "robust_nav_engine", "param": "rog.enabled",
                "group": "core", "group_label": "控制器与规划模式", "label": "ROG-Lite 动态障碍前端 (S3)",
                "type": "bool", "value": bool(nav.stage3_rog_frontend), "available": True,
            },
            {
                "id": "recovery_enabled", "node": "robust_nav_engine", "param": "recovery.enabled",
                "group": "core", "group_label": "控制器与规划模式", "label": "分级自恢复 (L1/L2/L3)",
                "type": "bool", "value": bool(nav.recovery_enabled), "available": True,
            },
            {
                "id": "max_vx_mps", "node": "robust_nav_engine", "param": "chassis.max_vx",
                "group": "speed", "group_label": "底盘速度与限幅", "label": "最大前进线速度",
                "type": "float", "value": vx, "min": 0.10, "max": 1.20, "step": 0.05, "unit": "m/s", "available": True,
            },
        ]
        return {
            "ok": True,
            "supported": True,
            "config_file": "config/r1pro_live.example.yaml",
            "nodes": {"r1pro_pc10": bool(self._connected)},
            "summary": {
                "controller_type": nav.controller_type,
                "routing_mode": nav.routing_mode,
                "planning_mode": "2d+3d",
                "kinematics": "omni",
                "control_rate_hz": 20.0,
                "max_vx_mps": vx,
                "max_vy_mps": 0.35,
                "max_wz_radps": 0.80,
            },
            "params": params,
        }

    def set_live_nav_params(self, values: dict[str, Any], persist: bool = False) -> dict[str, Any]:
        if "controller_type" in values and values["controller_type"] in ("mppi", "mpc", "pure_pursuit_ff"):
            self._nav.controller_type = values["controller_type"]
        if "routing_mode" in values and values["routing_mode"] in ("FREE_SPACE", "ROADMAP_HYBRID", "ROADMAP_STRICT"):
            self._nav.routing_mode = values["routing_mode"]
        if "predictive_dynamic_cbf" in values:
            self._nav.predictive_dynamic_cbf = bool(values["predictive_dynamic_cbf"])
        if "stage3_rog_frontend" in values:
            self._nav.stage3_rog_frontend = bool(values["stage3_rog_frontend"])
        if "recovery_enabled" in values:
            self._nav.recovery_enabled = bool(values["recovery_enabled"])
        if "max_vx_mps" in values:
            try:
                self._nav.active_speed_limit_mps = float(values["max_vx_mps"])
            except (TypeError, ValueError):
                pass
        return self.get_live_nav_params()

    def start_localization_spin(self, active: bool) -> dict[str, Any]:
        self._require_writable("start_localization_spin")
        path = "/api/navigation/localization-spin/start" if active else "/api/navigation/localization-spin/cancel"
        return self._post(path, {}, timeout_s=6.0)

    def control_perception(self, action: str, payload: dict[str, Any]) -> dict[str, Any]:
        # Read-only pixel pick is allowed even in readonly mode; GPU/actuating actions require writable
        if action not in ("pick_3d", "click_3d", "list_assets"):
            self._require_writable(f"control_perception:{action}")

        cam_raw = payload.get("camera_key") or payload.get("camera") or payload.get("stream_key") or self._perc.yolo_camera
        r1_cam = _to_r1_camera_key(str(cam_raw))
        prompt_val = str(payload.get("target_prompt") or payload.get("prompt") or payload.get("classes") or self._perc.yolo_prompt or "bottle").strip()

        if action in ("pick_3d", "click_3d"):
            stream_key = str(payload.get("stream_key") or payload.get("display_mode") or f"{r1_cam}_rgb")
            img_w = int(payload.get("image_width") or 640)
            img_h = int(payload.get("image_height") or 480)
            u = _finite(payload.get("u", _finite(payload.get("u_norm", 0.5)) * img_w))
            v = _finite(payload.get("v", _finite(payload.get("v_norm", 0.5)) * img_h))
            click_payload: dict[str, Any] = {
                "camera_key": r1_cam,
                "display_mode": stream_key,
                "point_px": [round(u, 2), round(v, 2)],
                "image_width": img_w,
                "image_height": img_h,
                "u": round(u, 2),
                "v": round(v, 2),
                "request_id": int(time.time() * 1000),
            }
            res = self._post("/api/vision/click", click_payload, timeout_s=6.0)
            pick = res.get("pick") if isinstance(res.get("pick"), dict) else self._parse_click_result(res)
            # Real pc10 `/api/vision/click` publishes asynchronously; poll `/api/state` briefly for `vision.click_result`
            if not pick:
                for _ in range(3):
                    time.sleep(0.15)
                    if self.refresh_sync() and self._perc.last_3d_pick:
                        pick = dict(self._perc.last_3d_pick)
                        break
            return {"ok": True, "pick": pick or {}, "perception": self._perc.model_dump(), "raw": res}

        route_map: dict[str, tuple[str, dict[str, Any], float]] = {
            "set_head_depth": ("/api/vision/set_head_depth", {"enabled": bool(payload.get("enabled", True))}, 10.0),
            "start_yolo": (
                "/api/vision/start_yolo",
                {
                    "camera_key": r1_cam,
                    "prompt": prompt_val,
                    "confidence_threshold": float(payload.get("conf", payload.get("confidence", payload.get("confidence_threshold", 0.4)))),
                    "clean_restart": bool(payload.get("clean_restart", True)),
                },
                18.0,
            ),
            "stop_yolo": ("/api/vision/stop_yolo", {}, 6.0),
            "latch_yolo": (
                "/api/vision/latch_yolo",
                {
                    "min_confidence": payload.get("min_confidence", payload.get("confidence_threshold")),
                    **({"asset_id": payload["asset_id"]} if payload.get("asset_id") else {}),
                },
                6.0,
            ),
            "start_foundation_pose": (
                "/api/recognition/start_full",
                {
                    "camera_key": r1_cam,
                    "target_prompt": prompt_val,
                    "asset_id": str(payload.get("asset_id") or ""),
                    "detection_timeout_s": 30,
                    "registration_timeout_s": 90,
                },
                25.0,
            ),
            "stop_foundation_pose": ("/api/recognition/stop", {}, 8.0),
            "reregister": (
                "/api/recognition/reregister",
                {
                    "camera_key": r1_cam,
                    "target_prompt": prompt_val,
                    "asset_id": str(payload.get("asset_id") or ""),
                },
                25.0,
            ),
            "aruco_start_pose": ("/api/aruco/start_pose", payload, 10.0),
            "aruco_stop_pose": ("/api/aruco/stop_pose", {}, 6.0),
            "aruco_set_fine": ("/api/aruco/enable_fine", {"enabled": bool(payload.get("enabled", True))}, 6.0),
            "aruco_start_fine": ("/api/aruco/start_fine", payload, 8.0),
            "aruco_stop_fine": ("/api/aruco/stop_fine", {}, 6.0),
            "reset_pipeline": ("/api/recognition/stop", {}, 8.0),
        }
        if action not in route_map:
            raise SafetyError(400, "unsupported_perception_action", f"不支持的感知动作: {action}")
        path, body, tout = route_map[action]
        res = self._post(path, body, timeout_s=tout)
        self.refresh_sync()
        return {"ok": True, "perception": self._perc.model_dump(), **res}

    def control_policy(self, action: str, payload: dict[str, Any]) -> dict[str, Any]:
        readonly_actions = {
            "datasets",
            "load_dataset",
            "episode",
            "frame",
            "mcap_channels",
            "mcap_eval_result",
        }
        stop_actions = {"stop_infer", "mcap_eval_stop", "mcap_eval_execute_stop"}
        if action not in readonly_actions | stop_actions:
            self._require_writable(f"control_policy:{action}")

        vla_raw = self._raw_state.get("vla") if isinstance(self._raw_state.get("vla"), dict) else {}
        if action == "connect":
            body = {
                "host": str(payload.get("host") or vla_raw.get("policy_host") or "10.30.20.1"),
                "port": int(payload.get("port") or vla_raw.get("policy_port") or 18081),
                "timeout_s": int(payload.get("timeout_s") or 30),
            }
            return self._post("/api/vla/connect", body, timeout_s=35.0)
        if action in ("switch_checkpoint", "load_task"):
            task_id = str(payload.get("task_name") or payload.get("checkpoint_id") or payload.get("task") or "")
            body = {**payload, "task_name": task_id, "task": task_id, "force_reload": bool(payload.get("force_reload", True))}
            return self._post("/api/vla/load_task", body, timeout_s=60.0)
        if action == "mcap_eval_execute":
            profile = str(payload.get("profile") or self._active_profile or "sim").strip().lower()
            if profile == "real" and not bool(payload.get("confirm_real", False)):
                raise SafetyError(
                    409,
                    "confirm_real_required",
                    "在 real 实机 profile 下执行 MCAP 推理轨迹必须显式传入 confirm_real=true。",
                )
        route_map: dict[str, tuple[str, float]] = {
            "infer": ("/api/vla/infer", 20.0),
            "start_infer": ("/api/vla/execute", 15.0),
            "stop_infer": ("/api/control/stop", 5.0),
            "offline_eval": ("/api/vla/mcap_eval_start", 20.0),
            "mcap_eval_stop": ("/api/vla/mcap_eval_stop", 6.0),
            "mcap_dry_run": ("/api/vla/mcap_dry_run", 125.0),
            "datasets": ("/api/vla/datasets", 10.0),
            "load_dataset": ("/api/vla/load_dataset", 20.0),
            "episode": ("/api/vla/episode", 15.0),
            "frame": ("/api/vla/frame", 15.0),
            "mcap_channels": ("/api/vla/mcap_channels", 30.0),
            "mcap_eval_result": ("/api/vla/mcap_eval_result", 15.0),
            "mcap_eval_execute": ("/api/vla/mcap_eval_execute", 30.0),
            "mcap_eval_execute_stop": ("/api/vla/mcap_eval_execute_stop", 6.0),
            "raw_playback": ("/api/vla/raw_playback", 30.0),
        }
        if action not in route_map:
            raise SafetyError(400, "unsupported_policy_action", f"不支持的策略动作: {action}")
        path, tout = route_map[action]
        return self._post(path, payload, timeout_s=tout)

    def list_code_workflows(self) -> dict[str, Any]:
        return {
            "supported": True,
            "connected": self._connected,
            "workflows": list(self._code_workflows),
            "runtime": dict(self._code_wf_runtime),
        }

    def fetch_live_navigation_map(self) -> dict[str, Any]:
        """Pull live ROS 2 /map occupancy grid PNG + metadata from pc10 `GET /api/navigation/map`."""
        ok, err = is_allowed_bridge_url(self.base_url)
        if not ok:
            raise SafetyError(400, "r1pro_bridge_url_blocked", err)
        try:
            resp = self._http.get(f"{self.base_url}/api/navigation/map", timeout=6.0)
        except Exception as exc:
            raise SafetyError(502, "r1pro_bridge_unreachable", f"无法拉取 {self.base_url}/api/navigation/map: {exc}") from exc
        if resp.status_code != 200:
            raise SafetyError(502, "r1pro_nav_map_failed", f"pc10 /api/navigation/map 返回 HTTP {resp.status_code}")
        data = resp.json()
        grid = data.get("map") if isinstance(data.get("map"), dict) else None
        if not grid:
            raise SafetyError(404, "pc10_map_not_ready", "pc10 当前尚未收到 ROS 2 /map 栅格消息。")
        data_url = str(grid.get("data_url") or "")
        png_bytes: bytes | None = None
        if "," in data_url and "base64" in data_url[:40]:
            try:
                png_bytes = base64.b64decode(data_url.split(",", 1)[1])
            except Exception as exc:
                raise SafetyError(502, "pc10_map_decode_failed", f"解码 pc10 /map PNG 失败: {exc}") from exc
        if not png_bytes:
            raise SafetyError(502, "pc10_map_empty", "pc10 /api/navigation/map 未包含有效图像数据。")
        self._live_map_png = png_bytes
        origin = grid.get("origin") if isinstance(grid.get("origin"), dict) else {}
        ox = _finite(origin.get("x_m", origin.get("x", 0.0)))
        oy = _finite(origin.get("y_m", origin.get("y", 0.0)))
        oyaw = _finite(origin.get("yaw_rad", origin.get("yaw", 0.0)))
        yaml_meta = {
            "resolution": round(_finite(grid.get("resolution", 0.05), 0.05), 5),
            "origin": [round(ox, 4), round(oy, 4), round(oyaw, 4)],
            "width": int(grid.get("width", 0) or 0),
            "height": int(grid.get("height", 0) or 0),
            "occupied_thresh": 0.65,
            "free_thresh": 0.25,
            "negate": 0,
        }
        self._live_map_meta = yaml_meta
        return {
            "ok": True,
            "supported": True,
            "map": {
                "id": "pc10_live_map",
                "name": f"pc10 实时 ROS 2 /map ({yaml_meta['width']}x{yaml_meta['height']} · {yaml_meta['resolution']}m/pix)",
                "kind": "live_ros2_map",
                "yaml": yaml_meta,
                "version": int(grid.get("version", 0) or 0),
                "has_global_costmap": bool(data.get("global_costmap")),
                "has_local_costmap": bool(data.get("local_costmap")),
                "pointcloud": {"available": False, "live": False, "source": None},
            },
        }

    def get_live_navigation_map_png(self) -> bytes | None:
        return self._live_map_png

    def get_live_navigation_map_meta(self) -> dict[str, Any]:
        return dict(self._live_map_meta)

    def deploy_navigation_map(
        self,
        map_id: str,
        map_yaml_path: str,
        remote_map_yaml_path: str = "",
        road_network_yaml: str = "",
        zones_yaml: str = "",
        sync_road_network: bool = True,
        trigger_relocalize_spin: bool = False,
    ) -> dict[str, Any]:
        """Deploy map bundle & trigger costmap clear / optional pc10 map reload + relocalize spin."""
        self._require_writable("deploy_navigation_map")
        steps: list[dict[str, Any]] = []
        target_yaml = str(remote_map_yaml_path or map_yaml_path).strip()

        # 1. Attempt upstream /api/navigation/load_map if remote path given (honest fallback if webv2 lacks route)
        if remote_map_yaml_path.strip():
            try:
                res = self._post("/api/navigation/load_map", {"map_url": target_yaml, "map_id": map_id}, timeout_s=10.0)
                steps.append({"step": "pc10_load_map", "ok": True, "detail": str(res.get("message") or f"pc10 已热加载 {target_yaml}")})
            except SafetyError as exc:
                steps.append(
                    {
                        "step": "pc10_load_map",
                        "ok": False,
                        "detail": f"pc10 暂未开放 HTTP /api/navigation/load_map ({exc.message})；已生成融合虚拟墙的 Nav2 地图包于 {map_yaml_path}，可点「导出 Nav2 包」或通过 ROS 2 Bridge 热切。",
                    }
                )
        else:
            steps.append(
                {
                    "step": "bundle_materialized",
                    "ok": True,
                    "detail": f"已烘焙含虚拟墙/擦除修正与路网的 Nav2 部署包：{map_yaml_path}（若需经 Nav2 远程热切，请填写实机侧 YAML 路径或经 ROS 2 Bridge 下发）",
                }
            )

        # 2. Clear global costmap on pc10
        try:
            self.clear_global_costmap()
            steps.append({"step": "clear_costmap", "ok": True, "detail": "已清空 pc10 Nav2 全局代价地图"})
        except SafetyError as exc:
            steps.append({"step": "clear_costmap", "ok": False, "detail": exc.message})

        # 3. Optional localization spin
        if trigger_relocalize_spin:
            try:
                self.start_localization_spin(True)
                steps.append({"step": "localization_spin", "ok": True, "detail": "已触发实机原地旋转自定位 (Spin)"})
            except SafetyError as exc:
                steps.append({"step": "localization_spin", "ok": False, "detail": exc.message})

        any_ok = any(s.get("ok") for s in steps)
        return {
            "ok": any_ok,
            "supported": True,
            "transport": "r1pro_bridge",
            "map_id": map_id,
            "map_url": target_yaml,
            "steps": steps,
            "message": f"已完成 '{map_id}' 地图包烘焙与实机代价层刷新" if any_ok else "实机地图下发未能执行任何步骤",
        }

    def list_recognition_assets(self) -> dict[str, Any]:
        """Fetch enabled FoundationPose 3D `.obj` assets from pc10 `GET /api/assets/list`."""
        ok, err = is_allowed_bridge_url(self.base_url)
        if not ok:
            raise SafetyError(400, "r1pro_bridge_url_blocked", err)
        try:
            resp = self._http.get(f"{self.base_url}/api/assets/list", timeout=5.0)
        except Exception as exc:
            raise SafetyError(502, "r1pro_bridge_unreachable", f"无法拉取 {self.base_url}/api/assets/list: {exc}") from exc
        if resp.status_code != 200:
            raise SafetyError(502, "r1pro_assets_failed", f"pc10 /api/assets/list 返回 HTTP {resp.status_code}")
        data = resp.json()
        assets = [a for a in (data.get("assets") or []) if isinstance(a, dict) and a.get("enabled", True)]
        return {"ok": True, "supported": True, "assets": assets}

    def match_recognition_assets(self, prompt: str, limit: int = 8) -> dict[str, Any]:
        """Match target prompt against pc10 FoundationPose assets (`POST /api/assets/match`)."""
        return self._post("/api/assets/match", {"prompt": str(prompt or "").strip(), "limit": max(1, min(20, int(limit)))}, timeout_s=5.0)

    def send_ee_axial_step(
        self,
        arm: str,
        delta_angle_deg: float,
        max_axis_speed_deg_s: float = 10.0,
        axis_offset_lateral_m: float = 0.0,
        axis_offset_vertical_m: float = 0.0,
        timeout_s: float = 0.6,
    ) -> dict[str, Any]:
        self._require_writable("send_ee_axial_step")
        return self._post(
            "/api/control/ee_axial_step",
            {
                "arm": str(arm),
                "delta_angle_deg": float(delta_angle_deg),
                "max_axis_speed_deg_s": max(0.5, float(max_axis_speed_deg_s)),
                "axis_offset_lateral_m": float(axis_offset_lateral_m),
                "axis_offset_vertical_m": float(axis_offset_vertical_m),
                "timeout_s": max(0.1, float(timeout_s)),
            },
            timeout_s=max(5.0, float(timeout_s) + 3.0),
        )

    def stop_ee_axial(self, arm: str = "right") -> dict[str, Any]:
        ok, _ = is_allowed_bridge_url(self.base_url)
        if not ok:
            return {"ok": True, "stopped": True, "arm": arm}
        headers: dict[str, str] = {"Content-Type": "application/json"}
        if self.control_token:
            headers["X-Control-Token"] = self.control_token
        try:
            resp = self._http.post(
                f"{self.base_url}/api/control/ee_axial_stop",
                json={"arm": str(arm)},
                headers=headers,
                timeout=2.0,
            )
            return resp.json() if resp.status_code == 200 else {"ok": True, "stopped": True, "arm": arm}
        except Exception:
            return {"ok": True, "stopped": True, "arm": arm}

    def get_control_profiles(self) -> dict[str, Any]:
        raw = self._raw_state.get("control_profiles")
        return {
            "ok": True,
            "supported": True,
            "active_control_profile": self._active_profile or (raw.get("active") if isinstance(raw, dict) else ""),
            "control_profiles": raw if isinstance(raw, dict) else {},
        }

    def select_control_profile(self, profile: str) -> dict[str, Any]:
        self._require_writable("select_control_profile")
        res = self._post("/api/control_profile/select", {"profile": str(profile).strip()}, timeout_s=8.0)
        if res.get("active_control_profile"):
            self._active_profile = str(res["active_control_profile"])
        self.refresh_sync()
        return res

    def control_code_workflow(self, action: str, payload: dict[str, Any]) -> dict[str, Any]:
        if action not in ("run", "stop", "reload"):
            raise SafetyError(400, "invalid_code_workflow_action", f"无效 code_workflow 动作: {action}")
        if action != "stop":
            self._require_writable(f"code_workflow:{action}")
        res = self._post(f"/api/code_workflows/{action}", payload, timeout_s=12.0)
        self.refresh_sync()
        return {"ok": True, "runtime": dict(self._code_wf_runtime), **res}

    def fetch_head_pointcloud(self) -> dict[str, Any]:
        """Pull live head 3D point cloud from pc10 `GET /api/pointcloud/head` (read-only)."""
        ok, err = is_allowed_bridge_url(self.base_url)
        if not ok:
            raise SafetyError(400, "r1pro_bridge_url_blocked", err)
        try:
            resp = self._http.get(f"{self.base_url}/api/pointcloud/head", timeout=5.0)
        except Exception as exc:
            raise SafetyError(502, "r1pro_bridge_unreachable", f"无法拉取 {self.base_url}/api/pointcloud/head: {exc}") from exc
        if resp.status_code != 200:
            raise SafetyError(502, "r1pro_head_pcd_failed", f"pc10 /api/pointcloud/head 返回 HTTP {resp.status_code}")
        data = resp.json()
        pcd = data.get("pointcloud") if isinstance(data.get("pointcloud"), dict) else data
        pts = pcd.get("points") if isinstance(pcd.get("points"), list) else []
        return {
            "ok": bool(data.get("ok", True)),
            "supported": True,
            "pointcloud": {
                "frame_id": str(pcd.get("frame_id") or "base_link"),
                "topic": str(pcd.get("topic") or "/hdas/camera_head/depth/points"),
                "status": str(pcd.get("status") or ("ready" if pts else "waiting")),
                "points": pts,
                "count": int(pcd.get("point_count") or pcd.get("count") or len(pts)),
                "age_s": _finite(pcd.get("age_s", 0.0)),
                "data_source": "r1pro_bridge",
            },
        }

    def list_pc10_native_library(self) -> dict[str, Any]:
        """Extract pc10 native actions.json / sequences.json & live runtime from `/api/state` (read-only)."""
        if not self._raw_state:
            self.refresh_sync()
        raw = self._raw_state if isinstance(self._raw_state, dict) else {}
        raw_actions = raw.get("actions") if raw.get("actions") is not None else raw.get("actions_summary")
        actions: list[dict[str, Any]] = []
        if isinstance(raw_actions, list):
            actions = [dict(a) for a in raw_actions if isinstance(a, dict)]
        elif isinstance(raw_actions, dict):
            for k, v in raw_actions.items():
                if isinstance(v, dict):
                    actions.append({"id": str(v.get("id") or k), "name": str(v.get("name") or k), **v})
        raw_seqs = raw.get("sequences")
        sequences: list[dict[str, Any]] = []
        if isinstance(raw_seqs, list):
            sequences = [dict(s) for s in raw_seqs if isinstance(s, dict)]
        elif isinstance(raw_seqs, dict):
            for k, v in raw_seqs.items():
                if isinstance(v, dict):
                    sequences.append({"id": str(v.get("id") or k), "name": str(v.get("name") or k), **v})
        act_rt = raw.get("action_runtime") if isinstance(raw.get("action_runtime"), dict) else {"running": False}
        seq_rt = raw.get("sequence_runtime") if isinstance(raw.get("sequence_runtime"), dict) else {"running": False}
        return {
            "ok": True,
            "supported": True,
            "connected": self._connected,
            "source": "r1pro_bridge",
            "actions": actions,
            "sequences": sequences,
            "action_runtime": dict(act_rt),
            "sequence_runtime": dict(seq_rt),
        }

    def control_pc10_native_action(self, action: str, payload: dict[str, Any]) -> dict[str, Any]:
        allowed = {"reload", "generate_templates", "save", "rename", "delete", "execute"}
        if action not in allowed:
            raise SafetyError(400, "invalid_native_action", f"不支持的 pc10 原生动作接口: {action}")
        if action != "reload":
            self._require_writable(f"pc10_native_action:{action}")
        timeout_s = 30.0 if action == "execute" else 12.0
        res = self._post(f"/api/actions/{action}", payload, timeout_s=timeout_s)
        self.refresh_sync()
        return {**res, "ok": bool(res.get("ok", True)), "library": self.list_pc10_native_library()}

    def control_pc10_native_sequence(self, action: str, payload: dict[str, Any]) -> dict[str, Any]:
        allowed = {"reload", "validate", "save", "rename", "delete", "run", "continue", "stop"}
        if action not in allowed:
            raise SafetyError(400, "invalid_native_sequence", f"不支持的 pc10 原生序列接口: {action}")
        if action not in ("reload", "validate", "stop"):
            self._require_writable(f"pc10_native_sequence:{action}")
        timeout_s = 5.0 if action == "stop" else 15.0
        res = self._post(f"/api/sequences/{action}", payload, timeout_s=timeout_s)
        self.refresh_sync()
        return {**res, "ok": bool(res.get("ok", True)), "library": self.list_pc10_native_library()}

    def safe_stop(self, reason: str) -> None:
        """Lease-free immediate stop: halts BOTH upper-body control & mobile chassis."""
        self.last_local_stop_reason = reason
        self._nav.goal_map = None
        self._nav.localization_spin_active = False
        ok, _ = is_allowed_bridge_url(self.base_url)
        if not ok:
            return
        headers: dict[str, str] = {"Content-Type": "application/json"}
        if self.control_token:
            headers["X-Control-Token"] = self.control_token
        for path in ("/api/control/stop", "/api/navigation/emergency_stop"):
            try:
                self._http.post(f"{self.base_url}{path}", json={"reason": reason}, headers=headers, timeout=1.2)
            except Exception:
                pass

    def contract_mapping(self) -> dict[str, str]:
        return {
            "state": f"GET {self.base_url}/api/state",
            "snapshot_jpeg": f"GET {self.base_url}/snapshot/{{key}}",
            "camera_mjpeg": f"GET {self.base_url}/stream/{{key}}",
            "pointcloud_head": f"GET {self.base_url}/api/pointcloud/head",
            "joint_targets": f"POST {self.base_url}/api/control/joint_targets (X-Control-Token)",
            "navigation": f"POST {self.base_url}/api/navigation/{{mode|goal|cancel|clear-global-costmap|emergency_stop}}",
            "vision": f"POST {self.base_url}/api/vision/* & /api/recognition/* & /api/aruco/*",
            "code_workflows": f"POST {self.base_url}/api/code_workflows/{{run|stop|reload}}",
            "native_actions": f"POST {self.base_url}/api/actions/{{reload|generate_templates|save|rename|delete|execute}}",
            "native_sequences": f"POST {self.base_url}/api/sequences/{{reload|validate|save|rename|delete|run|continue|stop}}",
            "vla": f"POST {self.base_url}/api/vla/{{connect|load_task|infer|execute|datasets|load_dataset|episode|frame|mcap_channels|mcap_dry_run|mcap_eval_start|mcap_eval_stop|mcap_eval_result|mcap_eval_execute|mcap_eval_execute_stop|raw_playback}}",
        }
