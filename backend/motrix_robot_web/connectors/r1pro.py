"""Production transition bridge to Galaxea R1 Pro `r1pro_web_server` (e.g. pc10:8080).

Turns the legacy `r1pro_web_control` server into a headless backend capability provider
(20-DOF HDAS motion + 100Hz resident control, 4-camera real JPEG/MJPEG streams,
head stereo depth + 3D click backprojection, YOLO/FoundationPose/ArUco GPU workers,
12 Python `code_workflows`, and VLA/MCAP helper) while enforcing Motphys Robot Web's
dual-layer authority, Lease, 3s heartbeat watchdog, and lease-free E-Stop.
"""

from __future__ import annotations

import asyncio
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
    EEPose,
    InterlockItem,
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
        async with httpx.AsyncClient(timeout=timeout_s) as client:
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
        self.descriptor = descriptor.model_copy(
            update={
                "connector_type": "r1pro",
                "endpoint": self.base_url,
                "integration_status": "live",
                "readonly_only": effective_readonly,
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

        self._http = httpx.Client(timeout=httpx.Timeout(connect=1.5, read=3.5, write=2.0, pool=1.5))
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
        async with httpx.AsyncClient(timeout=httpx.Timeout(connect=1.5, read=2.5, write=2.0, pool=1.5)) as client:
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

        # 4. Navigation
        nav = data.get("navigation") or {}
        if isinstance(nav, dict):
            mode = str(nav.get("mode") or nav.get("control_mode") or "MANUAL").upper()
            if mode not in ("MANUAL", "SWITCHING", "NAVIGATION", "FAULT"):
                mode = "MANUAL"
            pose = nav.get("pose_map") or nav.get("robot_pose") or self._nav.pose_map
            if isinstance(pose, dict):
                pose_map = {
                    "x": round(_finite(pose.get("x", 0.0)), 4),
                    "y": round(_finite(pose.get("y", 0.0)), 4),
                    "yaw": round(_finite(pose.get("yaw", 0.0)), 4),
                }
            else:
                pose_map = self._nav.pose_map
            cvel = nav.get("chassis_vel") or nav.get("velocity") or {}
            chassis_vel = {
                "vx": round(_finite(cvel.get("vx", 0.0)), 3) if isinstance(cvel, dict) else 0.0,
                "vy": round(_finite(cvel.get("vy", 0.0)), 3) if isinstance(cvel, dict) else 0.0,
                "omega": round(_finite(cvel.get("omega", 0.0)), 3) if isinstance(cvel, dict) else 0.0,
            }
            self._nav = self._nav.model_copy(
                update={
                    "mode": mode,
                    "navigation_ready": bool(nav.get("ready", nav.get("navigation_ready", True))),
                    "pose_map": pose_map,
                    "goal_map": nav.get("goal_map") if isinstance(nav.get("goal_map"), dict) else None,
                    "chassis_vel": chassis_vel,
                    "localization_spin_active": bool(nav.get("localization_spin_active", False)),
                }
            )

        # 5. Perception (Head Depth, YOLO, Latched Mask, FoundationPose, ArUco)
        vis = data.get("vision") or {}
        hd = data.get("head_depth") or {}
        fp = data.get("foundation") or {}
        rec = data.get("recognition_workflow") or {}
        aruco = data.get("aruco") or {}
        latched = data.get("latched_yolo")
        fp_phase = str(rec.get("phase") or fp.get("phase") or ("tracking" if fp.get("running") else "idle")).lower()
        if fp_phase not in ("idle", "waiting", "registering", "pose_ready", "tracking"):
            fp_phase = "tracking" if fp.get("running") else "idle"
        aruco_markers: list[dict[str, Any]] = []
        if isinstance(aruco.get("markers"), list):
            aruco_markers = [m for m in aruco["markers"] if isinstance(m, dict)]
        elif aruco.get("marker_id") is not None:
            aruco_markers = [{"id": aruco["marker_id"], "detected": bool(aruco.get("detected", True))}]
        self._perc = PerceptionState(
            head_depth_enabled=bool(hd.get("enabled", False)),
            head_depth_ready=bool(hd.get("ready", False)),
            head_depth_fps=round(_finite(hd.get("fps", 0.0)), 1),
            yolo_running=bool(vis.get("running", vis.get("yolo_running", False))),
            yolo_camera=str(vis.get("camera_key") or "head_left_rgb"),
            yolo_prompt=str(vis.get("prompt") or "bottle"),
            yolo_conf=round(_finite(vis.get("confidence_threshold", 0.4), 0.4), 2),
            yolo_generation=int(vis.get("generation", 0) or 0),
            yolo_detections=list(vis.get("detections") or []),
            latched_mask=latched if isinstance(latched, dict) and latched else None,
            foundation_pose_running=bool(fp.get("running", False)),
            foundation_pose_phase=fp_phase,  # type: ignore[arg-type]
            foundation_pose_result=fp.get("pose") if isinstance(fp.get("pose"), dict) else None,
            aruco_pose_running=bool(aruco.get("pose_running", aruco.get("running", False))),
            aruco_fine_enabled=bool(aruco.get("fine_enabled", False)),
            aruco_markers=aruco_markers,
            logs=list(vis.get("logs") or [])[-20:],
        )

        # 6. VLA Policy + Code Workflows
        vla = data.get("vla") or {}
        if isinstance(vla, dict):
            self._policy = PolicyState(
                connected=bool(vla.get("connected", False)),
                endpoint=str(vla.get("endpoint") or self.base_url),
                active_checkpoint=str(vla.get("task_name") or vla.get("checkpoint") or ""),
                infer_running=bool(vla.get("executing", vla.get("running", False))),
                task_intent=str(vla.get("task_name") or vla.get("status") or ""),
            )
        if isinstance(data.get("code_workflows"), list):
            self._code_workflows = [w for w in data["code_workflows"] if isinstance(w, dict)]
        if isinstance(data.get("code_workflow_runtime"), dict):
            self._code_wf_runtime = dict(data["code_workflow_runtime"])
        self._has_live_sample = True

    # ---- HTTP Helpers ----

    def _require_writable(self, op_name: str) -> None:
        if self.descriptor.readonly_only:
            raise SafetyError(
                403,
                "r1pro_bridge_readonly",
                f"R1Pro Bridge '{self.descriptor.id}' 当前处于只读保护模式 (readonly_only=True)，禁止执行 {op_name}。",
            )

    def _post(self, path: str, payload: dict[str, Any] | None = None) -> dict[str, Any]:
        ok, err = is_allowed_bridge_url(self.base_url)
        if not ok:
            raise SafetyError(400, "r1pro_bridge_url_blocked", err)
        headers: dict[str, str] = {"Content-Type": "application/json"}
        if self.control_token:
            headers["X-Control-Token"] = self.control_token
        try:
            resp = self._http.post(f"{self.base_url}{path}", json=payload or {}, headers=headers)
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

    def mjpeg_stream_url(self, stream_key: str) -> str | None:
        key = str(stream_key or "").strip()
        if not _STREAM_KEY_RE.match(key):
            return None
        ok, _ = is_allowed_bridge_url(self.base_url)
        if not ok:
            return None
        return f"{self.base_url}/stream/{key}"

    def fetch_camera_jpeg(self, stream_key: str) -> bytes | None:
        key = str(stream_key or "").strip()
        if not _STREAM_KEY_RE.match(key):
            return None
        ok, _ = is_allowed_bridge_url(self.base_url)
        if not ok:
            return None
        try:
            resp = self._http.get(f"{self.base_url}/snapshot/{key}", timeout=1.5)
            if resp.status_code == 200 and resp.content:
                ctype = resp.headers.get("content-type", "")
                if "jpeg" in ctype or resp.content[:2] == b"\xff\xd8":
                    return resp.content
        except Exception:
            return None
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
                r1_targets.append({"group": grp, "index": idx, "name": r1_name, "unit": "open_0_100", "value": round(max(0.0, min(1.0, fval)) * 100.0, 2)})
            else:
                r1_targets.append({"group": grp, "index": idx, "name": r1_name, "unit": "rad", "value": round(fval, 5)})
        if not r1_targets:
            raise SafetyError(400, "empty_targets", "未包含任何有效的 R1 Pro 关节目标")
        return self._post("/api/control/joint_targets", {"targets": r1_targets, "timeout_s": max(0.5, float(duration_s))})

    def send_ee_step(
        self, arm: str, dx: float, dy: float, dz: float, droll_deg: float, dpitch_deg: float, dyaw_deg: float
    ) -> dict[str, Any]:
        self._require_writable("send_ee_step")
        return self._post(
            "/api/control/ee_step",
            {"arm": arm, "delta_xyz_m": [dx, dy, dz], "delta_rpy_deg": [droll_deg, dpitch_deg, dyaw_deg]},
        )

    def send_chassis_velocity(self, vx: float, vy: float, omega: float, duration_s: float = 0.4) -> dict[str, Any]:
        self._require_writable("send_chassis_velocity")
        return self._post(
            "/api/control/chassis",
            {"vx": float(vx), "vy": float(vy), "omega": float(omega), "duration_s": float(duration_s)},
        )

    def set_navigation_mode(self, mode: str) -> dict[str, Any]:
        self._require_writable("set_navigation_mode")
        res = self._post("/api/navigation/mode", {"mode": str(mode).upper()})
        self._nav.mode = str(mode).upper()  # type: ignore[assignment]
        return res

    def send_navigation_goal(
        self, x: float, y: float, yaw: float, path_points: list[list[float]] | None = None
    ) -> dict[str, Any]:
        self._require_writable("send_navigation_goal")
        payload: dict[str, Any] = {"x": float(x), "y": float(y), "yaw": float(yaw), "yaw_deg": round(math.degrees(yaw), 2)}
        if path_points:
            payload["path_points"] = path_points
        res = self._post("/api/navigation/goal", payload)
        self._nav.goal_map = {"x": float(x), "y": float(y), "yaw": float(yaw)}
        return res

    def cancel_navigation(self) -> dict[str, Any]:
        self._require_writable("cancel_navigation")
        self._nav.goal_map = None
        return self._post("/api/navigation/cancel", {})

    def clear_global_costmap(self) -> dict[str, Any]:
        self._require_writable("clear_global_costmap")
        return self._post("/api/navigation/clear-global-costmap", {})

    def start_localization_spin(self, active: bool) -> dict[str, Any]:
        self._require_writable("start_localization_spin")
        path = "/api/navigation/localization-spin/start" if active else "/api/navigation/localization-spin/cancel"
        return self._post(path, {})

    def control_perception(self, action: str, payload: dict[str, Any]) -> dict[str, Any]:
        # Read-only pixel pick is allowed even in readonly mode; GPU/actuating actions require writable
        if action not in ("pick_3d", "click_3d", "list_assets"):
            self._require_writable(f"control_perception:{action}")
        route_map: dict[str, tuple[str, dict[str, Any]]] = {
            "set_head_depth": ("/api/vision/set_head_depth", {"enabled": bool(payload.get("enabled", True))}),
            "start_yolo": (
                "/api/vision/start_yolo",
                {
                    "camera_key": payload.get("camera", payload.get("camera_key", "head_left_rgb")),
                    "prompt": payload.get("prompt", "bottle"),
                    "confidence_threshold": float(payload.get("confidence", payload.get("confidence_threshold", 0.4))),
                },
            ),
            "stop_yolo": ("/api/vision/stop_yolo", {}),
            "latch_yolo": ("/api/recognition/start_full", {"latch_only": True, **payload}),
            "start_foundation_pose": ("/api/recognition/start_full", payload),
            "stop_foundation_pose": ("/api/recognition/stop", {}),
            "reregister": ("/api/recognition/reregister", payload),
            "pick_3d": ("/api/vision/click", payload),
            "click_3d": ("/api/vision/click", payload),
            "aruco_start_pose": ("/api/aruco/start_pose", payload),
            "aruco_stop_pose": ("/api/aruco/stop_pose", {}),
            "aruco_set_fine": ("/api/aruco/enable_fine", {"enabled": bool(payload.get("enabled", True))}),
            "aruco_start_fine": ("/api/aruco/start_fine", payload),
            "aruco_stop_fine": ("/api/aruco/stop_fine", {}),
            "reset_pipeline": ("/api/recognition/stop", {}),
        }
        if action in ("pick_3d", "click_3d"):
            click_payload = {
                "camera_key": payload.get("stream_key") or payload.get("camera_key") or "head_left_rgb",
                "u": payload.get("u"),
                "v": payload.get("v"),
                "x_norm": payload.get("u_norm"),
                "y_norm": payload.get("v_norm"),
                **payload,
            }
            res = self._post("/api/vision/click", click_payload)
            pick = res.get("pick") if isinstance(res.get("pick"), dict) else {}
            if not pick:
                xyz = res.get("base_link_xyz_m") or res.get("point_base_link") or res.get("xyz_m")
                if isinstance(xyz, list) and len(xyz) >= 3:
                    pick = {
                        "stream_key": click_payload["camera_key"],
                        "base_link_xyz_m": [round(_finite(c), 4) for c in xyz[:3]],
                        "depth_m": round(_finite(res.get("depth_m", xyz[0])), 4),
                    }
            return {"ok": True, "pick": pick, "raw": res}
        if action not in route_map:
            raise SafetyError(400, "unsupported_perception_action", f"不支持的感知动作: {action}")
        path, body = route_map[action]
        return self._post(path, body)

    def control_policy(self, action: str, payload: dict[str, Any]) -> dict[str, Any]:
        self._require_writable(f"control_policy:{action}")
        route_map = {
            "connect": "/api/vla/connect",
            "switch_checkpoint": "/api/vla/load_task",
            "load_task": "/api/vla/load_task",
            "infer": "/api/vla/infer",
            "start_infer": "/api/vla/execute",
            "stop_infer": "/api/control/stop",
            "offline_eval": "/api/vla/mcap_eval_start",
            "mcap_eval_stop": "/api/vla/mcap_eval_stop",
            "mcap_dry_run": "/api/vla/mcap_dry_run",
        }
        if action not in route_map:
            raise SafetyError(400, "unsupported_policy_action", f"不支持的策略动作: {action}")
        return self._post(route_map[action], payload)

    def list_code_workflows(self) -> dict[str, Any]:
        return {
            "supported": True,
            "connected": self._connected,
            "workflows": list(self._code_workflows),
            "runtime": dict(self._code_wf_runtime),
        }

    def control_code_workflow(self, action: str, payload: dict[str, Any]) -> dict[str, Any]:
        if action not in ("run", "stop", "reload"):
            raise SafetyError(400, "invalid_code_workflow_action", f"无效 code_workflow 动作: {action}")
        if action != "stop":
            self._require_writable(f"code_workflow:{action}")
        return self._post(f"/api/code_workflows/{action}", payload)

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
            "joint_targets": f"POST {self.base_url}/api/control/joint_targets (X-Control-Token)",
            "navigation": f"POST {self.base_url}/api/navigation/{{mode|goal|cancel|clear-global-costmap|emergency_stop}}",
            "vision": f"POST {self.base_url}/api/vision/* & /api/recognition/* & /api/aruco/*",
            "code_workflows": f"POST {self.base_url}/api/code_workflows/{{run|stop|reload}}",
            "vla": f"POST {self.base_url}/api/vla/{{connect|load_task|infer|execute|mcap_eval_start}}",
        }
