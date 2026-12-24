"""Unitree G1 Robust-SLAM + WebRTC + Orin Stack Launcher connector for Motphys Loop Web Control.

Bridges two lightweight HTTP services on the Unitree G1 Orin NX without loading rclpy/DDS locally:
  1. `web_status_bridge` (`http://<orin>:8090`): live SLAM localization, 2D /map PNG, /plan paths,
     nav goal dispatch, web teleop (/manual_cmd_vel -> runtime_safety_gate -> g1_loco_bridge -> WebRTC),
     and dual-layer E-Stop.
  2. `g1_stack_launcher` (`http://<orin>:8095`): whitelist-only Docker stack start/switch/stop,
     D435i USB detection, session/map browser, logs, and redundant host-level E-Stop.
"""

from __future__ import annotations

import asyncio
import base64
import html
import math
import threading
import time
from typing import Any
from urllib.parse import urlparse

import httpx

from ..safety import SafetyError
from ..schemas import (
    BatteryState,
    CameraSpec,
    InterlockItem,
    NavigationState,
    ObservationSnapshot,
    PerceptionState,
    PolicyState,
    RobotCapabilities,
    RobotDescriptor,
)
from .base import RobotConnector
from .r1pro import is_allowed_bridge_url

G1_MAX_VX = 0.35
G1_MAX_VY = 0.18
G1_MAX_WZ = 0.45


def _finite(val: Any, default: float = 0.0) -> float:
    try:
        f = float(val)
        return f if math.isfinite(f) else default
    except (TypeError, ValueError):
        return default


def derive_launcher_url(base_url: str, explicit_launcher_url: str = "") -> str:
    if explicit_launcher_url and explicit_launcher_url.strip():
        return explicit_launcher_url.strip().rstrip("/")
    parsed = urlparse(base_url.strip())
    if parsed.hostname:
        scheme = parsed.scheme or "http"
        return f"{scheme}://{parsed.hostname}:8095"
    return "http://127.0.0.1:8095"


def g1_orin_descriptor(
    robot_id: str = "g1-orin-live",
    name: str = "Unitree G1 (Orin NX · Robust-SLAM + WebRTC)",
    base_url: str = "http://10.30.40.178:8090",
    launcher_url: str = "",
    readonly_only: bool = False,
    notes: str = "",
) -> RobotDescriptor:
    resolved_launcher = derive_launcher_url(base_url, launcher_url)
    return RobotDescriptor(
        id=robot_id,
        name=name,
        robot_type="unitree_g1",
        mode="real",
        integration_status="live",
        connector_type="g1_robust_slam",
        readonly_only=readonly_only,
        endpoint=base_url.rstrip("/"),
        launcher_url=resolved_launcher,
        arms_scope=[],
        network_note=notes
        or f"直连 Orin NX Robust-SLAM Web Bridge ({base_url.rstrip('/')}) + Stack Launcher ({resolved_launcher})；底盘经 runtime_safety_gate → g1_loco_bridge → 独立 WebRTC 代理控制。",
        safety_note="启动容器默认强制 nav_output_enabled=false；控车须先获取 Lease 租约并授权底盘输出；网页急停免租约同时触发安全门与桥接制动，现场物理遥控器始终拥有最高抢占权。",
        joints=[],
        cameras=[
            CameraSpec(key="d435i_rgb", label="D435i 头部 RGB-D", resolution="640x480", has_depth=True, fps_target=15.0),
        ],
        capabilities=RobotCapabilities(
            joints=False,
            urdf_3d=False,
            motrix_mirror=False,
            ee_6d=False,
            atomic_actions=False,
            workflows=False,
            navigation=True,
            chassis_teleop=True,
            cameras=True,
            head_depth=False,
            yolo_foundation_pose=False,
            aruco=False,
            policy_inference=False,
            dynamic_checkpoints=False,
            offline_replay=False,
            piper_safety_wizard=False,
            teach_arms_only=False,
            loop_registry=True,
        ),
    )


def probe_g1_robust_slam(base_url: str, launcher_url: str = "", timeout_s: float = 2.5) -> dict[str, Any]:
    """Read-only probe of Orin NX :8090 web_status_bridge and :8095 g1_stack_launcher."""
    bridge = base_url.strip().rstrip("/")
    launcher = derive_launcher_url(bridge, launcher_url)
    for label, u in (("bridge", bridge), ("launcher", launcher)):
        ok, err = is_allowed_bridge_url(u)
        if not ok:
            return {"ok": False, "error": f"{label} URL blocked: {err}", "bridge_url": bridge, "launcher_url": launcher}

    bridge_ok = False
    bridge_data: dict[str, Any] = {}
    launcher_ok = False
    launcher_data: dict[str, Any] = {}
    t0 = time.monotonic()
    with httpx.Client(timeout=timeout_s) as client:
        try:
            r = client.get(f"{bridge}/api/status")
            if r.status_code == 200:
                bridge_ok = True
                bridge_data = r.json()
        except Exception:
            pass
        try:
            r2 = client.get(f"{launcher}/v1/stack/status")
            if r2.status_code == 200:
                launcher_ok = True
                launcher_data = r2.json()
        except Exception:
            pass
    latency_ms = round((time.monotonic() - t0) * 1000.0, 1)
    return {
        "ok": bool(bridge_ok or launcher_ok),
        "latency_ms": latency_ms,
        "bridge_url": bridge,
        "bridge_ok": bridge_ok,
        "launcher_url": launcher,
        "launcher_ok": launcher_ok,
        "running": bool(launcher_data.get("running")) if launcher_ok else bridge_ok,
        "active_mode": launcher_data.get("active_mode", ""),
        "d435i_detected": bool(launcher_data.get("d435i_detected", False)),
        "bridge": bridge_data.get("bridge"),
        "safety": bridge_data.get("safety"),
        "localization": bridge_data.get("localization"),
    }


class G1RobustSlamConnector(RobotConnector):
    """Live HTTP connector for Unitree G1 running `robust_slam` + `g1_stack_launcher` on Orin NX."""

    def __init__(
        self,
        descriptor: RobotDescriptor,
        base_url: str,
        launcher_url: str = "",
        http_client: httpx.Client | None = None,
    ) -> None:
        self.base_url = base_url.strip().rstrip("/")
        self.launcher_url = derive_launcher_url(self.base_url, launcher_url or descriptor.launcher_url)
        self.descriptor = descriptor.model_copy(
            update={
                "connector_type": "g1_robust_slam",
                "endpoint": self.base_url,
                "launcher_url": self.launcher_url,
                "integration_status": "live",
            }
        )
        self._http = http_client or httpx.Client(timeout=3.5)
        self._lock = threading.Lock()
        self._bridge_status: dict[str, Any] = {}
        self._launcher_status: dict[str, Any] = {}
        self._bridge_ok = False
        self._launcher_ok = False
        self._last_poll_ts = 0.0
        self._last_launcher_poll_ts = 0.0
        self._measured_hz = 0.0
        self._last_error = ""
        self._live_map_png: bytes | None = None
        self._live_map_meta: dict[str, Any] = {}
        self._live_max_vx: float = G1_MAX_VX
        self._live_max_vy: float = G1_MAX_VY
        self._live_max_wz: float = G1_MAX_WZ
        self.last_remote_stop_confirmed = False
        self._bg_task: asyncio.Task[Any] | None = None
        self._stop_event = asyncio.Event()

    def start_background(self) -> None:
        if self._bg_task is not None and not self._bg_task.done():
            return
        try:
            loop = asyncio.get_running_loop()
            self._stop_event = asyncio.Event()
            self._bg_task = loop.create_task(self._poll_loop())
        except RuntimeError:
            pass

    async def stop_background(self) -> None:
        self._stop_event.set()
        if self._bg_task is not None:
            self._bg_task.cancel()
            try:
                await self._bg_task
            except Exception:
                pass
            self._bg_task = None

    async def _poll_loop(self) -> None:
        tick = 0
        async with httpx.AsyncClient(timeout=2.0) as client:
            while not self._stop_event.is_set():
                t0 = time.monotonic()
                try:
                    ok_b, _ = is_allowed_bridge_url(self.base_url)
                    if ok_b:
                        r = await client.get(f"{self.base_url}/api/status")
                        if r.status_code == 200:
                            payload = r.json()
                            now = time.time()
                            with self._lock:
                                dt = max(0.05, now - self._last_poll_ts) if self._last_poll_ts > 0 else 0.25
                                self._measured_hz = round(0.7 * self._measured_hz + 0.3 * min(10.0, 1.0 / dt), 1)
                                self._bridge_status = payload if isinstance(payload, dict) else {}
                                self._bridge_ok = True
                                self._last_poll_ts = now
                                self._last_error = ""
                        else:
                            with self._lock:
                                self._bridge_ok = False
                                self._last_error = f"bridge HTTP {r.status_code}"
                except Exception as exc:
                    with self._lock:
                        self._bridge_ok = False
                        self._last_error = str(exc)

                if tick % 8 == 0:
                    try:
                        ok_l, _ = is_allowed_bridge_url(self.launcher_url)
                        if ok_l:
                            rl = await client.get(f"{self.launcher_url}/v1/stack/status")
                            if rl.status_code == 200:
                                lp = rl.json()
                                with self._lock:
                                    self._launcher_status = lp if isinstance(lp, dict) else {}
                                    self._launcher_ok = True
                                    self._last_launcher_poll_ts = time.time()
                            else:
                                with self._lock:
                                    self._launcher_ok = False
                    except Exception:
                        with self._lock:
                            self._launcher_ok = False

                tick += 1
                elapsed = time.monotonic() - t0
                await asyncio.sleep(max(0.05, 0.25 - elapsed))

    def step(self, dt: float) -> None:
        # Telemetry updated asynchronously by _poll_loop
        return

    def get_g1_stack_snapshot(self) -> dict[str, Any]:
        with self._lock:
            bs = dict(self._bridge_status)
            ls = dict(self._launcher_status)
            b_ok = self._bridge_ok
            l_ok = self._launcher_ok
            err = self._last_error
        return {
            "bridge_url": self.base_url,
            "launcher_url": self.launcher_url,
            "bridge_connected": b_ok,
            "launcher_connected": l_ok,
            "last_error": err,
            "running": bool(ls.get("running", b_ok)),
            "active_mode": ls.get("active_mode", ""),
            "session_name": ls.get("session_name", ""),
            "available_images": ls.get("available_images", []),
            "default_image": ls.get("default_image", "robust_slam:arm64-webrtc"),
            "allowed_modes": ls.get(
                "allowed_modes",
                ["lidar_mapping", "rgbd_mapping", "localization_nav", "lidar_explore", "rgbd_explore"],
            ),
            "d435i_detected": bool(ls.get("d435i_detected", False)),
            "d435i_usb": ls.get("d435i_usb", ""),
            "robot_ip": ls.get("robot_ip", "192.168.123.161"),
            "robot_reachable": bool(ls.get("robot_reachable", False)),
            "foxglove_url": ls.get("foxglove_url", ""),
            "foxglove_preview_url": ls.get("foxglove_preview_url", ""),
            "bridge": bs.get("bridge") or ls.get("bridge") or {},
            "safety": bs.get("safety") or ls.get("safety") or {},
            "localization": bs.get("localization") or ls.get("localization") or {},
            "explore": bs.get("explore") or {},
            "color": bs.get("color") or {},
        }

    def get_observation(self) -> ObservationSnapshot:
        now = time.time()
        with self._lock:
            bs = dict(self._bridge_status)
            ls = dict(self._launcher_status)
            b_ok = self._bridge_ok
            l_ok = self._launcher_ok
            age_ms = round(max(0.0, (now - self._last_poll_ts) * 1000.0), 1) if self._last_poll_ts > 0 else 9999.0
            hz = self._measured_hz if b_ok else 0.0

        loc = bs.get("localization") if isinstance(bs.get("localization"), dict) else {}
        nav_d = bs.get("navigation") if isinstance(bs.get("navigation"), dict) else {}
        safety = bs.get("safety") if isinstance(bs.get("safety"), dict) else {}
        bridge = bs.get("bridge") if isinstance(bs.get("bridge"), dict) else {}
        teleop = bs.get("teleop") if isinstance(bs.get("teleop"), dict) else {}
        paths = bs.get("paths") if isinstance(bs.get("paths"), dict) else {}

        loc_state = str(loc.get("state") or ("OFFLINE" if not b_ok else "INIT"))
        loc_ok = bool(bs.get("localization_ready", loc_state in ("TRACKING_OK", "TRACKING_WEAK")))
        estop_state = str(safety.get("estop_state") or "NONE")
        nav_out_enabled = bool(safety.get("nav_output_enabled", False))
        manual_override = bool(safety.get("manual_override", False))

        bridge_state = str(bridge.get("state") or "UNKNOWN")
        bridge_fault = str(bridge.get("fault") or "")
        webrtc_ok = bool(bridge.get("webrtc_connected", False))
        fsm_id = bridge.get("fsm_id", -1)

        if estop_state != "NONE" or bridge_state == "SAFETY_FAULT":
            nav_mode = "FAULT"
        elif nav_out_enabled and not manual_override:
            nav_mode = "NAVIGATION"
        else:
            nav_mode = "MANUAL"

        global_pts_raw = paths.get("global") or []
        path_points: list[list[float]] = []
        for p in global_pts_raw:
            if isinstance(p, (list, tuple)) and len(p) >= 2:
                path_points.append([round(_finite(p[0]), 3), round(_finite(p[1]), 3)])
            elif isinstance(p, dict) and "x" in p and "y" in p:
                path_points.append([round(_finite(p["x"]), 3), round(_finite(p["y"]), 3)])

        interlocks: list[InterlockItem] = []
        if not l_ok:
            interlocks.append(
                InterlockItem(
                    code="g1_launcher_offline",
                    label="Orin Stack Launcher (:8095) 离线",
                    severity="warn",
                    detail=f"无法连接 {self.launcher_url}，容器一键启停暂不可用",
                )
            )
        if not b_ok:
            interlocks.append(
                InterlockItem(
                    code="g1_slam_bridge_offline",
                    label="Robust-SLAM Web Bridge (:8090) 未运行",
                    severity="block",
                    detail="请先在 G1 控制台点击「启动 / 切换模式」拉起容器",
                )
            )
        else:
            if not loc_ok:
                interlocks.append(
                    InterlockItem(
                        code="g1_localization_not_ready",
                        label=f"SLAM 定位未就绪 ({loc_state})",
                        severity="block",
                        detail="等待 Livox Mid-360 与 IMU 初始化完成",
                    )
                )
            if estop_state != "NONE":
                interlocks.append(
                    InterlockItem(
                        code="g1_safety_estop",
                        label=f"安全门急停锁存 ({estop_state})",
                        severity="block",
                        detail=str(safety.get("estop_reason") or "点击顶部「🔓 解除急停 (恢复运动)」一键恢复"),
                    )
                )
            if bridge_state == "SAFETY_FAULT":
                interlocks.append(
                    InterlockItem(
                        code="g1_bridge_fault",
                        label=f"G1 桥接故障锁存 ({bridge_fault or 'SAFETY_FAULT'})",
                        severity="block",
                        detail="点击顶部「🔓 解除急停 (恢复运动)」一键复位",
                    )
                )
            elif bridge_state == "REMOTE_PREEMPTED":
                interlocks.append(
                    InterlockItem(
                        code="g1_remote_preempted",
                        label="物理遥控器已抢占控制权",
                        severity="warn",
                        detail="松开遥控器后点击顶部「🔓 解除急停 (恢复运动)」恢复",
                    )
                )
            if not webrtc_ok and not bridge.get("dry_run", True):
                interlocks.append(
                    InterlockItem(
                        code="g1_webrtc_disconnected",
                        label="G1 WebRTC 通道未连接",
                        severity="block",
                        detail=f"检查 192.168.123.161 链路（当前 bridge={bridge_state}）",
                    )
                )
            elif fsm_id not in (500, 801) and not bridge.get("dry_run", True):
                interlocks.append(
                    InterlockItem(
                        code="g1_fsm_not_walking",
                        label=f"G1 当前 FSM={fsm_id}（未进入站立/行走 500/801）",
                        severity="warn",
                        detail="当前仅观测与规划，非零速度指令会被安全拦截",
                    )
                )
            if not nav_out_enabled:
                interlocks.append(
                    InterlockItem(
                        code="g1_nav_output_locked",
                        label="底盘安全门锁定 (nav_output_enabled=false)",
                        severity="warn",
                        detail="准备行走前需先点「授权底盘输出」或切到 NAVIGATION",
                    )
                )
            if manual_override:
                interlocks.append(
                    InterlockItem(
                        code="g1_manual_override",
                        label="网页手动遥操作占用中",
                        severity="warn",
                        detail="发送目标或点「恢复自动导航」释放手动占用",
                    )
                )
            if not ls.get("d435i_detected", False) and l_ok:
                interlocks.append(
                    InterlockItem(
                        code="g1_d435i_absent",
                        label="D435i 深度相机未枚举（仅纯雷达可用）",
                        severity="ok",
                        detail="lsusb 未检测到 Intel RealSense",
                    )
                )

        nav_state = NavigationState(
            supported=True,
            mode=nav_mode,  # type: ignore[arg-type]
            navigation_ready=bool(b_ok and loc_ok and estop_state == "NONE" and bridge_state != "SAFETY_FAULT"),
            pose_map={
                "x": round(_finite(loc.get("x")), 4),
                "y": round(_finite(loc.get("y")), 4),
                "yaw": round(_finite(loc.get("yaw")), 4),
            },
            chassis_vel={
                "vx": round(_finite(bridge.get("vx", teleop.get("vx", 0.0))), 3),
                "vy": round(_finite(bridge.get("vy", teleop.get("vy", 0.0))), 3),
                "omega": round(_finite(bridge.get("wz", teleop.get("wz", 0.0))), 3),
            },
            path_points=path_points,
            path_source="g1_robust_nav" if path_points else "",
            controller_type=str(nav_d.get("controller_type") or "pure_pursuit_ff"),
            routing_mode=str(nav_d.get("routing_mode") or "FREE_SPACE"),
            recovery_status=str(nav_d.get("run_state") or bridge.get("reason") or ("READY" if b_ok else "OFFLINE")),
            active_speed_limit_mps=round(_finite(nav_d.get("active_speed_limit_mps"), self._live_max_vx) or self._live_max_vx, 3),
        )

        is_dry_run = bool(bridge.get("dry_run", True))
        topics = [
            {"topic": "/livox/lidar -> /Odometry", "hz": 10.0 if b_ok else 0.0, "status": "ok" if loc_ok else "warn"},
            {"topic": "/g1_loco_bridge/status", "hz": 5.0 if b_ok else 0.0, "status": "ok" if bridge_state in ("READY", "ACTIVE") else "warn"},
            {
                "topic": (
                    f"WebRTC ({ls.get('robot_ip', '192.168.123.161')}) FSM={fsm_id}"
                    if webrtc_ok
                    else ("WebRTC (未连 · 手机可控)" if is_dry_run else f"WebRTC ({ls.get('robot_ip', '192.168.123.161')}) 断开")
                ),
                "hz": 15.0 if webrtc_ok else 0.0,
                "status": "ok" if (webrtc_ok or is_dry_run) else "block",
            },
            {"topic": "Orin Stack Launcher (:8095)", "hz": 1.0 if l_ok else 0.0, "status": "ok" if l_ok else "warn"},
        ]

        return ObservationSnapshot(
            telemetry_source="g1_robust_slam" if (b_ok or l_ok) else "unavailable",
            robot_id=self.descriptor.id,
            timestamp=now,
            connected=bool(b_ok or l_ok),
            mode=self.descriptor.mode,
            feedback_age_ms=age_ms if b_ok else 9999.0,
            measured_hz=hz,
            joint_positions={},
            joint_targets={},
            joint_velocities={},
            joint_efforts={},
            motors=[],
            interlocks=interlocks,
            battery=BatteryState(percentage=100.0, voltage_v=48.0, current_a=0.0, source="g1_orin"),
            navigation=nav_state,
            perception=PerceptionState(),
            policy=PolicyState(connected=False, endpoint=""),
            topics=topics,
        )

    def _require_writable(self) -> None:
        if self.descriptor.readonly_only:
            raise SafetyError(403, "readonly_connector", "当前 G1 连接器处于只读模式，禁止下发控制命令。")

    def _post_bridge(self, path: str, body: dict[str, Any], timeout: float = 4.0) -> dict[str, Any]:
        ok, err = is_allowed_bridge_url(self.base_url)
        if not ok:
            raise SafetyError(400, "g1_bridge_url_blocked", err)
        try:
            r = self._http.post(f"{self.base_url}{path}", json=body, timeout=timeout)
        except Exception as exc:
            raise SafetyError(502, "g1_bridge_unreachable", f"无法连接 G1 Web Bridge ({self.base_url}{path}): {exc}") from exc
        if r.status_code >= 400:
            raise SafetyError(502, "g1_bridge_error", f"G1 Web Bridge 返回 HTTP {r.status_code}: {r.text[:200]}")
        try:
            return r.json()
        except Exception:
            return {"ok": True, "raw": r.text[:200]}

    def _request_launcher(self, method: str, path: str, body: dict[str, Any] | None = None, timeout: float = 15.0) -> dict[str, Any]:
        ok, err = is_allowed_bridge_url(self.launcher_url)
        if not ok:
            raise SafetyError(400, "g1_launcher_url_blocked", err)
        try:
            if method == "GET":
                r = self._http.get(f"{self.launcher_url}{path}", timeout=timeout)
            else:
                r = self._http.post(f"{self.launcher_url}{path}", json=body or {}, timeout=timeout)
        except Exception as exc:
            raise SafetyError(502, "g1_launcher_unreachable", f"无法连接 Orin Stack Launcher ({self.launcher_url}{path}): {exc}") from exc
        try:
            data = r.json()
        except Exception as exc:
            raise SafetyError(502, "g1_launcher_bad_json", f"Launcher 返回非 JSON (HTTP {r.status_code})") from exc
        if r.status_code >= 400 and isinstance(data, dict):
            raise SafetyError(400, str(data.get("code") or "g1_launcher_rejected"), str(data.get("error") or data))
        return data if isinstance(data, dict) else {"ok": True, "data": data}

    def fetch_camera_jpeg(self, stream_key: str) -> bytes | None:
        ok, _ = is_allowed_bridge_url(self.base_url)
        if not ok:
            return None
        try:
            r = self._http.get(f"{self.base_url}/api/camera/rgb.jpg", timeout=1.5)
            if r.status_code == 200 and r.content and r.content[:2] == b"\xff\xd8":
                return r.content
        except Exception:
            pass
        return None

    def get_camera_svg(self, stream_key: str) -> str:
        label = html.escape(stream_key)
        st = self.get_g1_stack_snapshot()
        d435_txt = "D435i USB 已检测" if st.get("d435i_detected") else "D435i 未枚举（纯雷达模式）"
        fg = html.escape(st.get("foxglove_preview_url") or "ws://10.30.40.178:8766")
        return (
            '<svg xmlns="http://www.w3.org/2000/svg" width="640" height="360" viewBox="0 0 640 360">'
            '<rect width="640" height="360" fill="#0f172a"/>'
            f'<text x="24" y="48" fill="#38bdf8" font-family="monospace" font-size="18">G1 · {label}</text>'
            f'<text x="24" y="88" fill="#e2e8f0" font-family="sans-serif" font-size="14">{html.escape(d435_txt)}</text>'
            f'<text x="24" y="122" fill="#94a3b8" font-family="monospace" font-size="13">Foxglove 3D: {fg}</text>'
            "</svg>"
        )

    def send_joint_targets(self, targets: dict[str, float], duration_s: float = 1.2) -> dict[str, Any]:
        raise SafetyError(400, "joints_not_supported", "G1 Robust-SLAM 导航桥不直接下发上肢关节目标。")

    def send_ee_step(self, arm: str, dx: float, dy: float, dz: float, droll_deg: float, dpitch_deg: float, dyaw_deg: float) -> dict[str, Any]:
        raise SafetyError(400, "ee_not_supported", "G1 Robust-SLAM 导航桥不直接下发 6D 末端位姿。")

    def _ensure_output_enabled_if_clear(self) -> None:
        """Auto-enable Orin nav_output_enabled when Lease is held and no E-Stop is latched."""
        with self._lock:
            sf = self._bridge_status.get("safety") if isinstance(self._bridge_status.get("safety"), dict) else {}
        if str(sf.get("estop_state") or "NONE") == "NONE" and not bool(sf.get("nav_output_enabled", False)):
            try:
                self._post_bridge("/api/action", {"target": "safety", "command": "enable_output", "argument": "true"})
            except Exception:
                pass

    def send_chassis_velocity(self, vx: float, vy: float, omega: float, duration_s: float = 0.4) -> dict[str, Any]:
        self._require_writable()
        if not all(math.isfinite(v) for v in (vx, vy, omega)):
            self.safe_stop("non_finite_chassis_vel")
            raise SafetyError(422, "non_finite_velocity", "底盘速度包含 NaN/Inf，已触发急停。")
        cvx = max(-G1_MAX_VX, min(G1_MAX_VX, float(vx)))
        cvy = max(-G1_MAX_VY, min(G1_MAX_VY, float(vy)))
        cwz = max(-G1_MAX_WZ, min(G1_MAX_WZ, float(omega)))
        if abs(cvx) + abs(cvy) + abs(cwz) > 1e-4:
            self._ensure_output_enabled_if_clear()
        res = self._post_bridge("/api/teleop", {"vx": cvx, "vy": cvy, "wz": cwz})
        return {"ok": True, "vx": cvx, "vy": cvy, "omega": cwz, "bridge": res}

    def contract_mapping(self) -> dict[str, Any]:
        return {
            "transport": "http_bridge+orin_launcher",
            "bridge_url": self.base_url,
            "launcher_url": self.launcher_url,
            "safety": "runtime_safety_gate -> g1_loco_bridge -> webrtc_udp (remote_yield priority)",
        }

    def set_navigation_mode(self, mode: str) -> dict[str, Any]:
        self._require_writable()
        m = str(mode or "MANUAL").upper()
        if m == "NAVIGATION":
            self._post_bridge("/api/action", {"target": "safety", "command": "clear_manual_override", "argument": ""})
            res = self._post_bridge("/api/action", {"target": "safety", "command": "enable_output", "argument": "true"})
            return {"ok": True, "mode": "NAVIGATION", "bridge": res}
        res = self._post_bridge("/api/action", {"target": "safety", "command": "enable_output", "argument": "false"})
        return {"ok": True, "mode": "MANUAL", "bridge": res}

    def send_navigation_goal(
        self, x: float, y: float, yaw: float, path_points: list[list[float]] | None = None
    ) -> dict[str, Any]:
        self._require_writable()
        self._ensure_output_enabled_if_clear()
        res = self._post_bridge("/api/goal", {"x": float(x), "y": float(y), "z": 0.0, "yaw": float(yaw)})
        return {"ok": True, "goal": {"x": float(x), "y": float(y), "yaw": float(yaw)}, "bridge": res}

    def cancel_navigation(self) -> dict[str, Any]:
        res = self._post_bridge("/api/action", {"target": "nav", "command": "cancel", "argument": ""})
        return {"ok": True, "canceled": True, "bridge": res}

    def start_localization_spin(self, active: bool) -> dict[str, Any]:
        self._require_writable()
        if not active:
            return self.send_chassis_velocity(0.0, 0.0, 0.0)
        return self._post_bridge("/api/action", {"target": "slam", "command": "trigger_reloc", "argument": ""})

    def control_perception(self, action: str, payload: dict[str, Any]) -> dict[str, Any]:
        raise SafetyError(400, "perception_not_supported", "请通过 G1 全栈控制面板操作建图与导出。")

    def control_policy(self, action: str, payload: dict[str, Any]) -> dict[str, Any]:
        raise SafetyError(400, "policy_not_supported", "当前连接器面向 G1 SLAM 与导航控制。")

    def safe_stop(self, reason: str) -> None:
        """Lease-free redundant emergency stop: cancels active nav goal + hits :8090 Web Bridge AND :8095 Launcher."""
        confirmed = False
        try:
            ok, _ = is_allowed_bridge_url(self.base_url)
            if ok:
                try:
                    self._http.post(
                        f"{self.base_url}/api/action",
                        json={"target": "nav", "command": "cancel", "argument": ""},
                        timeout=1.5,
                    )
                except Exception:
                    pass
                r = self._http.post(
                    f"{self.base_url}/api/action",
                    json={"target": "safety", "command": "trigger_estop", "argument": reason},
                    timeout=2.0,
                )
                if r.status_code == 200:
                    confirmed = True
        except Exception:
            pass
        try:
            ok_l, _ = is_allowed_bridge_url(self.launcher_url)
            if ok_l:
                r2 = self._http.post(f"{self.launcher_url}/v1/stack/estop", json={"reason": reason}, timeout=2.5)
                if r2.status_code == 200 and (r2.json() or {}).get("ok"):
                    confirmed = True
        except Exception:
            pass
        self.last_remote_stop_confirmed = confirmed

    def clear_remote_estop(self) -> dict[str, Any]:
        """One-click full Orin unlock: cancel stale goal -> arm -> confirm -> clear bridge/manual -> enable output."""
        steps: dict[str, Any] = {}
        ok, err = is_allowed_bridge_url(self.base_url)
        if not ok:
            return {"ok": False, "error": err, "steps": steps}

        def _send(target: str, cmd: str, arg: str = "") -> bool:
            try:
                r = self._http.post(
                    f"{self.base_url}/api/action",
                    json={"target": target, "command": cmd, "argument": arg},
                    timeout=2.5,
                )
                ok_step = r.status_code == 200
                steps[f"{target}:{cmd}"] = {"status": r.status_code, "ok": ok_step}
                return ok_step
            except Exception as exc:
                steps[f"{target}:{cmd}"] = {"status": 0, "ok": False, "error": str(exc)}
                return False

        # Cancel any prior navigation goal FIRST so re-enabling output can NEVER lurch toward an old goal
        _send("nav", "cancel")
        _send("safety", "arm_release")
        time.sleep(0.18)
        _send("safety", "confirm_release")
        # Wait for /robust_safety/status (estop_state=NONE) to reach g1_loco_bridge_node before clear_preempt
        time.sleep(0.25)
        _send("safety", "clear_bridge_preempt")
        _send("safety", "clear_manual_override")
        _send("safety", "enable_output", "true")

        def _refresh_status() -> dict[str, Any]:
            try:
                rs = self._http.get(f"{self.base_url}/api/status", timeout=2.0)
                if rs.status_code == 200:
                    payload = rs.json()
                    if isinstance(payload, dict):
                        with self._lock:
                            self._bridge_status = payload
                            self._bridge_ok = True
                            self._last_poll_ts = time.time()
                        return payload
            except Exception:
                pass
            return {}

        time.sleep(0.12)
        st = _refresh_status()
        br_state = str((st.get("bridge") or {}).get("state") or "")
        if br_state in ("SAFETY_FAULT", "REMOTE_PREEMPTED"):
            time.sleep(0.20)
            _send("safety", "clear_bridge_preempt")
            _send("safety", "enable_output", "true")
            time.sleep(0.10)
            _refresh_status()
        return {"ok": all(v.get("ok") for v in steps.values()), "steps": steps}

    def fetch_live_navigation_map(self) -> dict[str, Any]:
        ok, err = is_allowed_bridge_url(self.base_url)
        if not ok:
            raise SafetyError(400, "g1_bridge_url_blocked", err)
        try:
            resp = self._http.get(f"{self.base_url}/api/map", timeout=5.0)
        except Exception as exc:
            raise SafetyError(502, "g1_bridge_unreachable", f"无法拉取 G1 /api/map: {exc}") from exc
        if resp.status_code != 200:
            raise SafetyError(502, "g1_map_failed", f"G1 /api/map 返回 HTTP {resp.status_code}")
        data = resp.json()
        if not data.get("available") or not data.get("png_base64"):
            raise SafetyError(404, "g1_map_not_ready", "G1 当前尚未生成 /map 栅格，请确认 SLAM 已初始化。")
        try:
            png_bytes = base64.b64decode(str(data["png_base64"]))
        except Exception as exc:
            raise SafetyError(502, "g1_map_decode_failed", f"解码 G1 /map PNG 失败: {exc}") from exc
        self._live_map_png = png_bytes
        yaml_meta = {
            "resolution": round(_finite(data.get("resolution"), 0.15), 5),
            "origin": [round(_finite(data.get("origin_x"), 0.0), 4), round(_finite(data.get("origin_y"), 0.0), 4), 0.0],
            "width": int(data.get("width", 0) or 0),
            "height": int(data.get("height", 0) or 0),
            "occupied_thresh": 0.65,
            "free_thresh": 0.25,
            "negate": 0,
        }
        self._live_map_meta = yaml_meta
        return {
            "ok": True,
            "supported": True,
            "map": {
                "id": "g1_live_map",
                "name": f"G1 Orin 实时 ROS 2 /map ({yaml_meta['width']}x{yaml_meta['height']} · {yaml_meta['resolution']}m/pix)",
                "kind": "live_ros2_map",
                "yaml": yaml_meta,
                "pointcloud": {
                    "available": True,
                    "live": True,
                    "source": "live_ros2_cloud",
                    "frame": "map",
                    "label": "Unitree G1 Orin NX 实时 Mid-360 3D 点云 (/pcd_map)",
                },
            },
        }

    def fetch_live_navigation_cloud(self) -> dict[str, Any]:
        """Read-only fetch of live 3D map PointCloud2 (`/api/cloud`) from Orin NX `:8090`."""
        ok, err = is_allowed_bridge_url(self.base_url)
        if not ok:
            raise SafetyError(400, "g1_bridge_url_blocked", err)
        try:
            resp = self._http.get(f"{self.base_url}/api/cloud", timeout=4.0)
        except Exception as exc:
            raise SafetyError(502, "g1_bridge_unreachable", f"无法拉取 G1 /api/cloud: {exc}") from exc
        if resp.status_code != 200:
            raise SafetyError(502, "g1_cloud_failed", f"G1 /api/cloud 返回 HTTP {resp.status_code}")
        data = resp.json()
        if not isinstance(data, dict) or not data.get("available"):
            return {"ok": False, "available": False, "count": 0, "error": (data or {}).get("error", "等待 /pcd_map 实时点云")}
        return {"ok": True, **data}

    def get_live_navigation_map_png(self) -> bytes | None:
        return self._live_map_png

    def get_live_navigation_map_meta(self) -> dict[str, Any]:
        return dict(self._live_map_meta)

    def push_robust_nav_assets(
        self,
        road_network_yaml: str | None = None,
        zones_yaml: str | None = None,
    ) -> dict[str, Any]:
        self._require_writable()
        out: dict[str, Any] = {"ok": True}
        if road_network_yaml is not None:
            out["road_network"] = self._post_bridge("/api/road_network", {"yaml": road_network_yaml})
        if zones_yaml is not None:
            out["zones"] = self._post_bridge("/api/zones", {"yaml": zones_yaml})
        return out

    def get_live_nav_params(self) -> dict[str, Any]:
        """Read-only live ROS 2 dynamic parameter introspection (`GET /api/params`) from Orin `:8090`."""
        ok, err = is_allowed_bridge_url(self.base_url)
        if not ok:
            raise SafetyError(400, "g1_bridge_url_blocked", err)
        try:
            resp = self._http.get(f"{self.base_url}/api/params", timeout=4.0)
        except Exception as exc:
            raise SafetyError(502, "g1_bridge_unreachable", f"无法读取 G1 实机参数 ({self.base_url}/api/params): {exc}") from exc
        if resp.status_code != 200:
            raise SafetyError(502, "g1_params_failed", f"G1 /api/params 返回 HTTP {resp.status_code}")
        data = resp.json() if resp.content else {}
        if isinstance(data, dict):
            summary = data.get("summary") or {}
            if summary.get("max_vx_mps") is not None:
                self._live_max_vx = _finite(summary.get("max_vx_mps"), self._live_max_vx)
            if summary.get("max_vy_mps") is not None:
                self._live_max_vy = _finite(summary.get("max_vy_mps"), self._live_max_vy)
            if summary.get("max_wz_radps") is not None:
                self._live_max_wz = _finite(summary.get("max_wz_radps"), self._live_max_wz)
        return data if isinstance(data, dict) else {"ok": False, "error": "Invalid /api/params JSON"}

    def set_live_nav_params(self, values: dict[str, Any], persist: bool = False) -> dict[str, Any]:
        """Hot-reconfigure live ROS 2 parameters on Orin (`POST /api/params`, rqt_reconfigure style)."""
        self._require_writable()
        if not isinstance(values, dict) or not values:
            raise SafetyError(400, "empty_params", "未提供需要热更新的参数。")
        res = self._post_bridge("/api/params", {"values": values, "persist": bool(persist)}, timeout=6.0)
        summary = res.get("summary") if isinstance(res, dict) else None
        if isinstance(summary, dict):
            if summary.get("max_vx_mps") is not None:
                self._live_max_vx = _finite(summary.get("max_vx_mps"), self._live_max_vx)
            if summary.get("max_vy_mps") is not None:
                self._live_max_vy = _finite(summary.get("max_vy_mps"), self._live_max_vy)
            if summary.get("max_wz_radps") is not None:
                self._live_max_wz = _finite(summary.get("max_wz_radps"), self._live_max_wz)
        return res

    def set_robust_nav_config(
        self,
        controller_type: str | None = None,
        routing_mode: str | None = None,
        predictive_dynamic_cbf: bool | None = None,
        recovery_enabled: bool | None = None,
        enhancement_preset: str | None = None,
        stage1_quad_esdf: bool | None = None,
        stage2_lookahead_mpc: bool | None = None,
        stage3_rog_frontend: bool | None = None,
        stage4a_adaptive_wheel: bool | None = None,
        stage4b_subscan_batch: bool | None = None,
        subscan_batch_count: int | None = None,
    ) -> dict[str, Any]:
        self._require_writable()
        updates: dict[str, Any] = {}
        if controller_type:
            updates["controller_type"] = str(controller_type)
        if routing_mode:
            updates["routing_mode"] = str(routing_mode)
        if recovery_enabled is not None:
            updates["recovery.enabled"] = bool(recovery_enabled)
        if stage3_rog_frontend is not None:
            updates["rog.enabled"] = bool(stage3_rog_frontend)
        res: dict[str, Any] = {"ok": True}
        if updates:
            res = self.set_live_nav_params(updates, persist=False)
        if enhancement_preset and enhancement_preset != "custom":
            try:
                self._post_bridge("/api/action", {"target": "nav", "command": "set_preset", "argument": str(enhancement_preset)})
            except Exception:
                pass
        return {**res, "enhancement_preset": enhancement_preset or "custom"}

    def clear_global_costmap(self) -> dict[str, Any]:
        self._require_writable()
        r1 = self._post_bridge("/api/action", {"target": "nav", "command": "clear_dynamic", "argument": ""})
        try:
            r2 = self._post_bridge("/api/action", {"target": "nav", "command": "clear_rog", "argument": ""})
        except Exception:
            r2 = {}
        return {"ok": bool(r1.get("ok", True)), "message": "已清空 G1 动态障碍代价地图与 ROG-Lite 滑窗", "dynamic": r1, "rog": r2}

    # ---- G1 Orin Host Stack Lifecycle & Operations ----
    def fetch_g1_stack_status(self) -> dict[str, Any]:
        try:
            data = self._request_launcher("GET", "/v1/stack/status", timeout=4.0)
            with self._lock:
                self._launcher_status = data
                self._launcher_ok = True
                self._last_launcher_poll_ts = time.time()
        except SafetyError:
            pass
        return self.get_g1_stack_snapshot()

    def fetch_g1_stack_logs(self, tail: int = 80) -> dict[str, Any]:
        return self._request_launcher("GET", f"/v1/stack/logs?tail={max(10, min(400, int(tail)))}", timeout=5.0)

    def fetch_g1_sessions(self) -> dict[str, Any]:
        return self._request_launcher("GET", "/v1/sessions", timeout=5.0)

    def start_g1_stack(self, payload: dict[str, Any]) -> dict[str, Any]:
        safe_payload = dict(payload or {})
        safe_payload["nav_output_enabled"] = False
        # Default to dry_run=True (no WebRTC occupation -> phone App remains usable) unless explicitly opted in.
        if "dry_run" not in safe_payload or safe_payload["dry_run"] is None:
            safe_payload["dry_run"] = True
        else:
            safe_payload["dry_run"] = bool(safe_payload["dry_run"])
        res = self._request_launcher("POST", "/v1/stack/start", safe_payload, timeout=25.0)
        return res

    def stop_g1_stack(self) -> dict[str, Any]:
        return self._request_launcher("POST", "/v1/stack/stop", {}, timeout=15.0)

    def run_g1_stack_action(self, action: str, arg: str = "") -> dict[str, Any]:
        return self._request_launcher("POST", "/v1/stack/action", {"action": action, "arg": arg}, timeout=35.0)
