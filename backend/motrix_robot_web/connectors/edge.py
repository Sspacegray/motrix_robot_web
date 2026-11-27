"""Production Edge Connector targeting BOTH `motrix-edge` /v1 and direct `r1pro_edge_bridge` (:8090).

Supports two wire profiles:
  1. `motrix_edge` (default):
     - GET  {base_url}/v1/health & /v1/preview
     - POST {base_url}/v1/leases
     - POST {base_url}/v1/commands (robot/execute, robot/estop)
     - GET/POST {base_url}/v1/captures & /v1/infers
  2. `r1pro_edge_bridge` (matches warehouse-robot commit ee2674ad):
     - POST {base_url}/v1/discover & GET /v1/health & GET /v1/cameras
     - POST {base_url}/v1/execute (action, layout="joint+gripper", arms)
     - POST {base_url}/v1/safe_stop & /v1/reset
     - POST {base_url}/v1/capture/{sync,start,end,cancel} & GET /v1/capture/status

Strict safety boundaries:
  - Never owns CAN/ROS drivers directly.
  - Defaults to `readonly_only=True` until explicitly unlocked.
  - `safe_stop()` ALWAYS bypasses Lease and forwards immediately (plus triggers any coupled chassis nav stop).
"""

from __future__ import annotations

import asyncio
import html
import math
import time
from typing import Any, Callable

import httpx

from ..safety import SafetyError, utc_iso
from ..schemas import (
    BatteryState,
    InterlockItem,
    NavigationState,
    ObservationSnapshot,
    PerceptionState,
    PolicyState,
    RobotDescriptor,
)
from .base import RobotConnector
from .r1pro import is_allowed_bridge_url


def _finite(val: Any, default: float = 0.0) -> float:
    try:
        f = float(val)
        return f if math.isfinite(f) else default
    except (TypeError, ValueError):
        return default


async def probe_edge_bridge(base_url: str, timeout_s: float = 2.5) -> dict[str, Any]:
    """Read-only probe detecting whether `base_url` is `motrix-edge` or direct `r1pro_edge_bridge`."""
    ok, err = is_allowed_bridge_url(base_url)
    if not ok:
        return {"ok": False, "base_url": base_url, "error": err}
    url = base_url.rstrip("/")
    t0 = time.monotonic()
    try:
        async with httpx.AsyncClient(timeout=timeout_s) as client:
            h_resp = await client.get(f"{url}/v1/health")
            latency_ms = round((time.monotonic() - t0) * 1000.0, 1)
            if h_resp.status_code != 200:
                return {"ok": False, "base_url": url, "latency_ms": latency_ms, "error": f"HTTP {h_resp.status_code}"}
            health = h_resp.json()
            # Try r1pro_edge_bridge /v1/discover (read-only metadata)
            detected_mode = "motrix_edge"
            robot_meta: dict[str, Any] = {}
            try:
                d_resp = await client.post(f"{url}/v1/discover", json={})
                if d_resp.status_code == 200:
                    d_data = d_resp.json()
                    if isinstance(d_data.get("robot"), dict):
                        detected_mode = "r1pro_edge_bridge"
                        robot_meta = d_data["robot"]
            except Exception:
                pass
            return {
                "ok": True,
                "base_url": url,
                "latency_ms": latency_ms,
                "edge_mode": detected_mode,
                "ready": bool(health.get("ok", False)),
                "safe_stopped": bool(health.get("safe_stopped", False)),
                "control_hz": health.get("control_hz"),
                "detail": str(health.get("detail") or ""),
                "robot": robot_meta,
                "message": f"已连通 {detected_mode} ({latency_ms} ms，ready={bool(health.get('ok', False))})",
            }
    except Exception as exc:
        return {"ok": False, "base_url": url, "error": f"无法连接 {url}: {exc}"}


class EdgeConnector(RobotConnector):
    """Mainline live HTTP connector targeting `motrix-edge /v1` or `r1pro_edge_bridge :8090`."""

    def __init__(
        self,
        descriptor: RobotDescriptor,
        base_url: str,
        edge_mode: str = "auto",
        poll_hz: float = 5.0,
    ) -> None:
        self.base_url = str(base_url or "").rstrip("/")
        self.edge_mode = edge_mode if edge_mode in ("auto", "motrix_edge", "r1pro_edge_bridge") else "auto"
        self._resolved_mode = "motrix_edge" if self.edge_mode == "auto" else self.edge_mode
        self.poll_hz = max(0.5, min(20.0, float(poll_hz)))
        url_ok, url_err = is_allowed_bridge_url(self.base_url)
        effective_readonly = bool(descriptor.readonly_only) or not url_ok
        self.descriptor = descriptor.model_copy(
            update={
                "connector_type": "edge",
                "endpoint": self.base_url,
                "integration_status": "live",
                "readonly_only": effective_readonly,
            }
        )

        self._connected = False
        self._ready = False
        self._safe_stopped = False
        self._health_detail = ""
        self._last_ok_ts = 0.0
        self._last_error = "" if url_ok else url_err
        self.last_local_stop_reason = ""
        self._edge_lease_id = ""
        self._discover_meta: dict[str, Any] = {}
        self._capture_running = False
        self._positions: dict[str, float] = {j.name: j.default for j in self.descriptor.joints}
        self._targets: dict[str, float] = dict(self._positions)
        self._coupled_stop_hook: Callable[[str], None] | None = None

        self._http = httpx.Client(timeout=httpx.Timeout(connect=1.5, read=3.0, write=2.0, pool=1.5))
        self._task: asyncio.Task[Any] | None = None
        self._stop_event: asyncio.Event | None = None

    def set_coupled_stop_hook(self, hook: Callable[[str], None] | None) -> None:
        """Register coupled chassis/nav stop hook so Edge E-Stop / safe_stop halts the mobile base too."""
        self._coupled_stop_hook = hook

    # ---- Async Background Poller ----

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
        self._task = loop.create_task(self._poll_loop(), name=f"edge-conn-{self.descriptor.id}")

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
                    await self._poll_once_async(client)
                except asyncio.CancelledError:
                    break
                except Exception as exc:
                    self._connected = False
                    self._last_error = str(exc)
                try:
                    await asyncio.wait_for(self._stop_event.wait(), timeout=period if self._connected else 1.5)
                except asyncio.TimeoutError:
                    pass

    async def _poll_once_async(self, client: httpx.AsyncClient) -> None:
        h_resp = await client.get(f"{self.base_url}/v1/health")
        if h_resp.status_code != 200:
            self._connected = False
            self._last_error = f"HTTP {h_resp.status_code}"
            return
        health = h_resp.json()
        self._ingest_health(health)
        if self.edge_mode == "auto" and not self._discover_meta:
            try:
                d_resp = await client.post(f"{self.base_url}/v1/discover", json={})
                if d_resp.status_code == 200 and isinstance(d_resp.json().get("robot"), dict):
                    self._resolved_mode = "r1pro_edge_bridge"
                    self._discover_meta = d_resp.json()["robot"]
            except Exception:
                pass
        if self._resolved_mode == "motrix_edge":
            try:
                p_resp = await client.get(f"{self.base_url}/v1/preview")
                if p_resp.status_code == 200:
                    self._ingest_preview(p_resp.json())
            except Exception:
                pass
        else:
            try:
                c_resp = await client.get(f"{self.base_url}/v1/capture/status")
                if c_resp.status_code == 200:
                    self._capture_running = bool(c_resp.json().get("running", False))
            except Exception:
                pass

    def refresh_sync(self) -> bool:
        """Synchronous single-shot health + discover/preview refresh."""
        ok, err = is_allowed_bridge_url(self.base_url)
        if not ok:
            self._last_error = err
            return False
        try:
            h_resp = self._http.get(f"{self.base_url}/v1/health")
            if h_resp.status_code != 200:
                self._connected = False
                self._last_error = f"HTTP {h_resp.status_code}"
                return False
            self._ingest_health(h_resp.json())
            if self.edge_mode == "auto" and not self._discover_meta:
                try:
                    d_resp = self._http.post(f"{self.base_url}/v1/discover", json={})
                    if d_resp.status_code == 200 and isinstance(d_resp.json().get("robot"), dict):
                        self._resolved_mode = "r1pro_edge_bridge"
                        self._discover_meta = d_resp.json()["robot"]
                except Exception:
                    pass
            if self._resolved_mode == "motrix_edge":
                try:
                    p_resp = self._http.get(f"{self.base_url}/v1/preview")
                    if p_resp.status_code == 200:
                        self._ingest_preview(p_resp.json())
                except Exception:
                    pass
            else:
                try:
                    c_resp = self._http.get(f"{self.base_url}/v1/capture/status")
                    if c_resp.status_code == 200:
                        self._capture_running = bool(c_resp.json().get("running", False))
                except Exception:
                    pass
            return True
        except Exception as exc:
            self._connected = False
            self._last_error = str(exc)
            return False

    def _ingest_health(self, health: dict[str, Any]) -> None:
        self._connected = True
        self._last_ok_ts = time.monotonic()
        self._last_error = ""
        self._ready = bool(health.get("ok", True))
        prev_stopped = self._safe_stopped
        self._safe_stopped = bool(health.get("safe_stopped", False))
        self._health_detail = str(health.get("detail") or "")
        # Safety interlock: if upstream Edge enters safe_stopped, halt coupled chassis immediately!
        if self._safe_stopped and not prev_stopped and self._coupled_stop_hook is not None:
            try:
                self._coupled_stop_hook("edge_safe_stopped")
            except Exception:
                pass

    def _ingest_preview(self, preview: dict[str, Any]) -> None:
        qpos = preview.get("qpos") or preview.get("joint_positions")
        if isinstance(qpos, dict):
            for k, v in qpos.items():
                if k in self._positions:
                    self._positions[k] = round(_finite(v, self._positions[k]), 5)
        elif isinstance(qpos, list):
            ordered = self._edge_ordered_joint_names()
            for idx, jname in enumerate(ordered):
                if idx < len(qpos) and jname in self._positions:
                    self._positions[jname] = round(_finite(qpos[idx], self._positions[jname]), 5)

    def _edge_ordered_joint_names(self) -> list[str]:
        """Map Edge action/qpos layout to canonical robot joint names (R1 Pro 16D dual-arm+gripper or Piper 14D)."""
        names = [j.name for j in self.descriptor.joints]
        if "left_arm_7" in names and "right_arm_7" in names:
            return [
                *(f"left_arm_{i}" for i in range(1, 8)),
                "left_gripper",
                *(f"right_arm_{i}" for i in range(1, 8)),
                "right_gripper",
            ]
        return names

    def _require_writable(self, op_name: str) -> None:
        if self.descriptor.readonly_only:
            raise SafetyError(
                403,
                "edge_readonly",
                f"EdgeConnector '{self.descriptor.id}' 当前处于只读保护模式 (readonly_only=True)，禁止执行 {op_name}。",
            )

    def _post(self, path: str, payload: dict[str, Any] | None = None, headers: dict[str, str] | None = None) -> dict[str, Any]:
        ok, err = is_allowed_bridge_url(self.base_url)
        if not ok:
            raise SafetyError(400, "edge_url_blocked", err)
        req_headers = {"Content-Type": "application/json", **(headers or {})}
        if self._edge_lease_id:
            req_headers.setdefault("X-Lease-Id", self._edge_lease_id)
        try:
            resp = self._http.post(f"{self.base_url}{path}", json=payload or {}, headers=req_headers)
        except Exception as exc:
            raise SafetyError(502, "edge_unreachable", f"无法请求 {self.base_url}{path}: {exc}") from exc
        try:
            body = resp.json()
        except Exception:
            body = {"detail": resp.text[:200]}
        if resp.status_code >= 400:
            raise SafetyError(
                resp.status_code if resp.status_code in (400, 403, 409, 422, 503) else 502,
                "edge_rejected",
                str(body.get("detail") or body.get("message") or f"HTTP {resp.status_code}"),
            )
        return body

    # ---- RobotConnector Interface ----

    def step(self, dt: float) -> None:
        return None

    def get_observation(self) -> ObservationSnapshot:
        age = round(max(0.0, time.monotonic() - self._last_ok_ts), 3) if self._last_ok_ts > 0 else 999.0
        fresh = self._connected and age < 4.0
        interlocks: list[InterlockItem] = []
        if not fresh:
            interlocks.append(
                InterlockItem(
                    code="edge_disconnected",
                    label="Edge 通信链路",
                    severity="block",
                    detail=f"Edge ({self._resolved_mode}) 未连接 ({self._last_error or f'age={age:.1f}s'})",
                )
            )
        elif self._safe_stopped:
            interlocks.append(
                InterlockItem(
                    code="edge_safe_stopped",
                    label="Edge 安全锁止",
                    severity="block",
                    detail="Edge Robot Server 已处于 safe_stop 锁止态，需显式 reset 解除。",
                )
            )
        elif not self._ready:
            interlocks.append(
                InterlockItem(
                    code="edge_not_ready",
                    label="Edge 就绪检查",
                    severity="warn",
                    detail=self._health_detail or "Edge 等待传感器/相机就绪",
                )
            )

        return ObservationSnapshot(
            robot_id=self.descriptor.id,
            timestamp=time.time(),
            connected=fresh,
            mode=self.descriptor.mode,
            telemetry_source="edge" if fresh else "unavailable",
            feedback_age_ms=round(age * 1000.0, 1) if self._last_ok_ts > 0 else 9999.0,
            measured_hz=self.poll_hz if fresh else 0.0,
            joint_positions=dict(self._positions) if fresh else {},
            joint_targets=dict(self._targets) if fresh else {},
            joint_velocities={k: 0.0 for k in self._positions} if fresh else {},
            joint_efforts={k: 0.0 for k in self._positions} if fresh else {},
            battery=BatteryState(percentage=0.0, voltage_v=0.0, current_a=0.0, source="edge"),
            navigation=NavigationState(supported=False, mode="MANUAL", navigation_ready=False),
            perception=PerceptionState(
                logs=[f"[edge:{self._resolved_mode}] ready={self._ready}, safe_stopped={self._safe_stopped}"]
            ),
            policy=PolicyState(
                connected=fresh,
                endpoint=self.base_url,
                infer_running=False,
                task_intent="capturing" if self._capture_running else (self._health_detail or "edge_ready"),
            ),
            interlocks=interlocks,
            topics=[
                {"name": f"edge/{self._resolved_mode}", "hz": self.poll_hz if fresh else 0.0, "status": "ok" if fresh else "offline"},
            ],
        )

    def get_camera_svg(self, stream_key: str) -> str:
        safe_key = html.escape(str(stream_key), quote=True)
        return (
            f'<svg xmlns="http://www.w3.org/2000/svg" width="640" height="360" viewBox="0 0 640 360">'
            f'<rect width="640" height="360" fill="#0f172a"/>'
            f'<text x="320" y="160" text-anchor="middle" fill="#38bdf8" font-family="monospace" font-size="18">'
            f'Edge Camera ({self._resolved_mode}): {safe_key}</text>'
            f'<text x="320" y="195" text-anchor="middle" fill="#94a3b8" font-family="sans-serif" font-size="13">'
            f'在线视觉由 motrix-edge WebRTC / SHM 提供</text>'
            f'</svg>'
        )

    def send_joint_targets(self, targets: dict[str, float], duration_s: float = 1.2) -> dict[str, Any]:
        self._require_writable("send_joint_targets")
        for k, v in targets.items():
            fv = _finite(v, float("nan"))
            if not math.isfinite(fv):
                raise SafetyError(400, "invalid_number", f"关节 {k} 含非法数值 (NaN/Inf)")
            if k in self._targets:
                self._targets[k] = fv

        ordered = self._edge_ordered_joint_names()
        vec = [round(float(self._targets.get(j, self._positions.get(j, 0.0))), 6) for j in ordered]
        if self._resolved_mode == "r1pro_edge_bridge":
            # r1pro_edge_bridge ee2674ad expects 16D (7+1 per arm) with layout="joint+gripper"
            return self._post(
                "/v1/execute",
                {"action": vec, "layout": "joint+gripper", "arms": ["left", "right"]},
            )
        return self._post(
            "/v1/commands",
            {"command": "robot/execute", "payload": {"action": vec, "layout": "joint+gripper", "duration_s": float(duration_s)}},
        )

    def reset_safe_stop(self) -> dict[str, Any]:
        """Explicitly clear r1pro_edge_bridge safe_stop latch (requires writable + lease)."""
        self._require_writable("reset_safe_stop")
        if self._resolved_mode == "r1pro_edge_bridge":
            res = self._post("/v1/reset", {})
            self._safe_stopped = False
            return res
        res = self._post("/v1/commands", {"command": "robot/reset", "payload": {}})
        self._safe_stopped = False
        return res

    def send_ee_step(
        self, arm: str, dx: float, dy: float, dz: float, droll_deg: float, dpitch_deg: float, dyaw_deg: float
    ) -> dict[str, Any]:
        raise SafetyError(501, "edge_ee_step_via_ik", "Edge 通道仅接收高层关节动作；请先经前端/URDF IK 解算后再下发 send_joint_targets。")

    def send_chassis_velocity(self, vx: float, vy: float, omega: float, duration_s: float = 0.4) -> dict[str, Any]:
        raise SafetyError(501, "edge_no_chassis", "当前 Edge 协议 (r1pro_edge_bridge ee2674ad) 不含底盘通道，请走同域 ROS 2 导航连接器。")

    def set_navigation_mode(self, mode: str) -> dict[str, Any]:
        raise SafetyError(501, "edge_no_navigation", "当前 Edge 协议不含底盘导航模式，请走同域 ROS 2 导航连接器。")

    def send_navigation_goal(
        self, x: float, y: float, yaw: float, path_points: list[list[float]] | None = None
    ) -> dict[str, Any]:
        raise SafetyError(501, "edge_no_navigation", "当前 Edge 协议不含底盘导航目标，请走同域 ROS 2 导航连接器。")

    def cancel_navigation(self) -> dict[str, Any]:
        raise SafetyError(501, "edge_no_navigation", "当前 Edge 协议不含底盘导航通道，请走同域 ROS 2 导航连接器。")

    def start_localization_spin(self, active: bool) -> dict[str, Any]:
        raise SafetyError(501, "edge_no_navigation", "当前 Edge 协议不含底盘定位旋转。")

    def control_perception(self, action: str, payload: dict[str, Any]) -> dict[str, Any]:
        raise SafetyError(501, "edge_no_perception", f"Edge 协议暂不含感知动作 '{action}'，请由 R1Pro Bridge 或独立 ROS 2 节点提供。")

    def control_policy(self, action: str, payload: dict[str, Any]) -> dict[str, Any]:
        self._require_writable(f"control_policy:{action}")
        if self._resolved_mode == "r1pro_edge_bridge":
            cap_map = {
                "capture_sync": "/v1/capture/sync",
                "capture_start": "/v1/capture/start",
                "capture_end": "/v1/capture/end",
                "capture_cancel": "/v1/capture/cancel",
            }
            if action in cap_map:
                res = self._post(cap_map[action], payload if action == "capture_sync" else {})
                if action == "capture_start":
                    self._capture_running = True
                elif action in ("capture_end", "capture_cancel"):
                    self._capture_running = False
                return res
            raise SafetyError(400, "edge_bridge_policy_unsupported", f"r1pro_edge_bridge 仅支持 capture_*，不支持 '{action}'")
        if action in ("start_infer", "stop_infer"):
            return self._post("/v1/infers", {"action": action, **payload})
        if action in ("capture_start", "capture_end", "capture_cancel"):
            return self._post("/v1/captures", {"action": action, **payload})
        raise SafetyError(400, "edge_policy_unsupported", f"EdgeConnector 暂不支持策略动作 '{action}'")

    def safe_stop(self, reason: str) -> None:
        """Lease-free immediate stop: calls Edge /v1/safe_stop (or robot/estop) + coupled chassis stop hook."""
        self.last_local_stop_reason = reason
        self._safe_stopped = True
        if self._coupled_stop_hook is not None:
            try:
                self._coupled_stop_hook(f"edge_estop:{reason}")
            except Exception:
                pass
        ok, _ = is_allowed_bridge_url(self.base_url)
        if not ok:
            return
        try:
            if self._resolved_mode == "r1pro_edge_bridge":
                self._http.post(f"{self.base_url}/v1/safe_stop", json={}, timeout=1.2)
            else:
                self._http.post(
                    f"{self.base_url}/v1/commands",
                    json={"command": "robot/estop", "payload": {"reason": reason}},
                    timeout=1.2,
                )
        except Exception:
            pass

    def contract_mapping(self) -> dict[str, str]:
        if self._resolved_mode == "r1pro_edge_bridge":
            return {
                "mode": "r1pro_edge_bridge (ee2674ad)",
                "discover": f"POST {self.base_url}/v1/discover",
                "health": f"GET {self.base_url}/v1/health",
                "cameras": f"GET {self.base_url}/v1/cameras",
                "execute": f"POST {self.base_url}/v1/execute (layout=joint+gripper)",
                "safe_stop": f"POST {self.base_url}/v1/safe_stop (lease-free)",
                "reset": f"POST {self.base_url}/v1/reset",
                "capture": f"POST {self.base_url}/v1/capture/{{sync|start|end|cancel}}",
            }
        return {
            "mode": "motrix_edge",
            "health": f"GET {self.base_url}/v1/health",
            "preview": f"GET {self.base_url}/v1/preview",
            "leases": f"POST {self.base_url}/v1/leases",
            "commands": f"POST {self.base_url}/v1/commands",
            "estop_bypass": f"POST {self.base_url}/v1/commands (command=robot/estop, lease-free)",
            "webrtc": f"POST {self.base_url}/v1/webrtc/offer",
            "infers": f"GET/POST {self.base_url}/v1/infers",
            "captures": f"GET/POST {self.base_url}/v1/captures",
        }
