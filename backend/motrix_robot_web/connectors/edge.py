"""Production Edge Connector targeting BOTH `motrix-edge` /v1 and direct `r1pro_edge_bridge` (:8090).

Supports two wire profiles:
  1. `motrix_edge` (default — aligned 1:1 with `motrix-loop/motrix-edge` FastAPI /v1):
     - GET  {base_url}/v1/health              ({"status": "ok", "identity": {...}, "robot": {...}, "adapters": {...}})
     - GET  {base_url}/v1/adapters/current    ({"enabled_arms", "enabled_cameras", "action_dim", "home_qpos"})
     - GET  {base_url}/v1/leases              (read-only lease status mirror)
     - POST {base_url}/v1/leases              (Console-authoritative LeaseInstallRequest)
     - POST {base_url}/v1/leases/{id}:renew   (LeaseRenewRequest with strictly increasing lease_version)
     - POST {base_url}/v1/leases/{id}:revoke  (revoke Edge lease mirror)
     - GET  {base_url}/v1/preview             (requires X-Lease-Id; returns nested observation.{qpos,action,pose,images,arms})
     - POST {base_url}/v1/commands            (CommandRequest: command_id, lease_id, capability, params)
     - GET/POST/DELETE {base_url}/v1/infers*  (session enter, connect/warmup, rollout, rollout/stop, prompt, rtc, config, exit)
     - GET/POST/DELETE {base_url}/v1/captures* (session enter, precheck, sync, exit)
     - POST {base_url}/v1/webrtc/offer        (requires X-Lease-Id; WebRTC SDP camera stream negotiation)
  2. `r1pro_edge_bridge` (matches warehouse-robot commit ee2674ad):
     - POST {base_url}/v1/discover & GET /v1/health & GET /v1/cameras
     - POST {base_url}/v1/execute (action, layout="joint+gripper", arms)
     - POST {base_url}/v1/safe_stop & /v1/reset
     - POST {base_url}/v1/capture/{sync,start,end,cancel} & GET /v1/capture/status

Strict safety & stability invariants:
  - Never owns CAN/ROS drivers directly.
  - Bypasses system HTTP proxies (`trust_env=False`) so local/LAN Edge endpoints are never hijacked.
  - Defaults to `readonly_only=True` until explicitly unlocked.
  - Console Lease <-> Edge Lease mirror kept strictly synchronized; external revocation/expiry immediately drops local authority.
  - `safe_stop()` ALWAYS forwards immediately and reports `last_remote_stop_confirmed` honestly (never fakes confirmation).
"""

from __future__ import annotations

import asyncio
import base64
import html
import math
import threading
from urllib.parse import urlparse
import time
import uuid
from datetime import datetime, timedelta, timezone
from typing import Any, Callable

import httpx

from ..safety import SafetyError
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

BEIJING_TZ = timezone(timedelta(hours=8))
DEFAULT_EDGE_LEASE_TTL_S = 15.0


def _finite(val: Any, default: float = 0.0) -> float:
    try:
        f = float(val)
        return f if math.isfinite(f) else default
    except (TypeError, ValueError):
        return default


def _beijing_expires_iso(ttl_s: float) -> str:
    return (datetime.now(BEIJING_TZ) + timedelta(seconds=max(3.0, float(ttl_s)))).isoformat()


def _extract_edge_id(health: dict[str, Any]) -> str:
    ident = health.get("identity")
    if isinstance(ident, dict):
        for key in ("X-Edge-Id", "x-edge-id", "X-Motrix-Edge-Id", "x-motrix-edge-id", "edge_id", "id"):
            val = ident.get(key)
            if isinstance(val, str) and val.strip():
                return val.strip()
    return "motrix-edge"


def _is_motrix_edge_health(health: dict[str, Any]) -> bool:
    if not isinstance(health, dict):
        return False
    if "status" in health and ("adapters" in health or "identity" in health or "version" in health):
        return True
    return False


def _derive_pipeline_observer_url(base_url: str) -> str:
    """Derive companion read-only `robot-pipeline` (:8090) URL on the same LAN host."""
    try:
        p = urlparse(base_url)
    except Exception:
        return ""
    if p.scheme not in ("http", "https") or not p.hostname:
        return ""
    cand = f"{p.scheme}://{p.hostname}:8090"
    ok, _ = is_allowed_bridge_url(cand)
    return cand if ok else ""


async def probe_edge_bridge(base_url: str, timeout_s: float = 2.5) -> dict[str, Any]:
    """Read-only probe detecting whether `base_url` is `motrix-edge` or direct `r1pro_edge_bridge`."""
    ok, err = is_allowed_bridge_url(base_url)
    if not ok:
        return {"ok": False, "base_url": base_url, "error": err}
    url = base_url.rstrip("/")
    t0 = time.monotonic()
    try:
        async with httpx.AsyncClient(timeout=timeout_s, trust_env=False) as client:
            h_resp = await client.get(f"{url}/v1/health")
            latency_ms = round((time.monotonic() - t0) * 1000.0, 1)
            if h_resp.status_code != 200:
                return {"ok": False, "base_url": url, "latency_ms": latency_ms, "error": f"HTTP {h_resp.status_code}"}
            health = h_resp.json()

            detected_mode = "motrix_edge"
            robot_meta: dict[str, Any] = {}
            adapter_current: dict[str, Any] = {}
            policies: list[dict[str, Any]] = []
            arms_list: list[str] = []
            edge_id = _extract_edge_id(health)

            if _is_motrix_edge_health(health):
                detected_mode = "motrix_edge"
                if isinstance(health.get("robot"), dict) and (health["robot"].get("name") or health["robot"].get("type")):
                    robot_meta = dict(health["robot"])
                adapters_obj = health.get("adapters")
                if isinstance(adapters_obj, dict) and isinstance(adapters_obj.get("policies"), list):
                    policies = [p for p in adapters_obj["policies"] if isinstance(p, dict)]
                try:
                    cur_resp = await client.get(f"{url}/v1/adapters/current")
                    if cur_resp.status_code == 200 and isinstance(cur_resp.json(), dict):
                        adapter_current = cur_resp.json()
                except Exception:
                    pass
                ready = str(health.get("status", "")).lower() == "ok" and bool(robot_meta or adapter_current)
                enabled_blk = adapter_current.get("enabled") if isinstance(adapter_current.get("enabled"), dict) else {}
                arms_raw = enabled_blk.get("arms") if "arms" in enabled_blk else adapter_current.get("enabled_arms")
                if isinstance(arms_raw, dict):
                    arms_list = [str(k) for k, v in arms_raw.items() if v]
                elif isinstance(arms_raw, list):
                    arms_list = [str(a) for a in arms_raw]
                else:
                    arms_list = []
                detail = (
                    f"robot={robot_meta.get('name') or 'unbound'}, arms={arms_list}"
                    if (robot_meta or adapter_current)
                    else "Edge 在线，等待绑定机器人 Adapter"
                )
            else:
                try:
                    d_resp = await client.post(f"{url}/v1/discover", json={})
                    if d_resp.status_code == 200:
                        d_data = d_resp.json()
                        if isinstance(d_data.get("robot"), dict):
                            detected_mode = "r1pro_edge_bridge"
                            robot_meta = d_data["robot"]
                except Exception:
                    pass
                ready = bool(health.get("ok", False))
                detail = str(health.get("detail") or "")

            adims = adapter_current.get("action_dims")
            total_action_dim = adapter_current.get("action_dim")
            if isinstance(adims, dict) and isinstance(adims.get("joint"), int):
                total_action_dim = int(adims["joint"]) + int(adims.get("gripper") or 0)
            return {
                "ok": True,
                "base_url": url,
                "latency_ms": latency_ms,
                "edge_mode": detected_mode,
                "edge_id": edge_id,
                "version": str(health.get("version") or ""),
                "ready": ready,
                "safe_stopped": bool(health.get("safe_stopped", False)),
                "control_hz": health.get("control_hz"),
                "detail": detail,
                "robot": robot_meta,
                "adapter_current": adapter_current,
                "enabled_arms": arms_list,
                "action_dim": total_action_dim,
                "policies": policies,
                "message": f"已连通 {detected_mode} ({latency_ms} ms，ready={ready}{f'，{detail}' if detail else ''})",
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
        lease_ttl_s: float = DEFAULT_EDGE_LEASE_TTL_S,
        observer_url: str | None = None,
    ) -> None:
        self.base_url = str(base_url or "").rstrip("/")
        raw_obs_url = str(observer_url).rstrip("/") if observer_url is not None else _derive_pipeline_observer_url(self.base_url)
        obs_ok, _ = is_allowed_bridge_url(raw_obs_url) if raw_obs_url else (False, "")
        self._observer_url = raw_obs_url if obs_ok else ""
        self.edge_mode = edge_mode if edge_mode in ("auto", "motrix_edge", "r1pro_edge_bridge") else "auto"
        self._resolved_mode = "motrix_edge" if self.edge_mode == "auto" else self.edge_mode
        self.poll_hz = max(0.5, min(20.0, float(poll_hz)))
        self.lease_ttl_s = max(6.0, min(120.0, float(lease_ttl_s)))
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

        self._lock = threading.RLock()
        self._connected = False
        self._ready = False
        self._safe_stopped = False
        self._node_state = "UNKNOWN"
        self._edge_id = "motrix-edge"
        self._edge_version = ""
        self._health_detail = ""
        self._last_ok_ts = 0.0
        self._last_preview_ts = 0.0
        self._last_error = "" if url_ok else url_err
        self._consecutive_errors = 0
        self._reconnect_count = 0
        self.last_local_stop_reason = ""
        self.last_remote_stop_confirmed = False

        # Edge lease mirror state (Console-authoritative)
        self._edge_lease_id = ""
        self._edge_lease_version = 0
        self._edge_lease_holder = ""
        self._edge_lease_expires_mono = 0.0
        self._last_renew_mono = 0.0
        self._cam_calib_cache: dict[str, Any] | None = None
        self._cam_calib_ts = 0.0
        self._remote_lease_status: dict[str, Any] = {}

        # Adapter / session runtime metadata
        self._discover_meta: dict[str, Any] = {}
        self._adapter_current: dict[str, Any] = {}
        self._enabled_arms: list[str] = list(descriptor.arms_scope or [])
        self._enabled_cameras: list[str] = [c.key for c in descriptor.cameras]
        self._action_dim: int = len(descriptor.joints)
        self._policies_catalog: list[dict[str, Any]] = []
        self._infer_snapshot: dict[str, Any] = {}
        self._capture_snapshot: dict[str, Any] = {}
        self._capture_running = False
        self._preview_images: list[str] = []
        self._ee_pose_raw: list[float] = []
        self._observer_lock = threading.Lock()
        self._observer_jpegs: dict[str, bytes] = {}
        self._last_observer_ts = 0.0
        self._observer_backoff_until = 0.0
        self._observer_available = False
        self._motion_backoff_until = 0.0
        self._motion_last_ts = 0.0
        self._motion_hz = 0.0

        self._positions: dict[str, float] = {j.name: j.default for j in self.descriptor.joints}
        self._targets: dict[str, float] = dict(self._positions)
        self._velocities: dict[str, float] = {j.name: 0.0 for j in self.descriptor.joints}
        self._efforts: dict[str, float] = {j.name: 0.0 for j in self.descriptor.joints}
        self._coupled_stop_hook: Callable[[str], None] | None = None
        self._on_lease_lost_hook: Callable[[str], None] | None = None

        limits = httpx.Limits(max_keepalive_connections=8, max_connections=16, keepalive_expiry=30.0)
        self._http = httpx.Client(
            timeout=httpx.Timeout(connect=1.5, read=4.0, write=2.5, pool=1.5),
            limits=limits,
            trust_env=False,
        )
        self._task: asyncio.Task[Any] | None = None
        self._motion_task: asyncio.Task[Any] | None = None
        self._stop_event: asyncio.Event | None = None

    def set_coupled_stop_hook(self, hook: Callable[[str], None] | None) -> None:
        """Register coupled chassis/nav stop hook so Edge E-Stop / safe_stop halts the mobile base too."""
        self._coupled_stop_hook = hook

    def set_on_lease_lost_hook(self, hook: Callable[[str], None] | None) -> None:
        """Register callback invoked when remote Edge reports our lease expired/revoked/missing."""
        self._on_lease_lost_hook = hook

    # ---- Async Background Poller (with bounded exponential backoff + lease auto-renew) ----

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
        if self._observer_url:
            self._motion_task = loop.create_task(self._motion_poll_loop(), name=f"edge-motion-{self.descriptor.id}")

    async def stop_background(self) -> None:
        if self._stop_event is not None:
            self._stop_event.set()
        for t in (self._motion_task, self._task):
            if t is not None:
                t.cancel()
                try:
                    await t
                except asyncio.CancelledError:
                    pass
        self._motion_task = None
        self._task = None
        try:
            if self._resolved_mode == "motrix_edge" and self._edge_lease_id:
                self.revoke_edge_lease()
        except Exception:
            pass
        with self._lock:
            self._connected = False
        try:
            self._http.close()
        except Exception:
            pass

    async def _poll_loop(self) -> None:
        ok, err = is_allowed_bridge_url(self.base_url)
        if not ok:
            with self._lock:
                self._last_error = err
            return
        assert self._stop_event is not None
        period = 1.0 / self.poll_hz
        limits = httpx.Limits(max_keepalive_connections=6, max_connections=12, keepalive_expiry=30.0)
        async with httpx.AsyncClient(
            timeout=httpx.Timeout(connect=1.5, read=3.0, write=2.0, pool=1.5),
            limits=limits,
            trust_env=False,
        ) as client:
            while not self._stop_event.is_set():
                was_connected = self._connected
                try:
                    await self._poll_once_async(client)
                    if not was_connected and self._connected and self._consecutive_errors > 0:
                        with self._lock:
                            self._reconnect_count += 1
                    with self._lock:
                        self._consecutive_errors = 0
                except asyncio.CancelledError:
                    break
                except Exception as exc:
                    with self._lock:
                        self._connected = False
                        self._consecutive_errors += 1
                        self._last_error = str(exc)
                if self._connected:
                    wait_s = period
                else:
                    # Bounded exponential backoff: 0.5s -> 1.0s -> 2.0s max
                    wait_s = min(2.0, 0.5 * (2 ** min(2, max(0, self._consecutive_errors - 1))))
                try:
                    await asyncio.wait_for(self._stop_event.wait(), timeout=wait_s)
                except asyncio.TimeoutError:
                    pass

    async def _poll_once_async(self, client: httpx.AsyncClient) -> None:
        h_resp = await client.get(f"{self.base_url}/v1/health")
        if h_resp.status_code != 200:
            with self._lock:
                self._connected = False
                self._last_error = f"HTTP {h_resp.status_code}"
            return
        health = h_resp.json()
        self._ingest_health(health)

        if self.edge_mode == "auto" and not self._discover_meta and not _is_motrix_edge_health(health):
            try:
                d_resp = await client.post(f"{self.base_url}/v1/discover", json={})
                if d_resp.status_code == 200 and isinstance(d_resp.json().get("robot"), dict):
                    with self._lock:
                        self._resolved_mode = "r1pro_edge_bridge"
                        self._discover_meta = d_resp.json()["robot"]
            except Exception:
                pass

        if self._resolved_mode == "motrix_edge":
            # 1. Read-only adapter capabilities & session snapshots (no lease needed)
            try:
                c_resp = await client.get(f"{self.base_url}/v1/adapters/current")
                if c_resp.status_code == 200 and isinstance(c_resp.json(), dict):
                    self._ingest_adapter_current(c_resp.json())
            except Exception:
                pass
            try:
                l_resp = await client.get(f"{self.base_url}/v1/leases")
                if l_resp.status_code == 200 and isinstance(l_resp.json(), dict):
                    with self._lock:
                        self._remote_lease_status = l_resp.json()
            except Exception:
                pass
            try:
                inf_resp = await client.get(f"{self.base_url}/v1/infers")
                if inf_resp.status_code == 200 and isinstance(inf_resp.json(), dict):
                    self._ingest_infer_snapshot(inf_resp.json())
            except Exception:
                pass
            try:
                cap_resp = await client.get(f"{self.base_url}/v1/captures")
                if cap_resp.status_code == 200 and isinstance(cap_resp.json(), dict):
                    self._ingest_capture_snapshot(cap_resp.json())
            except Exception:
                pass

            # 2. If holding an Edge lease, auto-renew before TTL expiry and pull /v1/preview
            lease_id = self._edge_lease_id
            if lease_id:
                now = time.monotonic()
                if self._edge_lease_expires_mono > 0 and (self._edge_lease_expires_mono - now) < (self.lease_ttl_s * 0.55):
                    await self._renew_edge_lease_async(client)
                    lease_id = self._edge_lease_id
            if lease_id:
                try:
                    p_resp = await client.get(
                        f"{self.base_url}/v1/preview",
                        headers={"X-Lease-Id": lease_id},
                    )
                    if p_resp.status_code == 200 and isinstance(p_resp.json(), dict):
                        self._ingest_preview(p_resp.json())
                    elif p_resp.status_code in (403, 409, 410):
                        self._handle_remote_lease_lost(f"preview_http_{p_resp.status_code}")
                except Exception:
                    pass
            elif self._observer_url:
                # 3. Fallback to /observe only if fast /v1/motion/state stream is not active
                now = time.monotonic()
                motion_live = (now - self._motion_last_ts) < 1.0
                if not motion_live and (now - self._last_observer_ts) >= 0.40 and now >= self._observer_backoff_until:
                    try:
                        o_resp = await client.get(f"{self._observer_url}/observe", timeout=1.5)
                        if o_resp.status_code == 200 and isinstance(o_resp.json(), dict):
                            self._ingest_pipeline_observe(o_resp.json())
                        else:
                            self._observer_backoff_until = time.monotonic() + 10.0
                    except Exception:
                        self._observer_backoff_until = time.monotonic() + 10.0
        else:
            try:
                c_resp = await client.get(f"{self.base_url}/v1/capture/status")
                if c_resp.status_code == 200 and isinstance(c_resp.json(), dict):
                    with self._lock:
                        self._capture_running = bool(c_resp.json().get("running", False))
            except Exception:
                pass

    def refresh_sync(self) -> bool:
        """Synchronous single-shot health + adapter/session/preview refresh."""
        ok, err = is_allowed_bridge_url(self.base_url)
        if not ok:
            with self._lock:
                self._last_error = err
            return False
        try:
            h_resp = self._http.get(f"{self.base_url}/v1/health")
            if h_resp.status_code != 200:
                with self._lock:
                    self._connected = False
                    self._last_error = f"HTTP {h_resp.status_code}"
                return False
            health = h_resp.json()
            self._ingest_health(health)

            if self.edge_mode == "auto" and not self._discover_meta and not _is_motrix_edge_health(health):
                try:
                    d_resp = self._http.post(f"{self.base_url}/v1/discover", json={})
                    if d_resp.status_code == 200 and isinstance(d_resp.json().get("robot"), dict):
                        with self._lock:
                            self._resolved_mode = "r1pro_edge_bridge"
                            self._discover_meta = d_resp.json()["robot"]
                except Exception:
                    pass

            if self._resolved_mode == "motrix_edge":
                try:
                    c_resp = self._http.get(f"{self.base_url}/v1/adapters/current")
                    if c_resp.status_code == 200 and isinstance(c_resp.json(), dict):
                        self._ingest_adapter_current(c_resp.json())
                except Exception:
                    pass
                try:
                    l_resp = self._http.get(f"{self.base_url}/v1/leases")
                    if l_resp.status_code == 200 and isinstance(l_resp.json(), dict):
                        with self._lock:
                            self._remote_lease_status = l_resp.json()
                except Exception:
                    pass
                try:
                    inf_resp = self._http.get(f"{self.base_url}/v1/infers")
                    if inf_resp.status_code == 200 and isinstance(inf_resp.json(), dict):
                        self._ingest_infer_snapshot(inf_resp.json())
                except Exception:
                    pass
                try:
                    cap_resp = self._http.get(f"{self.base_url}/v1/captures")
                    if cap_resp.status_code == 200 and isinstance(cap_resp.json(), dict):
                        self._ingest_capture_snapshot(cap_resp.json())
                except Exception:
                    pass
                lease_id = self._edge_lease_id
                if lease_id:
                    try:
                        p_resp = self._http.get(
                            f"{self.base_url}/v1/preview",
                            headers={"X-Lease-Id": lease_id},
                        )
                        if p_resp.status_code == 200 and isinstance(p_resp.json(), dict):
                            self._ingest_preview(p_resp.json())
                        elif p_resp.status_code in (403, 409, 410):
                            self._handle_remote_lease_lost(f"preview_http_{p_resp.status_code}")
                    except Exception:
                        pass
            else:
                try:
                    c_resp = self._http.get(f"{self.base_url}/v1/capture/status")
                    if c_resp.status_code == 200 and isinstance(c_resp.json(), dict):
                        with self._lock:
                            self._capture_running = bool(c_resp.json().get("running", False))
                except Exception:
                    pass
            return True
        except Exception as exc:
            with self._lock:
                self._connected = False
                self._consecutive_errors += 1
                self._last_error = str(exc)
            return False

    # ---- Edge Lease Lifecycle (Console-Authoritative <-> Edge Mirror) ----

    def install_edge_lease(
        self,
        lease_id: str,
        holder_subject_id: str,
        purpose: str = "control",
        ttl_s: float | None = None,
    ) -> dict[str, Any]:
        """Install Console-generated lease mirror on `motrix-edge` via POST /v1/leases."""
        if self._resolved_mode == "auto":
            self.refresh_sync()
        if self._resolved_mode != "motrix_edge":
            return {"status": "local_only", "mode": self._resolved_mode}
        ttl = float(ttl_s or self.lease_ttl_s)
        # Ensure we have edge_id from /v1/health before installing lease
        if not self._connected:
            self.refresh_sync()
        payload = {
            "lease_id": lease_id,
            "edge_id": self._edge_id or "motrix-edge",
            "holder_subject_id": holder_subject_id,
            "purpose": purpose,
            "state": "active",
            "expires_at": _beijing_expires_iso(ttl),
            "lease_version": 1,
            "ttl": ttl,
        }
        res = self._post("/v1/leases", payload, include_lease_header=False)
        now = time.monotonic()
        with self._lock:
            self._edge_lease_id = lease_id
            self._edge_lease_version = 1
            self._edge_lease_holder = holder_subject_id
            self._edge_lease_expires_mono = now + ttl
            self._last_renew_mono = now
            self._remote_lease_status = dict(res)
        # Immediately pull a fresh /v1/preview so 3D URDF & joint feedback populate on lease grant
        try:
            p_resp = self._http.get(f"{self.base_url}/v1/preview", headers={"X-Lease-Id": lease_id})
            if p_resp.status_code == 200 and isinstance(p_resp.json(), dict):
                self._ingest_preview(p_resp.json())
        except Exception:
            pass
        return res

    def renew_edge_lease_if_needed(self, force: bool = False) -> dict[str, Any] | None:
        """Renew Edge lease mirror via POST /v1/leases/{id}:renew (rate-limited unless forced)."""
        if self._resolved_mode != "motrix_edge":
            return None
        with self._lock:
            lease_id = self._edge_lease_id
            if not lease_id:
                return None
            now = time.monotonic()
            if not force and (now - self._last_renew_mono) < 2.0 and (self._edge_lease_expires_mono - now) > 4.0:
                return None
            next_ver = self._edge_lease_version + 1
        ttl = self.lease_ttl_s
        try:
            res = self._post(
                f"/v1/leases/{lease_id}:renew",
                {"lease_version": next_ver, "expires_at": _beijing_expires_iso(ttl)},
                include_lease_header=False,
            )
        except SafetyError as exc:
            if exc.status_code in (403, 404, 409, 410):
                self._handle_remote_lease_lost(f"renew_rejected_{exc.status_code}:{exc.message}")
            raise
        now = time.monotonic()
        with self._lock:
            if self._edge_lease_id == lease_id:
                self._edge_lease_version = next_ver
                self._edge_lease_expires_mono = now + ttl
                self._last_renew_mono = now
        return res

    async def _renew_edge_lease_async(self, client: httpx.AsyncClient) -> None:
        with self._lock:
            lease_id = self._edge_lease_id
            if not lease_id:
                return
            next_ver = self._edge_lease_version + 1
        ttl = self.lease_ttl_s
        try:
            resp = await client.post(
                f"{self.base_url}/v1/leases/{lease_id}:renew",
                json={"lease_version": next_ver, "expires_at": _beijing_expires_iso(ttl)},
            )
            if resp.status_code == 200:
                now = time.monotonic()
                with self._lock:
                    if self._edge_lease_id == lease_id:
                        self._edge_lease_version = next_ver
                        self._edge_lease_expires_mono = now + ttl
                        self._last_renew_mono = now
            elif resp.status_code in (403, 404, 409, 410):
                self._handle_remote_lease_lost(f"async_renew_http_{resp.status_code}")
        except Exception:
            pass

    def revoke_edge_lease(self) -> dict[str, Any] | None:
        """Revoke current Edge lease mirror cleanly via POST /v1/leases/{id}:revoke."""
        with self._lock:
            lease_id = self._edge_lease_id
            self._edge_lease_id = ""
            self._edge_lease_version = 0
            self._edge_lease_holder = ""
            self._edge_lease_expires_mono = 0.0
        if self._resolved_mode != "motrix_edge" or not lease_id:
            return None
        try:
            resp = self._http.post(f"{self.base_url}/v1/leases/{lease_id}:revoke", json={}, timeout=1.5)
            return resp.json() if resp.status_code < 400 else {"status": "ignored", "http": resp.status_code}
        except Exception:
            return None

    def _handle_remote_lease_lost(self, reason: str) -> None:
        with self._lock:
            had_lease = bool(self._edge_lease_id)
            self._edge_lease_id = ""
            self._edge_lease_version = 0
            self._edge_lease_expires_mono = 0.0
            self._last_error = f"edge_lease_lost:{reason}"
        if had_lease and self._on_lease_lost_hook is not None:
            try:
                self._on_lease_lost_hook(reason)
            except Exception:
                pass

    # ---- Telemetry Ingestion ----

    def _ingest_health(self, health: dict[str, Any]) -> None:
        trigger_coupled = False
        with self._lock:
            self._connected = True
            self._last_ok_ts = time.monotonic()
            self._last_error = ""
            prev_stopped = self._safe_stopped
            if _is_motrix_edge_health(health):
                if self.edge_mode == "auto":
                    self._resolved_mode = "motrix_edge"
                self._edge_id = _extract_edge_id(health)
                self._edge_version = str(health.get("version") or "")
                robot = health.get("robot")
                has_robot = isinstance(robot, dict) and bool(robot.get("name") or robot.get("type"))
                if has_robot:
                    self._discover_meta = dict(robot)
                adapters_obj = health.get("adapters")
                if isinstance(adapters_obj, dict) and isinstance(adapters_obj.get("policies"), list):
                    self._policies_catalog = [p for p in adapters_obj["policies"] if isinstance(p, dict)]
                status_ok = str(health.get("status", "")).lower() == "ok"
                self._ready = status_ok and has_robot and self._node_state != "ERROR"
                self._health_detail = (
                    f"node={self._node_state} robot={robot.get('name')}" if has_robot else f"node={self._node_state} (等待绑定机器人 Adapter)"
                )
            else:
                self._ready = bool(health.get("ok", True))
                self._safe_stopped = bool(health.get("safe_stopped", False))
                self._health_detail = str(health.get("detail") or "")
            if self._safe_stopped and not prev_stopped:
                trigger_coupled = True
        if trigger_coupled and self._coupled_stop_hook is not None:
            try:
                self._coupled_stop_hook("edge_safe_stopped")
            except Exception:
                pass

    def _ingest_adapter_current(self, cfg: dict[str, Any]) -> None:
        with self._lock:
            self._adapter_current = dict(cfg)
            enabled_blk = cfg.get("enabled") if isinstance(cfg.get("enabled"), dict) else {}
            arms = enabled_blk.get("arms") if "arms" in enabled_blk else cfg.get("enabled_arms")
            if isinstance(arms, dict):
                active_arms = [str(k) for k, v in arms.items() if v]
                if active_arms:
                    self._enabled_arms = active_arms
            elif isinstance(arms, list) and arms:
                self._enabled_arms = [str(a) for a in arms]
            cams = enabled_blk.get("cameras") if "cameras" in enabled_blk else cfg.get("enabled_cameras")
            if isinstance(cams, dict):
                self._enabled_cameras = [str(k) for k, v in cams.items() if v]
            elif isinstance(cams, list):
                self._enabled_cameras = [str(c) for c in cams]
            adims = cfg.get("action_dims")
            if isinstance(adims, dict) and isinstance(adims.get("joint"), int) and adims["joint"] > 0:
                self._action_dim = int(adims["joint"]) + int(adims.get("gripper") or 0)
            elif isinstance(cfg.get("action_dim"), int) and cfg["action_dim"] > 0:
                self._action_dim = int(cfg["action_dim"])

    def _ingest_infer_snapshot(self, snap: dict[str, Any]) -> None:
        trigger_coupled = False
        with self._lock:
            self._infer_snapshot = dict(snap)
            ns = str(snap.get("node_state") or "").upper()
            if ns:
                prev_stopped = self._safe_stopped
                self._node_state = ns
                self._safe_stopped = ns == "ERROR"
                if self._safe_stopped and not prev_stopped:
                    trigger_coupled = True
            cap_st = snap.get("capture_status")
            if isinstance(cap_st, dict) and "running" in cap_st:
                self._capture_running = bool(cap_st["running"])
        if trigger_coupled and self._coupled_stop_hook is not None:
            try:
                self._coupled_stop_hook("edge_node_error")
            except Exception:
                pass

    def _ingest_capture_snapshot(self, snap: dict[str, Any]) -> None:
        with self._lock:
            self._capture_snapshot = dict(snap)
            ns = str(snap.get("node_state") or "").upper()
            if ns:
                self._node_state = ns
                if ns == "ERROR":
                    self._safe_stopped = True
            cap_st = snap.get("capture_status")
            if isinstance(cap_st, dict) and "running" in cap_st:
                self._capture_running = bool(cap_st["running"])

    def _ingest_preview(self, preview: dict[str, Any]) -> None:
        obs_block = preview.get("observation") if isinstance(preview.get("observation"), dict) else preview
        qpos = obs_block.get("qpos") or obs_block.get("joint_positions")
        arms = obs_block.get("arms")
        images = obs_block.get("images")
        pose = obs_block.get("pose")
        with self._lock:
            self._last_preview_ts = time.monotonic()
            if isinstance(arms, list) and arms:
                self._enabled_arms = [str(a) for a in arms]
            if isinstance(images, list):
                self._preview_images = [str(i) for i in images]
            elif isinstance(images, dict):
                self._preview_images = [str(k) for k in images.keys()]
            if isinstance(pose, list):
                self._ee_pose_raw = [_finite(v, 0.0) for v in pose]
            if isinstance(qpos, dict):
                for k, v in qpos.items():
                    if k in self._positions:
                        self._positions[k] = round(_finite(v, self._positions[k]), 5)
            elif isinstance(qpos, list) and qpos:
                ordered = self._edge_ordered_joint_names(len(qpos))
                for idx, jname in enumerate(ordered):
                    if idx < len(qpos) and jname in self._positions:
                        self._positions[jname] = round(_finite(qpos[idx], self._positions[jname]), 5)

    def _ingest_pipeline_observe(self, data: dict[str, Any]) -> bool:
        """Ingest read-only `robot-pipeline` GET /observe payload (qpos, action, pose, JPEG images)."""
        decoded_jpegs: dict[str, bytes] = {}
        for k, v in data.items():
            if isinstance(k, str) and k.startswith("images/") and isinstance(v, str) and len(v) > 32:
                cam_name = k[len("images/"):]
                try:
                    raw = base64.b64decode(v, validate=False)
                    if raw[:2] == b"\xff\xd8":
                        decoded_jpegs[cam_name] = raw
                except Exception:
                    continue
        qpos = data.get("qpos")
        action = data.get("action")
        pose = data.get("pose")
        now = time.monotonic()
        with self._lock:
            self._last_observer_ts = now
            self._last_preview_ts = now
            self._observer_available = True
            self._observer_backoff_until = 0.0
            if decoded_jpegs:
                self._observer_jpegs.update(decoded_jpegs)
                self._preview_images = list(self._observer_jpegs.keys())
            if isinstance(pose, list):
                self._ee_pose_raw = [_finite(v, 0.0) for v in pose]
            if isinstance(qpos, list) and qpos:
                ordered = self._edge_ordered_joint_names(len(qpos))
                for idx, jname in enumerate(ordered):
                    if idx < len(qpos) and jname in self._positions:
                        self._positions[jname] = round(_finite(qpos[idx], self._positions[jname]), 5)
            if isinstance(action, list) and action:
                ordered = self._edge_ordered_joint_names(len(action))
                for idx, jname in enumerate(ordered):
                    if idx < len(action) and jname in self._targets:
                        self._targets[jname] = round(_finite(action[idx], self._targets[jname]), 5)
        return bool(decoded_jpegs or qpos)

    async def _motion_poll_loop(self) -> None:
        """High-rate (20 Hz) lightweight read-only joint/velocity/torque poller via :8090/v1/motion/state (~2 KB JSON)."""
        assert self._stop_event is not None
        limits = httpx.Limits(max_keepalive_connections=2, max_connections=4, keepalive_expiry=30.0)
        async with httpx.AsyncClient(
            timeout=httpx.Timeout(connect=0.8, read=1.2, write=1.0, pool=0.8),
            limits=limits,
            trust_env=False,
        ) as client:
            while not self._stop_event.is_set():
                now = time.monotonic()
                if now < self._motion_backoff_until or not self._observer_url:
                    wait_s = min(1.0, max(0.2, self._motion_backoff_until - now))
                    try:
                        await asyncio.wait_for(self._stop_event.wait(), timeout=wait_s)
                    except asyncio.TimeoutError:
                        pass
                    continue
                t0 = time.monotonic()
                try:
                    resp = await client.get(f"{self._observer_url}/v1/motion/state")
                    if resp.status_code == 200:
                        data = resp.json()
                        if isinstance(data, dict) and self._ingest_motion_state(data):
                            pass
                        else:
                            self._motion_backoff_until = time.monotonic() + 10.0
                    else:
                        self._motion_backoff_until = time.monotonic() + 10.0
                except Exception:
                    self._motion_backoff_until = time.monotonic() + 10.0
                elapsed = time.monotonic() - t0
                sleep_s = max(0.015, 0.045 - elapsed)  # target ~20–22 Hz smooth 3D mirror
                try:
                    await asyncio.wait_for(self._stop_event.wait(), timeout=sleep_s)
                except asyncio.TimeoutError:
                    pass

    def _ingest_motion_state(self, data: dict[str, Any]) -> bool:
        """Ingest lightweight `GET /v1/motion/state` (2 KB, zero JPEG overhead) for 20 Hz 3D digital twin."""
        obs = data.get("observation") if isinstance(data.get("observation"), dict) else data
        qpos = obs.get("observations/qpos") or obs.get("qpos")
        action = obs.get("action")
        pose = obs.get("observations/pose") or obs.get("pose")
        vel = obs.get("observations/joint_velocity")
        torque = obs.get("observations/torque")
        if not isinstance(qpos, list) or not qpos:
            return False
        now = time.monotonic()
        with self._lock:
            prev_ts = self._motion_last_ts
            if prev_ts > 0 and (now - prev_ts) > 1e-3:
                inst_hz = min(60.0, 1.0 / (now - prev_ts))
                self._motion_hz = round(0.94 * self._motion_hz + 0.06 * inst_hz, 1) if self._motion_hz > 0 else round(inst_hz, 1)
            self._motion_last_ts = now
            self._last_preview_ts = now
            self._observer_available = True
            self._motion_backoff_until = 0.0
            ordered = self._edge_ordered_joint_names(len(qpos))
            for idx, jname in enumerate(ordered):
                if idx < len(qpos) and jname in self._positions:
                    self._positions[jname] = round(_finite(qpos[idx], self._positions[jname]), 5)
            if isinstance(action, list) and action:
                for idx, jname in enumerate(ordered):
                    if idx < len(action) and jname in self._targets:
                        self._targets[jname] = round(_finite(action[idx], self._targets[jname]), 5)
            if isinstance(pose, list):
                self._ee_pose_raw = [_finite(v, 0.0) for v in pose]
            # 12D joint_velocity / torque map to non-gripper arm joints in order
            arm_joints = [j for j in ordered if not j.endswith("_gripper")]
            if isinstance(vel, list) and vel:
                for idx, jname in enumerate(arm_joints):
                    if idx < len(vel) and jname in self._velocities:
                        self._velocities[jname] = round(_finite(vel[idx], 0.0), 4)
            if isinstance(torque, list) and torque:
                for idx, jname in enumerate(arm_joints):
                    if idx < len(torque) and jname in self._efforts:
                        self._efforts[jname] = round(_finite(torque[idx], 0.0), 4)
        return True

    def fetch_camera_jpeg(self, stream_key: str) -> bytes | None:
        """Return live JPEG frame from companion read-only `robot-pipeline` /observe (coalesced across slots)."""
        key = stream_key[len("images/"):] if stream_key.startswith("images/") else stream_key
        now = time.monotonic()
        with self._lock:
            cached = self._observer_jpegs.get(key)
            fresh = (now - self._last_observer_ts) < 0.30
        if cached and fresh:
            return cached
        if not self._observer_url or now < self._observer_backoff_until:
            return cached
        with self._observer_lock:
            now2 = time.monotonic()
            with self._lock:
                cached2 = self._observer_jpegs.get(key)
                if cached2 and (now2 - self._last_observer_ts) < 0.30:
                    return cached2
            try:
                resp = self._http.get(f"{self._observer_url}/observe", timeout=1.5)
                if resp.status_code == 200 and isinstance(resp.json(), dict):
                    self._ingest_pipeline_observe(resp.json())
                else:
                    self._observer_backoff_until = time.monotonic() + 10.0
            except Exception:
                self._observer_backoff_until = time.monotonic() + 10.0
        with self._lock:
            return self._observer_jpegs.get(key)

    def fetch_workspace_camera_calibration(self, camera_key: str = "cam_head") -> dict[str, Any]:
        """Return calibrated camera-to-URDF-base extrinsics and intrinsics for 3D workspace reconstruction."""
        key = camera_key[len("images/"):] if camera_key.startswith("images/") else camera_key
        now = time.monotonic()
        raw_payload: dict[str, Any] | None = None
        with self._lock:
            if self._cam_calib_cache is not None and (now - self._cam_calib_ts) < 30.0:
                raw_payload = self._cam_calib_cache

        if raw_payload is None:
            endpoints: list[str] = []
            if self._observer_url:
                endpoints.append(f"{self._observer_url}/v1/cameras")
            if self.base_url and self._resolved_mode == "r1pro_edge_bridge":
                endpoints.append(f"{self.base_url}/v1/cameras")
            for ep in endpoints:
                try:
                    resp = self._http.get(ep, timeout=1.5)
                    if resp.status_code == 200:
                        data = resp.json()
                        if isinstance(data, dict) and (isinstance(data.get("cameras"), (dict, list)) or isinstance(data.get("frames"), dict)):
                            raw_payload = data
                            with self._lock:
                                self._cam_calib_cache = data
                                self._cam_calib_ts = time.monotonic()
                            break
                except Exception:
                    continue

        # Calibrated Piper Dual D405 default (URDF base_link frame; left_base_link offset = [0, +0.3375, +0.0882])
        default_t_urdf_cam = [
            0.0445721499, -0.9228290988, 0.3826222382, 0.0670441695,
            -0.9989983576, -0.0432506150, 0.0120692116, 0.0056091939,
            0.0054407519, -0.3827756411, -0.9238263951, 0.7683316509,
            0.0, 0.0, 0.0, 1.0,
        ]
        t_urdf_cam = list(default_t_urdf_cam)
        calibrated = False
        rms_m: float | None = None
        world_frame = "base_link"
        width = 640
        height = 480
        fx, fy, cx, cy = 605.0, 605.0, 320.0, 240.0
        intrinsics_source = "default_d405_640x480"
        has_hardware_depth = False
        source = "piper_dual_default"

        if isinstance(raw_payload, dict):
            frames = raw_payload.get("frames") if isinstance(raw_payload.get("frames"), dict) else {}
            world_frame = str(frames.get("world") or "left_base")

            # Merge camera metadata from top-level `cameras` (list or dict) and `frames.cameras[key]`
            cam_meta: dict[str, Any] = {}
            top_cams = raw_payload.get("cameras")
            if isinstance(top_cams, dict) and isinstance(top_cams.get(key), dict):
                cam_meta.update(top_cams[key])
            elif isinstance(top_cams, list):
                for item in top_cams:
                    if isinstance(item, dict) and str(item.get("name") or item.get("key") or "") == key:
                        cam_meta.update(item)
                        break
            frame_cams = frames.get("cameras") if isinstance(frames.get("cameras"), dict) else {}
            if isinstance(frame_cams.get(key), dict):
                cam_meta.update(frame_cams[key])

            cam_info = cam_meta or None
            if cam_info:
                raw_t = cam_info.get("T_world_cam")
                if isinstance(raw_t, list) and len(raw_t) == 16 and all(isinstance(v, (int, float)) for v in raw_t):
                    t_urdf_cam = [float(v) for v in raw_t]
                    # Translate from hardware world frame (left_base) into Piper Dual URDF base_link
                    if world_frame == "left_base":
                        t_urdf_cam[7] += 0.3375
                        t_urdf_cam[11] += 0.0882
                    elif world_frame == "right_base":
                        t_urdf_cam[7] -= 0.3375
                        t_urdf_cam[11] += 0.0882
                    calibrated = bool(cam_info.get("calibrated", True))
                    source = "edge_v1_cameras"
                elif isinstance(raw_t, list) and len(raw_t) == 4 and all(isinstance(r, list) and len(r) == 4 for r in raw_t):
                    flat = [float(v) for row in raw_t for v in row]
                    if world_frame == "left_base":
                        flat[7] += 0.3375
                        flat[11] += 0.0882
                    elif world_frame == "right_base":
                        flat[7] -= 0.3375
                        flat[11] += 0.0882
                    t_urdf_cam = flat
                    calibrated = bool(cam_info.get("calibrated", True))
                    source = "edge_v1_cameras"

                if isinstance(cam_info.get("rms_m"), (int, float)):
                    rms_m = float(cam_info["rms_m"])

                img_size = cam_info.get("image_size")
                if isinstance(img_size, list) and len(img_size) == 2:
                    width = max(64, int(img_size[0] or 640))
                    height = max(64, int(img_size[1] or 480))
                elif cam_info.get("width") and cam_info.get("height"):
                    width = max(64, int(cam_info["width"]))
                    height = max(64, int(cam_info["height"]))

                intr = cam_info.get("intrinsics") if isinstance(cam_info.get("intrinsics"), dict) else {}
                rfx = float(intr.get("fx") or 0.0)
                rfy = float(intr.get("fy") or 0.0)
                if rfx > 1.0 and rfy > 1.0:
                    fx = rfx
                    fy = rfy
                    cx = float(intr.get("cx") or (width * 0.5))
                    cy = float(intr.get("cy") or (height * 0.5))
                    intrinsics_source = "hardware"
                else:
                    cx = width * 0.5
                    cy = height * 0.5

                has_hardware_depth = cam_info.get("depth") not in (None, False, "", "none")

        return {
            "ok": True,
            "robot_id": self.descriptor.id,
            "camera_key": key,
            "stream_url": f"/api/robots/{self.descriptor.id}/camera/{key}",
            "is_live_camera": bool(self._observer_url),
            "calibrated": calibrated,
            "source": source,
            "world_frame": world_frame,
            "urdf_frame": "base_link",
            "rms_m": rms_m,
            "has_hardware_depth": has_hardware_depth,
            "depth_mode": "hardware_metric" if has_hardware_depth else "rgb_tabletop_relief",
            "T_urdf_cam": t_urdf_cam,
            "intrinsics": {
                "fx": fx,
                "fy": fy,
                "cx": cx,
                "cy": cy,
                "width": width,
                "height": height,
                "source": intrinsics_source,
            },
            "table_z": 0.0,
            "workspace_bounds": {
                "x_min": 0.16,
                "x_max": 0.62,
                "y_min": -0.40,
                "y_max": 0.40,
                "z_min": -0.01,
                "z_max": 0.35,
            },
        }

    def _edge_ordered_joint_names(self, expected_len: int | None = None) -> list[str]:
        """Map Edge action/qpos layout to canonical robot joint names.

        Supports:
          - R1 Pro dual-arm 16D: left_arm_1..7, left_gripper, right_arm_1..7, right_gripper
          - Piper Dual-Arm 14D: left_j1..6, left_gripper, right_j1..6, right_gripper
          - Piper Single-Arm 7D (enabled_arms=['right'] or ['left']): <side>_j1..6, <side>_gripper
        """
        names = [j.name for j in self.descriptor.joints]
        if "left_arm_7" in names and "right_arm_7" in names:
            left_seq = [*(f"left_arm_{i}" for i in range(1, 8)), "left_gripper"]
            right_seq = [*(f"right_arm_{i}" for i in range(1, 8)), "right_gripper"]
            if self._enabled_arms == ["left"] or expected_len == 8:
                return left_seq if self._enabled_arms != ["right"] else right_seq
            if self._enabled_arms == ["right"]:
                return right_seq
            return left_seq + right_seq

        if "left_j6" in names and "right_j6" in names:
            left_seq = [*(f"left_j{i}" for i in range(1, 7)), "left_gripper"]
            right_seq = [*(f"right_j{i}" for i in range(1, 7)), "right_gripper"]
            if self._enabled_arms == ["right"]:
                return right_seq
            if self._enabled_arms == ["left"]:
                return left_seq
            if expected_len == 7:
                return right_seq if self._enabled_arms == ["right"] else left_seq
            return left_seq + right_seq

        return names

    def _require_writable(self, op_name: str) -> None:
        if self.descriptor.readonly_only:
            raise SafetyError(
                403,
                "edge_readonly",
                f"EdgeConnector '{self.descriptor.id}' 当前处于只读保护模式 (readonly_only=True)，禁止执行 {op_name}。",
            )

    def _request(
        self,
        method: str,
        path: str,
        payload: dict[str, Any] | None = None,
        params: dict[str, Any] | None = None,
        headers: dict[str, str] | None = None,
        include_lease_header: bool = True,
    ) -> dict[str, Any]:
        ok, err = is_allowed_bridge_url(self.base_url)
        if not ok:
            raise SafetyError(400, "edge_url_blocked", err)
        req_headers = {"Content-Type": "application/json", **(headers or {})}
        if include_lease_header and self._edge_lease_id:
            req_headers.setdefault("X-Lease-Id", self._edge_lease_id)
        try:
            resp = self._http.request(
                method,
                f"{self.base_url}{path}",
                json=payload if method in ("POST", "PUT", "PATCH") else None,
                params=params,
                headers=req_headers,
            )
        except Exception as exc:
            raise SafetyError(502, "edge_unreachable", f"无法请求 {self.base_url}{path}: {exc}") from exc
        try:
            body = resp.json()
        except Exception:
            body = {"detail": resp.text[:240]}
        if resp.status_code >= 400:
            code = "edge_rejected"
            if resp.status_code == 409:
                code = "edge_conflict"
            elif resp.status_code == 410:
                code = "edge_lease_expired"
            raise SafetyError(
                resp.status_code if resp.status_code in (400, 403, 404, 409, 410, 422, 501, 503) else 502,
                code,
                str(body.get("detail") or body.get("error") or body.get("message") or f"HTTP {resp.status_code}"),
            )
        return body if isinstance(body, dict) else {"result": body}

    def _post(
        self,
        path: str,
        payload: dict[str, Any] | None = None,
        headers: dict[str, str] | None = None,
        include_lease_header: bool = True,
    ) -> dict[str, Any]:
        return self._request("POST", path, payload=payload or {}, headers=headers, include_lease_header=include_lease_header)

    def _send_edge_command(self, capability: str, params: dict[str, Any] | None = None) -> dict[str, Any]:
        """Submit canonical `motrix-edge` CommandRequest to POST /v1/commands and check receipt status."""
        req_body = {
            "command_id": f"cmd-{uuid.uuid4().hex[:12]}",
            "lease_id": self._edge_lease_id or None,
            "capability": capability,
            "params": params or {},
        }
        res = self._post("/v1/commands", req_body, include_lease_header=True)
        status = str(res.get("status") or "").lower()
        if status in ("rejected", "error"):
            err_msg = str(res.get("error") or f"Edge 命令 {capability} 被拒绝")
            err_code = str(res.get("code") or "edge_command_rejected")
            http_status = 400 if status == "rejected" else 502
            raise SafetyError(http_status, err_code, err_msg)
        return res

    def get_edge_status(self) -> dict[str, Any]:
        """Detailed Edge runtime diagnostics for /api/robots/{id}/edge/status."""
        with self._lock:
            now = time.monotonic()
            age_ms = round(max(0.0, now - self._last_ok_ts) * 1000.0, 1) if self._last_ok_ts > 0 else 9999.0
            lease_rem_s = round(max(0.0, self._edge_lease_expires_mono - now), 2) if self._edge_lease_id else 0.0
            return {
                "robot_id": self.descriptor.id,
                "base_url": self.base_url,
                "edge_mode": self._resolved_mode,
                "edge_id": self._edge_id,
                "edge_version": self._edge_version,
                "connected": self._connected and age_ms < 4000.0,
                "ready": self._ready,
                "node_state": self._node_state,
                "safe_stopped": self._safe_stopped,
                "health_detail": self._health_detail,
                "feedback_age_ms": age_ms,
                "consecutive_errors": self._consecutive_errors,
                "reconnect_count": self._reconnect_count,
                "last_error": self._last_error,
                "edge_lease": {
                    "active": bool(self._edge_lease_id),
                    "lease_id": self._edge_lease_id,
                    "lease_version": self._edge_lease_version,
                    "holder": self._edge_lease_holder,
                    "remaining_s": lease_rem_s,
                    "remote_status": dict(self._remote_lease_status),
                },
                "adapter": dict(self._discover_meta),
                "adapter_current": dict(self._adapter_current),
                "enabled_arms": list(self._enabled_arms),
                "enabled_cameras": list(self._enabled_cameras),
                "action_dim": self._action_dim,
                "preview_images": list(self._preview_images),
                "observer_url": self._observer_url,
                "observer_available": self._observer_available,
                "ee_pose_raw": list(self._ee_pose_raw),
                "policies_catalog": list(self._policies_catalog),
                "infer_snapshot": dict(self._infer_snapshot),
                "capture_snapshot": dict(self._capture_snapshot),
                "last_remote_stop_confirmed": self.last_remote_stop_confirmed,
            }

    def webrtc_offer(self, sdp: str, sdp_type: str = "offer") -> dict[str, Any]:
        """Forward WebRTC SDP offer to `motrix-edge` POST /v1/webrtc/offer (requires active Edge lease)."""
        if self._resolved_mode != "motrix_edge":
            raise SafetyError(501, "edge_webrtc_unsupported", f"当前模式 {self._resolved_mode} 不支持 /v1/webrtc/offer。")
        if not self._edge_lease_id:
            raise SafetyError(409, "edge_lease_required", "WebRTC 推流需要有效的 Edge 租约，请先申请控制权。")
        res = self._post("/v1/webrtc/offer", {"sdp": sdp, "type": sdp_type}, include_lease_header=True)
        with self._lock:
            cams = list(self._preview_images or self._enabled_cameras)
        return {**res, "cameras": cams}

    # ---- RobotConnector Interface ----

    def step(self, dt: float) -> None:
        return None

    def get_observation(self) -> ObservationSnapshot:
        with self._lock:
            now = time.monotonic()
            latest_ts = max(self._last_ok_ts, self._motion_last_ts)
            age = round(max(0.0, now - latest_ts), 3) if latest_ts > 0 else 999.0
            health_age = max(0.0, now - self._last_ok_ts) if self._last_ok_ts > 0 else 999.0
            fresh = self._connected and health_age < 4.0
            safe_stopped = self._safe_stopped
            ready = self._ready
            node_state = self._node_state
            detail = self._health_detail
            last_error = self._last_error
            positions = dict(self._positions)
            targets = dict(self._targets)
            infer_snap = dict(self._infer_snapshot)
            cap_running = self._capture_running
            preview_images = list(self._preview_images)
            enabled_arms = list(self._enabled_arms)
            action_dim = self._action_dim
            policies_cat = list(self._policies_catalog)
            edge_lease_id = self._edge_lease_id
            resolved_mode = self._resolved_mode

        interlocks: list[InterlockItem] = []
        if not fresh:
            interlocks.append(
                InterlockItem(
                    code="edge_disconnected",
                    label="Edge 通信链路",
                    severity="block",
                    detail=f"Edge ({resolved_mode}) 未连接 ({last_error or f'age={age:.1f}s'})",
                )
            )
        elif safe_stopped:
            interlocks.append(
                InterlockItem(
                    code="edge_safe_stopped",
                    label="Edge 安全锁止",
                    severity="block",
                    detail=f"Edge 处于锁止/ERROR 态 (node_state={node_state})，需排查现场并显式 reset 解除。",
                )
            )
        elif not ready:
            interlocks.append(
                InterlockItem(
                    code="edge_not_ready",
                    label="Edge 就绪检查",
                    severity="warn",
                    detail=detail or "Edge 等待机器人 Adapter / 传感器就绪",
                )
            )

        infer_running = bool(infer_snap.get("continuous", False) or infer_snap.get("state") == "RUNNING")
        active_policy = str(infer_snap.get("policy") or "")
        prompt_text = str(infer_snap.get("prompt") or "")
        available_ckpts = [
            {
                "id": str(p.get("type") or ""),
                "name": str(p.get("class") or p.get("type") or ""),
                "family": str(p.get("type") or "openpi"),
                "action_dim": action_dim,
                "path": f"edge://{self._edge_id}/policy/{p.get('type')}",
                "compatible": True,
                "note": f"Edge policy adapter ({p.get('module') or ''})",
            }
            for p in policies_cat
            if p.get("type")
        ]

        motion_live = (time.monotonic() - self._motion_last_ts) < 1.5
        effective_hz = self._motion_hz if (fresh and motion_live and self._motion_hz > 0) else (self.poll_hz if fresh else 0.0)
        with self._lock:
            velocities = dict(self._velocities)
            efforts = dict(self._efforts)

        return ObservationSnapshot(
            robot_id=self.descriptor.id,
            timestamp=time.time(),
            connected=fresh,
            mode=self.descriptor.mode,
            telemetry_source="edge" if fresh else "unavailable",
            feedback_age_ms=round(age * 1000.0, 1) if self._last_ok_ts > 0 else 9999.0,
            measured_hz=effective_hz,
            joint_positions=positions if fresh else {},
            joint_targets=targets if fresh else {},
            joint_velocities=velocities if fresh else {},
            joint_efforts=efforts if fresh else {},
            battery=BatteryState(percentage=0.0, voltage_v=0.0, current_a=0.0, source="edge"),
            navigation=NavigationState(supported=False, mode="MANUAL", navigation_ready=False),
            perception=PerceptionState(
                logs=[
                    f"[edge:{resolved_mode}] node={node_state} ready={ready} safe_stopped={safe_stopped} "
                    f"arms={enabled_arms} dim={action_dim} lease={'on' if edge_lease_id else 'off'} cams={preview_images}"
                ]
            ),
            policy=PolicyState(
                connected=fresh and (bool(infer_snap.get("connected", False)) or ready),
                endpoint=self.base_url,
                active_checkpoint=active_policy,
                available_checkpoints=available_ckpts,
                infer_running=infer_running,
                task_intent=prompt_text or ("capturing" if cap_running else (detail or "edge_ready")),
            ),
            interlocks=interlocks,
            topics=[
                {"name": f"edge/{resolved_mode}/health", "hz": self.poll_hz if fresh else 0.0, "status": "ok" if fresh else "offline"},
                {
                    "name": f"edge/{resolved_mode}/motion_state" if motion_live else f"edge/{resolved_mode}/preview",
                    "hz": effective_hz if (fresh and (motion_live or edge_lease_id)) else 0.0,
                    "status": "ok" if (fresh and (motion_live or edge_lease_id)) else "idle",
                },
            ],
        )

    def get_camera_svg(self, stream_key: str) -> str:
        safe_key = html.escape(str(stream_key), quote=True)
        state_line = f"node={self._node_state} · lease={'active' if self._edge_lease_id else 'none'}"
        return (
            f'<svg xmlns="http://www.w3.org/2000/svg" width="640" height="360" viewBox="0 0 640 360">'
            f'<rect width="640" height="360" fill="#0f172a"/>'
            f'<text x="320" y="150" text-anchor="middle" fill="#38bdf8" font-family="monospace" font-size="18">'
            f'Edge Camera ({self._resolved_mode}): {safe_key}</text>'
            f'<text x="320" y="185" text-anchor="middle" fill="#cbd5e1" font-family="monospace" font-size="13">'
            f'{html.escape(state_line)}</text>'
            f'<text x="320" y="215" text-anchor="middle" fill="#94a3b8" font-family="sans-serif" font-size="12">'
            f'实时视频经 POST /api/robots/{html.escape(self.descriptor.id)}/edge/webrtc/offer 走 WebRTC 推流</text>'
            f'</svg>'
        )

    def send_joint_targets(self, targets: dict[str, float], duration_s: float = 1.2) -> dict[str, Any]:
        self._require_writable("send_joint_targets")
        with self._lock:
            for k, v in targets.items():
                fv = _finite(v, float("nan"))
                if not math.isfinite(fv):
                    raise SafetyError(400, "invalid_number", f"关节 {k} 含非法数值 (NaN/Inf)")
                if k in self._targets:
                    self._targets[k] = fv
            ordered = self._edge_ordered_joint_names(self._action_dim if self._resolved_mode == "motrix_edge" else None)
            vec = [round(float(self._targets.get(j, self._positions.get(j, 0.0))), 6) for j in ordered]

        if self._resolved_mode == "r1pro_edge_bridge":
            return self._post(
                "/v1/execute",
                {"action": vec, "layout": "joint+gripper", "arms": ["left", "right"]},
            )
        # Canonical motrix-edge POST /v1/commands: capability="robot/execute", params={"qpos": "v1,v2,..."}
        qpos_str = ",".join(f"{v:.6f}" for v in vec)
        return self._send_edge_command("robot/execute", {"qpos": qpos_str})

    def reset_safe_stop(self) -> dict[str, Any]:
        """Explicitly clear Edge safe_stop / ERROR state (requires writable + lease)."""
        self._require_writable("reset_safe_stop")
        if self._resolved_mode == "r1pro_edge_bridge":
            res = self._post("/v1/reset", {})
            with self._lock:
                self._safe_stopped = False
            return res
        # On motrix-edge: ERROR state requires `node/reset` (ERROR -> IDLE), then `robot/reset` when READY
        results: dict[str, Any] = {}
        if self._node_state == "ERROR" or self._safe_stopped:
            results["node_reset"] = self._send_edge_command("node/reset", {})
        try:
            results["robot_reset"] = self._send_edge_command("robot/reset", {})
        except SafetyError as exc:
            # If node just transitioned ERROR -> IDLE and is re-binding adapter, node_reset itself succeeded
            if "node_reset" not in results:
                raise
            results["robot_reset_deferred"] = exc.message
        with self._lock:
            self._safe_stopped = False
        return {"ok": True, **results}

    def send_ee_step(
        self, arm: str, dx: float, dy: float, dz: float, droll_deg: float, dpitch_deg: float, dyaw_deg: float
    ) -> dict[str, Any]:
        raise SafetyError(501, "edge_ee_step_via_ik", "Edge 通道仅接收高层关节动作；请先经前端/URDF IK 解算后再下发 send_joint_targets。")

    def send_chassis_velocity(self, vx: float, vy: float, omega: float, duration_s: float = 0.4) -> dict[str, Any]:
        raise SafetyError(501, "edge_no_chassis", "当前 Edge 协议不含底盘通道，请走同域 ROS 2 导航连接器。")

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
                with self._lock:
                    if action == "capture_start":
                        self._capture_running = True
                    elif action in ("capture_end", "capture_cancel"):
                        self._capture_running = False
                return res
            raise SafetyError(400, "edge_bridge_policy_unsupported", f"r1pro_edge_bridge 仅支持 capture_*，不支持 '{action}'")

        # ---- Canonical `motrix-edge` /v1 session, infer, capture & teleop mapping ----
        if action == "enter_infer":
            body: dict[str, Any] = {}
            if payload.get("policy_type"):
                body["policy_type"] = str(payload["policy_type"])
            if isinstance(payload.get("config"), dict):
                body["config"] = payload["config"]
            return self._post("/v1/infers", body)

        if action == "connect_infer":
            return self._post("/v1/infers/connect", {})

        if action in ("single_infer", "rollout_single"):
            return self._post("/v1/infers/rollout", {"mode": "single"})

        if action in ("start_infer", "rollout_continuous"):
            # If not already in infer session, enter infer session first when policy_type/config provided
            res_steps: dict[str, Any] = {}
            if self._infer_snapshot.get("session_type") != "infer" and (payload.get("policy_type") or payload.get("config")):
                enter_body: dict[str, Any] = {}
                if payload.get("policy_type"):
                    enter_body["policy_type"] = str(payload["policy_type"])
                if isinstance(payload.get("config"), dict):
                    enter_body["config"] = payload["config"]
                res_steps["enter"] = self._post("/v1/infers", enter_body)
            if payload.get("prompt"):
                res_steps["prompt"] = self._post("/v1/infers/prompt", {"prompt": str(payload["prompt"])})
            mode = str(payload.get("mode") or "continuous")
            res_steps["rollout"] = self._post("/v1/infers/rollout", {"mode": mode})
            return res_steps if len(res_steps) > 1 else res_steps["rollout"]

        if action in ("stop_infer", "rollout_stop"):
            return self._post("/v1/infers/rollout/stop", {})

        if action == "exit_infer":
            return self._request("DELETE", "/v1/infers", params={"lease_id": self._edge_lease_id})

        if action == "set_prompt":
            prompt_str = str(payload.get("prompt") or "")
            try:
                return self._post("/v1/infers/prompt", {"prompt": prompt_str})
            except SafetyError as exc:
                if exc.status_code == 404:
                    return self._post("/v1/infers/config", {"config": {"prompt": prompt_str}})
                raise

        if action == "set_rtc":
            return self._post("/v1/infers/rtc", dict(payload))

        if action == "set_policy_config":
            cfg = payload.get("config") if isinstance(payload.get("config"), dict) else dict(payload)
            return self._post("/v1/infers/config", {"config": cfg})

        if action == "capture_enter":
            return self._post("/v1/captures", {})

        if action == "capture_start":
            res_steps = {}
            if self._capture_snapshot.get("session_type") != "capture":
                res_steps["enter"] = self._post("/v1/captures", {})
            if isinstance(payload.get("meta"), dict) and payload["meta"]:
                res_steps["sync"] = self._post("/v1/captures/sync", {"meta": payload["meta"]})
            res_steps["episode_start"] = self._send_edge_command("capture/episode/start", {})
            with self._lock:
                self._capture_running = True
            return res_steps

        if action in ("capture_end", "capture_cancel"):
            res = self._send_edge_command("capture/episode/end", {})
            with self._lock:
                self._capture_running = False
            if payload.get("exit_session"):
                self._request("DELETE", "/v1/captures", params={"lease_id": self._edge_lease_id})
            return res

        if action == "capture_exit":
            with self._lock:
                self._capture_running = False
            return self._request("DELETE", "/v1/captures", params={"lease_id": self._edge_lease_id})

        if action == "capture_sync":
            meta = payload.get("meta") if isinstance(payload.get("meta"), dict) else dict(payload)
            return self._post("/v1/captures/sync", {"meta": meta})

        if action == "teleop":
            params: dict[str, Any] = {"enabled": bool(payload.get("enabled", False))}
            if payload.get("mode"):
                params["mode"] = str(payload["mode"])
            return self._send_edge_command("robot/teleop", params)

        if action in ("homing", "robot_reset"):
            return self._send_edge_command("robot/reset", {})

        raise SafetyError(400, "edge_policy_unsupported", f"EdgeConnector 暂不支持策略动作 '{action}'")

    def safe_stop(self, reason: str) -> None:
        """Immediate stop: calls Edge /v1/safe_stop or canonical `robot/estop` + coupled chassis stop hook.

        Honestly records `self.last_remote_stop_confirmed` based on actual HTTP 2xx acknowledgement.
        """
        with self._lock:
            self.last_local_stop_reason = reason
            self._safe_stopped = True
            self.last_remote_stop_confirmed = False
            lease_id = self._edge_lease_id
            mode = self._resolved_mode

        if self._coupled_stop_hook is not None:
            try:
                self._coupled_stop_hook(f"edge_estop:{reason}")
            except Exception:
                pass
        ok, _ = is_allowed_bridge_url(self.base_url)
        if not ok:
            return
        try:
            if mode == "r1pro_edge_bridge":
                resp = self._http.post(f"{self.base_url}/v1/safe_stop", json={}, timeout=1.5)
                self.last_remote_stop_confirmed = 200 <= resp.status_code < 300
            else:
                req_body = {
                    "command_id": f"estop-{uuid.uuid4().hex[:10]}",
                    "lease_id": lease_id or None,
                    "capability": "robot/estop",
                    "params": {"reason": reason},
                }
                headers = {"Content-Type": "application/json"}
                if lease_id:
                    headers["X-Lease-Id"] = lease_id
                resp = self._http.post(
                    f"{self.base_url}/v1/commands",
                    json=req_body,
                    headers=headers,
                    timeout=1.5,
                )
                self.last_remote_stop_confirmed = 200 <= resp.status_code < 300
        except Exception:
            self.last_remote_stop_confirmed = False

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
            "adapter_current": f"GET {self.base_url}/v1/adapters/current",
            "preview": f"GET {self.base_url}/v1/preview (X-Lease-Id)",
            "leases": f"POST {self.base_url}/v1/leases | :renew | :revoke",
            "commands": f"POST {self.base_url}/v1/commands (capability=robot/execute|robot/reset|robot/teleop|robot/estop|node/reset)",
            "webrtc": f"POST {self.base_url}/v1/webrtc/offer (X-Lease-Id)",
            "infers": f"GET/POST/DELETE {self.base_url}/v1/infers[/connect|/rollout|/rollout/stop|/prompt|/rtc|/config]",
            "captures": f"GET/POST/DELETE {self.base_url}/v1/captures[/sync]",
        }
