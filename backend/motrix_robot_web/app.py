from __future__ import annotations

import asyncio
import json
import os
from contextlib import asynccontextmanager
from pathlib import Path
from typing import Any

import math
import re
import time
import httpx
import yaml
from fastapi import FastAPI, HTTPException, Query, Request, WebSocket, WebSocketDisconnect
from fastapi.exceptions import RequestValidationError
from fastapi.responses import FileResponse, JSONResponse, Response, StreamingResponse
from fastapi.staticfiles import StaticFiles

from .connectors import (
    DexW1ReadOnlyConnector,
    EdgeConnector,
    G1RobustSlamConnector,
    PiperLeLabConnector,
    R1ProBridgeConnector,
    RobotConnector,
    Ros2BridgeConnector,
    build_default_mock_connectors,
    g1_orin_descriptor,
    probe_edge_bridge,
    probe_g1_robust_slam,
    probe_r1pro_bridge,
    probe_ros2_bridge,
)
from .connectors.mock import MockRobotConnector, _piper_descriptor, _r1pro_descriptor, _w1_descriptor
from .connectors.r1pro import is_allowed_bridge_url
from .connectors.ros2_bridge import _is_allowed_ros2_host
from .kinematics import RobotKinematics
from .motrix_bridge import MotrixReadOnlyBridge
from .robot_importer import BUILTIN_ROBOT_IDS, RobotPackageManager, build_sample_robot_package_zip
from .robust_nav_bridge import (
    MapClearanceField,
    audit_road_network,
    auto_center_road_network,
    parse_road_network_yaml_file,
    road_network_to_yaml,
    simulate_robust_nav_preview,
    zones_to_yaml,
)
from .safety import RobotSafetyGate, SafetyError, utc_iso
from .schemas import (
    ChassisVelRequest,
    EEStepRequest,
    EstopRequest,
    JointTargetsRequest,
    KinematicsFKRequest,
    KinematicsIKRequest,
    LeaseRequest,
    NavGoalRequest,
    RobotDescriptor,
    RobustNavConfigRequest,
    RobustNavSimRequest,
    TaskPermission,
    TrajectoryPlanRequest,
    WorkflowDefinition,
)
from .bag_slam import BagSlamEngine
from .map_registry import BUILTIN_MAP_IDS, MapRegistry
from .storage import LocalStore
from .workflow_engine import WorkflowRunner, action_produces, action_requires

PROJECT_ROOT = Path(__file__).resolve().parents[2]
FRONTEND_DIR = PROJECT_ROOT / "frontend"
DEFAULT_DATA_DIR = PROJECT_ROOT / "data"


class AppContext:
    def __init__(self, data_dir: Path | None = None, config_path: Path | None = None) -> None:
        self.store = LocalStore(data_dir or DEFAULT_DATA_DIR)
        self.importer = RobotPackageManager(self.store.data_dir / "custom_robots")
        self.maps = MapRegistry(FRONTEND_DIR, self.store.data_dir)
        self.bag_slam = BagSlamEngine(FRONTEND_DIR, self.store.data_dir, self.maps)
        self.motrix_bridge = MotrixReadOnlyBridge()
        self.esdf_cache: dict[str, MapClearanceField] = {}
        self.coupled_estop_peers: dict[str, set[str]] = {}
        self.connectors: dict[str, RobotConnector] = build_default_mock_connectors()
        env_cfg = os.environ.get("MOTRIX_ROBOT_CONFIG", "").strip()
        resolved_cfg = config_path or (Path(env_cfg) if env_cfg else None)
        self._load_config_connectors(resolved_cfg)

        self.gates: dict[str, RobotSafetyGate] = {
            rid: RobotSafetyGate(conn.descriptor) for rid, conn in self.connectors.items()
        }
        self.kinematics: dict[str, RobotKinematics] = {}
        for rid, conn in self.connectors.items():
            try:
                self.kinematics[rid] = RobotKinematics(conn.descriptor, custom_robots_dir=self.importer.packages_dir)
            except Exception:
                pass
        self.runner = WorkflowRunner(self.store, kinematics_map=self.kinematics)
        for rid, gate in self.gates.items():
            gate.on_timeout = lambda reason, rid=rid: self.stop_robot(rid, f"watchdog:{reason}")
            c_init = self.connectors.get(rid)
            if isinstance(c_init, EdgeConnector):
                c_init.set_on_lease_lost_hook(lambda why, _rid=rid: self._on_edge_lease_lost(_rid, why))

        # Reload persisted custom robots imported via Robot Package Wizard
        for desc in self.importer.load_persisted_descriptors():
            if desc.id not in self.connectors:
                self.register_robot(desc)

        # Enforce Piper single-CAN-writer invariant at startup
        PiperLeLabConnector.assert_no_dual_can_writer(
            [
                (c.descriptor.robot_type, c.descriptor.connector_type, c.descriptor.readonly_only)
                for c in self.connectors.values()
            ]
        )
        self._bg_task: asyncio.Task[Any] | None = None

    def register_robot(self, desc: RobotDescriptor) -> RobotConnector:
        """Hot-register a validated RobotDescriptor into live connectors, safety gates, and kinematics."""
        if desc.connector_type == "mock":
            conn: RobotConnector = MockRobotConnector(desc, custom_robots_dir=self.importer.packages_dir)
        elif desc.connector_type == "ros2_bridge":
            conn = Ros2BridgeConnector(desc, desc.ros2_config, custom_robots_dir=self.importer.packages_dir)
            conn.start_background()
        elif desc.connector_type == "r1pro":
            conn = R1ProBridgeConnector(desc, desc.endpoint)
            conn.start_background()
        elif desc.connector_type == "g1_robust_slam":
            conn = G1RobustSlamConnector(desc, desc.endpoint, desc.launcher_url)
            conn.start_background()
        elif desc.connector_type == "piper_lelab":
            conn = PiperLeLabConnector(desc, desc.endpoint)
        elif desc.connector_type == "dex_w1":
            conn = DexW1ReadOnlyConnector(desc, desc.endpoint)
        else:
            # Mainline EdgeConnector (or generic HTTP bridge defaulting to readonly)
            conn = EdgeConnector(desc, desc.endpoint)
            conn.start_background()

        gate = RobotSafetyGate(conn.descriptor)
        rid = desc.id
        gate.on_timeout = lambda reason, rid=rid: self.stop_robot(rid, f"watchdog:{reason}")
        if isinstance(conn, EdgeConnector):
            conn.set_on_lease_lost_hook(lambda why, _rid=rid: self._on_edge_lease_lost(_rid, why))
        self.connectors[rid] = conn
        self.gates[rid] = gate
        try:
            self.kinematics[rid] = RobotKinematics(conn.descriptor, custom_robots_dir=self.importer.packages_dir)
        except Exception:
            self.kinematics.pop(rid, None)
        return conn

    def unregister_robot(self, robot_id: str) -> None:
        if robot_id in BUILTIN_ROBOT_IDS:
            raise ValueError(f"内置机型 '{robot_id}' 不可删除")
        if robot_id in self.connectors:
            try:
                self.stop_robot(robot_id, "robot_deleted")
            except Exception:
                pass
        if robot_id in self.gates:
            self.gates[robot_id].release_lease()
        old_conn = self.connectors.pop(robot_id, None)
        if old_conn is not None:
            try:
                loop = asyncio.get_running_loop()
                loop.create_task(old_conn.stop_background())
            except RuntimeError:
                pass
        self.gates.pop(robot_id, None)
        self.kinematics.pop(robot_id, None)
        peers = self.coupled_estop_peers.pop(robot_id, set())
        for p in peers:
            if p in self.coupled_estop_peers:
                self.coupled_estop_peers[p].discard(robot_id)

    def _on_edge_lease_lost(self, robot_id: str, reason: str) -> None:
        """If remote Edge expired/revoked our lease (e.g., Edge restart), drop local gate safely."""
        self.runner.abort_robot_jobs(robot_id, f"edge_lease_lost:{reason}")
        gate = self.gates.get(robot_id)
        if gate is not None:
            gate.release_lease()

    def stop_robot(self, robot_id: str, reason: str, _visited: set[str] | None = None) -> None:
        visited = _visited if _visited is not None else set()
        if robot_id in visited or robot_id not in self.connectors:
            return
        visited.add(robot_id)
        conn = self.connectors[robot_id]
        conn.safe_stop(reason)
        if isinstance(conn, EdgeConnector) and reason.startswith(("watchdog:", "robot_switch", "permission_downgrade", "robot_deleted")):
            conn.revoke_edge_lease()
        self.runner.abort_robot_jobs(robot_id, reason)
        for peer_id in list(self.coupled_estop_peers.get(robot_id) or ()):
            self.stop_robot(peer_id, f"coupled_from:{robot_id}:{reason}", _visited=visited)

    def _link_coupled_estop(self, a_id: str, b_id: str) -> None:
        if not a_id or not b_id or a_id == b_id:
            return
        self.coupled_estop_peers.setdefault(a_id, set()).add(b_id)
        self.coupled_estop_peers.setdefault(b_id, set()).add(a_id)
        ca = self.connectors.get(a_id)
        if isinstance(ca, EdgeConnector):
            ca.set_coupled_stop_hook(lambda why, target=b_id: self.stop_robot(target, why))

    def _load_config_connectors(self, config_path: Path | None) -> None:
        if not config_path or not config_path.exists():
            return
        cfg = yaml.safe_load(config_path.read_text(encoding="utf-8")) or {}
        pending_couples: list[tuple[str, str]] = []
        for entry in cfg.get("robots") or []:
            if not isinstance(entry, dict) or not entry.get("id"):
                continue
            ctype = str(entry.get("connector", "edge"))
            rid = str(entry["id"])
            base_url = str(entry.get("base_url", ""))
            readonly = bool(entry.get("readonly_only", True))
            mode = str(entry.get("mode", "real"))
            name = str(entry.get("name", rid))
            notes = str(entry.get("notes", ""))
            rtype = str(entry.get("robot_type") or "")
            coupled = str(entry.get("coupled_nav_robot_id") or "").strip()
            if coupled:
                pending_couples.append((rid, coupled))

            if ctype == "edge":
                base_desc = _r1pro_descriptor() if rtype == "r1pro" else _piper_descriptor()
                desc = base_desc.model_copy(
                    update={"id": rid, "name": name, "mode": mode, "connector_type": "edge", "readonly_only": readonly, "network_note": notes}
                )
                edge_mode = str(entry.get("edge_mode") or "auto")
                self.connectors[rid] = EdgeConnector(desc, base_url, edge_mode=edge_mode)
            elif ctype == "r1pro":
                desc = _r1pro_descriptor().model_copy(
                    update={"id": rid, "name": name, "mode": mode, "connector_type": "r1pro", "readonly_only": readonly, "network_note": notes}
                )
                token = str(entry.get("control_token") or "")
                self.connectors[rid] = R1ProBridgeConnector(desc, base_url, control_token=token)
            elif ctype == "g1_robust_slam":
                launcher_url = str(entry.get("launcher_url") or "")
                desc = g1_orin_descriptor(
                    robot_id=rid,
                    name=name,
                    base_url=base_url or "http://10.30.40.178:8090",
                    launcher_url=launcher_url,
                    readonly_only=readonly,
                    notes=notes,
                )
                self.connectors[rid] = G1RobustSlamConnector(desc, desc.endpoint, desc.launcher_url)
            elif ctype == "piper_lelab":
                desc = _piper_descriptor().model_copy(
                    update={"id": rid, "name": name, "mode": mode, "connector_type": "piper_lelab", "readonly_only": readonly, "network_note": notes}
                )
                self.connectors[rid] = PiperLeLabConnector(desc, base_url, str(entry.get("policy_url", "")))
            elif ctype == "ros2_bridge":
                from .schemas import Ros2BridgeConfig
                r2_cfg = Ros2BridgeConfig.model_validate(entry.get("ros2_config") or {"ws_url": base_url or "ws://127.0.0.1:9090"})
                base_desc = _r1pro_descriptor() if rtype == "r1pro" else _w1_descriptor() if rtype == "dexforce_w1" else _piper_descriptor()
                desc = base_desc.model_copy(
                    update={"id": rid, "name": name, "mode": mode, "connector_type": "ros2_bridge", "readonly_only": readonly, "endpoint": r2_cfg.ws_url, "ros2_config": r2_cfg, "network_note": notes}
                )
                self.connectors[rid] = Ros2BridgeConnector(desc, r2_cfg, custom_robots_dir=self.importer.packages_dir)
            elif ctype == "dex_w1":
                desc = _w1_descriptor().model_copy(
                    update={"id": rid, "name": name, "mode": mode, "connector_type": "dex_w1", "readonly_only": True, "network_note": notes}
                )
                self.connectors[rid] = DexW1ReadOnlyConnector(desc, base_url)

        for a_id, b_id in pending_couples:
            if a_id in self.connectors and b_id in self.connectors:
                self._link_coupled_estop(a_id, b_id)

    def get_robot(self, robot_id: str) -> tuple[RobotConnector, RobotSafetyGate]:
        if robot_id not in self.connectors:
            raise HTTPException(status_code=404, detail=f"Unknown robot_id: {robot_id}")
        return self.connectors[robot_id], self.gates[robot_id]

    async def background_loop(self) -> None:
        dt = 0.05  # 20 Hz simulation + watchdog loop
        mirror_tick = 0
        while True:
            for rid, conn in list(self.connectors.items()):
                conn.step(dt)
                gate = self.gates.get(rid)
                if gate is None:
                    continue

                def _on_timeout(reason: str, _c: RobotConnector = conn, _rid: str = rid) -> None:
                    _c.safe_stop(f"watchdog:{reason}")
                    self.runner.abort_robot_jobs(_rid, reason)

                gate.check_watchdogs(on_timeout=_on_timeout)

            mirror_tick += 1
            if self.motrix_bridge.client_count > 0:
                default_rid = next(iter(self.connectors.keys()))
                for target_rid in self.motrix_bridge.subscribed_robots(default_rid):
                    target_conn = self.connectors.get(target_rid)
                    if target_conn is not None:
                        obs = target_conn.get_observation()
                        await self.motrix_bridge.broadcast_observation(obs.robot_id, obs.joint_positions, obs.mode)

            await asyncio.sleep(dt)


def create_app(data_dir: Path | None = None, config_path: Path | None = None) -> FastAPI:
    ctx = AppContext(data_dir=data_dir, config_path=config_path)

    @asynccontextmanager
    async def lifespan(_app: FastAPI):
        for conn in list(ctx.connectors.values()):
            conn.start_background()
        ctx._bg_task = asyncio.create_task(ctx.background_loop())
        try:
            yield
        finally:
            if ctx._bg_task:
                ctx._bg_task.cancel()
                try:
                    await ctx._bg_task
                except asyncio.CancelledError:
                    pass
            for conn in list(ctx.connectors.values()):
                await conn.stop_background()

    app = FastAPI(title="Motphys Robot Control & Perception Web", version="0.1.0", lifespan=lifespan)
    app.state.ctx = ctx

    @app.exception_handler(SafetyError)
    async def safety_error_handler(_req: Request, exc: SafetyError):
        return JSONResponse(status_code=exc.status_code, content={"code": exc.code, "detail": exc.message})

    @app.exception_handler(RequestValidationError)
    async def validation_error_handler(_req: Request, exc: RequestValidationError):
        def _clean(obj: Any) -> Any:
            if isinstance(obj, float) and not math.isfinite(obj):
                return str(obj)
            if isinstance(obj, dict):
                return {k: _clean(v) for k, v in obj.items()}
            if isinstance(obj, (list, tuple)):
                return [_clean(v) for v in obj]
            return obj

        return JSONResponse(status_code=422, content={"detail": _clean(exc.errors())})

    # ---- Health & Robot Registry ----
    @app.get("/api/health")
    def health() -> dict[str, Any]:
        return {
            "status": "ok",
            "service": "motrix-robot-web",
            "timestamp": utc_iso(),
            "robots": list(ctx.connectors.keys()),
            "motrix_bridge": ctx.motrix_bridge.assert_driver_isolation(),
        }

    @app.get("/api/robots")
    def list_robots() -> dict[str, Any]:
        items = []
        for rid, conn in list(ctx.connectors.items()):
            d = conn.descriptor
            auth = ctx.gates[rid].snapshot()
            obs = conn.get_observation()
            items.append(
                {
                    "id": d.id,
                    "name": d.name,
                    "robot_type": d.robot_type,
                    "mode": d.mode,
                    "integration_status": d.integration_status,
                    "connector_type": d.connector_type,
                    "readonly_only": d.readonly_only,
                    "is_custom": d.is_custom,
                    "endpoint": d.endpoint,
                    "connected": obs.connected,
                    "lease_active": auth.lease_active,
                    "estop_latched": auth.estop_latched,
                    "dof": len(d.joints),
                    "capabilities": d.capabilities.model_dump(),
                }
            )
        return {"robots": items}

    # ---- Dynamic Robot Package Import & 6-Gate Preflight Wizard ----
    @app.get("/api/robots/import/template")
    def download_robot_template() -> Response:
        zip_bytes = build_sample_robot_package_zip("motphys-arm6-demo")
        return Response(
            content=zip_bytes,
            media_type="application/zip",
            headers={
                "Content-Disposition": 'attachment; filename="motphys_robot_template.zip"',
                "Cache-Control": "no-store",
            },
        )

    MAX_UPLOAD_ZIP_BYTES = 64 * 1024 * 1024  # 64 MB compressed upload cap

    @app.post("/api/robots/import/inspect")
    async def inspect_robot_import(request: Request, sample: bool = Query(False)) -> dict[str, Any]:
        """Accept raw .zip bytes (or ?sample=true built-in 6-DOF cobot sample), stage & run 6 preflight gates."""
        try:
            if sample:
                zip_bytes = build_sample_robot_package_zip("motphys-arm6-demo")
            else:
                cl = request.headers.get("content-length")
                if cl and cl.isdigit() and int(cl) > MAX_UPLOAD_ZIP_BYTES:
                    raise HTTPException(status_code=413, detail=f"上传压缩包超过上限 ({MAX_UPLOAD_ZIP_BYTES // (1024 * 1024)} MB)")
                chunks: list[bytes] = []
                total = 0
                async for chunk in request.stream():
                    total += len(chunk)
                    if total > MAX_UPLOAD_ZIP_BYTES:
                        raise HTTPException(status_code=413, detail=f"上传压缩包超过上限 ({MAX_UPLOAD_ZIP_BYTES // (1024 * 1024)} MB)")
                    chunks.append(chunk)
                zip_bytes = b"".join(chunks)
            return ctx.importer.inspect_zip(zip_bytes, ctx.connectors)
        except ValueError as exc:
            raise HTTPException(status_code=400, detail=str(exc)) from exc

    @app.post("/api/robots/import/validate")
    def validate_robot_import(body: dict[str, Any]) -> dict[str, Any]:
        stage_id = str(body.get("stage_id") or "").strip()
        manifest = body.get("manifest")
        if not stage_id or not isinstance(manifest, dict):
            raise HTTPException(status_code=400, detail="缺少 stage_id 或 manifest 配置")
        try:
            return ctx.importer.validate_staged(stage_id, manifest, ctx.connectors)
        except ValueError as exc:
            raise HTTPException(status_code=400, detail=str(exc)) from exc

    @app.post("/api/robots/import/commit")
    def commit_robot_import(body: dict[str, Any]) -> dict[str, Any]:
        stage_id = str(body.get("stage_id") or "").strip()
        manifest = body.get("manifest")
        if not stage_id or not isinstance(manifest, dict):
            raise HTTPException(status_code=400, detail="缺少 stage_id 或 manifest 配置")
        try:
            desc = ctx.importer.commit_staged(stage_id, manifest, ctx.connectors)
            ctx.register_robot(desc)
            return {"ok": True, "robot": desc.model_dump()}
        except ValueError as exc:
            raise HTTPException(status_code=400, detail=str(exc)) from exc

    @app.post("/api/robots/ros2/probe")
    async def ros2_probe(body: dict[str, Any]) -> dict[str, Any]:
        """Non-intrusive read-only connectivity test against a rosbridge_server WebSocket endpoint."""
        ws_url = str(body.get("ws_url") or "").strip()
        timeout_s = max(0.5, min(5.0, float(body.get("timeout_s", 2.0))))
        return await probe_ros2_bridge(ws_url, timeout_s=timeout_s)

    @app.delete("/api/robots/{robot_id}")
    def delete_custom_robot(robot_id: str) -> dict[str, Any]:
        if robot_id in BUILTIN_ROBOT_IDS:
            raise HTTPException(status_code=400, detail=f"内置机型 '{robot_id}' 受保护，不可删除")
        if robot_id not in ctx.connectors:
            raise HTTPException(status_code=404, detail=f"Unknown robot_id: {robot_id}")
        ctx.unregister_robot(robot_id)
        ctx.importer.delete_custom_robot(robot_id)
        return {"deleted": True, "robot_id": robot_id}

    @app.get("/api/robots/{robot_id}/descriptor")
    def get_descriptor(robot_id: str) -> dict[str, Any]:
        conn, _ = ctx.get_robot(robot_id)
        return conn.descriptor.model_dump()

    def _build_state_payload(robot_id: str) -> dict[str, Any]:
        conn, gate = ctx.get_robot(robot_id)
        obs = conn.get_observation()
        obs.motrix_mirror_clients = ctx.motrix_bridge.client_count
        auth = gate.snapshot()
        active_jobs = [j.model_dump() for j in ctx.store.list_jobs(robot_id=robot_id)[:12]]
        payload: dict[str, Any] = {
            "descriptor": conn.descriptor.model_dump(),
            "observation": obs.model_dump(),
            "authority": auth.model_dump(),
            "motrix": ctx.motrix_bridge.assert_driver_isolation(),
            "recent_jobs": active_jobs,
            "connectors": [
                {
                    "id": c.descriptor.id,
                    "name": c.descriptor.name,
                    "type": c.descriptor.connector_type,
                    "mode": c.descriptor.mode,
                    "readonly_only": c.descriptor.readonly_only,
                    "is_custom": c.descriptor.is_custom,
                    "mapping": c.contract_mapping() if hasattr(c, "contract_mapping") else {"transport": "in-process mock"},
                }
                for c in ctx.connectors.values()
            ],
        }
        if isinstance(conn, G1RobustSlamConnector):
            payload["g1_stack"] = conn.get_g1_stack_snapshot()
        return payload

    @app.get("/api/robots/{robot_id}/state")
    def get_robot_state(robot_id: str) -> dict[str, Any]:
        return _build_state_payload(robot_id)

    @app.get("/api/events")
    async def sse_events(request: Request, robot_id: str = Query("r1pro-mock")):
        ctx.get_robot(robot_id)

        async def event_stream():
            while True:
                if await request.is_disconnected():
                    break
                if robot_id not in ctx.connectors:
                    yield f"event: robot_removed\ndata: {json.dumps({'robot_id': robot_id})}\n\n"
                    break
                try:
                    payload = _build_state_payload(robot_id)
                except HTTPException:
                    break
                yield f"data: {json.dumps(payload, ensure_ascii=False)}\n\n"
                conn_obj = ctx.connectors.get(robot_id)
                is_live_stream = conn_obj is not None and conn_obj.descriptor.connector_type in ("edge", "r1pro", "ros2_bridge", "g1_robust_slam")
                await asyncio.sleep(0.04 if is_live_stream else 0.12)

        return StreamingResponse(event_stream(), media_type="text/event-stream")

    @app.get("/api/robots/{robot_id}/camera/{stream_key}")
    def get_camera_frame(robot_id: str, stream_key: str) -> Response:
        conn, _ = ctx.get_robot(robot_id)
        jpeg_bytes = conn.fetch_camera_jpeg(stream_key)
        if jpeg_bytes:
            return Response(
                content=jpeg_bytes,
                media_type="image/jpeg",
                headers={
                    "Cache-Control": "no-store",
                    "X-Content-Type-Options": "nosniff",
                },
            )
        svg = conn.get_camera_svg(stream_key)
        return Response(
            content=svg,
            media_type="image/svg+xml",
            headers={
                "Cache-Control": "no-store",
                "Content-Security-Policy": "default-src 'none'; sandbox",
                "X-Content-Type-Options": "nosniff",
            },
        )

    @app.get("/api/robots/{robot_id}/workspace/camera-calibration")
    def get_workspace_camera_calibration(robot_id: str, camera: str = "cam_head") -> dict[str, Any]:
        conn, _ = ctx.get_robot(robot_id)
        if hasattr(conn, "fetch_workspace_camera_calibration"):
            return conn.fetch_workspace_camera_calibration(camera)
        key = camera[len("images/"):] if camera.startswith("images/") else camera
        return {
            "ok": True,
            "robot_id": robot_id,
            "camera_key": key,
            "stream_url": f"/api/robots/{robot_id}/camera/{key}",
            "is_live_camera": False,
            "calibrated": False,
            "source": "piper_dual_default",
            "world_frame": "base_link",
            "urdf_frame": "base_link",
            "rms_m": None,
            "has_hardware_depth": False,
            "depth_mode": "rgb_tabletop_relief",
            "T_urdf_cam": [
                0.0445721499, -0.9228290988, 0.3826222382, 0.0670441695,
                -0.9989983576, -0.0432506150, 0.0120692116, 0.0056091939,
                0.0054407519, -0.3827756411, -0.9238263951, 0.7683316509,
                0.0, 0.0, 0.0, 1.0,
            ],
            "intrinsics": {
                "fx": 605.0,
                "fy": 605.0,
                "cx": 320.0,
                "cy": 240.0,
                "width": 640,
                "height": 480,
                "source": "default_d405_640x480",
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

    @app.get("/api/robots/{robot_id}/camera/{stream_key}/mjpeg")
    async def get_camera_mjpeg(robot_id: str, stream_key: str, request: Request):
        conn, _ = ctx.get_robot(robot_id)
        if not isinstance(conn, R1ProBridgeConnector):
            raise HTTPException(status_code=404, detail="当前连接器未提供原生 MJPEG 流，请使用单帧轮询端点。")
        upstream_url = conn.mjpeg_stream_url(stream_key)
        if not upstream_url:
            raise HTTPException(status_code=400, detail="非法相机流标识或上游地址被 SSRF 策略拦截。")

        async def _relay():
            try:
                async with httpx.AsyncClient(timeout=httpx.Timeout(connect=2.0, read=10.0, write=2.0, pool=2.0), trust_env=False) as client:
                    async with client.stream("GET", upstream_url) as resp:
                        if resp.status_code != 200:
                            return
                        async for chunk in resp.aiter_bytes(chunk_size=16384):
                            if await request.is_disconnected():
                                break
                            yield chunk
            except Exception:
                return

        return StreamingResponse(
            _relay(),
            media_type="multipart/x-mixed-replace; boundary=frame",
            headers={"Cache-Control": "no-store", "X-Content-Type-Options": "nosniff"},
        )

    @app.post("/api/robots/r1pro/probe")
    async def probe_r1pro_route(body: dict[str, Any]) -> dict[str, Any]:
        return await probe_r1pro_bridge(
            base_url=str(body.get("base_url") or ""),
            control_token=str(body.get("control_token") or ""),
            timeout_s=min(5.0, max(0.5, float(body.get("timeout_s") or 2.5))),
        )

    @app.post("/api/robots/edge/probe")
    async def probe_edge_route(body: dict[str, Any]) -> dict[str, Any]:
        return await probe_edge_bridge(
            base_url=str(body.get("base_url") or ""),
            timeout_s=min(5.0, max(0.5, float(body.get("timeout_s") or 2.5))),
        )

    @app.post("/api/robots/g1/probe")
    def probe_g1_route(body: dict[str, Any]) -> dict[str, Any]:
        return probe_g1_robust_slam(
            base_url=str(body.get("base_url") or "http://10.30.40.178:8090"),
            launcher_url=str(body.get("launcher_url") or ""),
            timeout_s=min(5.0, max(0.5, float(body.get("timeout_s") or 2.5))),
        )

    @app.get("/api/robots/{robot_id}/g1-stack/status")
    def get_g1_stack_status(robot_id: str) -> dict[str, Any]:
        conn, _ = ctx.get_robot(robot_id)
        if not isinstance(conn, G1RobustSlamConnector):
            raise SafetyError(400, "not_g1_connector", "仅 Unitree G1 Robust-SLAM 连接器支持全栈控制状态查询。")
        return conn.fetch_g1_stack_status()

    @app.get("/api/robots/{robot_id}/g1-stack/logs")
    def get_g1_stack_logs(robot_id: str, tail: int = Query(80, ge=10, le=400)) -> dict[str, Any]:
        conn, _ = ctx.get_robot(robot_id)
        if not isinstance(conn, G1RobustSlamConnector):
            raise SafetyError(400, "not_g1_connector", "仅 Unitree G1 Robust-SLAM 连接器支持容器日志查询。")
        return conn.fetch_g1_stack_logs(tail=tail)

    @app.get("/api/robots/{robot_id}/g1-stack/sessions")
    def get_g1_stack_sessions(robot_id: str) -> dict[str, Any]:
        conn, _ = ctx.get_robot(robot_id)
        if not isinstance(conn, G1RobustSlamConnector):
            raise SafetyError(400, "not_g1_connector", "仅 Unitree G1 Robust-SLAM 连接器支持会话地图目录查询。")
        return conn.fetch_g1_sessions()

    @app.post("/api/robots/{robot_id}/g1-stack/start")
    def start_g1_stack_route(robot_id: str, body: dict[str, Any] | None = None) -> dict[str, Any]:
        """Start or switch the Orin NX robust_slam_g1 Docker stack (always fail-closed nav_output_enabled=false)."""
        conn, gate = ctx.get_robot(robot_id)
        if not isinstance(conn, G1RobustSlamConnector):
            raise SafetyError(400, "not_g1_connector", "仅 Unitree G1 Robust-SLAM 连接器支持容器模式启停。")
        if conn.descriptor.readonly_only:
            raise SafetyError(403, "readonly_connector", "当前 G1 连接器为只读模式，禁止启动或切换容器。")
        if gate.snapshot().task_permission not in ("operator", "admin"):
            raise SafetyError(403, "permission_denied", "启动或切换 G1 全栈模式需要 Operator 或 Admin 权限。")
        payload = dict(body or {})
        payload["nav_output_enabled"] = False
        return conn.start_g1_stack(payload)

    @app.post("/api/robots/{robot_id}/g1-stack/stop")
    def stop_g1_stack_route(robot_id: str) -> dict[str, Any]:
        """Lease-free safe stop of the Orin NX robust_slam_g1 container (triggers E-Stop before docker stop)."""
        conn, _ = ctx.get_robot(robot_id)
        if not isinstance(conn, G1RobustSlamConnector):
            raise SafetyError(400, "not_g1_connector", "仅 Unitree G1 Robust-SLAM 连接器支持容器停止。")
        if conn.descriptor.readonly_only:
            raise SafetyError(403, "readonly_connector", "当前 G1 连接器为只读模式，禁止停止远程容器。")
        return conn.stop_g1_stack()

    @app.post("/api/robots/{robot_id}/g1-stack/action")
    def run_g1_stack_action_route(robot_id: str, body: dict[str, Any]) -> dict[str, Any]:
        conn, gate = ctx.get_robot(robot_id)
        if not isinstance(conn, G1RobustSlamConnector):
            raise SafetyError(400, "not_g1_connector", "仅 Unitree G1 Robust-SLAM 连接器支持 G1 建图与桥接操作。")
        action = str(body.get("action") or "").strip()
        arg = str(body.get("arg") or "").strip()
        if not action:
            raise SafetyError(400, "action_required", "缺少 action 参数。")
        if action != "explore_stop":
            if conn.descriptor.readonly_only:
                raise SafetyError(403, "readonly_connector", "当前 G1 连接器为只读模式。")
            if gate.snapshot().task_permission not in ("operator", "admin"):
                raise SafetyError(403, "permission_denied", f"执行 {action} 需要 Operator 或 Admin 权限。")
        if action == "explore_start":
            # Autonomous exploration moves the physical chassis -> require active Lease + clear safety gate!
            gate.require_control_authority(conn.get_observation())
        return conn.run_g1_stack_action(action=action, arg=arg)

    @app.post("/api/robots/bridges/register")
    async def register_live_bridge(body: dict[str, Any]) -> dict[str, Any]:
        """Dynamically register an R1Pro / Edge / ROS2 live bridge channel (defaults to readonly_only=True)."""
        rid = str(body.get("id") or "").strip().lower()
        if not re.match(r"^[a-z0-9][a-z0-9_-]{1,47}$", rid):
            raise SafetyError(400, "invalid_robot_id", "通道 ID 需为 2-48 位小写字母、数字、下划线或连字符。")
        if rid in BUILTIN_ROBOT_IDS:
            raise SafetyError(400, "builtin_id_reserved", f"不能覆盖内置机型 ID '{rid}'。")
        ctype = str(body.get("connector") or "r1pro").strip().lower()
        if ctype not in ("r1pro", "edge", "ros2_bridge", "g1_robust_slam"):
            raise SafetyError(400, "invalid_connector_type", f"仅支持在线注册 r1pro / edge / ros2_bridge / g1_robust_slam，收到 '{ctype}'。")
        rtype = str(body.get("robot_type") or ("unitree_g1" if ctype == "g1_robust_slam" else "r1pro")).strip().lower()
        name = str(body.get("name") or rid).strip()[:64]
        base_url = str(body.get("base_url") or "").strip()
        readonly = bool(body.get("readonly_only", True))
        notes = str(body.get("notes") or "runtime bridge").strip()[:200]
        coupled = str(body.get("coupled_nav_robot_id") or "").strip()

        if ctype in ("r1pro", "edge", "g1_robust_slam"):
            ok, err = is_allowed_bridge_url(base_url)
            if not ok:
                raise SafetyError(400, "bridge_url_blocked", err)
            if ctype == "g1_robust_slam" and body.get("launcher_url"):
                ok_l, err_l = is_allowed_bridge_url(str(body.get("launcher_url") or "").strip())
                if not ok_l:
                    raise SafetyError(400, "bridge_url_blocked", err_l)
        else:
            from urllib.parse import urlparse
            parsed = urlparse(base_url)
            if parsed.scheme not in ("ws", "wss") or not parsed.hostname or not _is_allowed_ros2_host(parsed.hostname):
                raise SafetyError(400, "ros2_url_blocked", f"ROS 2 Bridge 地址必须为本机或局域网 ws:///wss:// 地址，拒绝 '{base_url}'。")

        # Enforce Piper single-CAN-writer invariant before mutating registry
        active_list = [
            (c.descriptor.robot_type, c.descriptor.connector_type, c.descriptor.readonly_only)
            for k, c in ctx.connectors.items()
            if k != rid
        ]
        active_list.append((rtype, ctype, readonly))
        PiperLeLabConnector.assert_no_dual_can_writer(active_list)

        if rid in ctx.connectors:
            old_conn = ctx.connectors[rid]
            await old_conn.stop_background()
            ctx.unregister_robot(rid)

        base_desc = (
            _r1pro_descriptor()
            if rtype == "r1pro"
            else _w1_descriptor()
            if rtype == "dexforce_w1"
            else _piper_descriptor()
        )
        if ctype == "r1pro":
            desc = base_desc.model_copy(
                update={
                    "id": rid,
                    "name": name,
                    "mode": "real",
                    "connector_type": "r1pro",
                    "readonly_only": readonly,
                    "endpoint": base_url,
                    "network_note": notes,
                }
            )
            conn: RobotConnector = R1ProBridgeConnector(desc, base_url, control_token=str(body.get("control_token") or ""))
        elif ctype == "edge":
            desc = base_desc.model_copy(
                update={
                    "id": rid,
                    "name": name,
                    "mode": "real",
                    "connector_type": "edge",
                    "readonly_only": readonly,
                    "endpoint": base_url,
                    "network_note": notes,
                }
            )
            conn = EdgeConnector(desc, base_url, edge_mode=str(body.get("edge_mode") or "auto"))
        elif ctype == "g1_robust_slam":
            desc = g1_orin_descriptor(
                robot_id=rid,
                name=name,
                base_url=base_url,
                launcher_url=str(body.get("launcher_url") or ""),
                readonly_only=readonly,
                notes=notes,
            )
            conn = G1RobustSlamConnector(desc, desc.endpoint, desc.launcher_url)
        else:
            from .schemas import Ros2BridgeConfig
            r2_cfg = Ros2BridgeConfig.model_validate(body.get("ros2_config") or {"ws_url": base_url})
            desc = base_desc.model_copy(
                update={
                    "id": rid,
                    "name": name,
                    "mode": "real",
                    "connector_type": "ros2_bridge",
                    "readonly_only": readonly,
                    "endpoint": r2_cfg.ws_url,
                    "ros2_config": r2_cfg,
                    "network_note": notes,
                }
            )
            conn = Ros2BridgeConnector(desc, r2_cfg, custom_robots_dir=ctx.importer.packages_dir)

        conn.start_background()
        gate = RobotSafetyGate(conn.descriptor)
        gate.on_timeout = lambda reason, _rid=rid: ctx.stop_robot(_rid, f"watchdog:{reason}")
        if isinstance(conn, EdgeConnector):
            conn.set_on_lease_lost_hook(lambda why, _rid=rid: ctx._on_edge_lease_lost(_rid, why))
        ctx.connectors[rid] = conn
        ctx.gates[rid] = gate
        try:
            ctx.kinematics[rid] = RobotKinematics(conn.descriptor, custom_robots_dir=ctx.importer.packages_dir)
        except Exception:
            ctx.kinematics.pop(rid, None)
        if coupled and coupled in ctx.connectors:
            ctx._link_coupled_estop(rid, coupled)

        return {
            "ok": True,
            "robot": conn.descriptor.model_dump(),
            "coupled_nav_robot_id": coupled if (coupled and coupled in ctx.connectors) else "",
        }

    @app.delete("/api/robots/bridges/{robot_id}")
    async def unregister_live_bridge(robot_id: str) -> dict[str, Any]:
        if robot_id in BUILTIN_ROBOT_IDS:
            raise SafetyError(400, "builtin_id_reserved", f"内置机型 '{robot_id}' 不可移除。")
        if robot_id not in ctx.connectors:
            raise HTTPException(status_code=404, detail=f"Unknown bridge robot_id: {robot_id}")
        old_conn = ctx.connectors[robot_id]
        await old_conn.stop_background()
        ctx.unregister_robot(robot_id)
        return {"ok": True, "deleted": True, "robot_id": robot_id}

    @app.get("/api/robots/{robot_id}/edge/status")
    def get_edge_status(robot_id: str) -> dict[str, Any]:
        conn, _ = ctx.get_robot(robot_id)
        if not isinstance(conn, EdgeConnector):
            raise SafetyError(400, "not_edge_connector", "仅 Edge 连接器支持 Edge 运行状态查询。")
        return conn.get_edge_status()

    @app.post("/api/robots/{robot_id}/edge/webrtc/offer")
    def edge_webrtc_offer(robot_id: str, body: dict[str, Any]) -> dict[str, Any]:
        conn, gate = ctx.get_robot(robot_id)
        if not isinstance(conn, EdgeConnector):
            raise SafetyError(400, "not_edge_connector", "仅 Edge 连接器支持 WebRTC 推流信令。")
        gate.require_control_authority(None)
        sdp = str(body.get("sdp") or "")
        if not sdp:
            raise SafetyError(400, "invalid_sdp", "WebRTC offer 缺少 sdp 字段。")
        return conn.webrtc_offer(sdp=sdp, sdp_type=str(body.get("type") or "offer"))

    @app.post("/api/robots/{robot_id}/edge/reset")
    def reset_edge_safe_stop(robot_id: str) -> dict[str, Any]:
        conn, gate = ctx.get_robot(robot_id)
        if not isinstance(conn, EdgeConnector):
            raise SafetyError(400, "not_edge_connector", "仅 Edge 连接器支持 safe_stop 复位。")
        gate.require_control_authority(None)
        return conn.reset_safe_stop()

    @app.get("/api/robots/{robot_id}/code-workflows")
    def list_robot_code_workflows(robot_id: str) -> dict[str, Any]:
        conn, _ = ctx.get_robot(robot_id)
        return conn.list_code_workflows()

    @app.post("/api/robots/{robot_id}/code-workflows/{action}")
    def control_robot_code_workflow(robot_id: str, action: str, body: dict[str, Any] | None = None) -> dict[str, Any]:
        conn, gate = ctx.get_robot(robot_id)
        if action != "stop":
            gate.require_control_authority(conn.get_observation())
        return conn.control_code_workflow(action, body or {})

    # ---- Authority: High-Level Permission vs Underlying Lease & Lease-Free E-Stop ----
    @app.post("/api/robots/{robot_id}/permission")
    def set_permission(robot_id: str, body: dict[str, Any]) -> dict[str, Any]:
        conn, gate = ctx.get_robot(robot_id)
        perm: TaskPermission = body.get("task_permission", "operator")
        if perm not in ("viewer", "operator", "admin"):
            raise SafetyError(400, "invalid_permission", f"无效高层任务权限：{perm}")
        if perm == "viewer":
            ctx.stop_robot(robot_id, "permission_downgrade")
        auth = gate.set_task_permission(perm, body.get("operator_name"))
        return {"authority": auth.model_dump()}

    @app.post("/api/robots/{robot_id}/lease/acquire")
    def acquire_lease(robot_id: str, req: LeaseRequest) -> dict[str, Any]:
        conn, gate = ctx.get_robot(robot_id)
        if isinstance(conn, EdgeConnector) and conn._resolved_mode == "auto":
            conn.refresh_sync()
        is_motrix_edge = isinstance(conn, EdgeConnector) and conn._resolved_mode == "motrix_edge"
        source = (
            "motrix_edge_lease"
            if is_motrix_edge
            else "ros2_bridge_local_lease"
            if conn.descriptor.connector_type == "ros2_bridge"
            else "g1_robust_slam_local_lease"
            if conn.descriptor.connector_type == "g1_robust_slam"
            else "mock_local_lease_not_edge"
        )
        auth = gate.acquire_lease(
            operator_name=req.operator_name,
            task_permission=req.task_permission,
            confirm_safety=req.confirm_safety,
            lease_source=source,
        )
        if is_motrix_edge:
            assert isinstance(conn, EdgeConnector)
            try:
                conn.install_edge_lease(
                    lease_id=auth.lease_id or "",
                    holder_subject_id=req.operator_name,
                    purpose="control",
                )
            except Exception:
                # Fail-closed: roll back local lease if Edge rejects (409 conflict / unreachable)
                gate.release_lease()
                raise
        for other_id, other_gate in ctx.gates.items():
            if other_id != robot_id and other_gate.snapshot().lease_active:
                ctx.stop_robot(other_id, "robot_switch")
                other_gate.release_lease()
        return {"authority": auth.model_dump()}

    @app.post("/api/robots/{robot_id}/lease/release")
    def release_lease(robot_id: str) -> dict[str, Any]:
        conn, gate = ctx.get_robot(robot_id)
        snap = gate.snapshot()
        if snap.lease_active or conn.get_observation().connected:
            conn.safe_stop("lease_released")
        if isinstance(conn, EdgeConnector):
            conn.revoke_edge_lease()
        ctx.runner.abort_robot_jobs(robot_id, "lease_released")
        auth = gate.release_lease()
        return {"authority": auth.model_dump()}

    @app.post("/api/robots/{robot_id}/lease/heartbeat")
    def lease_heartbeat(robot_id: str, body: dict[str, Any] | None = None) -> dict[str, Any]:
        conn, gate = ctx.get_robot(robot_id)
        lease_id = (body or {}).get("lease_id")
        auth = gate.heartbeat(lease_id=lease_id)
        if isinstance(conn, EdgeConnector) and conn._resolved_mode == "motrix_edge" and auth.lease_active:
            conn.renew_edge_lease_if_needed()
        return {"authority": auth.model_dump()}

    @app.post("/api/robots/{robot_id}/estop")
    def trigger_estop(robot_id: str, req: EstopRequest | None = None) -> dict[str, Any]:
        """Always allowed WITHOUT lease or task permission (cascades to coupled Edge/Nav peers)."""
        conn, gate = ctx.get_robot(robot_id)
        payload = req or EstopRequest()
        ctx.stop_robot(robot_id, f"estop:{payload.reason}")
        auth = gate.trigger_estop(source=payload.source, reason=payload.reason)
        coupled = sorted(ctx.coupled_estop_peers.get(robot_id) or ())
        for peer_id in coupled:
            peer_gate = ctx.gates.get(peer_id)
            if peer_gate is not None:
                peer_gate.trigger_estop(source=payload.source, reason=f"coupled_from:{robot_id}:{payload.reason}")
        remote_confirmed = (
            bool(conn.last_remote_stop_confirmed)
            if isinstance(conn, (EdgeConnector, G1RobustSlamConnector))
            else conn.descriptor.connector_type in ("r1pro", "ros2_bridge")
        )
        return {
            "accepted": True,
            "bypass_lease": True,
            "coupled_peers_stopped": coupled,
            "scope": "local_mock" if conn.descriptor.connector_type == "mock" else "forwarded_safe_stop",
            "remote_stop_confirmed": remote_confirmed,
            "authority": auth.model_dump(),
        }

    @app.post("/api/robots/{robot_id}/estop/clear")
    def clear_estop(robot_id: str, body: dict[str, Any] | None = None) -> dict[str, Any]:
        conn, gate = ctx.get_robot(robot_id)
        operator = str((body or {}).get("operator_name") or "operator@motphys")
        auth = gate.clear_estop(operator_name=operator)
        remote_clear: dict[str, Any] | None = None
        if isinstance(conn, G1RobustSlamConnector):
            remote_clear = conn.clear_remote_estop()
        elif conn.descriptor.capabilities.navigation:
            # Also allow clearing FAULT nav state back to MANUAL cleanly for non-G1 connectors
            try:
                conn.set_navigation_mode("MANUAL")
            except SafetyError:
                pass
        out: dict[str, Any] = {"authority": auth.model_dump()}
        if remote_clear is not None:
            out["remote_clear"] = remote_clear
        return out

    # ---- Motion: Joints, 6D EE, Arms-Only Teach ----
    @app.post("/api/robots/{robot_id}/joints/targets")
    def send_joint_targets(robot_id: str, req: JointTargetsRequest) -> dict[str, Any]:
        conn, gate = ctx.get_robot(robot_id)
        obs = conn.get_observation()
        validated = gate.validate_joint_targets(req.targets, obs)
        res = conn.send_joint_targets(validated, duration_s=req.duration_s)
        return {"result": res, "authority": gate.snapshot().model_dump()}

    @app.post("/api/robots/{robot_id}/ee/step")
    def send_ee_step(robot_id: str, req: EEStepRequest) -> dict[str, Any]:
        conn, gate = ctx.get_robot(robot_id)
        gate.require_control_authority(conn.get_observation())
        res = conn.send_ee_step(req.arm, req.dx, req.dy, req.dz, req.droll_deg, req.dpitch_deg, req.dyaw_deg)
        return {"result": res}

    @app.post("/api/robots/{robot_id}/ee/axial-step")
    def send_ee_axial_step(robot_id: str, body: dict[str, Any]) -> dict[str, Any]:
        conn, gate = ctx.get_robot(robot_id)
        gate.require_control_authority(conn.get_observation())
        arm = str(body.get("arm") or "right")
        if arm not in ("left", "right"):
            raise SafetyError(400, "invalid_arm", f"无效机械臂标识: {arm}")
        try:
            delta_deg = float(body.get("delta_angle_deg", 0.0))
            max_spd = float(body.get("max_axis_speed_deg_s", 10.0))
            lat = float(body.get("axis_offset_lateral_m", 0.0))
            vert = float(body.get("axis_offset_vertical_m", 0.0))
            tout = float(body.get("timeout_s", 0.6))
        except (TypeError, ValueError) as exc:
            raise SafetyError(400, "invalid_number", f"轴向微调参数必须为数字: {exc}") from exc
        if not all(math.isfinite(v) for v in (delta_deg, max_spd, lat, vert, tout)):
            raise SafetyError(422, "invalid_number", "轴向微调参数包含非法值 (NaN/Inf)")
        if abs(delta_deg) > 90.0 or max_spd <= 0.0 or max_spd > 60.0 or abs(lat) > 0.5 or abs(vert) > 0.5:
            raise SafetyError(400, "axial_limit_exceeded", "轴向微调参数超出安全范围 (|Δθ|≤90°, 速度 0-60°/s, 偏置≤0.5m)")
        return conn.send_ee_axial_step(arm, delta_deg, max_spd, lat, vert, tout)

    @app.post("/api/robots/{robot_id}/ee/axial-stop")
    def stop_ee_axial(robot_id: str, body: dict[str, Any] | None = None) -> dict[str, Any]:
        """Lease-free immediate stop for continuous/step L-axis rotation."""
        conn, _ = ctx.get_robot(robot_id)
        arm = str((body or {}).get("arm") or "right")
        return conn.stop_ee_axial(arm)

    @app.get("/api/robots/{robot_id}/control-profiles")
    def get_robot_control_profiles(robot_id: str) -> dict[str, Any]:
        conn, _ = ctx.get_robot(robot_id)
        return conn.get_control_profiles()

    @app.post("/api/robots/{robot_id}/control-profiles/select")
    def select_robot_control_profile(robot_id: str, body: dict[str, Any]) -> dict[str, Any]:
        conn, gate = ctx.get_robot(robot_id)
        gate.require_control_authority(conn.get_observation())
        profile = str(body.get("profile") or "").strip()
        if not profile:
            raise SafetyError(400, "profile_required", "必须指定目标 control_profile")
        return conn.select_control_profile(profile)

    # ---- Read-Only URDF FK/IK & Quintic Trajectory Planning (Zero Lease, Zero Motion!) ----
    @app.post("/api/robots/{robot_id}/kinematics/fk")
    def kinematics_fk(robot_id: str, req: KinematicsFKRequest | None = None) -> dict[str, Any]:
        conn, _ = ctx.get_robot(robot_id)
        kin = ctx.kinematics.get(robot_id)
        if kin is None:
            raise HTTPException(status_code=400, detail=f"Robot '{robot_id}' has no URDF kinematics configured")
        obs = conn.get_observation()
        joints = (req.joints if req and req.joints else obs.joint_positions)
        if req and req.arm:
            return {"fk": {req.arm: kin.fk(req.arm, joints)}, "base_frame": kin.base_frame}
        return {"fk": kin.fk_all_arms(joints), "base_frame": kin.base_frame}

    @app.post("/api/robots/{robot_id}/kinematics/ik")
    def kinematics_ik(robot_id: str, req: KinematicsIKRequest) -> dict[str, Any]:
        conn, _ = ctx.get_robot(robot_id)
        kin = ctx.kinematics.get(robot_id)
        if kin is None:
            raise HTTPException(status_code=400, detail=f"Robot '{robot_id}' has no URDF kinematics configured")
        obs = conn.get_observation()
        seed = req.seed_joints if req.seed_joints else obs.joint_positions
        cur_fk = kin.fk(req.arm, seed)
        if req.xyz_m is not None and len(req.xyz_m) >= 3:
            tgt_xyz = [float(req.xyz_m[0]), float(req.xyz_m[1]), float(req.xyz_m[2])]
        else:
            d = req.delta_xyz_m or [0.0, 0.0, 0.0]
            tgt_xyz = [cur_fk["position"][i] + float(d[i]) for i in range(3)]
        if req.rpy_deg is not None and len(req.rpy_deg) >= 3:
            tgt_rpy: list[float] | None = [float(req.rpy_deg[0]), float(req.rpy_deg[1]), float(req.rpy_deg[2])]
        elif req.delta_rpy_deg is not None and len(req.delta_rpy_deg) >= 3:
            tgt_rpy = [cur_fk["rpy_deg"][i] + float(req.delta_rpy_deg[i]) for i in range(3)]
        else:
            tgt_rpy = cur_fk["rpy_deg"]
        if req.plan_trajectory:
            return kin.plan_cartesian_ik(
                req.arm,
                seed,
                tgt_xyz,
                tgt_rpy,
                position_only=req.position_only,
                waypoints=req.waypoints,
                duration_s=req.duration_s,
                max_vel=req.max_vel,
            )
        ik_res = kin.solve_ik(req.arm, tgt_xyz, tgt_rpy, seed, position_only=req.position_only)
        return {"ik": ik_res, "plan": None}

    @app.post("/api/robots/{robot_id}/kinematics/plan")
    def kinematics_plan(robot_id: str, req: TrajectoryPlanRequest) -> dict[str, Any]:
        conn, _ = ctx.get_robot(robot_id)
        kin = ctx.kinematics.get(robot_id)
        if kin is None:
            raise HTTPException(status_code=400, detail=f"Robot '{robot_id}' has no URDF kinematics configured")
        obs = conn.get_observation()
        start = req.start_joints if req.start_joints else obs.joint_positions
        goal = {**start, **req.targets}
        plan = kin.build_joint_plan(start, goal, max_vel=req.max_vel, duration_s=req.duration_s)
        return {"ok": True, "plan": plan}

    @app.post("/api/robots/{robot_id}/teach/check")
    def check_teach_groups(robot_id: str, body: dict[str, Any]) -> dict[str, Any]:
        conn, gate = ctx.get_robot(robot_id)
        gate.require_control_authority(conn.get_observation())
        groups = list(body.get("groups") or [])
        gate.validate_teach_request(groups)
        return {"allowed": True, "groups": groups, "policy": "arms_only"}

    # ---- Navigation & Chassis ----
    @app.get("/api/robots/{robot_id}/navigation/map")
    def get_nav_map(robot_id: str) -> dict[str, Any]:
        """Read-only unified map catalog (built-in + custom uploaded maps + per-robot scene binding)."""
        conn, _gate = ctx.get_robot(robot_id)
        desc = conn.descriptor
        if not desc.capabilities.navigation:
            return {
                "supported": False,
                "reason": f"{desc.name} 无移动底盘导航能力，不提供占用栅格或点云，也不使用其他机型地图替代。",
                "pointcloud": {"available": False, "live": False, "source": None},
                "maps": [],
            }
        if isinstance(conn, G1RobustSlamConnector):
            # Never show R1 Pro offline mock maps for a live Unitree G1! Always lead with live Orin /map.
            g1_custom = [
                ctx.maps._serialize_custom_entry(m)
                for m in ctx.maps.custom_maps.values()
                if desc.id in (m.get("robot_tags") or []) or desc.robot_type in (m.get("robot_tags") or [])
            ]
            live_entry: dict[str, Any] | None = None
            try:
                live_res = conn.fetch_live_navigation_map()
                if live_res.get("ok") and isinstance(live_res.get("map"), dict):
                    live_entry = dict(live_res["map"])
                    live_entry["image_url"] = f"/api/robots/{robot_id}/navigation/live-map.png?_t={int(time.time() * 1000)}"
            except SafetyError:
                live_entry = None
            maps = ([live_entry] if live_entry else []) + g1_custom
            if not maps:
                return {
                    "supported": True,
                    "default_map_id": "",
                    "kind": "live_ros2_map",
                    "image_url": "",
                    "yaml": {"resolution": 0.15, "origin": [-15.0, -15.0, 0.0], "width": 200, "height": 200},
                    "pointcloud": {"available": False, "live": False, "source": None},
                    "maps": [],
                    "reason": "G1 Orin NX 尚未生成实时 /map（请先点击上方「启动 / 切换模式」）。",
                }
            chosen = maps[0]
            return {
                "supported": True,
                "default_map_id": chosen["id"],
                "kind": chosen["kind"],
                "image_url": chosen["image_url"],
                "yaml": chosen["yaml"],
                "pointcloud": chosen.get("pointcloud") or {"available": False, "live": False, "source": None},
                "maps": maps,
            }
        if desc.is_custom:
            robot_specific_custom = [
                ctx.maps._serialize_custom_entry(m)
                for m in ctx.maps.custom_maps.values()
                if desc.id in (m.get("robot_tags") or []) or desc.robot_type in (m.get("robot_tags") or [])
            ]
            if not desc.extra_maps and not robot_specific_custom:
                return {
                    "supported": False,
                    "reason": f"{desc.name} 导入包未包含 2D/3D 导航地图文件（map.png + map.yaml），不替代其他机型地图；可在地图管理中为其导入专属地图。",
                    "pointcloud": {"available": False, "live": False, "source": None},
                    "maps": [],
                }
            maps = [*robot_specific_custom, *[dict(em, is_custom=False) for em in (desc.extra_maps or [])]]
            saved_mid = str(ctx.maps.get_robot_binding(desc.id).get("active_map_id") or "")
            valid_ids = {m["id"] for m in maps}
            default_id = saved_mid if saved_mid in valid_ids else maps[0]["id"]
            chosen = next((m for m in maps if m["id"] == default_id), maps[0])
            return {
                "supported": True,
                "default_map_id": chosen["id"],
                "kind": chosen["kind"],
                "image_url": chosen["image_url"],
                "yaml": chosen["yaml"],
                "pointcloud": chosen["pointcloud"],
                "maps": maps,
            }

        maps, default_id = ctx.maps.list_maps_for_robot(
            robot_id=desc.id,
            robot_type=desc.robot_type,
            is_custom_robot=False,
        )
        chosen = next((m for m in maps if m["id"] == default_id), maps[0])
        return {
            "supported": True,
            "default_map_id": chosen["id"],
            "kind": chosen["kind"],
            "image_url": chosen["image_url"],
            "yaml": chosen["yaml"],
            "pointcloud": chosen["pointcloud"],
            "maps": maps,
        }

    def _get_map_esdf(map_id: str, zones: list[dict[str, Any]] | None = None) -> MapClearanceField:
        mid = str(map_id or "fast_slam_20260914").strip()
        png_p, ym, _ = ctx.maps.resolve_map_disk_assets(mid)
        res = float(ym.get("resolution", 0.05))
        origin = ym.get("origin") or [0.0, 0.0, 0.0]
        ox, oy = float(origin[0]), float(origin[1])
        z_sig = json.dumps(zones or [], sort_keys=True)
        cache_key = f"{mid}:{png_p.stat().st_mtime_ns if png_p.exists() else 0}:{hash(z_sig)}"
        if cache_key not in ctx.esdf_cache:
            if len(ctx.esdf_cache) > 16:
                ctx.esdf_cache.clear()
            ctx.esdf_cache[cache_key] = MapClearanceField(png_p, res, ox, oy, zones=zones)
        return ctx.esdf_cache[cache_key]

    # ---- Unified Map Asset Registry, `.pcd`/2D Importer & Per-Robot Scene Binding ----
    MAX_MAP_UPLOAD_BYTES = 128 * 1024 * 1024  # 128 MB cap for large 3D .pcd / .zip map bundles

    @app.get("/api/navigation/maps")
    def list_navigation_maps(robot_id: str | None = None) -> dict[str, Any]:
        if robot_id and robot_id in ctx.connectors:
            desc = ctx.connectors[robot_id].descriptor
            maps, default_id = ctx.maps.list_maps_for_robot(
                robot_id=desc.id,
                robot_type=desc.robot_type,
                is_custom_robot=desc.is_custom,
                extra_maps=desc.extra_maps,
            )
            return {"ok": True, "robot_id": robot_id, "default_map_id": default_id, "maps": maps}
        all_custom = [ctx.maps._serialize_custom_entry(m) for m in ctx.maps.custom_maps.values()]
        all_custom.sort(key=lambda x: x.get("created_at") or "", reverse=True)
        return {"ok": True, "default_map_id": "fast_slam_20260914", "maps": [*all_custom, *ctx.maps.builtin_maps()]}

    @app.get("/api/navigation/maps/{map_id}/files/{filename}")
    def get_custom_map_file(map_id: str, filename: str) -> FileResponse:
        file_path = ctx.maps.get_custom_file_path(map_id, filename)
        if file_path is None:
            raise HTTPException(status_code=404, detail=f"未找到地图文件: {map_id}/{filename}")
        media = (
            "image/png"
            if filename.endswith(".png")
            else "text/yaml; charset=utf-8"
            if filename.endswith(".yaml")
            else "application/octet-stream"
        )
        return FileResponse(file_path, media_type=media, headers={"Cache-Control": "no-store"})

    @app.post("/api/navigation/maps/import")
    async def import_navigation_map(
        request: Request,
        filename: str = Query("upload.pcd"),
        name: str = Query(""),
        map_id: str = Query(""),
        resolution: float = Query(0.05),
        origin_x: float = Query(0.0),
        origin_y: float = Query(0.0),
        z_min: float = Query(0.18),
        z_max: float = Query(1.90),
        robot_id: str = Query(""),
        robot_tags: str = Query(""),
    ) -> dict[str, Any]:
        """Upload raw `.pcd`, `.png`, `.pgm`, or `.zip` map bundle; `.pcd` is auto-sliced into 2D Nav2 grid."""
        cl = request.headers.get("content-length")
        if cl and cl.isdigit() and int(cl) > MAX_MAP_UPLOAD_BYTES:
            raise HTTPException(status_code=413, detail=f"地图文件超过上限 ({MAX_MAP_UPLOAD_BYTES // (1024 * 1024)} MB)")
        chunks: list[bytes] = []
        total = 0
        async for chunk in request.stream():
            total += len(chunk)
            if total > MAX_MAP_UPLOAD_BYTES:
                raise HTTPException(status_code=413, detail=f"地图文件超过上限 ({MAX_MAP_UPLOAD_BYTES // (1024 * 1024)} MB)")
            chunks.append(chunk)
        raw = b"".join(chunks)
        tags = [t.strip() for t in robot_tags.split(",") if t.strip()]
        try:
            res = ctx.maps.import_upload(
                raw_bytes=raw,
                filename=filename,
                name=name,
                map_id=map_id,
                resolution=resolution,
                origin_x=origin_x,
                origin_y=origin_y,
                z_min=z_min,
                z_max=z_max,
                robot_tags=tags,
            )
        except ValueError as exc:
            raise HTTPException(status_code=400, detail=str(exc)) from exc
        ctx.esdf_cache.clear()
        if robot_id and robot_id in ctx.connectors:
            ctx.maps.set_robot_active_map(robot_id, res["map"]["id"])
            res["bound_robot_id"] = robot_id
        return res

    @app.patch("/api/navigation/maps/{map_id}")
    def update_navigation_map(map_id: str, body: dict[str, Any]) -> dict[str, Any]:
        try:
            tags = body.get("robot_tags") if isinstance(body.get("robot_tags"), list) else None
            return ctx.maps.update_custom_map(map_id, name=body.get("name"), robot_tags=tags)
        except ValueError as exc:
            raise HTTPException(status_code=400, detail=str(exc)) from exc
        except KeyError as exc:
            raise HTTPException(status_code=404, detail=str(exc)) from exc

    @app.delete("/api/navigation/maps/{map_id}")
    def delete_navigation_map(map_id: str) -> dict[str, Any]:
        if map_id in BUILTIN_MAP_IDS:
            raise HTTPException(status_code=400, detail=f"内置地图 '{map_id}' 受保护，不可删除")
        if not ctx.maps.delete_custom_map(map_id):
            raise HTTPException(status_code=404, detail=f"未找到自定义地图: {map_id}")
        ctx.esdf_cache.clear()
        return {"ok": True, "deleted": True, "map_id": map_id}

    @app.get("/api/navigation/maps/{map_id}/export-bundle")
    def export_navigation_map_bundle(map_id: str, robot_id: str | None = None) -> Response:
        """Download complete Nav2 + Robust-Nav `.zip` pack with baked virtual walls, road network & zones."""
        edits = ctx.store.get_map_edits(map_id)
        rn = ctx.store.get_road_network(map_id)
        zones = ctx.store.get_zones(map_id)
        wps = [w.model_dump() for w in ctx.store.list_waypoints(robot_id=robot_id, map_id=map_id)]
        zip_bytes = ctx.maps.export_map_bundle_zip(map_id, edits, rn, zones, wps)
        safe_id = re.sub(r"[^a-zA-Z0-9_-]+", "_", map_id)
        return Response(
            content=zip_bytes,
            media_type="application/zip",
            headers={
                "Content-Disposition": f'attachment; filename="{safe_id}_nav2_bundle.zip"',
                "Cache-Control": "no-store",
            },
        )

    @app.get("/api/navigation/bag-slam/sources")
    def list_bag_slam_sources() -> dict[str, Any]:
        return {
            "ok": True,
            "sources": ctx.bag_slam.list_sources(),
            "profiles": ctx.bag_slam.list_profiles(),
        }

    @app.post("/api/navigation/bag-slam/inspect")
    def inspect_bag_slam_source(body: dict[str, Any]) -> dict[str, Any]:
        try:
            return ctx.bag_slam.inspect_source(
                source_path=str(body.get("source_path") or ""),
                profile_path=str(body.get("profile_path") or "auto"),
            )
        except ValueError as exc:
            raise HTTPException(status_code=400, detail=str(exc)) from exc

    @app.post("/api/navigation/bag-slam/upload")
    async def upload_bag_slam_file(request: Request, filename: str = Query("upload.db3")) -> dict[str, Any]:
        raw = await request.body()
        if len(raw) > 250 * 1024 * 1024:
            raise HTTPException(status_code=413, detail="上传文件超过 250 MB 上限")
        try:
            return ctx.bag_slam.save_uploaded_bag(filename, raw)
        except ValueError as exc:
            raise HTTPException(status_code=400, detail=str(exc)) from exc

    @app.post("/api/navigation/bag-slam/start")
    def start_bag_slam(body: dict[str, Any]) -> dict[str, Any]:
        try:
            return ctx.bag_slam.start(
                source_path=str(body.get("source_path") or ""),
                speed=float(body.get("speed") or 1.0),
                resolution=float(body.get("resolution") or 0.05),
                z_min=float(body.get("z_min") if body.get("z_min") is not None else 0.15),
                z_max=float(body.get("z_max") if body.get("z_max") is not None else 2.10),
                profile_path=str(body.get("profile_path") or "auto"),
                sensor_overrides=body.get("sensor_overrides") if isinstance(body.get("sensor_overrides"), dict) else None,
            )
        except ValueError as exc:
            raise HTTPException(status_code=400, detail=str(exc)) from exc

    @app.post("/api/navigation/bag-slam/speed")
    def set_bag_slam_speed(body: dict[str, Any]) -> dict[str, Any]:
        return ctx.bag_slam.set_speed(float(body.get("speed") or 1.0))

    @app.post("/api/navigation/bag-slam/pause")
    def pause_bag_slam() -> dict[str, Any]:
        return ctx.bag_slam.pause()

    @app.post("/api/navigation/bag-slam/resume")
    def resume_bag_slam() -> dict[str, Any]:
        return ctx.bag_slam.resume()

    @app.post("/api/navigation/bag-slam/stop")
    def stop_bag_slam(body: dict[str, Any] | None = None) -> dict[str, Any]:
        # MotrixSim runs: default stop = graceful "finish mapping" (final PGO + HD map); {"hard": true} aborts.
        return ctx.bag_slam.stop(hard=bool((body or {}).get("hard", False)))

    # ---- Mode A + B: MotrixSim 1.0 live simulated mapping (same LIO runner, live cloud & save flow) ----

    @app.get("/api/navigation/sim-slam/scenes")
    def list_sim_slam_scenes(refresh: bool = Query(False)) -> dict[str, Any]:
        return ctx.bag_slam.list_sim_scenes(force=refresh)

    @app.post("/api/navigation/sim-slam/start")
    def start_sim_slam(body: dict[str, Any]) -> dict[str, Any]:
        try:
            return ctx.bag_slam.start_sim(
                scene=str(body.get("scene") or ""),
                drive_mode=str(body.get("drive_mode") or "auto"),
                speed=float(body.get("speed") or 2.0),
                resolution=float(body.get("resolution") or 0.05),
                max_time_s=float(body.get("max_time_s") or 900.0),
                record_db3=bool(body.get("record_db3", True)),
                auto_finish=bool(body.get("auto_finish", True)),
                profile_path=str(body.get("profile_path") or "auto"),
                render=bool(body.get("render", True)),
                render_camera=str(body.get("render_camera") or "follow"),
                render_fps=float(body.get("render_fps") or 30.0),
                planner=str(body.get("planner") or "robust_nav"),
                nav_controller=str(body.get("nav_controller") or "holonomic_mpc"),
                nav_pose=str(body.get("nav_pose") or "slam"),
            )
        except ValueError as exc:
            raise HTTPException(status_code=400, detail=str(exc)) from exc

    @app.post("/api/navigation/sim-slam/render")
    def set_sim_slam_render(body: dict[str, Any]) -> dict[str, Any]:
        try:
            en = body.get("enabled")
            fps = body.get("fps")
            return ctx.bag_slam.sim_set_render(
                enabled=None if en is None else bool(en),
                camera=str(body.get("camera") or "") or None,
                fps=None if fps is None else float(fps),
            )
        except ValueError as exc:
            raise HTTPException(status_code=409, detail=str(exc)) from exc

    @app.get("/api/navigation/sim-slam/render.jpg")
    def get_sim_slam_render_frame(request: Request) -> Response:
        inm = request.headers.get("if-none-match", "")
        jpg, etag, not_modified = ctx.bag_slam.get_sim_render_frame(inm)
        if not_modified:
            return Response(status_code=304, headers={"ETag": etag, "Cache-Control": "no-store"})
        if not jpg:
            raise HTTPException(status_code=404, detail="暂无 MotrixSim 渲染画面")
        return Response(
            content=jpg,
            media_type="image/jpeg",
            headers={"ETag": etag, "Cache-Control": "no-store"},
        )

    @app.get("/api/navigation/sim-slam/render.mjpg")
    async def stream_sim_slam_render(request: Request) -> StreamingResponse:
        async def gen():
            last_etag = ""
            idle = 0
            while idle < 600:
                if await request.is_disconnected():
                    break
                jpg, etag, not_mod = ctx.bag_slam.get_sim_render_frame(last_etag)
                if jpg and not not_mod:
                    last_etag = etag
                    idle = 0
                    yield (
                        b"\r\n--frame\r\nContent-Type: image/jpeg\r\nContent-Length: "
                        + str(len(jpg)).encode()
                        + b"\r\n\r\n"
                        + jpg
                        + b"\r\n"
                    )
                else:
                    idle += 1
                    if ctx.bag_slam.status().get("state") not in ("loading", "running", "paused") and idle >= 15:
                        break
                await asyncio.sleep(0.09)

        return StreamingResponse(
            gen(),
            media_type="multipart/x-mixed-replace; boundary=frame",
            headers={"Cache-Control": "no-store"},
        )

    @app.post("/api/navigation/sim-slam/drive-mode")
    def set_sim_slam_drive_mode(body: dict[str, Any]) -> dict[str, Any]:
        try:
            return ctx.bag_slam.sim_set_drive_mode(str(body.get("mode") or ""))
        except ValueError as exc:
            raise HTTPException(status_code=400, detail=str(exc)) from exc

    @app.post("/api/navigation/sim-slam/teleop")
    def sim_slam_teleop(body: dict[str, Any]) -> dict[str, Any]:
        try:
            return ctx.bag_slam.sim_teleop(
                float(body.get("vx") or 0.0), float(body.get("vy") or 0.0), float(body.get("wz") or 0.0)
            )
        except ValueError as exc:
            raise HTTPException(status_code=409, detail=str(exc)) from exc

    @app.get("/api/navigation/bag-slam/status")
    def get_bag_slam_status() -> dict[str, Any]:
        return ctx.bag_slam.status()

    @app.get("/api/navigation/bag-slam/map.png")
    def get_bag_slam_preview_png() -> Response:
        png = ctx.bag_slam.get_preview_png()
        if not png:
            raise HTTPException(status_code=404, detail="尚未生成 Bag-SLAM 实时建图预览")
        return Response(content=png, media_type="image/png", headers={"Cache-Control": "no-store"})

    @app.get("/api/navigation/bag-slam/cloud")
    def get_bag_slam_live_cloud(
        max_points: int = Query(450000, ge=1000, le=480000),
        since: int = Query(0, ge=0),
        rev: int = Query(-1),
    ) -> dict[str, Any]:
        return ctx.bag_slam.get_live_cloud(max_points=max_points, since=since, rev=rev)

    @app.get("/api/navigation/bag-slam/download.pcd")
    def download_bag_slam_pcd() -> Response:
        try:
            fname, pcd_bytes = ctx.bag_slam.get_download_pcd()
        except ValueError as exc:
            raise HTTPException(status_code=404, detail=str(exc)) from exc
        return Response(
            content=pcd_bytes,
            media_type="application/octet-stream",
            headers={
                "Content-Disposition": f'attachment; filename="{fname}"',
                "Cache-Control": "no-store",
            },
        )

    @app.post("/api/navigation/bag-slam/save")
    def save_bag_slam_to_registry(body: dict[str, Any] | None = None) -> dict[str, Any]:
        body = body or {}
        try:
            saved = ctx.bag_slam.save_to_registry(
                map_name=str(body.get("name") or ""),
                map_id=str(body.get("map_id") or ""),
            )
            ctx.esdf_cache.clear()
            map_entry = saved.get("map") if isinstance(saved, dict) and isinstance(saved.get("map"), dict) else saved
            return {"ok": True, "map": map_entry}
        except ValueError as exc:
            raise HTTPException(status_code=400, detail=str(exc)) from exc

    @app.put("/api/robots/{robot_id}/navigation/active-map")
    def set_robot_active_map(robot_id: str, body: dict[str, Any]) -> dict[str, Any]:
        """Persist per-robot active map scene binding (zero Lease, workspace preference)."""
        conn, _ = ctx.get_robot(robot_id)
        if not conn.descriptor.capabilities.navigation:
            raise HTTPException(status_code=400, detail=f"{conn.descriptor.name} 无移动底盘导航能力")
        map_id = str(body.get("map_id") or "").strip()
        if not map_id:
            raise HTTPException(status_code=400, detail="缺少 map_id")
        binding = ctx.maps.set_robot_active_map(robot_id, map_id)
        return {"ok": True, "binding": binding}

    @app.post("/api/robots/{robot_id}/navigation/save-live-map")
    def save_live_nav_map(robot_id: str, body: dict[str, Any] | None = None) -> dict[str, Any]:
        """Persist the latest live ROS 2 /map pulled from this robot permanently into MapRegistry."""
        conn, _ = ctx.get_robot(robot_id)
        png = conn.get_live_navigation_map_png()
        meta = conn.get_live_navigation_map_meta()
        if not png:
            fetched = conn.fetch_live_navigation_map()
            png = conn.get_live_navigation_map_png()
            meta = conn.get_live_navigation_map_meta() or (fetched.get("map", {}).get("yaml") or {})
        if not png:
            raise HTTPException(status_code=404, detail="尚未获取到实时 /map 图像，请先点击「拉取实机 /map」。")
        payload = body or {}
        tags = payload.get("robot_tags") if isinstance(payload.get("robot_tags"), list) else []
        res = ctx.maps.save_live_map_snapshot(
            png_bytes=png,
            yaml_meta=meta,
            name=str(payload.get("name") or ""),
            map_id=str(payload.get("map_id") or ""),
            robot_tags=tags,
        )
        ctx.maps.set_robot_active_map(robot_id, res["map"]["id"])
        ctx.esdf_cache.clear()
        return {**res, "bound_robot_id": robot_id}

    @app.post("/api/robots/{robot_id}/navigation/deploy-map")
    def deploy_nav_map_to_robot(robot_id: str, body: dict[str, Any]) -> dict[str, Any]:
        """Step 2: Lease-gated & stationary-verified hot-swap of baked 2D map + road network/zones to live Nav2 / Robust-Nav."""
        conn, gate = ctx.get_robot(robot_id)
        obs = conn.get_observation()
        gate.require_control_authority(obs)
        if not conn.descriptor.capabilities.navigation:
            raise SafetyError(400, "navigation_unsupported", f"{conn.descriptor.name} 无移动底盘导航能力。")
        if not bool(body.get("confirm_stationary", False)):
            raise SafetyError(
                409,
                "confirm_stationary_required",
                "下发并热切导航地图前，必须显式确认机器人处于静止安全状态 (confirm_stationary=true)。",
            )
        vel = obs.navigation.chassis_vel or {}
        speed_lin = math.hypot(float(vel.get("vx", 0.0) or 0.0), float(vel.get("vy", 0.0) or 0.0))
        speed_ang = abs(float(vel.get("omega", 0.0) or 0.0))
        if speed_lin > 0.05 or speed_ang > 0.08:
            raise SafetyError(
                409,
                "robot_in_motion",
                f"检测到机器人仍在移动 (v={speed_lin:.2f}m/s, ω={speed_ang:.2f}rad/s)，请先停车后再切换地图。",
            )

        map_id = str(body.get("map_id") or ctx.maps.get_robot_binding(robot_id).get("active_map_id") or "fast_slam_20260914").strip()
        edits = ctx.store.get_map_edits(map_id)
        rn = ctx.store.get_road_network(map_id)
        zones = ctx.store.get_zones(map_id)
        mat = ctx.maps.materialize_deploy_files(map_id, edits, rn, zones)
        res = conn.deploy_navigation_map(
            map_id=map_id,
            map_yaml_path=mat["map_yaml_path"],
            remote_map_yaml_path=str(body.get("remote_map_yaml_path") or "").strip(),
            road_network_yaml=mat["road_network_yaml"],
            zones_yaml=mat["zones_yaml"],
            sync_road_network=bool(body.get("sync_road_network", True)),
            trigger_relocalize_spin=bool(body.get("trigger_relocalize_spin", False)),
        )
        ctx.maps.set_robot_active_map(robot_id, map_id)
        return {
            **res,
            "deploy_dir": mat["deploy_dir"],
            "map_yaml_path": mat["map_yaml_path"],
            "has_pcd": bool(mat["pcd_path"]),
            "export_bundle_url": f"/api/navigation/maps/{map_id}/export-bundle?robot_id={robot_id}",
        }

    # ---- Robust-Nav P0+P1 Road Network, Zones, ESDF Audit, Corridor Auto-Center & Sim Preview ----
    @app.get("/api/navigation/road-network")
    def get_road_network(map_id: str = "fast_slam_20260914") -> dict[str, Any]:
        rn = ctx.store.get_road_network(map_id)
        return {"ok": True, "map_id": map_id, "road_network": rn}

    @app.put("/api/navigation/road-network/{map_id}")
    def save_road_network(map_id: str, body: dict[str, Any]) -> dict[str, Any]:
        try:
            saved = ctx.store.save_road_network(map_id, body)
        except Exception as exc:
            raise HTTPException(status_code=400, detail=f"无效路网数据: {exc}") from exc
        return {
            "ok": True,
            "map_id": map_id,
            "node_count": len(saved["nodes"]),
            "edge_count": len(saved["edges"]),
            "road_network": saved,
        }

    @app.post("/api/navigation/road-network/{map_id}/audit")
    def audit_map_road_network(map_id: str, body: dict[str, Any]) -> dict[str, Any]:
        rn = body if body.get("nodes") is not None else ctx.store.get_road_network(map_id)
        zones = body.get("zones") if isinstance(body.get("zones"), list) else ctx.store.get_zones(map_id)
        warn_m = float(body.get("warn_clearance_m", 0.50))
        field = _get_map_esdf(map_id, zones=zones)
        return audit_road_network(field, rn, warn_clearance_m=warn_m)

    @app.post("/api/navigation/road-network/{map_id}/auto-center")
    def auto_center_map_road_network(map_id: str, body: dict[str, Any]) -> dict[str, Any]:
        rn = body if body.get("nodes") is not None else ctx.store.get_road_network(map_id)
        zones = body.get("zones") if isinstance(body.get("zones"), list) else ctx.store.get_zones(map_id)
        edge_idx = body.get("edge_index")
        if edge_idx is not None:
            edge_idx = int(edge_idx)
        target_m = float(body.get("target_clearance_m", 0.85))
        field = _get_map_esdf(map_id, zones=zones)
        res = auto_center_road_network(field, rn, edge_index=edge_idx, target_clearance_m=target_m)
        if res.get("ok") and body.get("persist", True):
            ctx.store.save_road_network(map_id, res["road_network"])
        return res

    @app.post("/api/navigation/road-network/{map_id}/load-preset")
    def load_road_network_preset(map_id: str) -> dict[str, Any]:
        mid = str(map_id or "fast_slam_20260914").strip()
        if mid.startswith("parking_hd_"):
            floor_num = int(mid.replace("parking_hd_", "").replace("f", "") or "2")
            auto_yaml = FRONTEND_DIR / "assets" / "maps" / "parking_hd" / "auto_3d_road_network.yaml"
            rn = parse_road_network_yaml_file(auto_yaml, floor_filter=floor_num)
            saved = ctx.store.save_road_network(mid, rn)
            return {"ok": True, "source": f"auto_3d_road_network.yaml ({floor_num}F)", "road_network": saved}
        # Default curated Cubic Bezier showcase loop for fast_slam_20260914 / mx_map
        if mid == "mx_map":
            preset = {
                "map_frame": "map",
                "nodes": [
                    {"id": 1, "name": "dock_origin", "x": 0.0, "y": 0.0, "z": 0.0, "floor_id": 1, "node_type": "charge"},
                    {"id": 2, "name": "aisle_mid", "x": 1.15, "y": -0.45, "z": 0.0, "floor_id": 1, "node_type": "waypoint"},
                    {"id": 3, "name": "station_b", "x": 2.1, "y": 0.65, "z": 0.0, "floor_id": 1, "node_type": "waypoint"},
                ],
                "edges": [
                    {"from": 1, "to": 2, "curve_type": "bezier", "cp1": [0.4, -0.35, 0.0], "cp2": [0.85, -0.55, 0.0], "corridor_width_m": 1.6, "max_speed_mps": 0.55},
                    {"from": 2, "to": 3, "curve_type": "bezier", "cp1": [1.65, -0.30, 0.0], "cp2": [1.95, 0.15, 0.0], "corridor_width_m": 1.6, "max_speed_mps": 0.55},
                ],
            }
        else:
            preset = {
                "map_frame": "map",
                "nodes": [
                    {"id": 1, "name": "dock_south", "x": 0.0, "y": -10.6, "z": 0.0, "floor_id": 1, "node_type": "charge"},
                    {"id": 2, "name": "atrium_mid", "x": 5.0, "y": -11.2, "z": 0.0, "floor_id": 1, "node_type": "transit"},
                    {"id": 3, "name": "hall_east", "x": 11.0, "y": -10.2, "z": 0.0, "floor_id": 1, "node_type": "waypoint"},
                ],
                "edges": [
                    {"from": 1, "to": 2, "curve_type": "bezier", "cp1": [1.8, -10.8, 0.0], "cp2": [3.5, -11.4, 0.0], "corridor_width_m": 2.4, "max_speed_mps": 0.65},
                    {"from": 2, "to": 3, "curve_type": "bezier", "cp1": [6.2, -9.1, 0.0], "cp2": [8.6, -10.6, 0.0], "corridor_width_m": 2.4, "max_speed_mps": 0.65},
                ],
            }
        saved = ctx.store.save_road_network(mid, preset)
        return {"ok": True, "source": f"bezier_preset:{mid}", "road_network": saved}

    @app.get("/api/navigation/zones")
    def get_nav_zones(map_id: str = "fast_slam_20260914") -> dict[str, Any]:
        return {"ok": True, "map_id": map_id, "zones": ctx.store.get_zones(map_id)}

    @app.put("/api/navigation/zones/{map_id}")
    def save_nav_zones(map_id: str, body: dict[str, Any]) -> dict[str, Any]:
        try:
            saved = ctx.store.save_zones(map_id, body)
        except Exception as exc:
            raise HTTPException(status_code=400, detail=f"无效电子围栏区域数据: {exc}") from exc
        return {"ok": True, "map_id": map_id, "zone_count": len(saved), "zones": saved}

    @app.get("/api/navigation/export-yaml/{map_id}")
    def export_robust_nav_yaml(map_id: str) -> dict[str, Any]:
        rn = ctx.store.get_road_network(map_id)
        zones = ctx.store.get_zones(map_id)
        return {
            "ok": True,
            "map_id": map_id,
            "road_network_yaml": road_network_to_yaml(rn),
            "zones_yaml": zones_to_yaml(zones),
        }

    @app.get("/api/robots/{robot_id}/navigation/params")
    def get_robot_nav_params(robot_id: str) -> dict[str, Any]:
        """Read-only live ROS 2 dynamic parameter introspection (rqt_reconfigure style)."""
        conn, _ = ctx.get_robot(robot_id)
        if hasattr(conn, "get_live_nav_params"):
            return conn.get_live_nav_params()
        return {"ok": False, "supported": False, "error": "当前连接器暂不支持在线读取 ROS 2 导航参数"}

    @app.post("/api/robots/{robot_id}/navigation/params")
    def set_robot_nav_params(robot_id: str, body: dict[str, Any]) -> dict[str, Any]:
        """Hot-reconfigure live ROS 2 navigation/safety/bridge parameters (rqt_reconfigure style)."""
        conn, gate = ctx.get_robot(robot_id)
        snap = gate.snapshot()
        if snap.estop_latched:
            raise SafetyError(409, "estop_latched", "急停锁存中，请先解除急停再调整参数。")
        if snap.task_permission == "viewer":
            raise SafetyError(403, "viewer_readonly", "当前权限为只读 (viewer)，请切换至 operator/admin。")
        if not hasattr(conn, "set_live_nav_params"):
            raise SafetyError(400, "params_not_supported", "当前连接器暂不支持在线热调参。")
        values = body.get("values") if isinstance(body, dict) and isinstance(body.get("values"), dict) else {}
        persist = bool((body or {}).get("persist", False))
        return conn.set_live_nav_params(values, persist=persist)

    @app.post("/api/robots/{robot_id}/navigation/robust-config")
    def set_robot_robust_nav_config(robot_id: str, req: RobustNavConfigRequest) -> dict[str, Any]:
        conn, gate = ctx.get_robot(robot_id)
        gate.require_control_authority(conn.get_observation())
        return conn.set_robust_nav_config(
            controller_type=req.controller_type,
            routing_mode=req.routing_mode,
            predictive_dynamic_cbf=req.predictive_dynamic_cbf,
            recovery_enabled=req.recovery_enabled,
            enhancement_preset=req.enhancement_preset,
            stage1_quad_esdf=req.stage1_quad_esdf,
            stage2_lookahead_mpc=req.stage2_lookahead_mpc,
            stage3_rog_frontend=req.stage3_rog_frontend,
            stage4a_adaptive_wheel=req.stage4a_adaptive_wheel,
            stage4b_subscan_batch=req.stage4b_subscan_batch,
            subscan_batch_count=req.subscan_batch_count,
        )

    @app.post("/api/robots/{robot_id}/navigation/sync-robust-assets")
    def sync_robust_nav_assets_to_robot(robot_id: str, body: dict[str, Any] | None = None) -> dict[str, Any]:
        """Push current map's road_network.yaml & zones.yaml to live ROS 2 `robust_nav_engine` (Lease-gated)."""
        conn, gate = ctx.get_robot(robot_id)
        gate.require_control_authority(conn.get_observation())
        map_id = str((body or {}).get("map_id") or "fast_slam_20260914")
        rn_yaml = road_network_to_yaml(ctx.store.get_road_network(map_id))
        z_yaml = zones_to_yaml(ctx.store.get_zones(map_id))
        return conn.push_robust_nav_assets(road_network_yaml=rn_yaml, zones_yaml=z_yaml)

    @app.post("/api/robots/{robot_id}/navigation/clear-costmap")
    def clear_robot_global_costmap(robot_id: str) -> dict[str, Any]:
        conn, gate = ctx.get_robot(robot_id)
        gate.require_control_authority(conn.get_observation())
        return conn.clear_global_costmap()

    @app.post("/api/robots/{robot_id}/navigation/robust-sim")
    def run_robust_nav_sim(robot_id: str, req: RobustNavSimRequest) -> dict[str, Any]:
        """Read-only P0+P1 closed-loop simulation preview (zero lease, zero hardware motion)."""
        conn, _ = ctx.get_robot(robot_id)
        if not conn.descriptor.capabilities.navigation:
            raise HTTPException(status_code=400, detail=f"{conn.descriptor.name} 无移动底盘导航能力")
        rn = req.road_network if req.road_network is not None else ctx.store.get_road_network(req.map_id)
        zones = req.zones if req.zones is not None else ctx.store.get_zones(req.map_id)
        field = _get_map_esdf(req.map_id, zones=zones)
        return simulate_robust_nav_preview(
            field=field,
            road_network=rn,
            zones=zones,
            start_xy=(req.start_x, req.start_y),
            goal_xy=(req.goal_x, req.goal_y),
            controller_type=req.controller_type,
            routing_mode=req.routing_mode,
            predictive_cbf=req.predictive_cbf,
            with_oncoming_pedestrian=req.with_oncoming_pedestrian,
        )

    @app.get("/api/navigation/waypoints")
    def list_waypoints(robot_id: str | None = None, map_id: str | None = None) -> dict[str, Any]:
        return {"waypoints": [w.model_dump() for w in ctx.store.list_waypoints(robot_id=robot_id, map_id=map_id)]}

    @app.post("/api/navigation/waypoints")
    def save_waypoint(body: dict[str, Any]) -> dict[str, Any]:
        wp = ctx.store.upsert_waypoint(body)
        return {"waypoint": wp.model_dump()}

    @app.delete("/api/navigation/waypoints/{waypoint_id}")
    def delete_waypoint(waypoint_id: str) -> dict[str, Any]:
        if not ctx.store.delete_waypoint(waypoint_id):
            raise HTTPException(status_code=404, detail="Waypoint not found")
        return {"deleted": True, "id": waypoint_id}

    @app.get("/api/navigation/map-edits")
    def get_map_edits(map_id: str = "fast_slam_20260914") -> dict[str, Any]:
        ov = ctx.store.get_map_edits(map_id)
        return {"edits": ov.model_dump()}

    @app.put("/api/navigation/map-edits/{map_id}")
    def save_map_edits(map_id: str, body: dict[str, Any]) -> dict[str, Any]:
        try:
            ov = ctx.store.save_map_edits(map_id, body)
        except Exception as exc:
            raise HTTPException(status_code=400, detail=f"无效地图编辑数据: {exc}") from exc
        return {"edits": ov.model_dump()}

    @app.delete("/api/navigation/map-edits/{map_id}")
    def reset_map_edits(map_id: str) -> dict[str, Any]:
        ov = ctx.store.reset_map_edits(map_id)
        return {"reset": True, "edits": ov.model_dump()}

    @app.post("/api/robots/{robot_id}/navigation/mode")
    def set_nav_mode(robot_id: str, body: dict[str, Any]) -> dict[str, Any]:
        conn, gate = ctx.get_robot(robot_id)
        gate.require_control_authority(conn.get_observation())
        return conn.set_navigation_mode(str(body.get("mode", "MANUAL")))

    @app.post("/api/robots/{robot_id}/navigation/goal")
    def send_nav_goal(robot_id: str, req: NavGoalRequest) -> dict[str, Any]:
        conn, gate = ctx.get_robot(robot_id)
        gate.require_control_authority(conn.get_observation())
        return conn.send_navigation_goal(req.x, req.y, req.yaw, path_points=req.path_points)

    @app.post("/api/robots/{robot_id}/navigation/cancel")
    def cancel_nav(robot_id: str) -> dict[str, Any]:
        conn, _ = ctx.get_robot(robot_id)
        return conn.cancel_navigation()

    @app.post("/api/robots/{robot_id}/navigation/chassis")
    def send_chassis(robot_id: str, req: ChassisVelRequest) -> dict[str, Any]:
        conn, gate = ctx.get_robot(robot_id)
        gate.require_control_authority(conn.get_observation())
        return conn.send_chassis_velocity(req.vx, req.vy, req.omega, req.duration_s)

    @app.post("/api/robots/{robot_id}/navigation/spin")
    def nav_spin(robot_id: str, body: dict[str, Any]) -> dict[str, Any]:
        conn, gate = ctx.get_robot(robot_id)
        gate.require_control_authority(conn.get_observation())
        return conn.start_localization_spin(bool(body.get("active", True)))

    @app.post("/api/robots/{robot_id}/navigation/fetch-live-map")
    def fetch_live_nav_map(robot_id: str) -> dict[str, Any]:
        """Read-only fetch of live ROS 2 /map occupancy grid from pc10 (`GET /api/navigation/map`)."""
        conn, _ = ctx.get_robot(robot_id)
        res = conn.fetch_live_navigation_map()
        if res.get("ok") and isinstance(res.get("map"), dict):
            res["map"]["image_url"] = f"/api/robots/{robot_id}/navigation/live-map.png?_t={int(time.time() * 1000)}"
        return res

    @app.get("/api/robots/{robot_id}/navigation/live-map.png")
    def get_live_nav_map_png(robot_id: str) -> Response:
        conn, _ = ctx.get_robot(robot_id)
        png = conn.get_live_navigation_map_png()
        if not png:
            raise HTTPException(status_code=404, detail="尚未拉取实时 /map 栅格图像，请先点击「拉取实机 /map」。")
        return Response(
            content=png,
            media_type="image/png",
            headers={"Cache-Control": "no-store", "X-Content-Type-Options": "nosniff"},
        )

    @app.get("/api/robots/{robot_id}/navigation/live-cloud")
    def get_live_nav_cloud(robot_id: str) -> dict[str, Any]:
        """Read-only fetch of live 3D SLAM point cloud from G1 Orin NX (`GET /api/cloud`)."""
        conn, _ = ctx.get_robot(robot_id)
        if not hasattr(conn, "fetch_live_navigation_cloud"):
            return {"ok": False, "available": False, "count": 0, "error": "当前连接器不支持实时 3D 点云流"}
        return conn.fetch_live_navigation_cloud()

    @app.get("/api/robots/{robot_id}/perception/assets")
    def list_perception_assets(robot_id: str) -> dict[str, Any]:
        conn, _ = ctx.get_robot(robot_id)
        return conn.list_recognition_assets()

    @app.post("/api/robots/{robot_id}/perception/assets/match")
    def match_perception_assets(robot_id: str, body: dict[str, Any]) -> dict[str, Any]:
        conn, _ = ctx.get_robot(robot_id)
        return conn.match_recognition_assets(str(body.get("prompt") or ""), int(body.get("limit") or 8))

    @app.get("/api/robots/{robot_id}/perception/head-pointcloud")
    def get_head_pointcloud(robot_id: str) -> dict[str, Any]:
        """Read-only snapshot of live head 3D point cloud (`GET /api/pointcloud/head`)."""
        conn, _ = ctx.get_robot(robot_id)
        return conn.fetch_head_pointcloud()

    # ---- Perception (Cameras, Head Depth, Strict 3-step YOLO->Latch->FoundationPose, ArUco) ----
    @app.post("/api/robots/{robot_id}/perception/{action}")
    def perception_action(robot_id: str, action: str, body: dict[str, Any] | None = None) -> dict[str, Any]:
        conn, gate = ctx.get_robot(robot_id)
        # Reading/picking 3D point or inspecting perception is allowed in read-only;
        # chassis fine approach or starting GPU workers can run under operator permission/lease.
        stop_actions = {"stop_yolo", "stop_foundation_pose", "aruco_stop_pose", "aruco_stop_fine"}
        stopping_fine = action == "aruco_set_fine" and not bool((body or {}).get("enabled"))
        if action not in stop_actions | {"pick_3d"} and not stopping_fine:
            gate.require_control_authority(conn.get_observation())
        return conn.control_perception(action, body or {})

    # ---- Policy, Dynamic Checkpoints, Offline Replay, Dataset/MCAP Browser, Episode Tagging ----
    @app.post("/api/robots/{robot_id}/policy/{action}")
    def policy_action(robot_id: str, action: str, body: dict[str, Any] | None = None) -> dict[str, Any]:
        conn, gate = ctx.get_robot(robot_id)
        readonly_vla = {
            "datasets",
            "load_dataset",
            "episode",
            "frame",
            "mcap_channels",
            "mcap_eval_result",
        }
        stop_vla = {
            "stop_infer",
            "rollout_stop",
            "mcap_eval_stop",
            "mcap_eval_execute_stop",
            "capture_cancel",
        }
        if action not in readonly_vla | stop_vla:
            gate.require_control_authority(conn.get_observation())
        return conn.control_policy(action, body or {})

    # ---- pc10 Native Actions & Sequences Direct Passthrough (`actions.json` / `sequences.json`) ----
    @app.get("/api/robots/{robot_id}/r1pro-native/library")
    def get_r1pro_native_library(robot_id: str) -> dict[str, Any]:
        """Read-only fetch of pc10 native actions.json / sequences.json & live runtime."""
        conn, _ = ctx.get_robot(robot_id)
        return conn.list_pc10_native_library()

    @app.post("/api/robots/{robot_id}/r1pro-native/actions/{action}")
    def r1pro_native_action(robot_id: str, action: str, body: dict[str, Any] | None = None) -> dict[str, Any]:
        conn, gate = ctx.get_robot(robot_id)
        if action != "reload":
            gate.require_control_authority(conn.get_observation())
        return conn.control_pc10_native_action(action, body or {})

    @app.post("/api/robots/{robot_id}/r1pro-native/sequences/{action}")
    def r1pro_native_sequence(robot_id: str, action: str, body: dict[str, Any] | None = None) -> dict[str, Any]:
        conn, gate = ctx.get_robot(robot_id)
        # `reload` and `validate` are read-only; `stop` is ALWAYS lease-free for immediate halt.
        if action not in ("reload", "validate", "stop"):
            gate.require_control_authority(conn.get_observation())
        return conn.control_pc10_native_sequence(action, body or {})

    # ---- Fault Injection (Mock Interlock Drills) ----
    @app.post("/api/robots/{robot_id}/faults/{fault_type}")
    def inject_fault(robot_id: str, fault_type: str) -> dict[str, Any]:
        conn, gate = ctx.get_robot(robot_id)
        # Clearing an injected Mock fault still requires an active lease & operator role,
        # but must not be blocked by the very interlock/stale-feedback fault being cleared.
        obs_for_gate = None if fault_type == "clear" else conn.get_observation()
        gate.require_control_authority(obs_for_gate)
        return conn.inject_fault(fault_type)

    # ---- Atomic Actions & R1 Pro JSON Compatibility ----
    @app.get("/api/actions")
    def list_actions(robot_id: str | None = None) -> dict[str, Any]:
        items = []
        for a in ctx.store.list_actions(robot_id):
            d = a.model_dump()
            d["produces"] = sorted(action_produces(a))
            d["requires"] = sorted(action_requires(a))
            items.append(d)
        return {"actions": items}

    @app.post("/api/actions")
    def save_action(body: dict[str, Any]) -> dict[str, Any]:
        act = ctx.store.upsert_action(body)
        return {"action": act.model_dump()}

    @app.delete("/api/actions/{action_id}")
    def delete_action(action_id: str) -> dict[str, Any]:
        if not ctx.store.delete_action(action_id):
            raise HTTPException(status_code=404, detail="Action not found")
        return {"deleted": True, "id": action_id}

    @app.post("/api/actions/{action_id}/execute")
    async def execute_atomic_action(action_id: str, body: dict[str, Any] | None = None) -> dict[str, Any]:
        """Execute a single AtomicAction through WorkflowRunner (identical SafetyGate + Lease + audit trail)."""
        from .schemas import WorkflowStep

        act = ctx.store.actions.get(action_id)
        if not act:
            raise HTTPException(status_code=404, detail="Action not found")
        conn, gate = ctx.get_robot(act.robot_id)
        dry_run = bool((body or {}).get("dry_run", False))
        operator = str((body or {}).get("operator") or gate.snapshot().operator_name)
        duration = float(act.params.get("duration_s", 1.2))
        ephemeral = WorkflowDefinition(
            id=f"single-{act.id}",
            name=f"action:{act.name}",
            robot_id=act.robot_id,
            description=act.description,
            kind="Manual",
            steps=[WorkflowStep(id="st-1", action_name=act.name, delay_s=0.0, duration_s=max(0.2, min(15.0, duration)))],
        )
        job = ctx.runner.start_workflow(ephemeral, conn, gate, dry_run=dry_run, operator=operator)
        job.workflow_id = None
        ctx.store.save_job(job)
        return {"job": job.model_dump()}

    @app.post("/api/actions/import-r1pro")
    def import_r1pro_actions(body: dict[str, Any], robot_id: str = Query("r1pro-mock")) -> dict[str, Any]:
        imported = ctx.store.import_r1pro_actions(body, robot_id=robot_id)
        return {"imported_count": len(imported), "actions": [a.model_dump() for a in imported[:10]]}

    @app.post("/api/actions/sync-r1pro-snapshot")
    def sync_r1pro_site_snapshot(robot_id: str = Query("r1pro-mock")) -> dict[str, Any]:
        """One-click sync of verified R1 Pro pc10 runtime snapshot (93 actions + 7 workflows, zero motion/lease)."""
        preset_dir = Path(__file__).resolve().parent / "presets" / "r1pro_site_snapshot"
        acts_file = preset_dir / "actions.json"
        seqs_file = preset_dir / "sequences.json"
        if not acts_file.exists() or not seqs_file.exists():
            raise HTTPException(status_code=404, detail="R1 Pro 现场快照文件缺失")
        raw_acts = json.loads(acts_file.read_text(encoding="utf-8"))
        raw_seqs = json.loads(seqs_file.read_text(encoding="utf-8"))
        imported_acts = ctx.store.import_r1pro_actions(raw_acts, robot_id=robot_id)
        imported_wfs = ctx.store.import_r1pro_sequences(raw_seqs, robot_id=robot_id)
        validations = [
            {"id": w.id, "name": w.name, "steps": len(w.steps), **ctx.runner.validate_workflow(w)}
            for w in imported_wfs
        ]
        return {
            "ok": True,
            "robot_id": robot_id,
            "imported_actions": len(imported_acts),
            "imported_workflows": len(imported_wfs),
            "all_valid": all(v["ok"] for v in validations),
            "validations": validations,
        }

    @app.get("/api/actions/export-r1pro")
    def export_r1pro_bundle(robot_id: str = Query("r1pro-mock")) -> dict[str, Any]:
        return ctx.store.export_r1pro_bundle(robot_id)

    # ---- Workflows & Loop-Style Execution Jobs ----
    @app.get("/api/workflows")
    def list_workflows(robot_id: str | None = None) -> dict[str, Any]:
        out = []
        for w in ctx.store.list_workflows(robot_id):
            d = w.model_dump()
            d["validation"] = ctx.runner.validate_workflow(w)
            out.append(d)
        return {"workflows": out}

    @app.post("/api/workflows/validate")
    def validate_workflow_route(body: dict[str, Any]) -> dict[str, Any]:
        wf_id = body.get("workflow_id") or body.get("id")
        if wf_id and not body.get("steps") and wf_id in ctx.store.workflows:
            wf = ctx.store.workflows[wf_id]
        else:
            wf = WorkflowDefinition.model_validate({
                "id": str(body.get("id") or "draft-validate"),
                "name": str(body.get("name") or "draft"),
                "robot_id": str(body.get("robot_id") or "r1pro-mock"),
                "description": str(body.get("description") or ""),
                "kind": body.get("kind") or "Workflow",
                "steps": body.get("steps") or [],
            })
        return ctx.runner.validate_workflow(wf)

    @app.post("/api/workflows/{workflow_id}/preview")
    def preview_workflow(workflow_id: str) -> dict[str, Any]:
        """Read-only 3D trajectory + parameter-passing preview for any workflow (zero Lease, zero motion)."""
        wf = ctx.store.workflows.get(workflow_id)
        if not wf:
            raise HTTPException(status_code=404, detail="Workflow not found")
        conn, _ = ctx.get_robot(wf.robot_id)
        return ctx.runner.preview_workflow_trajectory(wf, conn)

    @app.post("/api/workflows")
    def save_workflow(body: dict[str, Any]) -> dict[str, Any]:
        wf = ctx.store.upsert_workflow(body)
        return {"workflow": wf.model_dump(), "validation": ctx.runner.validate_workflow(wf)}

    @app.delete("/api/workflows/{workflow_id}")
    def delete_workflow(workflow_id: str) -> dict[str, Any]:
        if not ctx.store.delete_workflow(workflow_id):
            raise HTTPException(status_code=404, detail="Workflow not found")
        return {"deleted": True, "id": workflow_id}

    @app.post("/api/workflows/import-r1pro")
    def import_r1pro_sequences(body: dict[str, Any], robot_id: str = Query("r1pro-mock")) -> dict[str, Any]:
        imported = ctx.store.import_r1pro_sequences(body, robot_id=robot_id)
        return {"imported_count": len(imported), "workflows": [w.model_dump() for w in imported]}

    @app.post("/api/workflows/{workflow_id}/run")
    async def run_workflow(workflow_id: str, body: dict[str, Any] | None = None) -> dict[str, Any]:
        wf = ctx.store.workflows.get(workflow_id)
        if not wf:
            raise HTTPException(status_code=404, detail="Workflow not found")
        conn, gate = ctx.get_robot(wf.robot_id)
        dry_run = bool((body or {}).get("dry_run", False))
        step_mode = bool((body or {}).get("step_mode", False))
        operator = str((body or {}).get("operator") or gate.snapshot().operator_name)
        job = ctx.runner.start_workflow(wf, conn, gate, dry_run=dry_run, operator=operator, step_mode=step_mode)
        return {"job": job.model_dump()}

    @app.get("/api/jobs")
    def list_jobs(
        robot_id: str | None = None,
        state: str | None = None,
        kind: str | None = None,
    ) -> dict[str, Any]:
        return {"jobs": [j.model_dump() for j in ctx.store.list_jobs(robot_id=robot_id, state=state, kind=kind)]}

    @app.get("/api/jobs/{job_id}")
    def get_job(job_id: str) -> dict[str, Any]:
        job = ctx.store.get_job(job_id)
        if not job:
            raise HTTPException(status_code=404, detail="Job not found")
        return {"job": job.model_dump()}

    @app.post("/api/jobs/{job_id}/pause")
    async def pause_job(job_id: str) -> dict[str, Any]:
        job = ctx.runner.pause_job(job_id)
        if not job:
            raise HTTPException(status_code=404, detail="Job not found")
        return {"job": job.model_dump()}

    @app.post("/api/jobs/{job_id}/resume")
    async def resume_job(job_id: str) -> dict[str, Any]:
        job = ctx.runner.resume_job(job_id, single_step=False)
        if not job:
            raise HTTPException(status_code=404, detail="Job not found")
        return {"job": job.model_dump()}

    @app.post("/api/jobs/{job_id}/step")
    async def step_job(job_id: str) -> dict[str, Any]:
        job = ctx.runner.resume_job(job_id, single_step=True)
        if not job:
            raise HTTPException(status_code=404, detail="Job not found")
        return {"job": job.model_dump()}

    @app.post("/api/jobs/{job_id}/retry")
    async def retry_job(job_id: str, body: dict[str, Any] | None = None) -> dict[str, Any]:
        old = ctx.store.get_job(job_id)
        if not old or not old.workflow_id:
            raise HTTPException(status_code=404, detail="Job or source workflow not found")
        wf = ctx.store.workflows.get(old.workflow_id)
        if not wf:
            raise HTTPException(status_code=404, detail="Workflow no longer exists")
        conn, gate = ctx.get_robot(wf.robot_id)
        dry_run = bool((body or {}).get("dry_run", not gate.snapshot().lease_active))
        step_mode = bool((body or {}).get("step_mode", False))
        job = ctx.runner.start_workflow(wf, conn, gate, dry_run=dry_run, operator=old.operator, step_mode=step_mode)
        return {"job": job.model_dump()}

    @app.post("/api/jobs/{job_id}/cancel")
    async def cancel_job(job_id: str) -> dict[str, Any]:
        existing = ctx.store.get_job(job_id)
        if existing and existing.state in ("Running", "Paused") and existing.lease_id:
            ctx.stop_robot(existing.robot_id, "job_cancel")
        job = ctx.runner.cancel_job(job_id)
        if not job:
            raise HTTPException(status_code=404, detail="Job not found")
        return {"job": job.model_dump()}

    # ---- Loop Object Chain Manual Registry ----
    @app.get("/api/loop/records")
    def list_loop_records(robot_id: str | None = None) -> dict[str, Any]:
        return {"records": [r.model_dump() for r in ctx.store.list_loop_records(robot_id=robot_id)]}

    @app.post("/api/loop/records")
    def save_loop_record(body: dict[str, Any]) -> dict[str, Any]:
        rec = ctx.store.upsert_loop_record(body)
        return {"record": rec.model_dump()}

    @app.delete("/api/loop/records/{record_id}")
    def delete_loop_record(record_id: str) -> dict[str, Any]:
        if not ctx.store.delete_loop_record(record_id):
            raise HTTPException(status_code=404, detail="Loop record not found")
        return {"deleted": True, "record_id": record_id}

    # ---- Strictly Read-Only Motrix Mirror Bridge ----
    @app.get("/api/motrix/state")
    def motrix_state() -> dict[str, Any]:
        return ctx.motrix_bridge.assert_driver_isolation()

    @app.websocket("/ws/sim-slam/render")
    async def ws_sim_slam_render(ws: WebSocket):
        """Push each new MotrixSim 1.0 PBR JPEG frame as a binary message the moment it lands (no polling)."""
        await ws.accept()
        last_etag = ""
        idle = 0
        try:
            while True:
                jpg, etag, not_mod = ctx.bag_slam.get_sim_render_frame(last_etag)
                if jpg and not not_mod:
                    last_etag = etag
                    idle = 0
                    await ws.send_bytes(jpg)
                else:
                    idle += 1
                    if idle >= 200 and ctx.bag_slam.status().get("state") not in ("loading", "running", "paused"):
                        break
                await asyncio.sleep(0.012)
        except WebSocketDisconnect:
            return
        except Exception:
            pass
        try:
            await ws.close()
        except Exception:
            pass

    @app.websocket("/ws/motrix")
    async def ws_motrix(ws: WebSocket, robot_id: str | None = Query(None)):
        accepted = await ctx.motrix_bridge.register(ws, robot_id=robot_id)
        if not accepted:
            return
        try:
            while True:
                raw = await ws.receive_text()
                resp = ctx.motrix_bridge.handle_incoming_message(raw, ws=ws)
                await ws.send_json(resp)
        except WebSocketDisconnect:
            pass
        finally:
            ctx.motrix_bridge.unregister(ws)

    @app.middleware("http")
    async def revalidate_frontend(request, call_next):
        response = await call_next(request)
        if request.url.path == "/" or request.url.path.startswith(("/js/", "/css/", "/assets/urdf/", "/custom-robots/")):
            response.headers["Cache-Control"] = "no-cache, must-revalidate"
        return response

    # ---- Static Frontend, Public Custom Robot Packages (never _staging or registry.json) & Offline Vendor Mounts ----
    app.mount("/custom-robots", StaticFiles(directory=str(ctx.importer.packages_dir)), name="custom-robots")
    if (FRONTEND_DIR / "vendor").exists():
        app.mount("/vendor", StaticFiles(directory=str(FRONTEND_DIR / "vendor")), name="vendor")
    if (FRONTEND_DIR / "assets").exists():
        app.mount("/assets", StaticFiles(directory=str(FRONTEND_DIR / "assets")), name="assets")
    if (FRONTEND_DIR / "css").exists():
        app.mount("/css", StaticFiles(directory=str(FRONTEND_DIR / "css")), name="css")
    if (FRONTEND_DIR / "js").exists():
        app.mount("/js", StaticFiles(directory=str(FRONTEND_DIR / "js")), name="js")

    @app.get("/favicon.ico", include_in_schema=False)
    def favicon():
        return FileResponse(FRONTEND_DIR / "assets/motphys-icon.svg", media_type="image/svg+xml")

    @app.get("/")
    def index():
        return FileResponse(FRONTEND_DIR / "index.html")

    return app


app = create_app()
