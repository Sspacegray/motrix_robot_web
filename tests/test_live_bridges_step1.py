"""End-to-end contract tests for Step 1 live bridges:
1. R1ProBridgeConnector against a real local HTTP mock r1pro_web_server (pc10:8080 contract)
2. EdgeConnector against BOTH mock r1pro_edge_bridge (ee2674ad :8090) & mock motrix-edge (/v1/*)
3. Coupled dual-arm Edge + ROS 2 chassis E-Stop cascade
4. Ros2BridgeConnector live /robust_nav/status parsing & /robust_nav/control service dispatch
"""

from __future__ import annotations

import asyncio
import json
import threading
from http.server import BaseHTTPRequestHandler, HTTPServer
from typing import Any

import pytest
from fastapi.testclient import TestClient

from motrix_robot_web.app import create_app
from motrix_robot_web.connectors.edge import EdgeConnector
from motrix_robot_web.connectors.mock import _r1pro_descriptor
from motrix_robot_web.connectors.r1pro import R1ProBridgeConnector
from motrix_robot_web.connectors.ros2_bridge import Ros2BridgeConnector
from motrix_robot_web.safety import SafetyError
from motrix_robot_web.schemas import Ros2BridgeConfig


def _start_mock_http_server(handler_cls):
    server = HTTPServer(("127.0.0.1", 0), handler_cls)
    port = server.server_address[1]
    thread = threading.Thread(target=server.serve_forever, daemon=True)
    thread.start()
    return server, f"http://127.0.0.1:{port}"


def test_r1pro_bridge_live_state_jpeg_camera_control_code_workflows_and_estop(tmp_path):
    recorded_posts: list[tuple[str, str, dict[str, Any]]] = []
    expected_token = "secret-pc10-token"
    fake_jpeg = b"\xff\xd8\xff\xe0\x00\x10JFIF\x00\x01\x01\x00\x00\x01\x00\x01\x00\x00\xff\xd9"

    class MockR1ProHandler(BaseHTTPRequestHandler):
        def log_message(self, fmt, *args):
            return

        def _json(self, payload: dict[str, Any], code: int = 200):
            raw = json.dumps(payload).encode("utf-8")
            self.send_response(code)
            self.send_header("Content-Type", "application/json")
            self.send_header("Content-Length", str(len(raw)))
            self.end_headers()
            self.wfile.write(raw)

        def do_GET(self):
            if self.path == "/api/state":
                return self._json(
                    {
                        "ok": True,
                        "active_control_profile": "real_r1pro",
                        "auth": {"control_token_required": True},
                        "camera_streams": [{"key": "head_left_rgb"}, {"key": "wrist_right_rgb"}],
                        "feedback": {
                            "torso": {"positions": [0.1, -0.2, 0.3, 0.0]},
                            "left_arm": {"positions": [0.1, 0.2, 0.3, 0.4, 0.5, 0.6, 0.7]},
                            "right_arm": {"positions": [-0.1, -0.2, -0.3, -0.4, -0.5, -0.6, -0.7]},
                            "left_gripper": {"positions": [80.0]},
                            "right_gripper": {"positions": [20.0]},
                        },
                        "current_ee_poses": {
                            "right": {"position": [0.42, -0.31, 0.91], "rpy_deg": [0.0, -30.0, 15.0]}
                        },
                        "battery": {"percentage": 87.5, "voltage_v": 51.8, "current_a": -4.2},
                        "navigation": {"mode": "MANUAL", "ready": True, "pose_map": {"x": 1.25, "y": -0.75, "yaw": 0.5}},
                        "head_depth": {"enabled": True, "ready": True},
                        "vision": {"running": True, "prompt": "bottle", "confidence_threshold": 0.5, "detections": [{"label": "bottle", "score": 0.91}]},
                        "foundation": {"running": False, "phase": "idle"},
                        "aruco": {"pose_running": True, "detected": True, "marker_id": 1},
                        "vla": {"connected": True, "task_name": "pour_liquid"},
                        "code_workflows": [{"id": "liquid_crystal_pour", "name": "倒液晶闭环"}],
                        "code_workflow_runtime": {"running": False},
                    }
                )
            if self.path == "/snapshot/head_left_rgb":
                self.send_response(200)
                self.send_header("Content-Type", "image/jpeg")
                self.send_header("Content-Length", str(len(fake_jpeg)))
                self.end_headers()
                self.wfile.write(fake_jpeg)
                return
            self._json({"ok": False}, 404)

        def do_POST(self):
            token = self.headers.get("X-Control-Token", "")
            length = int(self.headers.get("Content-Length") or 0)
            body = json.loads(self.rfile.read(length).decode("utf-8")) if length > 0 else {}
            if token != expected_token:
                return self._json({"ok": False, "message": "control token required"}, 401)
            recorded_posts.append((self.path, token, body))
            return self._json({"ok": True, "message": f"accepted {self.path}"})

    srv, base_url = _start_mock_http_server(MockR1ProHandler)
    try:
        cfg_file = tmp_path / "r1pro.yaml"
        cfg_file.write_text(
            f"""
robots:
  - id: r1pro-ro
    name: "R1 Pro ReadOnly"
    connector: r1pro
    base_url: "{base_url}"
    control_token: "{expected_token}"
    readonly_only: true
  - id: r1pro-rw
    name: "R1 Pro Live"
    connector: r1pro
    base_url: "{base_url}"
    control_token: "{expected_token}"
    readonly_only: false
""",
            encoding="utf-8",
        )
        with TestClient(create_app(data_dir=tmp_path, config_path=cfg_file)) as client:
            # 1. Probe endpoint works read-only
            probe = client.post("/api/robots/r1pro/probe", json={"base_url": base_url, "control_token": expected_token})
            assert probe.status_code == 200
            pdata = probe.json()
            assert pdata["ok"] is True
            assert "head_left_rgb" in pdata["camera_streams"]
            assert "liquid_crystal_pour" in pdata["code_workflows"]

            # 2. Refresh state and verify 20-DOF mapping, normalized grippers, battery, nav, perception, VLA
            conn_rw = client.app.state.ctx.connectors["r1pro-rw"]
            assert isinstance(conn_rw, R1ProBridgeConnector)
            assert conn_rw.refresh_sync() is True
            st = client.get("/api/robots/r1pro-rw/state").json()
            obs = st["observation"]
            assert obs["connected"] is True
            assert obs["joint_positions"]["torso_1"] == 0.1
            assert obs["joint_positions"]["left_gripper"] == 0.8
            assert obs["joint_positions"]["right_gripper"] == 0.2
            assert obs["battery"]["percentage"] == 87.5
            assert obs["navigation"]["pose_map"]["x"] == 1.25
            assert obs["perception"]["yolo_running"] is True
            assert obs["perception"]["aruco_markers"][0]["id"] == 1
            assert obs["policy"]["active_checkpoint"] == "pour_liquid"

            # 3. Camera endpoint returns real JPEG bytes (not SVG!) when live upstream frame exists
            cam_resp = client.get("/api/robots/r1pro-rw/camera/head_left_rgb")
            assert cam_resp.status_code == 200
            assert cam_resp.headers["content-type"] == "image/jpeg"
            assert cam_resp.content == fake_jpeg

            # 4. Readonly instance blocks lease acquisition and writes (403)
            conn_ro = client.app.state.ctx.connectors["r1pro-ro"]
            conn_ro.refresh_sync()
            assert client.post("/api/robots/r1pro-ro/lease/acquire", json={"operator_name": "op", "confirm_safety": True}).status_code == 403
            assert client.post("/api/robots/r1pro-ro/joints/targets", json={"targets": {"torso_1": 0.2}}).status_code == 403

            # 5. Writable instance enforces Lease -> forwards X-Control-Token to joint_targets, vision, code_workflows
            assert client.post("/api/robots/r1pro-rw/code-workflows/run", json={"workflow_id": "liquid_crystal_pour"}).status_code == 403
            assert client.post("/api/robots/r1pro-rw/lease/acquire", json={"operator_name": "op", "confirm_safety": True}).status_code == 200
            assert client.post("/api/robots/r1pro-rw/joints/targets", json={"targets": {"torso_1": 0.2, "left_gripper": 0.5}}).status_code == 200
            assert client.post("/api/robots/r1pro-rw/code-workflows/run", json={"workflow_id": "liquid_crystal_pour"}).status_code == 200
            assert client.post("/api/robots/r1pro-rw/navigation/clear-costmap").status_code == 200

            paths = [p for p, _tok, _b in recorded_posts]
            assert "/api/control/joint_targets" in paths
            assert "/api/code_workflows/run" in paths
            assert "/api/navigation/clear-global-costmap" in paths
            # Verify gripper was converted back to 0..100 for r1pro_web_server
            jt_body = next(b for p, _t, b in recorded_posts if p == "/api/control/joint_targets")
            grip = next(item for item in jt_body["targets"] if item["group"] == "left_gripper")
            assert grip["unit"] == "open_0_100" and grip["value"] == 50.0

            # 6. Lease-free E-Stop stops BOTH upper-body control AND mobile chassis
            recorded_posts.clear()
            client.post("/api/robots/r1pro-rw/lease/release")
            estop = client.post("/api/robots/r1pro-rw/estop", json={"reason": "test_estop"})
            assert estop.status_code == 200
            assert estop.json()["remote_stop_confirmed"] is True
            stop_paths = [p for p, _t, _b in recorded_posts]
            assert "/api/control/stop" in stop_paths
            assert "/api/navigation/emergency_stop" in stop_paths
    finally:
        srv.shutdown()
        srv.server_close()


def test_edge_connector_r1pro_edge_bridge_and_coupled_chassis_estop(tmp_path):
    edge_calls: list[tuple[str, dict[str, Any]]] = []
    safe_stopped_flag = {"val": False}

    class MockR1ProEdgeBridgeHandler(BaseHTTPRequestHandler):
        def log_message(self, fmt, *args):
            return

        def _json(self, payload: dict[str, Any], code: int = 200):
            raw = json.dumps(payload).encode("utf-8")
            self.send_response(code)
            self.send_header("Content-Type", "application/json")
            self.send_header("Content-Length", str(len(raw)))
            self.end_headers()
            self.wfile.write(raw)

        def do_GET(self):
            if self.path == "/v1/health":
                return self._json({"ok": not safe_stopped_flag["val"], "control_hz": 100, "safe_stopped": safe_stopped_flag["val"], "detail": ""})
            if self.path == "/v1/capture/status":
                return self._json({"running": False, "meta": {}, "data_dir": "data"})
            self._json({"detail": "not found"}, 404)

        def do_POST(self):
            length = int(self.headers.get("Content-Length") or 0)
            body = json.loads(self.rfile.read(length).decode("utf-8")) if length > 0 else {}
            edge_calls.append((self.path, body))
            if self.path == "/v1/discover":
                return self._json({"status": "accepted", "robot": {"id": "warehouse-r1pro", "type": "r1pro_ros", "action_dim": 14}})
            if self.path == "/v1/safe_stop":
                safe_stopped_flag["val"] = True
                return self._json({"status": "accepted"})
            if self.path == "/v1/reset":
                safe_stopped_flag["val"] = False
                return self._json({"status": "accepted"})
            if self.path in ("/v1/execute", "/v1/capture/start", "/v1/capture/end"):
                return self._json({"status": "accepted"})
            self._json({"detail": "unknown"}, 404)

    srv, base_url = _start_mock_http_server(MockR1ProEdgeBridgeHandler)
    try:
        cfg_file = tmp_path / "edge_coupled.yaml"
        cfg_file.write_text(
            f"""
robots:
  - id: r1pro-edge
    name: "R1 Pro Edge Arms"
    robot_type: r1pro
    connector: edge
    edge_mode: auto
    base_url: "{base_url}"
    readonly_only: false
    coupled_nav_robot_id: r1pro-mock
""",
            encoding="utf-8",
        )
        with TestClient(create_app(data_dir=tmp_path, config_path=cfg_file)) as client:
            probe = client.post("/api/robots/edge/probe", json={"base_url": base_url}).json()
            assert probe["ok"] is True
            assert probe["edge_mode"] == "r1pro_edge_bridge"
            assert probe["robot"]["type"] == "r1pro_ros"

            conn = client.app.state.ctx.connectors["r1pro-edge"]
            assert isinstance(conn, EdgeConnector)
            assert conn.refresh_sync() is True
            assert conn._resolved_mode == "r1pro_edge_bridge"

            # Acquire lease and send joint targets -> forwards 16D joint+gripper to /v1/execute
            assert client.post("/api/robots/r1pro-edge/lease/acquire", json={"operator_name": "op", "confirm_safety": True}).status_code == 200
            res = client.post("/api/robots/r1pro-edge/joints/targets", json={"targets": {"left_arm_1": 0.25, "left_gripper": 0.6}})
            assert res.status_code == 200
            exec_call = next(b for p, b in edge_calls if p == "/v1/execute")
            assert exec_call["layout"] == "joint+gripper"
            assert exec_call["arms"] == ["left", "right"]
            assert len(exec_call["action"]) == 16
            assert abs(exec_call["action"][0] - 0.25) < 1e-5
            assert abs(exec_call["action"][7] - 0.6) < 1e-5

            # Lease-free E-Stop on Edge robot MUST cascade to coupled chassis peer (r1pro-mock)!
            client.post("/api/robots/r1pro-edge/lease/release")
            estop = client.post("/api/robots/r1pro-edge/estop", json={"reason": "dual_channel_stop"})
            assert estop.status_code == 200
            assert "r1pro-mock" in estop.json()["coupled_peers_stopped"]
            assert any(p == "/v1/safe_stop" for p, _ in edge_calls)
            peer_state = client.get("/api/robots/r1pro-mock/state").json()
            assert peer_state["authority"]["estop_latched"] is True
    finally:
        srv.shutdown()
        srv.server_close()


def test_ros2_bridge_robust_nav_status_and_control_service_dispatch():
    desc = _r1pro_descriptor().model_copy(update={"id": "r1pro-ros2", "readonly_only": False})
    conn = Ros2BridgeConnector(desc, Ros2BridgeConfig(ws_url="ws://127.0.0.1:9090"))

    # 1. Inbound /robust_nav/status JSON telemetry updates NavigationState cleanly
    status_payload = {
        "controller_type": "mppi",
        "routing_mode": "ROADMAP_STRICT",
        "recovery_level": 2,
        "recovery_state": "L2_ESCAPE",
        "effective_speed_limit_mps": 0.28,
        "in_speed_zone": True,
        "mppi_rollout": [[0.0, 0.0], [0.5, 0.1], [1.0, 0.2]],
        "tracked_obstacles": [{"id": 7, "x": 2.1, "y": -0.3, "vx": -1.1, "vy": 0.0, "radius_m": 0.28, "is_moving": True}],
    }
    conn._handle_ros_message("/robust_nav/status", {"data": json.dumps(status_payload)})
    obs = conn.get_observation()
    assert obs.navigation.routing_mode == "ROADMAP_STRICT"
    assert obs.navigation.recovery_level == "L2_ESCAPE"
    assert obs.navigation.recovery_status == "L2_ESCAPE"
    assert obs.navigation.active_speed_limit_mps == 0.28
    assert obs.navigation.in_speed_zone is True
    assert len(obs.navigation.mppi_rollout) == 3
    assert obs.navigation.tracked_obstacles[0]["id"] == 7

    # 2. Outbound /robust_nav/control service calls enqueue cleanly when connected
    loop = asyncio.new_event_loop()
    try:
        conn._loop = loop
        conn._outbox = asyncio.Queue(maxsize=32)
        conn._connected = True
        conn.set_robust_nav_config(controller_type="mpc", routing_mode="ROADMAP_HYBRID")
        conn.push_robust_nav_assets(road_network_yaml="map_frame: map\n", zones_yaml="zones: []\n")
        conn.clear_global_costmap()
        conn.safe_stop("test")
        # Drain call_soon_threadsafe callbacks on loop
        loop.run_until_complete(asyncio.sleep(0))
        items = []
        while not conn._outbox.empty():
            items.append(conn._outbox.get_nowait())
        srv_cmds = [it["args"]["command"] for it in items if it.get("op") == "call_service" and it.get("service") == "/robust_nav/control"]
        assert "set_controller" in srv_cmds
        assert "set_routing_mode" in srv_cmds
        assert "load_road_network_yaml" in srv_cmds
        assert "load_zones_yaml" in srv_cmds
        assert "clear_costmap" in srv_cmds
        assert "stop" in srv_cmds
    finally:
        loop.close()
