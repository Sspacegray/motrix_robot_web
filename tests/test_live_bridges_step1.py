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
                        "battery": {"percentage": 87.5, "voltage": 51.8, "current": -4.2},
                        "navigation": {
                            "ui_state": "MANUAL",
                            "mode": "manual",
                            "navigation_ready": True,
                            "pose": {"x_m": 1.25, "y_m": -0.75, "yaw_deg": 28.65},
                            "localization_spin": {"active": False},
                        },
                        "head_depth": {"enabled": True, "ready": True},
                        "vision_worker": {"running": True},
                        "vision": {
                            "status": "running",
                            "config": {"camera_key": "head_left", "prompt": "bottle", "confidence_threshold": 0.5, "config_id": 2},
                            "detections": [{"label": "bottle", "score": 0.91}],
                        },
                        "foundation": {
                            "running": True,
                            "mode": "tracking",
                            "object_pose": {"frame_id": "base_link", "position": [0.62, -0.11, 0.84], "rpy_deg": [0.0, 0.0, -90.0]},
                        },
                        "aruco": {
                            "box_pose_running": True,
                            "fine_enabled": False,
                            "pose": {"frame_id": "base_link", "marker_id": 1, "position": [0.58, 0.02, 0.72], "rpy_deg": [0.0, 0.0, -89.5]},
                        },
                        "vla": {"connected": True, "selected_task": "pour_liquid", "policy_host": "10.30.20.1", "policy_port": 18081},
                        "code_workflows": [{"id": "liquid_crystal_pour", "name": "倒液晶闭环"}],
                        "code_workflow_runtime": {"running": False, "action_name": "liquid_crystal_pour", "log": ["step 1 ok"]},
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

            # 2. Refresh state and verify real pc10 state format (20-DOF, nav pose.{x_m,y_m,yaw_deg}, foundation.object_pose, aruco.box_pose_running, RuntimeStatus log)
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
            assert abs(obs["navigation"]["pose_map"]["yaw"] - 0.5) < 0.01
            assert obs["perception"]["yolo_running"] is True
            assert obs["perception"]["foundation_pose_result"]["xyz_m"] == [0.62, -0.11, 0.84]
            assert obs["perception"]["aruco_pose_running"] is True
            assert obs["perception"]["aruco_markers"][0]["id"] == 1
            assert obs["perception"]["aruco_markers"][0]["x_m"] == 0.58
            assert obs["policy"]["active_checkpoint"] == "pour_liquid"
            cwfs = client.get("/api/robots/r1pro-rw/code-workflows").json()
            assert cwfs["runtime"]["workflow_id"] == "liquid_crystal_pour"
            assert cwfs["runtime"]["logs"] == ["step 1 ok"]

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

            # 5. Writable instance enforces Lease -> sends exact real pc10 wire schemas!
            assert client.post("/api/robots/r1pro-rw/code-workflows/run", json={"workflow_id": "liquid_crystal_pour"}).status_code == 403
            assert client.post("/api/robots/r1pro-rw/lease/acquire", json={"operator_name": "op", "confirm_safety": True}).status_code == 200
            assert client.post("/api/robots/r1pro-rw/joints/targets", json={"targets": {"torso_1": 0.5, "left_gripper": 0.5}}).status_code == 200
            assert client.post("/api/robots/r1pro-rw/navigation/goal", json={"x": 2.0, "y": -1.5, "yaw": 1.5708}).status_code == 200
            assert client.post("/api/robots/r1pro-rw/perception/start_yolo", json={"camera": "head_left_rgb", "prompt": "bottle"}).status_code == 200
            assert client.post("/api/robots/r1pro-rw/perception/latch_yolo", json={}).status_code == 200
            assert client.post("/api/robots/r1pro-rw/perception/start_foundation_pose", json={"camera": "head_left_rgb", "classes": "bottle"}).status_code == 200
            assert client.post("/api/robots/r1pro-rw/code-workflows/run", json={"workflow_id": "liquid_crystal_pour"}).status_code == 200
            assert client.post("/api/robots/r1pro-rw/navigation/clear-costmap").status_code == 200

            paths = [p for p, _tok, _b in recorded_posts]
            assert "/api/control/joint_targets" in paths
            assert "/api/navigation/goal" in paths
            assert "/api/vision/start_yolo" in paths
            assert "/api/vision/latch_yolo" in paths
            assert "/api/recognition/start_full" in paths
            assert "/api/code_workflows/run" in paths
            assert "/api/navigation/clear-global-costmap" in paths

            # CRITICAL CHECK 1: torso/arms MUST be sent in DEGREES (pc10 display_to_ros calls math.radians!)
            jt_body = next(b for p, _t, b in recorded_posts if p == "/api/control/joint_targets")
            torso_item = next(item for item in jt_body["targets"] if item["group"] == "torso")
            assert torso_item["unit"] == "deg" and abs(torso_item["value"] - 28.648) < 0.05
            grip = next(item for item in jt_body["targets"] if item["group"] == "left_gripper")
            assert grip["unit"] == "open_0_100" and grip["value"] == 50.0

            # CRITICAL CHECK 2: navigation/goal MUST send x_m, y_m, yaw_deg
            goal_body = next(b for p, _t, b in recorded_posts if p == "/api/navigation/goal")
            assert goal_body["x_m"] == 2.0 and goal_body["y_m"] == -1.5 and abs(goal_body["yaw_deg"] - 90.0) < 0.1

            # CRITICAL CHECK 3: vision/recognition MUST use pc10 camera_key (`head_left`, NOT `head_left_rgb`) & target_prompt
            yolo_body = next(b for p, _t, b in recorded_posts if p == "/api/vision/start_yolo")
            assert yolo_body["camera_key"] == "head_left"
            rec_body = next(b for p, _t, b in recorded_posts if p == "/api/recognition/start_full")
            assert rec_body["camera_key"] == "head_left" and rec_body["target_prompt"] == "bottle"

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
        "enhancement_preset": "recommended_v1.1",
        "stage1_quad_esdf": True,
        "stage2_lookahead_mpc": False,
        "stage3_rog_frontend": True,
        "rog_obstacle_cells": 148,
        "rog_update_ms": 0.382,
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
    assert obs.navigation.enhancement_preset == "recommended_v1.1"
    assert obs.navigation.rog_obstacle_cells == 148
    assert abs(obs.navigation.rog_update_ms - 0.382) < 1e-3

    # 2. Outbound /robust_nav/control & /robust_slam/control service calls enqueue cleanly when connected
    loop = asyncio.new_event_loop()
    try:
        conn._loop = loop
        conn._outbox = asyncio.Queue(maxsize=64)
        conn._connected = True
        conn.set_robust_nav_config(
            controller_type="mpc",
            routing_mode="ROADMAP_HYBRID",
            enhancement_preset="agile_all4_v1.1",
            subscan_batch_count=4,
        )
        conn.set_robust_nav_config(stage2_lookahead_mpc=False)  # triggers custom per-stage calls
        conn.push_robust_nav_assets(road_network_yaml="map_frame: map\n", zones_yaml="zones: []\n")
        conn.clear_global_costmap()
        conn.safe_stop("test")
        # Drain call_soon_threadsafe callbacks on loop
        loop.run_until_complete(asyncio.sleep(0))
        items = []
        while not conn._outbox.empty():
            items.append(conn._outbox.get_nowait())
        nav_calls = [it["args"] for it in items if it.get("op") == "call_service" and it.get("service") == "/robust_nav/control"]
        slam_calls = [it["args"] for it in items if it.get("op") == "call_service" and it.get("service") == "/robust_slam/control"]
        srv_cmds = [a["command"] for a in nav_calls]
        slam_cmds = [a["command"] for a in slam_calls]
        assert all("argument" in a for a in nav_calls + slam_calls)
        assert "set_controller" in srv_cmds
        assert "set_routing_mode" in srv_cmds
        assert "set_preset" in srv_cmds
        assert "set_stage2" in srv_cmds
        assert "load_road_network_yaml" in srv_cmds
        assert "load_zones_yaml" in srv_cmds
        assert "clear_costmap" in srv_cmds
        assert "stop" in srv_cmds
        assert "set_lio_preset" in slam_cmds
        assert "set_adaptive_wheel_cov" in slam_cmds
        assert "set_subscan_batch" in slam_cmds
        assert "set_subscan_batches" in slam_cmds
    finally:
        loop.close()
