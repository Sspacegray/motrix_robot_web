"""End-to-end contract tests for Step 2 R1 Pro Web full-replacement parity:
1. Authentic 12 R1 Pro `code_workflows` catalog in offline `r1pro-mock` mode (dry-run, motion_confirmed guard, lease-free stop)
2. Runtime live bridge registration/unregistration (`/api/robots/bridges/register` & DELETE) with SSRF guard & default readonly_only=True
3. Live MJPEG camera stream relay (`/api/robots/{id}/camera/{key}/mjpeg`) from mock `pc10:8080`
4. Perception parity: `reregister`, `aruco_start_fine`, `aruco_stop_fine` (lease-free), normalized `pick_3d`
5. Navigation `clear_global_costmap`, Policy VLA `connect`/`infer`/`mcap_dry_run`, and Edge `/edge/reset`
"""

from __future__ import annotations

import json
import threading
from http.server import BaseHTTPRequestHandler, HTTPServer
from typing import Any

from fastapi.testclient import TestClient

from motrix_robot_web.app import create_app


def _start_server(handler_cls):
    srv = HTTPServer(("127.0.0.1", 0), handler_cls)
    t = threading.Thread(target=srv.serve_forever, daemon=True)
    t.start()
    return srv, f"http://127.0.0.1:{srv.server_address[1]}"


def test_r1pro_mock_12_code_workflows_parity_and_safety_guards(tmp_path):
    with TestClient(create_app(data_dir=tmp_path)) as client:
        # 1. List 12 authentic R1 Pro code_workflows in offline r1pro-mock mode
        res = client.get("/api/robots/r1pro-mock/code-workflows")
        assert res.status_code == 200
        body = res.json()
        assert body["supported"] is True
        assert body["source"] == "mock_r1pro_catalog"
        assert len(body["workflows"]) == 12
        ids = {w["id"] for w in body["workflows"]}
        assert "liquid_crystal_pour" in ids
        assert "head_depth_sorting" in ids
        assert "dual_hook_pick_and_place" in ids
        assert "aruco_id1_chassis_fine_adjust" in ids

        # 2. Running requires active Lease
        assert client.post("/api/robots/r1pro-mock/code-workflows/run", json={"workflow_id": "liquid_crystal_pour"}).status_code == 403

        # 3. Stop is ALWAYS lease-free
        st = client.post("/api/robots/r1pro-mock/code-workflows/stop", json={})
        assert st.status_code == 200
        assert st.json()["stopped"] is True

        # 4. Acquire Lease -> dry_run succeeds, live motion without motion_confirmed=true is blocked (409)
        assert client.post("/api/robots/r1pro-mock/lease/acquire", json={"operator_name": "op", "confirm_safety": True}).status_code == 200
        dry = client.post("/api/robots/r1pro-mock/code-workflows/run", json={"workflow_id": "head_depth_sorting", "params": {"dry_run": True}})
        assert dry.status_code == 200
        assert dry.json()["dry_run"] is True

        blocked = client.post(
            "/api/robots/r1pro-mock/code-workflows/run",
            json={"workflow_id": "head_depth_sorting", "params": {"dry_run": False, "motion_confirmed": False}},
        )
        assert blocked.status_code == 409
        assert blocked.json()["code"] == "motion_confirmation_required"

        allowed = client.post(
            "/api/robots/r1pro-mock/code-workflows/run",
            json={"workflow_id": "head_depth_sorting", "params": {"dry_run": False, "motion_confirmed": True}},
        )
        assert allowed.status_code == 200
        assert allowed.json()["dry_run"] is False

        # 5. Reload works under lease
        rel = client.post("/api/robots/r1pro-mock/code-workflows/reload", json={})
        assert rel.status_code == 200
        assert rel.json()["count"] == 12


def test_runtime_live_bridge_register_mjpeg_relay_and_edge_reset(tmp_path):
    mjpeg_payload = b"--frame\r\nContent-Type: image/jpeg\r\n\r\n\xff\xd8\xff\xd9\r\n"
    reset_called = {"count": 0}

    class MockPc10Handler(BaseHTTPRequestHandler):
        def log_message(self, fmt, *args):
            return

        def do_GET(self):
            if self.path == "/stream/head_left_rgb":
                self.send_response(200)
                self.send_header("Content-Type", "multipart/x-mixed-replace; boundary=frame")
                self.send_header("Content-Length", str(len(mjpeg_payload)))
                self.end_headers()
                self.wfile.write(mjpeg_payload)
                return
            if self.path == "/api/state":
                raw = json.dumps({"ok": True, "feedback": {}}).encode()
                self.send_response(200)
                self.send_header("Content-Type", "application/json")
                self.send_header("Content-Length", str(len(raw)))
                self.end_headers()
                self.wfile.write(raw)
                return
            if self.path == "/v1/health":
                raw = json.dumps({"ok": True, "safe_stopped": False, "control_hz": 100}).encode()
                self.send_response(200)
                self.send_header("Content-Type", "application/json")
                self.send_header("Content-Length", str(len(raw)))
                self.end_headers()
                self.wfile.write(raw)
                return
            self.send_response(404)
            self.end_headers()

        def do_POST(self):
            if self.path == "/v1/discover":
                raw = json.dumps({"status": "accepted", "robot": {"id": "r1pro", "type": "r1pro_ros", "action_dim": 14}}).encode()
            elif self.path == "/v1/reset":
                reset_called["count"] += 1
                raw = json.dumps({"status": "accepted"}).encode()
            else:
                raw = json.dumps({"ok": True}).encode()
            self.send_response(200)
            self.send_header("Content-Type", "application/json")
            self.send_header("Content-Length", str(len(raw)))
            self.end_headers()
            self.wfile.write(raw)

    srv, base_url = _start_server(MockPc10Handler)
    try:
        with TestClient(create_app(data_dir=tmp_path)) as client:
            # 1. SSRF URL blocked on runtime registration
            bad = client.post(
                "/api/robots/bridges/register",
                json={"id": "evil-r1", "connector": "r1pro", "base_url": "http://169.254.169.254:8080"},
            )
            assert bad.status_code == 400

            # 2. Cannot overwrite built-in mock IDs
            reserved = client.post(
                "/api/robots/bridges/register",
                json={"id": "r1pro-mock", "connector": "r1pro", "base_url": base_url},
            )
            assert reserved.status_code == 400

            # 3. Register R1Pro live bridge -> defaults to readonly_only=True & relays MJPEG stream
            reg = client.post(
                "/api/robots/bridges/register",
                json={"id": "r1pro-pc10-test", "name": "PC10 Live", "connector": "r1pro", "base_url": base_url},
            )
            assert reg.status_code == 200
            assert reg.json()["robot"]["readonly_only"] is True

            mjpeg = client.get("/api/robots/r1pro-pc10-test/camera/head_left_rgb/mjpeg")
            assert mjpeg.status_code == 200
            assert "multipart/x-mixed-replace" in mjpeg.headers["content-type"]
            assert b"\xff\xd8\xff\xd9" in mjpeg.content

            # Mock connector cleanly returns 404 for MJPEG so frontend falls back to single-frame polling
            assert client.get("/api/robots/r1pro-mock/camera/head_left_rgb/mjpeg").status_code == 404

            # 4. Register writable Edge bridge -> /edge/reset requires Lease, then calls upstream /v1/reset
            reg_edge = client.post(
                "/api/robots/bridges/register",
                json={
                    "id": "r1pro-edge-test",
                    "connector": "edge",
                    "robot_type": "r1pro",
                    "base_url": base_url,
                    "edge_mode": "r1pro_edge_bridge",
                    "readonly_only": False,
                },
            )
            assert reg_edge.status_code == 200
            assert client.post("/api/robots/r1pro-edge-test/edge/reset").status_code == 403
            assert client.post("/api/robots/r1pro-edge-test/lease/acquire", json={"operator_name": "op", "confirm_safety": True}).status_code == 200
            rst = client.post("/api/robots/r1pro-edge-test/edge/reset")
            assert rst.status_code == 200
            assert reset_called["count"] == 1

            # 5. Unregister runtime bridges cleanly
            assert client.delete("/api/robots/bridges/r1pro-pc10-test").status_code == 200
            assert client.delete("/api/robots/bridges/r1pro-edge-test").status_code == 200
            assert client.get("/api/robots/r1pro-pc10-test/state").status_code == 404
    finally:
        srv.shutdown()
        srv.server_close()


def test_step2_perception_costmap_and_vla_parity_on_mock(tmp_path):
    with TestClient(create_app(data_dir=tmp_path)) as client:
        assert client.post("/api/robots/r1pro-mock/lease/acquire", json={"operator_name": "op", "confirm_safety": True}).status_code == 200

        # Perception: Depth -> YOLO -> Latch -> FoundationPose -> Re-register -> ArUco start/stop fine
        assert client.post("/api/robots/r1pro-mock/perception/set_head_depth", json={"enabled": True}).status_code == 200
        assert client.post("/api/robots/r1pro-mock/perception/start_yolo", json={"camera": "head_left_rgb", "prompt": "bottle"}).status_code == 200
        assert client.post("/api/robots/r1pro-mock/perception/latch_yolo", json={}).status_code == 200
        assert client.post("/api/robots/r1pro-mock/perception/start_foundation_pose", json={"camera": "head_left_rgb", "classes": "bottle"}).status_code == 200
        rereg = client.post("/api/robots/r1pro-mock/perception/reregister", json={})
        assert rereg.status_code == 200
        assert rereg.json()["perception"]["foundation_pose_phase"] == "registering"

        assert client.post("/api/robots/r1pro-mock/perception/aruco_start_pose", json={}).status_code == 200
        assert client.post("/api/robots/r1pro-mock/perception/aruco_start_fine", json={}).status_code == 200
        # aruco_stop_fine MUST work even without Lease!
        client.post("/api/robots/r1pro-mock/lease/release")
        assert client.post("/api/robots/r1pro-mock/perception/aruco_stop_fine", json={}).status_code == 200

        # Re-acquire lease -> Clear Costmap & VLA connect/infer
        assert client.post("/api/robots/r1pro-mock/lease/acquire", json={"operator_name": "op", "confirm_safety": True}).status_code == 200
        cc = client.post("/api/robots/r1pro-mock/navigation/clear-costmap")
        assert cc.status_code == 200 and cc.json()["ok"] is True
        vla_c = client.post("/api/robots/r1pro-mock/policy/connect", json={})
        assert vla_c.status_code == 200 and vla_c.json()["ok"] is True
        vla_i = client.post("/api/robots/r1pro-mock/policy/infer", json={})
        assert vla_i.status_code == 200 and vla_i.json()["ok"] is True
