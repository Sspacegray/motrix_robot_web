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
from motrix_robot_web.safety import SafetyError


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

        # Offline mock parity for: live /map fetch, FoundationPose assets list/match, EE axial step/stop, control_profile select
        lm = client.post("/api/robots/r1pro-mock/navigation/fetch-live-map")
        assert lm.status_code == 200 and lm.json()["ok"] is True and lm.json()["map"]["id"] == "pc10_live_map"
        png = client.get("/api/robots/r1pro-mock/navigation/live-map.png")
        assert png.status_code == 200 and png.headers["content-type"] == "image/png"

        alist = client.get("/api/robots/r1pro-mock/perception/assets").json()
        assert alist["ok"] is True and len(alist["assets"]) >= 3
        amatch = client.post("/api/robots/r1pro-mock/perception/assets/match", json={"prompt": "bottle"}).json()
        assert amatch["ok"] is True and len(amatch["candidates"]) >= 2

        ax = client.post("/api/robots/r1pro-mock/ee/axial-step", json={"arm": "right", "delta_angle_deg": 5.0})
        assert ax.status_code == 200 and ax.json()["ok"] is True
        client.post("/api/robots/r1pro-mock/lease/release")
        # axial-stop MUST work lease-free!
        assert client.post("/api/robots/r1pro-mock/ee/axial-stop", json={"arm": "right"}).status_code == 200

        profs = client.get("/api/robots/r1pro-mock/control-profiles").json()
        assert profs["active_control_profile"] == "real"
        assert client.post("/api/robots/r1pro-mock/control-profiles/select", json={"profile": "sim"}).status_code == 403
        assert client.post("/api/robots/r1pro-mock/lease/acquire", json={"operator_name": "op", "confirm_safety": True}).status_code == 200
        sw = client.post("/api/robots/r1pro-mock/control-profiles/select", json={"profile": "sim"})
        assert sw.status_code == 200 and sw.json()["active_control_profile"] == "sim"


def test_pc10_live_map_assets_axial_and_control_profile_wire_contracts(tmp_path):
    import base64

    fake_png = b"\x89PNG\r\n\x1a\n\x00\x00\x00\rIHDR\x00\x00\x00\x01\x00\x00\x00\x01\x08\x02\x00\x00\x00\x90wS\xde"
    recorded: list[tuple[str, dict[str, Any]]] = []
    cur_profile = {"val": "real"}

    class MockPc10ExtrasHandler(BaseHTTPRequestHandler):
        def log_message(self, fmt, *args):
            return

        def _json(self, obj: dict[str, Any], code: int = 200):
            raw = json.dumps(obj).encode()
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
                        "active_control_profile": cur_profile["val"],
                        "control_profiles": {
                            "active": cur_profile["val"],
                            "profiles": {"real": {"key": "real", "label": "Real"}, "sim": {"key": "sim", "label": "Sim"}},
                        },
                        "feedback": {},
                    }
                )
            if self.path == "/api/navigation/map":
                b64 = base64.b64encode(fake_png).decode("ascii")
                return self._json(
                    {
                        "ok": True,
                        "map": {
                            "width": 320,
                            "height": 240,
                            "resolution": 0.05,
                            "origin": {"x_m": -5.0, "y_m": -4.0, "yaw_rad": 0.0},
                            "version": 7,
                            "data_url": f"data:image/png;base64,{b64}",
                        },
                        "global_costmap": {"width": 320},
                    }
                )
            if self.path == "/api/assets/list":
                return self._json(
                    {
                        "ok": True,
                        "assets": [
                            {"id": "wahaha", "name": "Wahaha", "enabled": True},
                            {"id": "disabled_x", "name": "Disabled", "enabled": False},
                        ],
                    }
                )
            self._json({"ok": False}, 404)

        def do_POST(self):
            ln = int(self.headers.get("Content-Length") or 0)
            body = json.loads(self.rfile.read(ln).decode()) if ln > 0 else {}
            recorded.append((self.path, body))
            if self.path == "/api/assets/match":
                return self._json({"ok": True, "matched": True, "asset": {"id": "wahaha", "name": "Wahaha"}, "candidates": [{"asset": {"id": "wahaha"}, "score": 95}]})
            if self.path == "/api/control/ee_axial_step":
                return self._json({"ok": True, "ee_axis": {"motion_duration_s": 0.5, "next_offset_lateral_m": 0.01, "next_offset_vertical_m": 0.0}})
            if self.path == "/api/control/ee_axial_stop":
                return self._json({"ok": True, "message": "stopped"})
            if self.path == "/api/control_profile/select":
                cur_profile["val"] = str(body.get("profile") or "real")
                return self._json({"ok": True, "active_control_profile": cur_profile["val"]})
            return self._json({"ok": True})

    srv, base_url = _start_server(MockPc10ExtrasHandler)
    try:
        with TestClient(create_app(data_dir=tmp_path)) as client:
            reg = client.post(
                "/api/robots/bridges/register",
                json={"id": "pc10-ext", "connector": "r1pro", "base_url": base_url, "readonly_only": False},
            )
            assert reg.status_code == 200
            conn = client.app.state.ctx.connectors["pc10-ext"]
            assert conn._task is not None and not conn._task.done()
            assert conn.refresh_sync() is True

            # 1. Live /map fetch (read-only, no lease required!)
            fm = client.post("/api/robots/pc10-ext/navigation/fetch-live-map")
            assert fm.status_code == 200 and fm.json()["map"]["yaml"]["width"] == 320
            png = client.get("/api/robots/pc10-ext/navigation/live-map.png")
            assert png.status_code == 200 and png.content == fake_png

            # 2. FoundationPose assets list & match (filters disabled assets cleanly)
            al = client.get("/api/robots/pc10-ext/perception/assets").json()
            assert [a["id"] for a in al["assets"]] == ["wahaha"]
            am = client.post("/api/robots/pc10-ext/perception/assets/match", json={"prompt": "bottle"}).json()
            assert am["matched"] is True and am["asset"]["id"] == "wahaha"

            # 3. EE axial step (Lease-gated) + axial stop (lease-free) + control_profile select
            assert client.post("/api/robots/pc10-ext/ee/axial-step", json={"arm": "right", "delta_angle_deg": 10.0}).status_code == 403
            assert client.post("/api/robots/pc10-ext/lease/acquire", json={"operator_name": "op", "confirm_safety": True}).status_code == 200
            assert client.post("/api/robots/pc10-ext/ee/axial-step", json={"arm": "right", "delta_angle_deg": 10.0, "max_axis_speed_deg_s": 12.0}).status_code == 200
            assert client.post("/api/robots/pc10-ext/control-profiles/select", json={"profile": "sim"}).status_code == 200
            client.post("/api/robots/pc10-ext/lease/release")
            assert client.post("/api/robots/pc10-ext/ee/axial-stop", json={"arm": "right"}).status_code == 200

            paths = [p for p, _ in recorded]
            assert "/api/assets/match" in paths
            assert "/api/control/ee_axial_step" in paths
            assert "/api/control/ee_axial_stop" in paths
            assert "/api/control_profile/select" in paths
    finally:
        srv.shutdown()
        srv.server_close()


def test_mock_vla_browser_head_pointcloud_and_native_library_parity(tmp_path):
    with TestClient(create_app(data_dir=tmp_path)) as client:
        # 1. Head live pointcloud preview is read-only (no lease needed)
        pcd = client.get("/api/robots/r1pro-mock/perception/head-pointcloud")
        assert pcd.status_code == 200
        pcd_body = pcd.json()
        assert pcd_body["ok"] is True and pcd_body["supported"] is True
        assert pcd_body["pointcloud"]["frame_id"] == "base_link"
        assert pcd_body["pointcloud"]["data_source"] == "synthetic_mock"
        assert len(pcd_body["pointcloud"]["points"]) > 200

        # 2. Read-only VLA dataset/episode/frame/MCAP channels/eval_result require ZERO lease
        for act, body in (
            ("datasets", {}),
            ("load_dataset", {"dataset_path": "/data/vla_datasets/r1pro_water_tap_mcap_20261120", "dataset_format": "mcap"}),
            ("episode", {"dataset_path": "/data/vla_datasets/r1pro_water_tap_mcap_20261120", "episode_index": 0}),
            ("frame", {"episode_index": 0, "frame_index": 12}),
            ("mcap_channels", {"dataset_path": "/data/vla_datasets/r1pro_water_tap_mcap_20261120"}),
            ("mcap_eval_result", {}),
        ):
            r = client.post(f"/api/robots/r1pro-mock/policy/{act}", json=body)
            assert r.status_code == 200, f"{act} failed: {r.text}"
            assert r.json()["ok"] is True
            assert r.json().get("data_source") == "synthetic_mock"

        # 3. Motion VLA routes require Lease; real profile enforces confirm_real=True; stop is lease-free
        assert client.post("/api/robots/r1pro-mock/policy/mcap_eval_execute", json={"profile": "sim"}).status_code == 403
        assert client.post("/api/robots/r1pro-mock/policy/raw_playback", json={"episode_index": 0}).status_code == 403
        assert client.post("/api/robots/r1pro-mock/lease/acquire", json={"operator_name": "op", "confirm_safety": True}).status_code == 200

        assert client.post("/api/robots/r1pro-mock/policy/mcap_eval_execute", json={"profile": "real", "confirm_real": False}).status_code == 409
        ex_ok = client.post(
            "/api/robots/r1pro-mock/policy/mcap_eval_execute",
            json={"profile": "real", "execution_schema": "upper_body_20", "speed_scale": 0.4, "confirm_real": True},
        )
        assert ex_ok.status_code == 200 and ex_ok.json()["executing"] is True
        pb = client.post(
            "/api/robots/r1pro-mock/policy/raw_playback",
            json={"dataset_path": "/data/vla_datasets/r1pro_water_tap_mcap_20261120", "episode_index": 1, "profile": "sim", "speed_scale": 0.5},
        )
        assert pb.status_code == 200 and pb.json()["playing"] is True

        client.post("/api/robots/r1pro-mock/lease/release")
        # Lease-free stop MUST succeed without Lease
        st = client.post("/api/robots/r1pro-mock/policy/mcap_eval_execute_stop", json={})
        assert st.status_code == 200 and st.json()["stopped"] is True

        # 4. Native pc10 actions.json / sequences.json library (read-only vs Lease-gated vs lease-free stop)
        lib = client.get("/api/robots/r1pro-mock/r1pro-native/library").json()
        assert lib["ok"] is True and lib["supported"] is True
        assert len(lib["actions"]) >= 4 and len(lib["sequences"]) >= 2

        # Read-only reload & validate work without Lease
        assert client.post("/api/robots/r1pro-mock/r1pro-native/actions/reload", json={}).status_code == 200
        assert client.post("/api/robots/r1pro-mock/r1pro-native/sequences/reload", json={}).status_code == 200
        val = client.post("/api/robots/r1pro-mock/r1pro-native/sequences/validate", json={"id": "seq_warehouse_bin_pick"})
        assert val.status_code == 200 and val.json()["valid"] is True

        # Mutating / executing requires Lease
        assert client.post("/api/robots/r1pro-mock/r1pro-native/actions/execute", json={"name": "home_ready"}).status_code == 403
        assert client.post("/api/robots/r1pro-mock/r1pro-native/sequences/run", json={"name": "seq_warehouse_bin_pick"}).status_code == 403

        assert client.post("/api/robots/r1pro-mock/lease/acquire", json={"operator_name": "op", "confirm_safety": True}).status_code == 200
        assert client.post("/api/robots/r1pro-mock/r1pro-native/actions/generate_templates", json={}).status_code == 200
        assert client.post(
            "/api/robots/r1pro-mock/r1pro-native/actions/save",
            json={"action": {"name": "custom_test_pose", "type": "joint_targets", "description": "test"}},
        ).status_code == 200
        assert client.post(
            "/api/robots/r1pro-mock/r1pro-native/actions/rename",
            json={"name": "custom_test_pose", "new_name": "custom_test_pose_v2"},
        ).status_code == 200
        assert client.post("/api/robots/r1pro-mock/r1pro-native/actions/execute", json={"name": "custom_test_pose_v2"}).status_code == 200
        assert client.post("/api/robots/r1pro-mock/r1pro-native/actions/delete", json={"name": "custom_test_pose_v2"}).status_code == 200

        # Sequence save -> rename -> run (hits waiting_operator) -> continue -> delete, plus lease-free stop
        assert client.post(
            "/api/robots/r1pro-mock/r1pro-native/sequences/save",
            json={"sequence": {"name": "seq_tmp", "steps": [{"action": "home_ready", "confirm_before": True}]}},
        ).status_code == 200
        assert client.post(
            "/api/robots/r1pro-mock/r1pro-native/sequences/rename",
            json={"name": "seq_tmp", "new_name": "seq_tmp_v2"},
        ).status_code == 200
        run_res = client.post("/api/robots/r1pro-mock/r1pro-native/sequences/run", json={"name": "seq_tmp_v2"})
        assert run_res.status_code == 200 and run_res.json()["runtime"]["waiting_operator"] is True
        cont_res = client.post("/api/robots/r1pro-mock/r1pro-native/sequences/continue", json={"step_index": 0})
        assert cont_res.status_code == 200 and cont_res.json()["runtime"]["phase"] == "succeeded"
        assert client.post("/api/robots/r1pro-mock/r1pro-native/sequences/delete", json={"name": "seq_tmp_v2"}).status_code == 200

        # Run pause sequence again, release lease, then stop lease-free!
        assert client.post("/api/robots/r1pro-mock/r1pro-native/sequences/run", json={"name": "seq_warehouse_bin_pick"}).status_code == 200
        client.post("/api/robots/r1pro-mock/lease/release")
        stop_seq = client.post("/api/robots/r1pro-mock/r1pro-native/sequences/stop", json={})
        assert stop_seq.status_code == 200 and stop_seq.json()["stopped"] is True


def test_pc10_vla_pointcloud_and_native_actions_sequences_wire_contracts(tmp_path):
    recorded: list[tuple[str, dict[str, Any]]] = []
    state_box: dict[str, Any] = {
        "actions": [{"id": "pick_bottle", "name": "pick_bottle", "type": "joint_targets"}],
        "sequences": [{"id": "seq_pick", "name": "seq_pick", "steps": [{"action": "pick_bottle"}]}],
        "action_runtime": {"running": False, "logs": []},
        "sequence_runtime": {"running": False, "phase": "idle", "logs": []},
    }

    class MockPc10FullHandler(BaseHTTPRequestHandler):
        def log_message(self, fmt, *args):
            return

        def _json(self, obj: dict[str, Any], code: int = 200):
            raw = json.dumps(obj).encode()
            self.send_response(code)
            self.send_header("Content-Type", "application/json")
            self.send_header("Content-Length", str(len(raw)))
            self.end_headers()
            self.wfile.write(raw)

        def do_GET(self):
            if self.path == "/api/state":
                return self._json({"ok": True, "feedback": {}, **state_box})
            if self.path == "/api/pointcloud/head":
                return self._json(
                    {
                        "ok": True,
                        "pointcloud": {
                            "frame_id": "base_link",
                            "topic": "/hdas/camera_head/depth/points",
                            "points": [[0.65, -0.05, 0.82], [0.70, 0.02, 0.78]],
                            "count": 2,
                            "age_s": 0.03,
                        },
                    }
                )
            return self._json({"ok": False}, 404)

        def do_POST(self):
            ln = int(self.headers.get("Content-Length") or 0)
            body = json.loads(self.rfile.read(ln).decode()) if ln > 0 else {}
            recorded.append((self.path, body))
            if self.path == "/api/vla/datasets":
                return self._json({"ok": True, "datasets": [{"name": "ds1", "path": "/data/ds1", "format": "mcap"}]})
            if self.path == "/api/vla/load_dataset":
                return self._json({"ok": True, "dataset": {"dataset_path": body.get("dataset_path"), "episode_count": 3}})
            if self.path == "/api/vla/episode":
                return self._json({"ok": True, "episode": {"episode_index": body.get("episode_index", 0), "num_frames": 100}})
            if self.path == "/api/vla/frame":
                return self._json({"ok": True, "frame": {"frame_index": body.get("frame_index", 0), "state": [0.0] * 20}})
            if self.path == "/api/vla/mcap_channels":
                return self._json({"ok": True, "files": [{"file": "/data/ds1/ep0.mcap", "channels": []}]})
            if self.path == "/api/vla/mcap_dry_run":
                return self._json({"ok": True, "chunks": 4})
            if self.path == "/api/vla/mcap_eval_result":
                return self._json({"ok": True, "result": {"mae_rad": 0.019}})
            if self.path == "/api/vla/mcap_eval_execute":
                return self._json({"ok": True, "executing": True, "profile": body.get("profile")})
            if self.path == "/api/vla/mcap_eval_execute_stop":
                return self._json({"ok": True, "stopped": True})
            if self.path == "/api/vla/raw_playback":
                return self._json({"ok": True, "playing": True})
            if self.path == "/api/sequences/validate":
                return self._json({"ok": True, "valid": True, "errors": []})
            if self.path == "/api/sequences/run":
                state_box["sequence_runtime"] = {"running": True, "phase": "waiting_operator", "waiting_operator": True, "logs": ["paused"]}
                return self._json({"ok": True, "started": True})
            if self.path == "/api/sequences/continue":
                state_box["sequence_runtime"] = {"running": False, "phase": "succeeded", "waiting_operator": False, "logs": ["resumed"]}
                return self._json({"ok": True, "continued": True})
            if self.path == "/api/sequences/stop":
                state_box["sequence_runtime"] = {"running": False, "phase": "stopped", "waiting_operator": False, "logs": ["stopped"]}
                return self._json({"ok": True, "stopped": True})
            return self._json({"ok": True})

    srv, base_url = _start_server(MockPc10FullHandler)
    try:
        with TestClient(create_app(data_dir=tmp_path)) as client:
            # Register writable bridge + readonly bridge to verify BOTH safety contracts
            assert client.post(
                "/api/robots/bridges/register",
                json={"id": "pc10-full", "connector": "r1pro", "base_url": base_url, "readonly_only": False},
            ).status_code == 200
            assert client.post(
                "/api/robots/bridges/register",
                json={"id": "pc10-ro", "connector": "r1pro", "base_url": base_url, "readonly_only": True},
            ).status_code == 200
            assert client.app.state.ctx.connectors["pc10-full"].refresh_sync() is True
            assert client.app.state.ctx.connectors["pc10-ro"].refresh_sync() is True

            # Readonly bridge allows inspection & lease-free stop, blocks writes with 403
            assert client.get("/api/robots/pc10-ro/perception/head-pointcloud").status_code == 200
            assert client.post("/api/robots/pc10-ro/policy/datasets", json={}).status_code == 200
            assert client.get("/api/robots/pc10-ro/r1pro-native/library").status_code == 200
            assert client.post("/api/robots/pc10-ro/r1pro-native/actions/reload", json={}).status_code == 200
            assert client.post("/api/robots/pc10-ro/r1pro-native/sequences/validate", json={"sequence": {"id": "seq_pick"}}).status_code == 200
            assert client.post("/api/robots/pc10-ro/r1pro-native/sequences/stop", json={}).status_code == 200
            assert client.post("/api/robots/pc10-ro/policy/mcap_eval_execute_stop", json={}).status_code == 200
            # Readonly bridge denies lease acquisition AND connector-level writes
            assert client.post("/api/robots/pc10-ro/lease/acquire", json={"operator_name": "op", "confirm_safety": True}).status_code == 403
            assert client.post("/api/robots/pc10-ro/r1pro-native/actions/execute", json={"id": "pick_bottle"}).status_code == 403
            assert client.post("/api/robots/pc10-ro/policy/raw_playback", json={"episode_index": 0}).status_code == 403
            ro_conn = client.app.state.ctx.connectors["pc10-ro"]
            try:
                ro_conn.control_pc10_native_action("execute", {"id": "pick_bottle"})
                raise AssertionError("readonly connector must reject native action execute")
            except SafetyError as exc:
                assert exc.status_code == 403 and exc.code == "r1pro_bridge_readonly"

            # Writable bridge exercises every single real pc10 wire endpoint!
            pcd = client.get("/api/robots/pc10-full/perception/head-pointcloud").json()
            assert pcd["pointcloud"]["count"] == 2 and pcd["pointcloud"]["data_source"] == "r1pro_bridge"

            for act, body in (
                ("datasets", {}),
                ("load_dataset", {"dataset_path": "/data/ds1", "dataset_format": "mcap"}),
                ("episode", {"dataset_path": "/data/ds1", "episode_index": 0}),
                ("frame", {"dataset_path": "/data/ds1", "episode_index": 0, "frame_index": 5}),
                ("mcap_channels", {"dataset_path": "/data/ds1"}),
                ("mcap_eval_result", {}),
            ):
                assert client.post(f"/api/robots/pc10-full/policy/{act}", json=body).status_code == 200

            assert client.post("/api/robots/pc10-full/lease/acquire", json={"operator_name": "op", "confirm_safety": True}).status_code == 200
            assert client.post("/api/robots/pc10-full/policy/mcap_dry_run", json={"dataset_path": "/data/ds1"}).status_code == 200
            assert client.post("/api/robots/pc10-full/policy/mcap_eval_execute", json={"profile": "real", "confirm_real": False}).status_code == 409
            assert client.post("/api/robots/pc10-full/policy/mcap_eval_execute", json={"profile": "real", "confirm_real": True}).status_code == 200
            assert client.post("/api/robots/pc10-full/policy/raw_playback", json={"dataset_path": "/data/ds1", "episode_index": 0}).status_code == 200

            for act, body in (
                ("reload", {}),
                ("generate_templates", {}),
                ("save", {"action": {"id": "a1", "name": "a1"}}),
                ("rename", {"id": "a1", "new_name": "a2"}),
                ("execute", {"id": "a2"}),
                ("delete", {"id": "a2"}),
            ):
                assert client.post(f"/api/robots/pc10-full/r1pro-native/actions/{act}", json=body).status_code == 200

            for seq_act, body in (
                ("reload", {}),
                ("validate", {"sequence": {"id": "seq_pick"}}),
                ("save", {"sequence": {"id": "s1", "name": "s1", "steps": []}}),
                ("rename", {"id": "s1", "new_name": "s2"}),
                ("run", {"id": "seq_pick"}),
                ("continue", {"step_index": 0}),
                ("delete", {"id": "s2"}),
            ):
                assert client.post(f"/api/robots/pc10-full/r1pro-native/sequences/{seq_act}", json=body).status_code == 200

            client.post("/api/robots/pc10-full/lease/release")
            assert client.post("/api/robots/pc10-full/r1pro-native/sequences/stop", json={}).status_code == 200
            assert client.post("/api/robots/pc10-full/policy/mcap_eval_execute_stop", json={}).status_code == 200

            paths = {p for p, _ in recorded}
            for expected in (
                "/api/vla/datasets",
                "/api/vla/load_dataset",
                "/api/vla/episode",
                "/api/vla/frame",
                "/api/vla/mcap_channels",
                "/api/vla/mcap_dry_run",
                "/api/vla/mcap_eval_result",
                "/api/vla/mcap_eval_execute",
                "/api/vla/mcap_eval_execute_stop",
                "/api/vla/raw_playback",
                "/api/actions/reload",
                "/api/actions/generate_templates",
                "/api/actions/save",
                "/api/actions/rename",
                "/api/actions/delete",
                "/api/actions/execute",
                "/api/sequences/reload",
                "/api/sequences/validate",
                "/api/sequences/save",
                "/api/sequences/rename",
                "/api/sequences/delete",
                "/api/sequences/run",
                "/api/sequences/continue",
                "/api/sequences/stop",
            ):
                assert expected in paths, f"Missing wire call to {expected}"
    finally:
        srv.shutdown()
        srv.server_close()
