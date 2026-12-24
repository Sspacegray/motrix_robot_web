"""Unit tests for Unitree G1 Robust-SLAM + Orin Stack Launcher integration in Loop Web Control."""

from __future__ import annotations

import base64
import json
from pathlib import Path

import httpx
from fastapi.testclient import TestClient

from motrix_robot_web.app import create_app
from motrix_robot_web.connectors.g1_robust_slam import G1RobustSlamConnector, g1_orin_descriptor

TINY_PNG = base64.b64decode(
    "iVBORw0KGgoAAAANSUhEUgAAAAEAAAABCAQAAAC1HAwCAAAAC0lEQVR42mNk+A8AAQUBAScY42YAAAAASUVORK5CYII="
)


def _make_mock_app(tmp_path: Path):
    recorded_requests: list[tuple[str, str, dict | None]] = []

    def handler(request: httpx.Request) -> httpx.Response:
        url = str(request.url)
        body = json.loads(request.content.decode("utf-8")) if request.content else None
        recorded_requests.append((request.method, url, body))

        if url.endswith(":8090/api/status"):
            return httpx.Response(
                200,
                json={
                    "localization_ready": True,
                    "localization": {"state": "TRACKING_OK", "x": 1.25, "y": -0.4, "z": 0.02, "yaw": 0.5},
                    "safety": {"estop_state": "NONE", "nav_output_enabled": False, "manual_override": False},
                    "bridge": {
                        "state": "READY",
                        "fault": "",
                        "webrtc_connected": True,
                        "fsm_id": 500,
                        "dry_run": False,
                        "vx": 0.0,
                        "vy": 0.0,
                        "wz": 0.0,
                    },
                    "paths": {"global": [[0.0, 0.0], [1.0, 0.5]]},
                },
            )
        if url.endswith(":8090/api/map"):
            return httpx.Response(
                200,
                json={
                    "available": True,
                    "width": 120,
                    "height": 100,
                    "resolution": 0.15,
                    "origin_x": -9.0,
                    "origin_y": -7.5,
                    "png_base64": base64.b64encode(TINY_PNG).decode("ascii"),
                },
            )
        if url.endswith(":8090/api/cloud"):
            import struct
            xyz = struct.pack("<6f", 0.0, 0.0, 0.5, 1.0, 2.0, 1.2)
            return httpx.Response(
                200,
                json={
                    "available": True,
                    "source": "ros2:/pcd_map",
                    "frame": "map",
                    "count": 2,
                    "total_points": 2,
                    "has_rgb": False,
                    "bounds": {"minX": 0.0, "maxX": 1.0, "minY": 0.0, "maxY": 2.0, "minZ": 0.5, "maxZ": 1.2},
                    "xyz_f32_b64": base64.b64encode(xyz).decode("ascii"),
                    "rgb_u8_b64": "",
                },
            )
        if url.endswith(":8090/api/camera/rgb.jpg"):
            return httpx.Response(200, content=b"\xff\xd8\xff\xe0MOCKJPEG", headers={"Content-Type": "image/jpeg"})
        if url.endswith(":8090/api/params") and request.method == "GET":
            return httpx.Response(
                200,
                json={
                    "ok": True,
                    "config_file": "/opt/robust_slam/config/g1_mid360_d435i.yaml",
                    "nodes": {"/robust_nav_engine": True, "/robust_runtime_safety_gate": True, "/g1_loco_bridge": True},
                    "summary": {"controller_type": "pure_pursuit_ff", "routing_mode": "FREE_SPACE", "max_vx_mps": 0.35},
                    "params": [{"id": "max_vx_mps", "node": "/robust_nav_engine", "param": "max_vx_mps", "type": "float", "value": 0.35, "available": True}],
                },
            )
        if url.endswith(":8090/api/params") and request.method == "POST":
            vals = (body or {}).get("values") or {}
            return httpx.Response(
                200,
                json={
                    "ok": True,
                    "persisted": bool((body or {}).get("persist", False)),
                    "config_file": "/opt/robust_slam/config/g1_mid360_d435i.yaml",
                    "summary": {"controller_type": vals.get("controller_type", "pure_pursuit_ff"), "max_vx_mps": vals.get("max_vx_mps", 0.35)},
                    "params": [{"id": "max_vx_mps", "node": "/robust_nav_engine", "param": "max_vx_mps", "type": "float", "value": vals.get("max_vx_mps", 0.35), "available": True}],
                },
            )
        if url.endswith(":8090/api/action") or url.endswith(":8090/api/teleop") or url.endswith(":8090/api/goal"):
            return httpx.Response(200, json={"ok": True, "echo": body})
        if url.endswith(":8095/v1/stack/status"):
            return httpx.Response(
                200,
                json={
                    "ok": True,
                    "running": True,
                    "active_mode": "lidar_mapping",
                    "session_name": "lidar_mapping_20261223",
                    "d435i_detected": True,
                    "d435i_usb": "Bus 001 Device 003: ID 8086:0b3a Intel RealSense D435i",
                    "robot_ip": "192.168.123.161",
                    "robot_reachable": True,
                    "foxglove_url": "ws://10.30.40.178:8765",
                    "foxglove_preview_url": "ws://10.30.40.178:8766",
                },
            )
        if ":8095/v1/stack/logs" in url:
            return httpx.Response(200, json={"ok": True, "lines": ["[info] lidar 10Hz", "[info] webrtc READY"], "count": 2})
        if url.endswith(":8095/v1/sessions"):
            return httpx.Response(
                200,
                json={"ok": True, "sessions": [{"name": "lidar_mapping_20261223", "has_map_pcd": True, "map_pcd": "/data/sessions/lidar_mapping_20261223/lidar_map/map.pcd"}]},
            )
        if url.endswith(":8095/v1/stack/start"):
            return httpx.Response(200, json={"ok": True, "mode": body.get("mode"), "nav_output_enabled": False})
        if url.endswith(":8095/v1/stack/stop"):
            return httpx.Response(200, json={"ok": True, "stopped": True})
        if url.endswith(":8095/v1/stack/estop"):
            return httpx.Response(200, json={"ok": True, "web_bridge_estop": True, "direct_bridge_estop": True})
        if url.endswith(":8095/v1/stack/action"):
            return httpx.Response(200, json={"ok": True, "action": body.get("action"), "result": {"ok": True}})
        return httpx.Response(404, json={"error": f"unexpected {url}"})

    cfg = tmp_path / "g1.yaml"
    cfg.write_text(
        """
robots:
  - id: g1-orin-live
    name: "Unitree G1 Test"
    robot_type: unitree_g1
    connector: g1_robust_slam
    mode: real
    base_url: http://10.30.40.178:8090
    launcher_url: http://10.30.40.178:8095
    readonly_only: false
""",
        encoding="utf-8",
    )
    app = create_app(data_dir=tmp_path / "data", config_path=cfg)
    conn = app.state.ctx.connectors["g1-orin-live"]
    assert isinstance(conn, G1RobustSlamConnector)
    conn._http = httpx.Client(transport=httpx.MockTransport(handler))
    # Prime snapshot once synchronously
    conn._bridge_status = conn._http.get("http://10.30.40.178:8090/api/status").json()
    conn._bridge_ok = True
    conn._last_poll_ts = 1e12
    conn._measured_hz = 4.0
    conn.fetch_g1_stack_status()
    recorded_requests.clear()
    return app, conn, recorded_requests


def test_g1_config_state_and_live_map(tmp_path: Path) -> None:
    app, _conn, _reqs = _make_mock_app(tmp_path)
    client = TestClient(app)

    robots = client.get("/api/robots").json()["robots"]
    g1 = next(r for r in robots if r["id"] == "g1-orin-live")
    assert g1["connector_type"] == "g1_robust_slam"
    assert g1["capabilities"]["navigation"] is True
    assert g1["capabilities"]["chassis_teleop"] is True

    st = client.get("/api/robots/g1-orin-live/state").json()
    assert st["observation"]["telemetry_source"] == "g1_robust_slam"
    assert st["observation"]["connected"] is True
    assert st["g1_stack"]["running"] is True
    assert st["g1_stack"]["d435i_detected"] is True
    assert st["g1_stack"]["bridge"]["fsm_id"] == 500

    # Default nav map catalog for G1 must return G1 live /map (never R1 Pro mock maps)
    nav_map = client.get("/api/robots/g1-orin-live/navigation/map").json()
    assert nav_map["supported"] is True
    assert nav_map["default_map_id"] == "g1_live_map"
    assert all(item["id"] != "fast_slam_20260914" for item in nav_map["maps"])

    m = client.post("/api/robots/g1-orin-live/navigation/fetch-live-map")
    assert m.status_code == 200
    assert m.json()["map"]["id"] == "g1_live_map"
    png = client.get("/api/robots/g1-orin-live/navigation/live-map.png")
    assert png.status_code == 200
    assert png.content == TINY_PNG

    cld = client.get("/api/robots/g1-orin-live/navigation/live-cloud")
    assert cld.status_code == 200
    assert cld.json()["available"] is True
    assert cld.json()["count"] == 2
    assert cld.json()["source"] == "ros2:/pcd_map"

    cam = client.get("/api/robots/g1-orin-live/camera/d435i_rgb")
    assert cam.status_code == 200
    assert cam.headers["content-type"] == "image/jpeg"
    assert cam.content.startswith(b"\xff\xd8")


def test_g1_stack_start_stop_actions_and_safety(tmp_path: Path) -> None:
    app, _conn, reqs = _make_mock_app(tmp_path)
    client = TestClient(app)

    # Viewer cannot start container
    client.post("/api/robots/g1-orin-live/permission", json={"task_permission": "viewer"})
    r_deny = client.post("/api/robots/g1-orin-live/g1-stack/start", json={"mode": "lidar_mapping"})
    assert r_deny.status_code == 403

    # Operator can start container; omitting dry_run defaults to dry_run=True (no WebRTC occupation)
    client.post("/api/robots/g1-orin-live/permission", json={"task_permission": "operator"})
    r_default = client.post(
        "/api/robots/g1-orin-live/g1-stack/start",
        json={"mode": "lidar_mapping", "nav_output_enabled": True},
    )
    assert r_default.status_code == 200
    default_req = [b for m, u, b in reqs if u.endswith("/v1/stack/start")][-1]
    assert default_req["nav_output_enabled"] is False
    assert default_req["dry_run"] is True

    # Explicit dry_run=False connects WebRTC when user manually opts in, still forcing nav_output_enabled=False
    r_ok = client.post(
        "/api/robots/g1-orin-live/g1-stack/start",
        json={"mode": "lidar_mapping", "dry_run": False, "nav_output_enabled": True},
    )
    assert r_ok.status_code == 200
    start_req = [b for m, u, b in reqs if u.endswith("/v1/stack/start")][-1]
    assert start_req["nav_output_enabled"] is False
    assert start_req["dry_run"] is False

    # Logs & sessions
    assert client.get("/api/robots/g1-orin-live/g1-stack/logs?tail=30").json()["count"] == 2
    assert len(client.get("/api/robots/g1-orin-live/g1-stack/sessions").json()["sessions"]) == 1

    # explore_start requires active Lease (blocked without lease!)
    r_exp = client.post("/api/robots/g1-orin-live/g1-stack/action", json={"action": "explore_start"})
    assert r_exp.status_code in (401, 403, 409)

    # save_snapshot works under Operator without motion Lease
    r_save = client.post("/api/robots/g1-orin-live/g1-stack/action", json={"action": "save_snapshot"})
    assert r_save.status_code == 200 and r_save.json()["ok"] is True

    # Stop container is lease-free
    r_stop = client.post("/api/robots/g1-orin-live/g1-stack/stop")
    assert r_stop.status_code == 200 and r_stop.json()["stopped"] is True


def test_g1_lease_free_dual_estop_and_teleop_clamp(tmp_path: Path) -> None:
    app, _conn, reqs = _make_mock_app(tmp_path)
    client = TestClient(app)

    # Lease-free E-Stop hits BOTH :8090 and :8095
    r_estop = client.post("/api/robots/g1-orin-live/estop", json={"source": "test", "reason": "drill"})
    assert r_estop.status_code == 200
    data = r_estop.json()
    assert data["bypass_lease"] is True
    assert data["remote_stop_confirmed"] is True
    assert any(u.endswith(":8090/api/action") and b["command"] == "trigger_estop" and b["argument"] == "estop:drill" for _, u, b in reqs)
    assert any(u.endswith(":8095/v1/stack/estop") for _, u, _ in reqs)

    # Clear estop (one-click clears web + Orin safety gate, bridge preempt, and enables output cleanly!)
    reqs.clear()
    r_clr = client.post("/api/robots/g1-orin-live/estop/clear", json={"operator_name": "tester"})
    assert r_clr.status_code == 200
    assert any(u.endswith(":8090/api/action") and b and b.get("target") == "nav" and b.get("command") == "cancel" for _, u, b in reqs)
    clr_cmds = [b["command"] for _, u, b in reqs if u.endswith(":8090/api/action") and b and b.get("target") == "safety"]
    for expected_cmd in ("arm_release", "confirm_release", "clear_bridge_preempt", "clear_manual_override", "enable_output"):
        assert expected_cmd in clr_cmds
    enable_calls = [b["argument"] for _, u, b in reqs if u.endswith(":8090/api/action") and b and b.get("command") == "enable_output"]
    assert enable_calls[-1] == "true"
    r_lease = client.post(
        "/api/robots/g1-orin-live/lease/acquire",
        json={"operator_name": "tester", "task_permission": "operator", "confirm_safety": True},
    )
    assert r_lease.status_code == 200

    reqs.clear()
    r_vel = client.post("/api/robots/g1-orin-live/navigation/chassis", json={"vx": 0.9, "vy": -0.9, "omega": 1.2, "duration_s": 0.3})
    assert r_vel.status_code == 200
    assert r_vel.json()["vx"] == 0.35
    assert r_vel.json()["vy"] == -0.18
    assert r_vel.json()["omega"] == 0.45

    reqs.clear()
    r_mode = client.post("/api/robots/g1-orin-live/navigation/mode", json={"mode": "NAVIGATION"})
    assert r_mode.status_code == 200
    enable_call = next(b for _, u, b in reqs if u.endswith(":8090/api/action") and b["command"] == "enable_output")
    assert enable_call["argument"] == "true"


def test_g1_descriptor_defaults() -> None:
    d = g1_orin_descriptor()
    assert d.connector_type == "g1_robust_slam"
    assert d.launcher_url == "http://10.30.40.178:8095"


def test_g1_live_reconfigure_params_api(tmp_path: Path) -> None:
    app, _conn, reqs = _make_mock_app(tmp_path)
    client = TestClient(app)

    r_get = client.get("/api/robots/g1-orin-live/navigation/params")
    assert r_get.status_code == 200
    body = r_get.json()
    assert body["ok"] is True
    assert body["config_file"].endswith("g1_mid360_d435i.yaml")
    assert body["summary"]["controller_type"] == "pure_pursuit_ff"

    reqs.clear()
    r_set = client.post(
        "/api/robots/g1-orin-live/navigation/params",
        json={"values": {"max_vx_mps": 0.25, "controller_type": "mpc"}, "persist": True},
    )
    assert r_set.status_code == 200
    assert r_set.json()["ok"] is True
    assert r_set.json()["persisted"] is True
    assert any(u.endswith(":8090/api/params") and b["values"]["max_vx_mps"] == 0.25 and b["persist"] is True for _, u, b in reqs)
