"""End-to-end tests for Unified Map Asset Registry, `.pcd`->2D Nav2 Slicer,
Per-Robot Scene Binding, Nav2 Bundle Export & Step 2 Real-Robot Map Hot-Swap Deployment.
"""

from __future__ import annotations

import io
import json
import struct
import threading
import zipfile
from http.server import BaseHTTPRequestHandler, HTTPServer
from typing import Any

from fastapi.testclient import TestClient

from motrix_robot_web.app import create_app


def _make_synthetic_room_pcd_binary() -> bytes:
    """Create a valid binary `.pcd` of a 6m x 4m room with floor (z=0), 4 walls (z=0.4..1.4) & ceiling (z=2.8)."""
    pts: list[tuple[float, float, float]] = []
    # Floor points (z ~= 0.0)
    for ix in range(30):
        x = -3.0 + ix * 0.2
        for iy in range(20):
            y = -2.0 + iy * 0.2
            pts.append((x, y, 0.0))
    # 4 walls (z = 0.5, 1.0, 1.4)
    for z in (0.5, 1.0, 1.4):
        for ix in range(31):
            x = -3.0 + ix * 0.2
            pts.append((x, -2.0, z))
            pts.append((x, 2.0, z))
        for iy in range(21):
            y = -2.0 + iy * 0.2
            pts.append((-3.0, y, z))
            pts.append((3.0, y, z))
    # Ceiling (z = 2.8 -> should be sliced out above z_max=1.9)
    for ix in range(10):
        for iy in range(10):
            pts.append((-2.0 + ix * 0.4, -1.5 + iy * 0.3, 2.8))

    header = (
        "# .PCD v0.7 - Point Cloud Data file format\n"
        "VERSION 0.7\n"
        "FIELDS x y z\n"
        "SIZE 4 4 4\n"
        "TYPE F F F\n"
        "COUNT 1 1 1\n"
        f"WIDTH {len(pts)}\n"
        "HEIGHT 1\n"
        "VIEWPOINT 0 0 0 1 0 0 0\n"
        f"POINTS {len(pts)}\n"
        "DATA binary\n"
    ).encode("ascii")
    body = b"".join(struct.pack("<fff", x, y, z) for x, y, z in pts)
    return header + body


def _make_pgm_zip_bundle() -> bytes:
    w, h = 40, 30
    pixels = bytearray([254] * (w * h))
    # Draw dark border walls
    for x in range(w):
        pixels[x] = 0
        pixels[(h - 1) * w + x] = 0
    for y in range(h):
        pixels[y * w] = 0
        pixels[y * w + (w - 1)] = 0
    pgm = f"P5\n{w} {h}\n255\n".encode("ascii") + bytes(pixels)
    yml = (
        "image: room.pgm\n"
        "resolution: 0.10\n"
        "origin: [-2.0, -1.5, 0.0]\n"
        "negate: 0\n"
        "occupied_thresh: 0.65\n"
        "free_thresh: 0.25\n"
    )
    buf = io.BytesIO()
    with zipfile.ZipFile(buf, "w", zipfile.ZIP_DEFLATED) as zf:
        zf.writestr("room.pgm", pgm)
        zf.writestr("room.yaml", yml)
    return buf.getvalue()


def test_pcd_import_auto_slices_nav2_grid_persists_robot_binding_and_runs_esdf(tmp_path):
    pcd_bytes = _make_synthetic_room_pcd_binary()
    with TestClient(create_app(data_dir=tmp_path)) as client:
        res = client.post(
            "/api/navigation/maps/import",
            params={
                "filename": "warehouse_room.pcd",
                "name": "3号仓库测试点云",
                "resolution": "0.10",
                "z_min": "0.20",
                "z_max": "1.90",
                "robot_id": "r1pro-mock",
            },
            content=pcd_bytes,
            headers={"Content-Type": "application/octet-stream"},
        )
        assert res.status_code == 200, res.text
        data = res.json()
        assert data["ok"] is True
        mp = data["map"]
        mid = mp["id"]
        assert mp["is_custom"] is True
        assert mp["pointcloud"]["source"] == "recorded_lidar_pcd"
        assert mp["pointcloud"]["point_count"] > 600
        assert mp["yaml"]["width"] >= 50 and mp["yaml"]["height"] >= 35

        # Files are served cleanly and path traversal is rejected
        png_r = client.get(f"/api/navigation/maps/{mid}/files/map.png")
        assert png_r.status_code == 200 and png_r.content[:8] == b"\x89PNG\r\n\x1a\n"
        yml_r = client.get(f"/api/navigation/maps/{mid}/files/map.yaml")
        assert yml_r.status_code == 200 and "resolution:" in yml_r.text
        pcd_r = client.get(f"/api/navigation/maps/{mid}/files/cloud.pcd")
        assert pcd_r.status_code == 200 and len(pcd_r.content) == len(pcd_bytes)
        assert client.get(f"/api/navigation/maps/{mid}/files/secret.txt").status_code == 404

        # Robot binding auto-restores default_map_id
        nav_meta = client.get("/api/robots/r1pro-mock/navigation/map").json()
        assert nav_meta["supported"] is True
        assert nav_meta["default_map_id"] == mid

        # ESDF audit works directly on the newly sliced custom PCD map!
        audit = client.post(
            f"/api/navigation/road-network/{mid}/audit",
            json={
                "map_frame": "map",
                "nodes": [
                    {"id": 1, "name": "a", "x": -1.0, "y": 0.0},
                    {"id": 2, "name": "b", "x": 1.0, "y": 0.0},
                ],
                "edges": [{"from": 1, "to": 2, "curve_type": "straight"}],
            },
        )
        assert audit.status_code == 200 and audit.json()["ok"] is True

        # Non-navigation robot still strictly refuses maps
        piper_meta = client.get("/api/robots/piper-dual-mock/navigation/map").json()
        assert piper_meta["supported"] is False

    # Persistence check across full app restart
    with TestClient(create_app(data_dir=tmp_path)) as client2:
        nav_meta2 = client2.get("/api/robots/r1pro-mock/navigation/map").json()
        assert nav_meta2["default_map_id"] == mid
        assert any(m["id"] == mid for m in nav_meta2["maps"])


def test_pgm_zip_import_save_live_map_rename_export_bundle_and_delete(tmp_path):
    zip_bytes = _make_pgm_zip_bundle()
    with TestClient(create_app(data_dir=tmp_path)) as client:
        # 1. Import .zip containing P5 .pgm + .yaml
        imp = client.post(
            "/api/navigation/maps/import",
            params={"filename": "lab_floor.zip", "name": "实验室 P5 栅格图"},
            content=zip_bytes,
            headers={"Content-Type": "application/octet-stream"},
        )
        assert imp.status_code == 200, imp.text
        mid = imp.json()["map"]["id"]
        assert imp.json()["map"]["yaml"]["width"] == 40
        assert imp.json()["map"]["yaml"]["height"] == 30
        assert imp.json()["map"]["yaml"]["resolution"] == 0.1

        # 2. Save virtual wall & export full Nav2 + Robust-Nav bundle .zip
        client.put(
            f"/api/navigation/map-edits/{mid}",
            json={
                "denoise_level": 1,
                "virtual_walls": [{"id": "w1", "x1": -0.5, "y1": -0.5, "x2": 0.5, "y2": 0.5, "thickness_m": 0.2}],
                "erase_strokes": [],
            },
        )
        bundle = client.get(f"/api/navigation/maps/{mid}/export-bundle?robot_id=r1pro-mock")
        assert bundle.status_code == 200
        with zipfile.ZipFile(io.BytesIO(bundle.content)) as zf:
            names = set(zf.namelist())
            assert f"{mid}/map.png" in names
            assert f"{mid}/map.yaml" in names
            assert f"{mid}/road_network.yaml" in names
            assert f"{mid}/zones.yaml" in names
            assert f"{mid}/waypoints.json" in names
            assert f"{mid}/apply_to_nav2.sh" in names

        # 3. Save live /map snapshot permanently
        saved_live = client.post("/api/robots/r1pro-mock/navigation/save-live-map", json={"name": "现场固化图A"})
        assert saved_live.status_code == 200 and saved_live.json()["ok"] is True
        live_mid = saved_live.json()["map"]["id"]

        # 4. Rename & Delete custom maps; built-in map stays protected
        ren = client.patch(f"/api/navigation/maps/{mid}", json={"name": "实验室改名图"})
        assert ren.status_code == 200 and ren.json()["map"]["name"] == "实验室改名图"
        assert client.delete("/api/navigation/maps/fast_slam_20260914").status_code == 400
        assert client.delete(f"/api/navigation/maps/{mid}").status_code == 200
        assert client.delete(f"/api/navigation/maps/{live_mid}").status_code == 200


def test_step2_deploy_map_safety_guards_mock_ros2_and_pc10_wire_contracts(tmp_path):
    recorded: list[tuple[str, dict[str, Any]]] = []

    class MockPc10DeployHandler(BaseHTTPRequestHandler):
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
                        "feedback": {},
                        "navigation": {"ui_state": "MANUAL", "chassis_vel": {"vx": 0.0, "vy": 0.0, "omega": 0.0}},
                    }
                )
            return self._json({"ok": False}, 404)

        def do_POST(self):
            ln = int(self.headers.get("Content-Length") or 0)
            body = json.loads(self.rfile.read(ln).decode()) if ln > 0 else {}
            recorded.append((self.path, body))
            return self._json({"ok": True, "message": f"handled {self.path}"})

    srv = HTTPServer(("127.0.0.1", 0), MockPc10DeployHandler)
    t = threading.Thread(target=srv.serve_forever, daemon=True)
    t.start()
    base_url = f"http://127.0.0.1:{srv.server_address[1]}"

    try:
        with TestClient(create_app(data_dir=tmp_path)) as client:
            # 1. Mock deploy requires Lease (403) + confirm_stationary (409) + stationary chassis (409)
            assert client.post(
                "/api/robots/r1pro-mock/navigation/deploy-map",
                json={"map_id": "mx_map", "confirm_stationary": True},
            ).status_code == 403
            assert client.post(
                "/api/robots/r1pro-mock/lease/acquire",
                json={"operator_name": "op", "confirm_safety": True},
            ).status_code == 200
            assert client.post(
                "/api/robots/r1pro-mock/navigation/deploy-map",
                json={"map_id": "mx_map", "confirm_stationary": False},
            ).status_code == 409

            # Simulate chassis in motion -> MUST refuse with 409 robot_in_motion!
            mock_conn = client.app.state.ctx.connectors["r1pro-mock"]
            mock_conn._nav.chassis_vel = {"vx": 0.35, "vy": 0.0, "omega": 0.0}
            moving = client.post(
                "/api/robots/r1pro-mock/navigation/deploy-map",
                json={"map_id": "mx_map", "confirm_stationary": True},
            )
            assert moving.status_code == 409
            mock_conn._nav.chassis_vel = {"vx": 0.0, "vy": 0.0, "omega": 0.0}

            dep = client.post(
                "/api/robots/r1pro-mock/navigation/deploy-map",
                json={
                    "map_id": "mx_map",
                    "confirm_stationary": True,
                    "sync_road_network": True,
                    "trigger_relocalize_spin": True,
                },
            )
            assert dep.status_code == 200
            dep_body = dep.json()
            assert dep_body["ok"] is True and dep_body["map_id"] == "mx_map"
            assert any(s["step"] == "localization_spin" and s["ok"] for s in dep_body["steps"])
            assert client.get("/api/robots/r1pro-mock/navigation/map").json()["default_map_id"] == "mx_map"

            # 2. ROS 2 Bridge deploy enqueues /map_server/load_map + /robust_nav/control
            assert client.post(
                "/api/robots/bridges/register",
                json={"id": "r1pro-ros2-test", "connector": "ros2_bridge", "base_url": "ws://127.0.0.1:9090", "readonly_only": False},
            ).status_code == 200
            ros_conn = client.app.state.ctx.connectors["r1pro-ros2-test"]
            ros_calls: list[tuple[str, str, dict[str, Any]]] = []
            ros_conn._connected = True
            ros_conn._enqueue_service_call = lambda s, t, a: ros_calls.append((s, t, a))  # type: ignore[method-assign]
            ros_res = ros_conn.deploy_navigation_map(
                map_id="mx_map",
                map_yaml_path="/tmp/mx_map.yaml",
                remote_map_yaml_path="/home/nvidia/maps/mx_map.yaml",
                road_network_yaml="nodes: []\n",
                zones_yaml="zones: []\n",
                sync_road_network=True,
                trigger_relocalize_spin=False,
            )
            assert ros_res["ok"] is True and ros_res["transport"] == "ros2_bridge"
            services = [s for s, _, _ in ros_calls]
            assert "/map_server/load_map" in services
            assert "/robust_nav/control" in services
            load_call = next(a for s, _, a in ros_calls if s == "/map_server/load_map")
            assert load_call["map_url"] == "/home/nvidia/maps/mx_map.yaml"

            # 3. pc10 R1Pro bridge deploy hits /api/navigation/load_map + clear-global-costmap + spin
            assert client.post(
                "/api/robots/bridges/register",
                json={"id": "pc10-dep", "connector": "r1pro", "base_url": base_url, "readonly_only": False},
            ).status_code == 200
            pc10_conn = client.app.state.ctx.connectors["pc10-dep"]
            assert pc10_conn.refresh_sync() is True
            assert client.post(
                "/api/robots/pc10-dep/lease/acquire",
                json={"operator_name": "op", "confirm_safety": True},
            ).status_code == 200
            pc10_dep = client.post(
                "/api/robots/pc10-dep/navigation/deploy-map",
                json={
                    "map_id": "mx_map",
                    "confirm_stationary": True,
                    "remote_map_yaml_path": "/home/nvidia/maps/mx_map.yaml",
                    "trigger_relocalize_spin": True,
                },
            )
            assert pc10_dep.status_code == 200 and pc10_dep.json()["ok"] is True
            paths = {p for p, _ in recorded}
            assert "/api/navigation/load_map" in paths
            assert "/api/navigation/clear-global-costmap" in paths
            assert "/api/navigation/localization-spin/start" in paths
    finally:
        srv.shutdown()
        srv.server_close()
