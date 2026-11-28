"""Tests for unified Robust-Nav P0+P1 backend APIs in Motphys Robot Web."""

from __future__ import annotations

from fastapi.testclient import TestClient

from motrix_robot_web.app import create_app


def test_road_network_and_zones_crud_and_yaml_export(tmp_path):
    with TestClient(create_app(data_dir=tmp_path)) as client:
        # 1. Save straight + Cubic Bezier road network
        rn_payload = {
            "map_frame": "map",
            "nodes": [
                {"id": 1, "name": "dock", "x": 0.0, "y": 0.0, "z": 0.0, "floor_id": 1, "node_type": "charge"},
                {"id": 2, "name": "corridor_mid", "x": 3.0, "y": 0.2, "z": 0.0, "floor_id": 1, "node_type": "transit"},
                {"id": 3, "name": "station_a", "x": 6.0, "y": -0.6, "z": 0.0, "floor_id": 1, "node_type": "waypoint"},
            ],
            "edges": [
                {
                    "from": 1,
                    "to": 2,
                    "curve_type": "bezier",
                    "cp1": [1.0, 0.45, 0.0],
                    "cp2": [2.0, -0.35, 0.0],
                    "corridor_width_m": 2.0,
                    "max_speed_mps": 0.65,
                },
                {
                    "from": 2,
                    "to": 3,
                    "curve_type": "line",
                    "corridor_width_m": 1.8,
                    "max_speed_mps": 0.55,
                },
            ],
        }
        put_rn = client.put("/api/navigation/road-network/mx_map", json=rn_payload)
        assert put_rn.status_code == 200
        body = put_rn.json()
        assert body["ok"] is True
        assert body["node_count"] == 3
        assert body["edge_count"] == 2
        assert body["road_network"]["edges"][0]["curve_type"] == "bezier"
        assert body["road_network"]["edges"][0]["cp1"] == [1.0, 0.45, 0.0]

        got_rn = client.get("/api/navigation/road-network?map_id=mx_map").json()
        assert got_rn["ok"] is True
        assert len(got_rn["road_network"]["nodes"]) == 3

        # 2. Save Keepout & Speed-Limit zones
        zones_payload = {
            "zones": [
                {
                    "id": "keepout_glass",
                    "name": "玻璃展区禁行",
                    "type": "keepout",
                    "floor_id": 1,
                    "polygon": [[2.2, 1.0], [3.6, 1.0], [3.6, 2.2], [2.2, 2.2]],
                },
                {
                    "id": "slow_door",
                    "name": "电梯口限速区",
                    "type": "speed_limit",
                    "floor_id": 1,
                    "max_speed_mps": 0.28,
                    "polygon": [[0.5, -1.0], [2.5, -1.0], [2.5, 1.0], [0.5, 1.0]],
                },
            ]
        }
        put_z = client.put("/api/navigation/zones/mx_map", json=zones_payload)
        assert put_z.status_code == 200
        assert put_z.json()["zone_count"] == 2

        got_z = client.get("/api/navigation/zones?map_id=mx_map").json()
        assert len(got_z["zones"]) == 2
        assert got_z["zones"][0]["type"] == "keepout"
        assert got_z["zones"][1]["max_speed_mps"] == 0.28

        # 3. Export C++ wire-compatible YAML
        exp = client.get("/api/navigation/export-yaml/mx_map").json()
        assert exp["ok"] is True
        assert "curve_type: bezier" in exp["road_network_yaml"]
        assert "cp1: [1.0000, 0.4500, 0.0000]" in exp["road_network_yaml"]
        assert "type: keepout" in exp["zones_yaml"]
        assert "type: speed_limit" in exp["zones_yaml"]
        assert "max_speed_mps: 0.2800" in exp["zones_yaml"]


def test_load_3d_skeleton_preset_audit_and_corridor_auto_center(tmp_path):
    with TestClient(create_app(data_dir=tmp_path)) as client:
        # Load real 7-floor 2F skeleton from auto_3d_road_network.yaml
        preset = client.post("/api/navigation/road-network/parking_hd_2f/load-preset")
        assert preset.status_code == 200
        pdata = preset.json()
        assert pdata["ok"] is True
        assert len(pdata["road_network"]["nodes"]) >= 5
        assert len(pdata["road_network"]["edges"]) >= 5

        # Audit clearance on real floor_2_hd.png ESDF
        audit = client.post(
            "/api/navigation/road-network/parking_hd_2f/audit",
            json={"warn_clearance_m": 0.50},
        )
        assert audit.status_code == 200
        adata = audit.json()
        assert adata["ok"] is True
        assert adata["esdf_valid"] is True
        assert len(adata["edges"]) == len(pdata["road_network"]["edges"])

        # Deliberately create a grazing Bezier curve against a Keepout zone on mx_map and auto-center it!
        client.put(
            "/api/navigation/zones/mx_map",
            json={
                "zones": [
                    {
                        "id": "z_wall",
                        "name": "模拟障碍区",
                        "type": "keepout",
                        "polygon": [[0.4, -0.35], [1.6, -0.35], [1.6, 0.10], [0.4, 0.10]],
                    }
                ]
            },
        )
        grazing_rn = {
            "map_frame": "map",
            "nodes": [
                {"id": 1, "name": "a", "x": 0.0, "y": -0.1, "z": 0.0},
                {"id": 2, "name": "b", "x": 2.0, "y": -0.1, "z": 0.0},
            ],
            "edges": [
                {
                    "from": 1,
                    "to": 2,
                    "curve_type": "bezier",
                    "cp1": [0.7, -0.1, 0.0],
                    "cp2": [1.3, -0.1, 0.0],
                }
            ],
        }
        pre = client.post("/api/navigation/road-network/mx_map/audit", json=grazing_rn).json()
        assert pre["grazing_edges"] == 1
        assert pre["edges"][0]["min_clearance_m"] < 0.25

        centered = client.post(
            "/api/navigation/road-network/mx_map/auto-center",
            json={**grazing_rn, "target_clearance_m": 0.75},
        ).json()
        assert centered["ok"] is True
        assert centered["adjusted_edges"] == 1
        assert centered["details"][0]["after_m"] > centered["details"][0]["before_m"] + 0.15


def test_robust_config_enforces_lease_and_sim_preview_stays_readonly(tmp_path):
    with TestClient(create_app(data_dir=tmp_path)) as client:
        # 1. Changing live controller/routing config without lease MUST fail 403
        no_lease = client.post(
            "/api/robots/r1pro-mock/navigation/robust-config",
            json={"controller_type": "mpc", "routing_mode": "ROADMAP_STRICT"},
        )
        assert no_lease.status_code == 403

        # 2. Read-only P0+P1 closed-loop simulation works WITHOUT lease
        client.post("/api/navigation/road-network/fast_slam_20260914/load-preset")
        client.put(
            "/api/navigation/zones/fast_slam_20260914",
            json={
                "zones": [
                    {
                        "id": "slow_mid",
                        "name": "走廊限速",
                        "type": "speed_limit",
                        "max_speed_mps": 0.30,
                        "polygon": [[1.5, -12.0], [7.5, -12.0], [7.5, -7.5], [1.5, -7.5]],
                    }
                ]
            },
        )
        sim = client.post(
            "/api/robots/r1pro-mock/navigation/robust-sim",
            json={
                "map_id": "fast_slam_20260914",
                "controller_type": "mppi",
                "routing_mode": "ROADMAP_HYBRID",
                "predictive_cbf": True,
                "with_oncoming_pedestrian": True,
            },
        )
        assert sim.status_code == 200
        sdata = sim.json()
        assert sdata["ok"] is True
        assert len(sdata["trajectory"]) >= 10
        assert len(sdata["mppi_rollout"]) >= 5
        assert len(sdata["tracked_obstacles"]) == 1
        assert sdata["metrics"]["keepout_intrusions"] == 0
        assert sdata["metrics"]["max_speed_in_slow_zone_mps"] is not None
        assert sdata["metrics"]["max_speed_in_slow_zone_mps"] <= 0.305

        # Sim preview must NEVER acquire lease
        state = client.get("/api/robots/r1pro-mock/state").json()
        assert state["authority"]["lease_active"] is False

        # Non-navigation robots reject sim preview cleanly
        bad_robot = client.post("/api/robots/piper-dual-mock/navigation/robust-sim", json={})
        assert bad_robot.status_code == 400

        # 3. Acquire lease -> live robust-config succeeds and updates telemetry state
        acq = client.post(
            "/api/robots/r1pro-mock/lease/acquire",
            json={"operator_name": "op-nav", "confirm_safety": True},
        )
        assert acq.status_code == 200
        ok_cfg = client.post(
            "/api/robots/r1pro-mock/navigation/robust-config",
            json={
                "controller_type": "mpc",
                "routing_mode": "ROADMAP_STRICT",
                "predictive_dynamic_cbf": True,
                "recovery_enabled": True,
            },
        )
        assert ok_cfg.status_code == 200
        st2 = client.get("/api/robots/r1pro-mock/state").json()
        nav = st2["observation"]["navigation"]
        assert nav["controller_type"] == "mpc"
        assert nav["routing_mode"] == "ROADMAP_STRICT"
        assert nav["predictive_dynamic_cbf"] is True
        assert nav["recovery_enabled"] is True
        # Default v1.1 recommended preset is active
        assert nav["enhancement_preset"] == "recommended_v1.1"
        assert nav["stage1_quad_esdf"] is True
        assert nav["stage2_lookahead_mpc"] is False
        assert nav["stage3_rog_frontend"] is True
        assert nav["stage4a_adaptive_wheel"] is True
        assert nav["stage4b_subscan_batch"] is False

        # 4. Live A/B switching: baseline_v1.0 -> agile_all4_v1.1 -> custom override
        r_base = client.post(
            "/api/robots/r1pro-mock/navigation/robust-config",
            json={"enhancement_preset": "baseline_v1.0"},
        )
        assert r_base.status_code == 200
        bdata = r_base.json()
        assert bdata["enhancement_preset"] == "baseline_v1.0"
        assert bdata["stage1_quad_esdf"] is False
        assert bdata["stage3_rog_frontend"] is False
        assert bdata["stage4a_adaptive_wheel"] is False

        r_all = client.post(
            "/api/robots/r1pro-mock/navigation/robust-config",
            json={"enhancement_preset": "agile_all4_v1.1", "subscan_batch_count": 4},
        )
        assert r_all.status_code == 200
        adata = r_all.json()
        assert adata["enhancement_preset"] == "agile_all4_v1.1"
        assert adata["stage2_lookahead_mpc"] is True
        assert adata["stage4b_subscan_batch"] is True
        assert adata["subscan_batch_count"] == 4

        r_custom = client.post(
            "/api/robots/r1pro-mock/navigation/robust-config",
            json={"stage2_lookahead_mpc": False, "stage4b_subscan_batch": True},
        )
        assert r_custom.status_code == 200
        cdata = r_custom.json()
        assert cdata["enhancement_preset"] == "custom"
        assert cdata["stage1_quad_esdf"] is True
        assert cdata["stage2_lookahead_mpc"] is False
        assert cdata["stage4b_subscan_batch"] is True
