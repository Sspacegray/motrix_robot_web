"""Contract tests for MotrixSim 1.0 simulated mapping (Mode A live LIO pipeline + Mode B ROS 2 .db3 recording)."""
from __future__ import annotations

import json
import math
import sqlite3
import struct
from pathlib import Path

from fastapi.testclient import TestClient

from motrix_robot_web.app import create_app
from motrix_robot_web.bag_slam import BagSlamEngine, _decode_odom_or_pose, _decode_pointcloud2_local
from motrix_robot_web.map_registry import MapRegistry
from motrix_robot_web.ros2_db3_writer import Ros2Db3Writer, encode_imu, encode_odometry, encode_pointcloud2

REPO_ROOT = Path(__file__).resolve().parents[1]


def _engine(tmp_path: Path) -> BagSlamEngine:
    data_dir = tmp_path / "data"
    data_dir.mkdir(parents=True, exist_ok=True)
    return BagSlamEngine(REPO_ROOT / "frontend", data_dir, MapRegistry(REPO_ROOT / "frontend", data_dir))


def _write_sim_bag(path: Path, n_scans: int = 6) -> None:
    rec = Ros2Db3Writer(path)
    rec.add_topic("/sim/lidar_points", "sensor_msgs/msg/PointCloud2")
    rec.add_topic("/sim/imu", "sensor_msgs/msg/Imu")
    rec.add_topic("/sim/ground_truth", "nav_msgs/msg/Odometry")
    for k in range(n_scans):
        t = 0.1 * k
        for j in range(20):
            ti = t + j * 0.005
            rec.write("/sim/imu", ti, encode_imu(ti, "sim_mid360", (0.0, 0.0, 0.01), (0.0, 0.0, 9.81)))
        rows = bytearray()
        n = 0
        for a in range(0, 360, 4):
            ang = math.radians(a)
            rows.extend(struct.pack("<5f", 4.0 * math.cos(ang), 4.0 * math.sin(ang), 0.3, 100.0, 0.0))
            n += 1
        rec.write("/sim/lidar_points", t, encode_pointcloud2(t, "sim_mid360", bytes(rows), n))
        yaw = 0.05 * k
        rec.write(
            "/sim/ground_truth",
            t,
            encode_odometry(t, "world", "base_link", (0.2 * k, 0.0, 0.0), (0.0, 0.0, math.sin(yaw / 2), math.cos(yaw / 2))),
        )
    rec.close()


def test_ros2_db3_writer_produces_standard_rosbag2_sqlite(tmp_path: Path) -> None:
    bag = tmp_path / "sim.db3"
    _write_sim_bag(bag)
    con = sqlite3.connect(str(bag))
    topics = {r[1]: r[2] for r in con.execute("SELECT id, name, type FROM topics")}
    assert topics == {
        "/sim/lidar_points": "sensor_msgs/msg/PointCloud2",
        "/sim/imu": "sensor_msgs/msg/Imu",
        "/sim/ground_truth": "nav_msgs/msg/Odometry",
    }
    counts = dict(con.execute("SELECT t.name, COUNT(*) FROM messages m JOIN topics t ON t.id=m.topic_id GROUP BY t.name"))
    assert counts["/sim/lidar_points"] == 6 and counts["/sim/imu"] == 120 and counts["/sim/ground_truth"] == 6
    assert con.execute("SELECT serialization_format FROM topics LIMIT 1").fetchone()[0] == "cdr"
    # Timestamps are nanoseconds and monotonically indexed
    ts = [r[0] for r in con.execute("SELECT timestamp FROM messages ORDER BY timestamp")]
    assert ts[0] == 0 and ts[-1] == int(round(0.595 * 1e9))
    pc_blob = con.execute(
        "SELECT data FROM messages m JOIN topics t ON t.id=m.topic_id WHERE t.name='/sim/lidar_points' ORDER BY timestamp LIMIT 1 OFFSET 2"
    ).fetchone()[0]
    odom_blob = con.execute(
        "SELECT data FROM messages m JOIN topics t ON t.id=m.topic_id WHERE t.name='/sim/ground_truth' ORDER BY timestamp LIMIT 1 OFFSET 3"
    ).fetchone()[0]
    con.close()

    # The backend's own CDR decoders (same layout as robust_lio_bag_runner) read our messages back exactly
    dec = _decode_pointcloud2_local(bytes(pc_blob))
    assert dec is not None
    t_s, pts = dec
    assert abs(t_s - 0.2) < 1e-6 and len(pts) == 90
    assert all(abs(math.hypot(p[0], p[1]) - 4.0) < 1e-4 for p in pts)
    od = _decode_odom_or_pose(bytes(odom_blob), is_odom=True)
    assert od is not None
    assert abs(od[1] - 0.6) < 1e-9 and abs(od[3] - 0.15) < 1e-9


def test_recorded_sim_bag_is_replayable_and_auto_matches_sim_profile(tmp_path: Path) -> None:
    eng = _engine(tmp_path)
    bag = eng.bags_dir / "motrixsim_office_test.db3"
    _write_sim_bag(bag)
    assert eng._db3_has_lidar_and_imu(bag)
    profiles = {p["name"]: p for p in eng.list_profiles()}
    assert "motrixsim_r1pro_mid360.yaml" in profiles
    assert profiles["motrixsim_r1pro_mid360.yaml"]["lidar_topic"] == "/sim/lidar_points"
    # Topic-based auto-match picks the simulated profile (external YAML, no hardcoded extrinsics)
    assert eng._auto_select_profile_for_db3(bag, "auto").endswith("motrixsim_r1pro_mid360.yaml")
    info = eng.inspect_source(str(bag), "auto")
    kinds = {s["topic"]: s["kind"] for s in info.get("sensors", [])}
    assert kinds.get("/sim/lidar_points") == "lidar" and kinds.get("/sim/imu") == "imu"
    assert any(s["name"] == bag.name for s in eng.list_sources())


def test_sim_scene_listing_reports_unavailable_environment(tmp_path: Path, monkeypatch) -> None:
    monkeypatch.setenv("MOTRIXSIM_PYTHON", str(tmp_path / "no_such_python"))
    monkeypatch.setenv("MOTRIXSIM_LAB_ROOT", str(tmp_path / "no_lab"))
    eng = _engine(tmp_path)
    info = eng.list_sim_scenes(force=True)
    assert info["ok"] is True and info["available"] is False
    assert "MotrixSim 1.0" in info["reason"]
    ids = [s["id"] for s in info["scenes"]]
    assert ids[:2] == ["office_0914", "office_0918"] and {"nvidia_factory", "parking_2f", "parking_1f"} <= set(ids)
    assert all(s["available"] is False for s in info["scenes"])
    assert info["profile"].endswith("config/slam_profiles/motrixsim_r1pro_mid360.yaml")
    try:
        eng.start_sim("office_0914")
    except ValueError as exc:
        assert "不可用" in str(exc)
    else:  # pragma: no cover
        raise AssertionError("start_sim must refuse when MotrixSim 1.0 is unavailable")


def test_sim_teleop_takeover_and_graceful_finish_write_control_file(tmp_path: Path) -> None:
    eng = _engine(tmp_path)
    try:
        eng.sim_teleop(0.3, 0.0, 0.0)
    except ValueError:
        pass
    else:  # pragma: no cover
        raise AssertionError("teleop must be rejected when no simulation is running")

    run_dir = tmp_path / "run"
    run_dir.mkdir()
    eng._engine_mode = "motrixsim_lio"
    eng._state = "running"
    eng._lio_out_dir = run_dir
    eng._sim_ctrl = {"drive_mode": "auto", "teleop": {}, "auto_finish": True}

    res = eng.sim_teleop(0.4, 0.1, -0.2)
    assert res["takeover"] is True and res["drive_mode"] == "manual"
    ctrl = json.loads((run_dir / "control.json").read_text())
    assert ctrl["drive_mode"] == "manual" and ctrl["stop"] is False
    assert abs(ctrl["teleop"]["vx"] - 0.4) < 1e-9 and ctrl["teleop"]["ts"] > 0
    # Clamped to safe simulated chassis limits
    eng.sim_teleop(5.0, -5.0, 9.0)
    ctrl = json.loads((run_dir / "control.json").read_text())
    assert ctrl["teleop"]["vx"] == 0.8 and ctrl["teleop"]["vy"] == -0.5 and ctrl["teleop"]["wz"] == 1.0

    st = eng.sim_set_drive_mode("auto")
    assert st["engine"] == "motrixsim_lio"
    assert json.loads((run_dir / "control.json").read_text())["drive_mode"] == "auto"

    # Normal stop == "finish mapping": signal the stream, keep processes alive for final PGO export
    st = eng.stop()
    assert st["state"] == "finalizing"
    assert json.loads((run_dir / "control.json").read_text())["stop"] is True


def test_sim_status_ingest_exposes_gt_ate_and_overlays(tmp_path: Path) -> None:
    eng = _engine(tmp_path)
    run_dir = tmp_path / "run"
    run_dir.mkdir()
    eng._engine_mode = "motrixsim_lio"
    eng._state = "running"
    eng._lio_out_dir = run_dir
    (run_dir / "sim_status.json").write_text(json.dumps({
        "state": "running", "scene": "office_0914", "phase": "exploring", "drive_mode": "auto",
        "sim_time_s": 12.5, "rt_factor": 2.1, "goal": [3.0, -1.0], "frontiers": 4, "explored_m2": 210.0,
        "gt_trajectory": [[0, 0], [0.5, 0.1], [1.0, 0.2]], "plan_path": [[1.0, 0.2], [3.0, -1.0]],
        "db3": {"path": str(tmp_path / "x.db3"), "messages": 100, "size_mb": 1.0},
    }))
    (run_dir / "live_status.json").write_text(json.dumps({
        "state": "running", "frames_done": 120, "frames_total": 9000, "keyframes": 12, "loops": 0,
        "points_accumulated": 0, "source_kind": "stream", "gt_samples": 100, "gt_ate_mean_m": 0.05,
        "gt_ate_rmse_m": 0.07, "gt_ate_max_m": 0.12, "gt_err_cur_m": 0.06, "gt_final_rmse_m": -1.0,
        "gt_final_max_m": -1.0, "config_profile": "motrixsim_r1pro_mid360.yaml",
    }))
    eng._ingest_sim_status(run_dir)
    eng._ingest_lio_artifacts(run_dir)
    st = eng.status()
    assert st["state"] == "running" and st["sim"]["phase"] == "exploring"
    assert st["gt_ate"]["rmse_m"] == 0.07 and st["gt_ate"]["final_rmse_m"] is None
    assert "gt_trajectory" not in st["sim"]  # heavy overlays only travel with the live cloud payload
    cloud = eng.get_live_cloud()
    assert cloud["gt_trajectory"][-1] == [1.0, 0.2, 0.0] and cloud["sim_goal"] == [3.0, -1.0]
    # Paused sim must not be flipped back to running by a stale runner status file
    eng._state = "paused"
    eng._ingest_lio_artifacts(run_dir)
    assert eng.status()["state"] == "paused"


def test_sim_slam_render_control_and_frame_serving(tmp_path: Path) -> None:
    eng = _engine(tmp_path)
    assert eng.get_sim_render_jpeg() == b""
    run_dir = tmp_path / "run"
    run_dir.mkdir()
    eng._engine_mode = "motrixsim_lio"
    eng._state = "running"
    eng._lio_out_dir = run_dir
    eng._sim_ctrl = {"drive_mode": "auto", "teleop": {}, "auto_finish": True, "render_enabled": True, "render_cam": "follow"}

    st = eng.sim_set_render(enabled=False, camera="front")
    assert st["sim"]["render_enabled"] is False and st["sim"]["render_cam"] == "front"
    st = eng.sim_set_render(fps=99)
    assert st["sim"]["render_fps"] == 30.0
    assert json.loads((run_dir / "control.json").read_text())["render_fps"] == 30.0
    st = eng.sim_set_render(fps=0.5)
    assert st["sim"]["render_fps"] == 2.0
    ctrl = json.loads((run_dir / "control.json").read_text())
    assert ctrl["render_enabled"] is False and ctrl["render_cam"] == "front"

    (run_dir / "render.jpg").write_bytes(b"\xff\xd8\xff\xe0fakejpg")
    jpg, etag, nm = eng.get_sim_render_frame()
    assert jpg.startswith(b"\xff\xd8\xff") and etag and nm is False
    jpg2, etag2, nm2 = eng.get_sim_render_frame(etag)
    assert jpg2 == b"" and etag2 == etag and nm2 is True


def test_sim_slam_http_routes(tmp_path: Path, monkeypatch) -> None:
    monkeypatch.setenv("MOTRIXSIM_PYTHON", str(tmp_path / "no_such_python"))
    app = create_app(data_dir=tmp_path / "data")
    with TestClient(app) as client:
        r = client.get("/api/navigation/sim-slam/scenes?refresh=true")
        assert r.status_code == 200 and r.json()["available"] is False
        r = client.post("/api/navigation/sim-slam/start", json={"scene": "office_0914"})
        assert r.status_code == 400
        r = client.post("/api/navigation/sim-slam/teleop", json={"vx": 0.2})
        assert r.status_code == 409
        r = client.post("/api/navigation/sim-slam/render", json={"camera": "top"})
        assert r.status_code == 409
        r = client.get("/api/navigation/sim-slam/render.jpg")
        assert r.status_code == 404
        r = client.post("/api/navigation/bag-slam/stop", json={"hard": True})
        assert r.status_code == 200 and r.json()["state"] == "idle"


def test_motrixsim_lidar_layout_parser_handles_v1_4float_and_legacy_3float() -> None:
    import importlib.util

    spec = importlib.util.spec_from_file_location("motrixsim_slam_sim_worker", REPO_ROOT / "scripts" / "motrixsim_slam_sim_worker.py")
    assert spec and spec.loader
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)

    ref = (-0.6, -4.3, 0.3)
    # MotrixSim 1.0 layout: [dist, wx, wy, wz] with total float count divisible by BOTH 3 and 4 (60*4 = 240)
    v1_flat: list[float] = [0.0, 0.0, 0.0, 0.0]  # first ray invalid/miss
    v0_flat: list[float] = []
    for k in range(60):
        ang = 2.0 * math.pi * k / 60.0
        wx = ref[0] + 5.0 * math.cos(ang)
        wy = ref[1] + 5.0 * math.sin(ang)
        wz = 0.8
        v0_flat.extend((wx, wy, wz))
        if k > 0:
            dist = math.sqrt((wx - ref[0]) ** 2 + (wy - ref[1]) ** 2 + (wz - ref[2]) ** 2)
            v1_flat.extend((dist, wx, wy, wz))

    pts1, s4_1 = mod.parse_lidar_world_pts(v1_flat, ref)
    assert s4_1 is True and len(pts1) == 59
    assert max(abs(float(p[2]) - 0.8) for p in pts1) < 1e-6

    # Legacy MotrixSim 0.10.x layout: [wx, wy, wz] (60*3 = 180, also divisible by 4!)
    pts0, s4_0 = mod.parse_lidar_world_pts(v0_flat, ref)
    assert s4_0 is False and len(pts0) == 60
    assert max(abs(float(p[2]) - 0.8) for p in pts0) < 1e-6


def test_sim_profile_and_runner_wire_strict_loop_closure_gates() -> None:
    yaml_txt = (REPO_ROOT / "config" / "slam_profiles" / "motrixsim_r1pro_mid360.yaml").read_text(encoding="utf-8")
    cpp_txt = (REPO_ROOT / "scripts" / "robust_lio_bag_runner.cpp").read_text(encoding="utf-8")
    required_keys = (
        "loop_search_radius_m",
        "sc_dist_thresh",
        "loop_max_abs_xy_correction_m",
        "loop_max_correction_frac_of_path",
        "loop_max_icp_shift_from_guess_m",
        "loop_max_icp_yaw_from_guess_deg",
        "loop_max_rmse_m",
        "loop_reciprocal_trans_tol_m",
        "loop_reciprocal_yaw_tol_deg",
        "pgo_max_loop_edge_residual_m",
        "pgo_max_odom_residual_rms_m",
    )
    vals: dict[str, float] = {}
    for line in yaml_txt.splitlines():
        s = line.split("#", 1)[0].strip()
        if ":" in s:
            k, v = s.split(":", 1)
            try:
                vals[k.strip()] = float(v.strip())
            except ValueError:
                pass
    for key in required_keys:
        assert key in vals, f"missing {key} in motrixsim_r1pro_mid360.yaml"
        assert f'"{key}"' in cpp_txt, f"missing YAML wiring for {key} in robust_lio_bag_runner.cpp"
    assert vals["loop_max_abs_xy_correction_m"] <= 2.0
    assert vals["loop_search_radius_m"] <= 4.5
