"""Tests for full R1 Pro pc10 site snapshot (93 actions + 7 workflows) sync, validation & 3D preview."""

from __future__ import annotations

from fastapi.testclient import TestClient

from motrix_robot_web.app import create_app


def test_sync_r1pro_site_snapshot_imports_validates_and_previews_all_93_actions_and_7_workflows(tmp_path):
    with TestClient(create_app(data_dir=tmp_path)) as client:
        resp = client.post("/api/actions/sync-r1pro-snapshot?robot_id=r1pro-mock")
        assert resp.status_code == 200
        body = resp.json()
        assert body["ok"] is True
        assert body["imported_actions"] == 93
        assert body["imported_workflows"] == 7
        assert body["all_valid"] is True, f"Invalid workflows: {body['validations']}"

        # Verify every single imported joint_targets action uses canonical R1 Pro joint names only
        state = client.get("/api/robots/r1pro-mock/state").json()
        assert state["authority"]["lease_active"] is False  # sync is strictly non-actuating
        valid_joints = {j["name"] for j in state["descriptor"]["joints"]}
        actions = client.get("/api/actions?robot_id=r1pro-mock").json()["actions"]
        r1_imported = [a for a in actions if "r1pro_imported" in (a.get("tags") or [])]
        assert len(r1_imported) == 93
        for a in r1_imported:
            if a["kind"] == "joint_targets":
                for jname in (a["params"].get("targets") or {}):
                    assert jname in valid_joints, f"Unknown joint {jname} in action {a['name']}"

        # Verify ALL 7 imported workflows pass read-only 3D URDF IK / trajectory preview!
        expected_names = {"pickup02_flow", "放下箱子", "demo01", "demo02", "倒液晶", "倒液晶前半部分", "倒液晶02"}
        by_name = {v["name"]: v for v in body["validations"]}
        assert expected_names.issubset(by_name.keys())
        for name in expected_names:
            wf_id = by_name[name]["id"]
            prev = client.post(f"/api/workflows/{wf_id}/preview")
            assert prev.status_code == 200, f"Preview failed for {name}: {prev.text}"
            pdata = prev.json()
            assert pdata["ok"] is True
            assert len(pdata["step_segments"]) == by_name[name]["steps"]

        # Verify dry-run execution of pickup02_flow and 放下箱子 succeeds without Lease
        for name in ("pickup02_flow", "放下箱子"):
            wf_id = by_name[name]["id"]
            run_resp = client.post(f"/api/workflows/{wf_id}/run", json={"dry_run": True})
            assert run_resp.status_code == 200
            assert run_resp.json()["job"]["lease_id"] is None
