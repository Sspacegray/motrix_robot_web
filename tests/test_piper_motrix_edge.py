"""Comprehensive Piper <-> motrix-edge (/v1) contract, safety & stability tests.

Covers the EXACT `motrix-loop/motrix-edge` wire protocol:
  1. GET /v1/health (status="ok", identity.X-Motrix-Edge-Id, robot, adapters.policies)
  2. GET /v1/adapters/current (14D dual-arm AND 7D single right-arm enabled_arms=['right'])
  3. Console-authoritative Lease lifecycle: POST /v1/leases -> :renew (strictly monotonic version) -> :revoke
  4. GET /v1/preview (requires X-Lease-Id; nested observation.{qpos,action,pose,images,arms})
  5. POST /v1/commands (CommandRequest: command_id, lease_id, capability, params)
     - robot/execute (comma-separated qpos string, 14D & 7D)
     - robot/reset, robot/teleop, robot/estop (READY->ERROR), node/reset (ERROR->READY)
  6. /v1/infers* full session lifecycle (enter -> connect -> prompt -> rtc -> rollout -> stop -> exit)
  7. /v1/captures* full session lifecycle (enter -> sync -> episode/start -> episode/end -> exit)
  8. POST /v1/webrtc/offer (requires X-Lease-Id)
  9. Stability & Chaos:
     - 409 Lease conflict rollback (fail-closed)
     - Edge restart mid-lease (409/410 auto-detection drops local gate cleanly)
     - 50-cycle joint execute + heartbeat stress loop without leaks or version drift
     - Honest remote_stop_confirmed reporting when no Edge lease is held
"""

from __future__ import annotations

import json
import threading
import urllib.parse
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from typing import Any

from fastapi.testclient import TestClient

from motrix_robot_web.app import create_app
from motrix_robot_web.connectors.edge import EdgeConnector


def _start_strict_motrix_edge_server(enabled_arms: list[str] | None = None):
    arms = list(enabled_arms or ["left", "right"])
    dim = 7 * len(arms)
    state: dict[str, Any] = {
        "edge_id": "edge-piper-01",
        "node_state": "READY",
        "session_type": None,
        "arms": arms,
        "dim": dim,
        "qpos": [0.0] * dim,
        "lease": None,  # {"lease_id", "lease_version", "holder", "expires_at", "state"}
        "infer": {
            "connected": False,
            "warmed_up": False,
            "continuous": False,
            "policy": None,
            "prompt": "",
            "rtc": {"enabled": True, "action_horizon": 25},
        },
        "capture_running": False,
        "capture_meta": {},
        "commands": [],
        "requests": [],
    }
    lock = threading.Lock()

    class StrictMotrixEdgeHandler(BaseHTTPRequestHandler):
        def log_message(self, fmt, *args):
            return

        def _json(self, payload: dict[str, Any], code: int = 200):
            raw = json.dumps(payload).encode("utf-8")
            self.send_response(code)
            self.send_header("Content-Type", "application/json")
            self.send_header("Content-Length", str(len(raw)))
            self.end_headers()
            self.wfile.write(raw)

        def _require_lease(self, lease_id: str | None) -> tuple[bool, int, str]:
            cur = state["lease"]
            if cur is None or cur["state"] != "active":
                return False, 409, "lease_required: no active lease"
            if not lease_id:
                return False, 409, "lease_required: missing lease_id"
            if lease_id != cur["lease_id"]:
                return False, 403, "forbidden: lease_id mismatch"
            return True, 200, ""

        def do_GET(self):
            parsed = urllib.parse.urlparse(self.path)
            path = parsed.path
            with lock:
                state["requests"].append(("GET", path))
                if path == "/v1/health":
                    return self._json(
                        {
                            "status": "ok",
                            "version": "0.4.2",
                            "identity": {"X-Motrix-Edge-Id": state["edge_id"]},
                            "robot": {"name": "dual_piper", "type": "dual_piper"},
                            "adapters": {
                                "robots": [{"name": "dual_piper", "type": "dual_piper"}],
                                "policies": [
                                    {
                                        "type": "openpi",
                                        "class": "OpenPIClient",
                                        "module": "motrix_edge.policy.openpi",
                                        "config_items": [{"key": "host"}, {"key": "port"}, {"key": "prompt"}],
                                    }
                                ],
                            },
                        }
                    )
                if path == "/v1/adapters/current":
                    return self._json(
                        {
                            "adapter": {"name": "dual_piper", "type": "dual_piper"},
                            "enabled": {
                                "arms": {"left": "left" in state["arms"], "right": "right" in state["arms"]},
                                "cameras": {
                                    "cam_head": True,
                                    "cam_left_wrist": "left" in state["arms"],
                                    "cam_right_wrist": "right" in state["arms"],
                                },
                            },
                            "action_dim": state["dim"],
                            "home_qpos": [0.0] * state["dim"],
                        }
                    )
                if path == "/v1/leases":
                    return self._json({"lease": state["lease"], "leasable": state["lease"] is None})
                if path == "/v1/infers":
                    return self._json(
                        {
                            "node_state": state["node_state"],
                            "session_type": state["session_type"],
                            "state": "RUNNING" if state["infer"]["continuous"] else "READY",
                            "policy": state["infer"]["policy"],
                            "connected": state["infer"]["connected"],
                            "warmed_up": state["infer"]["warmed_up"],
                            "continuous": state["infer"]["continuous"],
                            "prompt": state["infer"]["prompt"],
                            "rtc": state["infer"]["rtc"],
                            "capture_status": {"running": state["capture_running"]},
                        }
                    )
                if path == "/v1/captures":
                    return self._json(
                        {
                            "node_state": state["node_state"],
                            "session_type": state["session_type"],
                            "capture_status": {"running": state["capture_running"], "meta": state["capture_meta"]},
                        }
                    )
                if path == "/v1/preview":
                    ok, code, err = self._require_lease(self.headers.get("X-Lease-Id"))
                    if not ok:
                        return self._json({"detail": err}, code)
                    return self._json(
                        {
                            "state": "ACTIVE" if state["session_type"] else "INIT",
                            "adapter": {"name": "dual_piper", "type": "dual_piper"},
                            "observation": {
                                "qpos": list(state["qpos"]),
                                "action": list(state["qpos"]),
                                "pose": [0.31, -0.18, 0.42, 0.0, 0.5, 0.1] * len(state["arms"]),
                                "images": ["cam_head", "cam_left_wrist", "cam_right_wrist"],
                                "arms": list(state["arms"]),
                            },
                        }
                    )
                return self._json({"detail": f"not found: {path}"}, 404)

        def do_POST(self):
            parsed = urllib.parse.urlparse(self.path)
            path = parsed.path
            length = int(self.headers.get("Content-Length") or 0)
            body = json.loads(self.rfile.read(length).decode("utf-8")) if length > 0 else {}
            with lock:
                state["requests"].append(("POST", path))
                # ---- Leases ----
                if path == "/v1/leases":
                    for req_k in ("lease_id", "edge_id", "holder_subject_id", "purpose", "expires_at", "lease_version"):
                        if req_k not in body:
                            return self._json({"detail": f"missing {req_k}"}, 422)
                    if state["lease"] is not None and state["lease"]["state"] == "active":
                        return self._json({"detail": "active lease already exists"}, 409)
                    state["lease"] = {
                        "lease_id": body["lease_id"],
                        "edge_id": body["edge_id"],
                        "holder_subject_id": body["holder_subject_id"],
                        "purpose": body["purpose"],
                        "state": "active",
                        "expires_at": body["expires_at"],
                        "lease_version": int(body["lease_version"]),
                    }
                    return self._json({"status": "accepted", "lease": state["lease"]})

                if path.startswith("/v1/leases/") and path.endswith(":renew"):
                    lid = path[len("/v1/leases/") : -len(":renew")]
                    cur = state["lease"]
                    if cur is None or cur["lease_id"] != lid or cur["state"] != "active":
                        return self._json({"detail": "lease not active"}, 410)
                    new_v = int(body.get("lease_version", 0))
                    if new_v <= cur["lease_version"]:
                        return self._json({"detail": "lease_version rollback"}, 409)
                    cur["lease_version"] = new_v
                    cur["expires_at"] = body["expires_at"]
                    return self._json({"status": "accepted", "lease_id": lid, "lease_version": new_v, "state": "active"})

                if path.startswith("/v1/leases/") and path.endswith(":revoke"):
                    lid = path[len("/v1/leases/") : -len(":revoke")]
                    cur = state["lease"]
                    if cur is None or cur["lease_id"] != lid:
                        return self._json({"detail": "lease not found"}, 404)
                    cur["state"] = "revoked"
                    state["lease"] = None
                    return self._json({"status": "accepted", "lease_id": lid, "state": "revoked"})

                # ---- Commands ----
                if path == "/v1/commands":
                    if "command_id" not in body or "capability" not in body:
                        return self._json({"detail": "CommandRequest requires command_id and capability"}, 422)
                    ok, code, err = self._require_lease(body.get("lease_id"))
                    if not ok:
                        return self._json({"detail": err}, code)
                    cap = body["capability"]
                    params = body.get("params") or {}
                    state["commands"].append((cap, params))
                    if cap == "robot/estop":
                        state["node_state"] = "ERROR"
                        state["infer"]["continuous"] = False
                        state["capture_running"] = False
                        return self._json({"command_id": body["command_id"], "status": "accepted", "executed": cap})
                    if cap == "node/reset":
                        state["node_state"] = "READY"
                        return self._json({"command_id": body["command_id"], "status": "ok", "executed": cap, "data": {"node_state": "READY"}})
                    if cap == "robot/reset":
                        state["qpos"] = [0.0] * state["dim"]
                        return self._json({"command_id": body["command_id"], "status": "ok", "executed": cap})
                    if cap == "robot/execute":
                        raw_q = params.get("qpos")
                        if not isinstance(raw_q, str):
                            return self._json({"command_id": body["command_id"], "status": "rejected", "error": "qpos must be comma string", "code": "invalid_argument"})
                        vals = [float(x) for x in raw_q.split(",") if x.strip()]
                        if len(vals) != state["dim"]:
                            return self._json({"command_id": body["command_id"], "status": "rejected", "error": f"expected {state['dim']}D, got {len(vals)}D", "code": "invalid_argument"})
                        state["qpos"] = vals
                        return self._json({"command_id": body["command_id"], "status": "ok", "executed": cap, "data": {"action": vals}})
                    if cap == "robot/teleop":
                        return self._json({"command_id": body["command_id"], "status": "ok", "executed": cap, "data": {"teleop": bool(params.get("enabled"))}})
                    if cap == "capture/episode/start":
                        state["capture_running"] = True
                        return self._json({"command_id": body["command_id"], "status": "ok", "executed": cap})
                    if cap == "capture/episode/end":
                        state["capture_running"] = False
                        return self._json({"command_id": body["command_id"], "status": "ok", "executed": cap})
                    return self._json({"detail": f"unknown capability {cap}"}, 404)

                # ---- Infers / Captures / WebRTC (all require X-Lease-Id) ----
                ok, code, err = self._require_lease(self.headers.get("X-Lease-Id"))
                if not ok:
                    return self._json({"detail": err}, code)
                if path == "/v1/infers":
                    state["node_state"] = "ACTIVE"
                    state["session_type"] = "infer"
                    state["infer"]["policy"] = body.get("policy_type") or "openpi"
                    return self._json({"status": "accepted", "session": "infer"})
                if path == "/v1/infers/connect":
                    state["infer"]["connected"] = True
                    state["infer"]["warmed_up"] = True
                    return self._json({"status": "warmed_up"})
                if path == "/v1/infers/prompt":
                    state["infer"]["prompt"] = str(body.get("prompt") or "")
                    return self._json({"status": "ok", "prompt": state["infer"]["prompt"]})
                if path == "/v1/infers/rtc":
                    state["infer"]["rtc"].update(body)
                    return self._json({"status": "ok", "rtc": state["infer"]["rtc"]})
                if path == "/v1/infers/rollout":
                    mode = body.get("mode") or "single"
                    state["infer"]["continuous"] = mode == "continuous"
                    return self._json({"status": "started", "mode": mode})
                if path == "/v1/infers/rollout/stop":
                    state["infer"]["continuous"] = False
                    return self._json({"status": "ok"})
                if path == "/v1/captures":
                    state["node_state"] = "ACTIVE"
                    state["session_type"] = "capture"
                    return self._json({"status": "accepted", "session": "capture"})
                if path == "/v1/captures/sync":
                    state["capture_meta"] = body.get("meta") or {}
                    return self._json({"status": "ok"})
                if path == "/v1/webrtc/offer":
                    return self._json({"sdp": f"v=0\r\nanswer-for:{body.get('sdp', '')[:16]}", "type": "answer"})
                return self._json({"detail": f"unknown post {path}"}, 404)

        def do_DELETE(self):
            parsed = urllib.parse.urlparse(self.path)
            qs = urllib.parse.parse_qs(parsed.query)
            lease_id = (qs.get("lease_id") or [None])[0]
            with lock:
                state["requests"].append(("DELETE", parsed.path))
                ok, code, err = self._require_lease(lease_id)
                if not ok:
                    return self._json({"detail": err}, code)
                if parsed.path in ("/v1/infers", "/v1/captures"):
                    state["session_type"] = None
                    state["node_state"] = "READY"
                    state["infer"]["continuous"] = False
                    state["capture_running"] = False
                    return self._json({"status": "ok", "node_state": "READY"})
                return self._json({"detail": "not found"}, 404)

    srv = ThreadingHTTPServer(("127.0.0.1", 0), StrictMotrixEdgeHandler)
    port = srv.server_address[1]
    t = threading.Thread(target=srv.serve_forever, daemon=True)
    t.start()
    return srv, f"http://127.0.0.1:{port}", state


def test_piper_dual_14d_full_motrix_edge_lifecycle_and_stress(tmp_path):
    srv, base_url, edge_state = _start_strict_motrix_edge_server(enabled_arms=["left", "right"])
    try:
        cfg_file = tmp_path / "piper_edge.yaml"
        cfg_file.write_text(
            f"""
robots:
  - id: piper-edge-01
    name: "Piper Dual-Arm (Motrix Edge)"
    robot_type: piper_dual
    connector: edge
    edge_mode: auto
    base_url: "{base_url}"
    readonly_only: false
""",
            encoding="utf-8",
        )
        with TestClient(create_app(data_dir=tmp_path, config_path=cfg_file)) as client:
            # 1. Read-only probe detects real motrix_edge, edge_id, 14D dual_piper & policies
            probe = client.post("/api/robots/edge/probe", json={"base_url": base_url}).json()
            assert probe["ok"] is True
            assert probe["edge_mode"] == "motrix_edge"
            assert probe["edge_id"] == "edge-piper-01"
            assert probe["ready"] is True
            assert probe["adapter_current"]["action_dim"] == 14
            assert probe["policies"][0]["type"] == "openpi"

            conn = client.app.state.ctx.connectors["piper-edge-01"]
            assert isinstance(conn, EdgeConnector)
            assert conn.refresh_sync() is True
            assert conn._resolved_mode == "motrix_edge"

            # 2. Without lease, write endpoints and WebRTC fail closed (403)
            assert client.post("/api/robots/piper-edge-01/joints/targets", json={"targets": {"right_j1": 0.2}}).status_code == 403
            assert client.post("/api/robots/piper-edge-01/edge/webrtc/offer", json={"sdp": "v=0"}).status_code == 403

            # 3. Acquire lease -> installs Edge lease mirror with exact motrix-edge schema
            acq = client.post(
                "/api/robots/piper-edge-01/lease/acquire",
                json={"operator_name": "tester@motphys", "confirm_safety": True},
            )
            assert acq.status_code == 200
            auth = acq.json()["authority"]
            assert auth["lease_source"] == "motrix_edge_lease"
            assert edge_state["lease"] is not None
            assert edge_state["lease"]["lease_id"] == auth["lease_id"]
            assert edge_state["lease"]["lease_version"] == 1

            # 4. Send 14D Piper joint targets -> canonical POST /v1/commands capability="robot/execute" with comma qpos
            res = client.post(
                "/api/robots/piper-edge-01/joints/targets",
                json={"targets": {"left_j1": 0.15, "left_gripper": 0.4, "right_j2": 0.85, "right_gripper": 0.9}},
            )
            assert res.status_code == 200
            assert len(edge_state["qpos"]) == 14
            assert abs(edge_state["qpos"][0] - 0.15) < 1e-5
            assert abs(edge_state["qpos"][6] - 0.4) < 1e-5
            assert abs(edge_state["qpos"][8] - 0.85) < 1e-5
            assert abs(edge_state["qpos"][13] - 0.9) < 1e-5

            # 5. Refresh /v1/preview (with X-Lease-Id) -> nested observation.qpos feeds back into Web state!
            assert conn.refresh_sync() is True
            st = client.get("/api/robots/piper-edge-01/state").json()
            obs = st["observation"]
            assert obs["connected"] is True
            assert obs["telemetry_source"] == "edge"
            assert abs(obs["joint_positions"]["left_j1"] - 0.15) < 1e-4
            assert abs(obs["joint_positions"]["right_j2"] - 0.85) < 1e-4

            # 6. Full Infer session lifecycle (enter -> connect -> prompt -> rtc -> rollout -> stop -> exit)
            assert client.post("/api/robots/piper-edge-01/policy/enter_infer", json={"policy_type": "openpi", "config": {"host": "10.30.20.8", "port": 18100}}).status_code == 200
            assert client.post("/api/robots/piper-edge-01/policy/connect_infer", json={}).status_code == 200
            assert client.post("/api/robots/piper-edge-01/policy/set_prompt", json={"prompt": "set the plates"}).status_code == 200
            assert client.post("/api/robots/piper-edge-01/policy/set_rtc", json={"execution_horizon": 8}).status_code == 200
            assert client.post("/api/robots/piper-edge-01/policy/rollout_continuous", json={"mode": "continuous"}).status_code == 200
            assert edge_state["infer"]["continuous"] is True
            assert client.post("/api/robots/piper-edge-01/policy/stop_infer", json={}).status_code == 200
            assert edge_state["infer"]["continuous"] is False
            assert client.post("/api/robots/piper-edge-01/policy/exit_infer", json={}).status_code == 200
            assert edge_state["session_type"] is None

            # 7. Capture lifecycle + WebRTC offer + Teleop
            assert client.post("/api/robots/piper-edge-01/policy/capture_start", json={"meta": {"task": "plates"}}).status_code == 200
            assert edge_state["capture_running"] is True
            assert client.post("/api/robots/piper-edge-01/policy/capture_end", json={"exit_session": True}).status_code == 200
            assert edge_state["capture_running"] is False
            rtc_resp = client.post("/api/robots/piper-edge-01/edge/webrtc/offer", json={"sdp": "v=0-offer-piper", "type": "offer"})
            assert rtc_resp.status_code == 200 and rtc_resp.json()["type"] == "answer"
            assert isinstance(rtc_resp.json().get("cameras"), list)
            assert client.post("/api/robots/piper-edge-01/policy/teleop", json={"enabled": True, "mode": "absolute"}).status_code == 200

            # 8. Stability stress: 50 rapid joint updates + forced lease renewals with monotonic version
            for i in range(50):
                val = round(0.01 * i, 4)
                r = client.post("/api/robots/piper-edge-01/joints/targets", json={"targets": {"right_j1": val}})
                assert r.status_code == 200
                if i % 10 == 0:
                    conn.renew_edge_lease_if_needed(force=True)
            assert edge_state["lease"]["lease_version"] >= 6
            edge_diag = client.get("/api/robots/piper-edge-01/edge/status").json()
            assert edge_diag["edge_lease"]["active"] is True
            assert edge_diag["enabled_arms"] == ["left", "right"]

            # 9. E-Stop while holding lease -> confirmed remote stop -> node_state=ERROR -> clear & reset recovers READY
            estop = client.post("/api/robots/piper-edge-01/estop", json={"reason": "operator_test"})
            assert estop.status_code == 200
            assert estop.json()["remote_stop_confirmed"] is True
            assert edge_state["node_state"] == "ERROR"
            assert client.post("/api/robots/piper-edge-01/estop/clear", json={"operator_name": "tester@motphys"}).status_code == 200
            # Re-acquire lease after estop clear and reset Edge ERROR -> READY
            conn.revoke_edge_lease()
            assert client.post("/api/robots/piper-edge-01/lease/acquire", json={"operator_name": "tester@motphys", "confirm_safety": True}).status_code == 200
            conn.refresh_sync()
            reset_res = client.post("/api/robots/piper-edge-01/edge/reset")
            assert reset_res.status_code == 200
            assert edge_state["node_state"] == "READY"

            # 10. Release lease -> revokes Edge lease cleanly
            assert client.post("/api/robots/piper-edge-01/lease/release").status_code == 200
            assert edge_state["lease"] is None

            # 11. Honest remote_stop_confirmed when NO Edge lease is active (motrix-edge rejects 409)
            estop_nolease = client.post("/api/robots/piper-edge-01/estop", json={"reason": "no_lease_test"})
            assert estop_nolease.status_code == 200
            assert estop_nolease.json()["remote_stop_confirmed"] is False
    finally:
        srv.shutdown()
        srv.server_close()


def test_piper_single_right_arm_7d_and_chaos_lease_conflict_and_edge_restart(tmp_path):
    """Verify 7D right-arm-only Piper (matches 10.30.20.48 hardware) + 409 conflict rollback + Edge restart recovery."""
    srv, base_url, edge_state = _start_strict_motrix_edge_server(enabled_arms=["right"])
    try:
        cfg_file = tmp_path / "piper_right_only.yaml"
        cfg_file.write_text(
            f"""
robots:
  - id: piper-right-edge
    name: "Piper Right-Arm (Motrix Edge)"
    robot_type: piper_dual
    connector: edge
    edge_mode: motrix_edge
    base_url: "{base_url}"
    readonly_only: false
""",
            encoding="utf-8",
        )
        with TestClient(create_app(data_dir=tmp_path, config_path=cfg_file)) as client:
            conn = client.app.state.ctx.connectors["piper-right-edge"]
            assert isinstance(conn, EdgeConnector)
            assert conn.refresh_sync() is True
            assert conn._enabled_arms == ["right"]
            assert conn._action_dim == 7

            # Chaos 1: Another console already holds Edge lease -> local acquire MUST fail-closed (409) and roll back!
            edge_state["lease"] = {
                "lease_id": "other-console-lease",
                "edge_id": "edge-piper-01",
                "holder_subject_id": "other@motphys",
                "purpose": "capture",
                "state": "active",
                "expires_at": "2099-01-01T00:00:00+08:00",
                "lease_version": 1,
            }
            fail_acq = client.post(
                "/api/robots/piper-right-edge/lease/acquire",
                json={"operator_name": "me@motphys", "confirm_safety": True},
            )
            assert fail_acq.status_code == 409
            assert client.get("/api/robots/piper-right-edge/state").json()["authority"]["lease_active"] is False

            # Clear foreign lease -> acquire succeeds -> sends exact 7D vector for right arm!
            edge_state["lease"] = None
            assert client.post(
                "/api/robots/piper-right-edge/lease/acquire",
                json={"operator_name": "me@motphys", "confirm_safety": True},
            ).status_code == 200
            r7 = client.post(
                "/api/robots/piper-right-edge/joints/targets",
                json={"targets": {"right_j1": 0.33, "right_j4": -0.25, "right_gripper": 0.72}},
            )
            assert r7.status_code == 200
            assert len(edge_state["qpos"]) == 7
            assert abs(edge_state["qpos"][0] - 0.33) < 1e-5
            assert abs(edge_state["qpos"][3] - (-0.25)) < 1e-5
            assert abs(edge_state["qpos"][6] - 0.72) < 1e-5

            # Chaos 2: Simulate sudden Edge restart (remote lease wiped) -> preview/renew detects 409/410 & drops local gate!
            edge_state["lease"] = None
            conn.refresh_sync()
            assert conn._edge_lease_id == ""
            assert client.get("/api/robots/piper-right-edge/state").json()["authority"]["lease_active"] is False
    finally:
        srv.shutdown()
        srv.server_close()
