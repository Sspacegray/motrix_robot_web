// Motphys Robot Web — Client API & Telemetry Manager

export class RobotApi {
  constructor() {
    this.currentRobotId = "r1pro-mock";
    this.listeners = new Set();
    this.sse = null;
    this.heartbeatTimer = null;
    this.cachedState = null;
  }

  async setRobotId(id, force = false) {
    if (!force && this.currentRobotId === id && this.sse) return;
    const oldId = this.currentRobotId;
    this.stopHeartbeat();
    if (!force && oldId !== id) {
      // Release the OLD robot before changing request routing or showing the new robot.
      await this.post(`/api/robots/${encodeURIComponent(oldId)}/lease/release`);
    }
    this.currentRobotId = id;
    this.cachedState = null;
    this.connectSSE();
    this.getState().then((s) => this._notify(s)).catch(() => {});
  }

  subscribe(callback) {
    this.listeners.add(callback);
    if (this.cachedState) callback(this.cachedState);
    return () => this.listeners.delete(callback);
  }

  _notify(state) {
    if (state.descriptor?.id !== this.currentRobotId) return;
    if (!state.authority?.lease_active) this.stopHeartbeat();
    this.cachedState = state;
    for (const cb of this.listeners) {
      try {
        cb(state);
      } catch (err) {
        console.error("Telemetry listener error", err);
      }
    }
  }

  connectSSE() {
    if (this.sse) {
      this.sse.close();
      this.sse = null;
    }
    const url = `/api/events?robot_id=${encodeURIComponent(this.currentRobotId)}`;
    this.sse = new EventSource(url);

    this.sse.onmessage = (evt) => {
      try {
        const data = JSON.parse(evt.data);
        this._notify(data);
      } catch (err) {
        console.warn("SSE JSON parse failed", err);
      }
    };

    this.sse.onerror = (err) => {
      console.warn("SSE connection interrupted, retrying...", err);
    };
  }

  startHeartbeat(leaseId) {
    this.stopHeartbeat();
    const robotId = this.currentRobotId;
    this.heartbeatTimer = setInterval(async () => {
      try {
        await this.post(`/api/robots/${robotId}/lease/heartbeat`, { lease_id: leaseId });
      } catch (err) {
        this.stopHeartbeat();
        console.warn("Heartbeat failed; explicit reacquire required", err);
      }
    }, 1000);
  }

  stopHeartbeat() {
    if (this.heartbeatTimer) {
      clearInterval(this.heartbeatTimer);
      this.heartbeatTimer = null;
    }
  }

  async get(path) {
    const res = await fetch(path);
    if (!res.ok) {
      const err = await res.json().catch(() => ({ detail: res.statusText }));
      throw new Error(err.detail || res.statusText);
    }
    return res.json();
  }

  async post(path, body = {}) {
    const res = await fetch(path, {
      method: "POST",
      headers: { "Content-Type": "application/json" },
      body: JSON.stringify(body),
    });
    if (!res.ok) {
      const err = await res.json().catch(() => ({ detail: res.statusText }));
      throw new Error(err.detail || res.statusText);
    }
    return res.json();
  }

  async put(path, body = {}) {
    const res = await fetch(path, {
      method: "PUT",
      headers: { "Content-Type": "application/json" },
      body: JSON.stringify(body),
    });
    if (!res.ok) {
      const err = await res.json().catch(() => ({ detail: res.statusText }));
      throw new Error(err.detail || res.statusText);
    }
    return res.json();
  }

  async delete(path) {
    const res = await fetch(path, { method: "DELETE" });
    if (!res.ok) {
      const err = await res.json().catch(() => ({ detail: res.statusText }));
      throw new Error(err.detail || res.statusText);
    }
    return res.json();
  }

  // Robot management & dynamic Robot Package import
  getRobots() {
    return this.get("/api/robots");
  }

  async inspectRobotZip(file = null, useSample = false) {
    const url = useSample ? "/api/robots/import/inspect?sample=true" : "/api/robots/import/inspect";
    const opts = useSample
      ? { method: "POST" }
      : { method: "POST", headers: { "Content-Type": "application/zip" }, body: file };
    const res = await fetch(url, opts);
    if (!res.ok) {
      const err = await res.json().catch(() => ({ detail: res.statusText }));
      throw new Error(err.detail || res.statusText);
    }
    return res.json();
  }

  validateRobotImport(stageId, manifest) {
    return this.post("/api/robots/import/validate", { stage_id: stageId, manifest });
  }

  commitRobotImport(stageId, manifest) {
    return this.post("/api/robots/import/commit", { stage_id: stageId, manifest });
  }

  deleteCustomRobot(robotId) {
    return this.delete(`/api/robots/${encodeURIComponent(robotId)}`);
  }

  probeRos2Bridge(wsUrl, timeoutS = 2.0) {
    return this.post("/api/robots/ros2/probe", { ws_url: wsUrl, timeout_s: timeoutS });
  }

  getState() {
    return this.get(`/api/robots/${this.currentRobotId}/state`);
  }

  // Lease & Safety Authority
  setPermission(permission, operatorName) {
    return this.post(`/api/robots/${this.currentRobotId}/permission`, {
      task_permission: permission,
      operator_name: operatorName,
    });
  }

  acquireLease(operatorName, taskPermission = "operator") {
    return this.post(`/api/robots/${this.currentRobotId}/lease/acquire`, {
      operator_name: operatorName,
      task_permission: taskPermission,
      confirm_safety: true,
    });
  }

  releaseLease() {
    this.stopHeartbeat();
    return this.post(`/api/robots/${this.currentRobotId}/lease/release`);
  }

  triggerEstop(reason = "Operator manual E-Stop") {
    return this.post(`/api/robots/${this.currentRobotId}/estop`, {
      source: "web_ui",
      reason,
    });
  }

  clearEstop(operatorName = "operator@motphys") {
    return this.post(`/api/robots/${this.currentRobotId}/estop/clear`, {
      operator_name: operatorName,
    });
  }

  // Motion
  sendJointTargets(targets, durationS = 1.2) {
    return this.post(`/api/robots/${this.currentRobotId}/joints/targets`, {
      targets,
      duration_s: durationS,
    });
  }

  sendEEStep(arm, dx, dy, dz, drollDeg = 0, dpitchDeg = 0, dyawDeg = 0) {
    return this.post(`/api/robots/${this.currentRobotId}/ee/step`, {
      arm,
      dx,
      dy,
      dz,
      droll_deg: drollDeg,
      dpitch_deg: dpitchDeg,
      dyaw_deg: dyawDeg,
    });
  }

  // Read-only URDF Kinematics (FK / 6D IK / Trajectory Plan — zero Lease, zero motion)
  getKinematicsFK(joints = null, arm = null) {
    return this.post(`/api/robots/${this.currentRobotId}/kinematics/fk`, { joints, arm });
  }

  solveIK(payload) {
    return this.post(`/api/robots/${this.currentRobotId}/kinematics/ik`, payload);
  }

  planJointTrajectory(targets, startJoints = null, maxVel = 1.2, durationS = null) {
    return this.post(`/api/robots/${this.currentRobotId}/kinematics/plan`, {
      targets,
      start_joints: startJoints,
      max_vel: maxVel,
      duration_s: durationS,
    });
  }

  // Navigation
  getNavMap() {
    return this.get(`/api/robots/${this.currentRobotId}/navigation/map`);
  }

  listWaypoints(mapId = null) {
    const q = new URLSearchParams({ robot_id: this.currentRobotId });
    if (mapId) q.set("map_id", mapId);
    return this.get(`/api/navigation/waypoints?${q.toString()}`);
  }

  saveWaypoint(data) {
    return this.post("/api/navigation/waypoints", data);
  }

  deleteWaypoint(waypointId) {
    return this.delete(`/api/navigation/waypoints/${waypointId}`);
  }

  getMapEdits(mapId) {
    const q = new URLSearchParams({ map_id: mapId || "fast_slam_20260914" });
    return this.get(`/api/navigation/map-edits?${q.toString()}`);
  }

  saveMapEdits(mapId, data) {
    return this.put(`/api/navigation/map-edits/${encodeURIComponent(mapId)}`, data);
  }

  resetMapEdits(mapId) {
    return this.delete(`/api/navigation/map-edits/${encodeURIComponent(mapId)}`);
  }

  setNavMode(mode) {
    return this.post(`/api/robots/${this.currentRobotId}/navigation/mode`, { mode });
  }

  sendNavGoal(x, y, yaw = 0, pathPoints = null) {
    const payload = { x, y, yaw };
    if (Array.isArray(pathPoints) && pathPoints.length >= 2) {
      payload.path_points = pathPoints;
    }
    return this.post(`/api/robots/${this.currentRobotId}/navigation/goal`, payload);
  }

  cancelNav() {
    return this.post(`/api/robots/${this.currentRobotId}/navigation/cancel`);
  }

  sendChassisVelocity(vx, vy, omega, durationS = 0.4) {
    return this.post(`/api/robots/${this.currentRobotId}/navigation/chassis`, {
      vx,
      vy,
      omega,
      duration_s: durationS,
    });
  }

  startLocalizationSpin(active = true) {
    return this.post(`/api/robots/${this.currentRobotId}/navigation/spin`, { active });
  }

  // Robust-Nav P0+P1: Straight + Cubic Bezier Road Network, Semantic Zones, ESDF Audit & Sim Preview
  getRoadNetwork(mapId) {
    const q = new URLSearchParams({ map_id: mapId || "fast_slam_20260914" });
    return this.get(`/api/navigation/road-network?${q.toString()}`);
  }

  saveRoadNetwork(mapId, data) {
    return this.put(`/api/navigation/road-network/${encodeURIComponent(mapId)}`, data);
  }

  auditRoadNetwork(mapId, body = {}) {
    return this.post(`/api/navigation/road-network/${encodeURIComponent(mapId)}/audit`, body);
  }

  autoCenterRoadNetwork(mapId, body = {}) {
    return this.post(`/api/navigation/road-network/${encodeURIComponent(mapId)}/auto-center`, body);
  }

  loadRoadNetworkPreset(mapId) {
    return this.post(`/api/navigation/road-network/${encodeURIComponent(mapId)}/load-preset`, {});
  }

  getNavZones(mapId) {
    const q = new URLSearchParams({ map_id: mapId || "fast_slam_20260914" });
    return this.get(`/api/navigation/zones?${q.toString()}`);
  }

  saveNavZones(mapId, zones) {
    return this.put(`/api/navigation/zones/${encodeURIComponent(mapId)}`, { zones });
  }

  exportRobustNavYaml(mapId) {
    return this.get(`/api/navigation/export-yaml/${encodeURIComponent(mapId)}`);
  }

  getNavLiveParams() {
    return this.get(`/api/robots/${this.currentRobotId}/navigation/params`);
  }

  setNavLiveParams(values, persist = false) {
    return this.post(`/api/robots/${this.currentRobotId}/navigation/params`, { values, persist: Boolean(persist) });
  }

  setRobustNavConfig(payload) {
    return this.post(`/api/robots/${this.currentRobotId}/navigation/robust-config`, payload);
  }

  syncRobustNavAssetsToRobot(mapId) {
    return this.post(`/api/robots/${this.currentRobotId}/navigation/sync-robust-assets`, { map_id: mapId });
  }

  clearGlobalCostmap() {
    return this.post(`/api/robots/${this.currentRobotId}/navigation/clear-costmap`, {});
  }

  fetchLiveNavMap() {
    return this.post(`/api/robots/${this.currentRobotId}/navigation/fetch-live-map`, {});
  }

  fetchLiveNavCloud() {
    return this.get(`/api/robots/${this.currentRobotId}/navigation/live-cloud`);
  }

  listNavMaps() {
    return this.get(`/api/navigation/maps?robot_id=${encodeURIComponent(this.currentRobotId)}`);
  }

  async importNavMap(file, opts = {}) {
    const q = new URLSearchParams();
    q.set("filename", opts.filename || file?.name || "upload.pcd");
    if (opts.name) q.set("name", opts.name);
    if (opts.map_id) q.set("map_id", opts.map_id);
    if (opts.resolution != null) q.set("resolution", String(opts.resolution));
    if (opts.origin_x != null) q.set("origin_x", String(opts.origin_x));
    if (opts.origin_y != null) q.set("origin_y", String(opts.origin_y));
    if (opts.z_min != null) q.set("z_min", String(opts.z_min));
    if (opts.z_max != null) q.set("z_max", String(opts.z_max));
    if (opts.robot_id) q.set("robot_id", opts.robot_id);
    if (opts.robot_tags) q.set("robot_tags", opts.robot_tags);
    const res = await fetch(`/api/navigation/maps/import?${q.toString()}`, {
      method: "POST",
      headers: { "Content-Type": "application/octet-stream" },
      body: file,
    });
    if (!res.ok) {
      const err = await res.json().catch(() => ({ detail: res.statusText }));
      throw new Error(err.detail || res.statusText);
    }
    return res.json();
  }

  async updateNavMap(mapId, payload = {}) {
    const res = await fetch(`/api/navigation/maps/${encodeURIComponent(mapId)}`, {
      method: "PATCH",
      headers: { "Content-Type": "application/json" },
      body: JSON.stringify(payload),
    });
    if (!res.ok) {
      const err = await res.json().catch(() => ({ detail: res.statusText }));
      throw new Error(err.detail || res.statusText);
    }
    return res.json();
  }

  deleteNavMap(mapId) {
    return this.delete(`/api/navigation/maps/${encodeURIComponent(mapId)}`);
  }

  setRobotActiveMap(mapId) {
    return this.put(`/api/robots/${this.currentRobotId}/navigation/active-map`, { map_id: mapId });
  }

  saveLiveNavMap(payload = {}) {
    return this.post(`/api/robots/${this.currentRobotId}/navigation/save-live-map`, payload);
  }

  deployNavMapToRobot(payload = {}) {
    return this.post(`/api/robots/${this.currentRobotId}/navigation/deploy-map`, payload);
  }

  exportNavMapBundleUrl(mapId) {
    return `/api/navigation/maps/${encodeURIComponent(mapId)}/export-bundle?robot_id=${encodeURIComponent(this.currentRobotId)}`;
  }

  listBagSlamSources() {
    return this.get("/api/navigation/bag-slam/sources");
  }

  inspectBagSlamSource(sourcePath, profilePath = "auto") {
    return this.post("/api/navigation/bag-slam/inspect", {
      source_path: sourcePath,
      profile_path: profilePath,
    });
  }

  async uploadBagSlamFile(file) {
    const q = new URLSearchParams({ filename: file?.name || "upload.db3" });
    const res = await fetch(`/api/navigation/bag-slam/upload?${q.toString()}`, {
      method: "POST",
      headers: { "Content-Type": "application/octet-stream" },
      body: file,
    });
    if (!res.ok) {
      const err = await res.json().catch(() => ({ detail: res.statusText }));
      throw new Error(err.detail || res.statusText);
    }
    return res.json();
  }

  startBagSlam(payload) {
    return this.post("/api/navigation/bag-slam/start", payload);
  }

  setBagSlamSpeed(speed) {
    return this.post("/api/navigation/bag-slam/speed", { speed });
  }

  pauseBagSlam() {
    return this.post("/api/navigation/bag-slam/pause", {});
  }

  resumeBagSlam() {
    return this.post("/api/navigation/bag-slam/resume", {});
  }

  stopBagSlam({ hard = false } = {}) {
    return this.post("/api/navigation/bag-slam/stop", { hard });
  }

  listSimSlamScenes(refresh = false) {
    return this.get(`/api/navigation/sim-slam/scenes${refresh ? "?refresh=true" : ""}`);
  }

  startSimSlam(payload) {
    return this.post("/api/navigation/sim-slam/start", payload);
  }

  setSimSlamDriveMode(mode) {
    return this.post("/api/navigation/sim-slam/drive-mode", { mode });
  }

  simSlamTeleop(vx, vy, wz) {
    return this.post("/api/navigation/sim-slam/teleop", { vx, vy, wz });
  }

  setSimSlamRender(payload) {
    return this.post("/api/navigation/sim-slam/render", payload);
  }

  getBagSlamStatus() {
    return this.get("/api/navigation/bag-slam/status");
  }

  getBagSlamCloud({ maxPoints = 450000, since = 0, rev = -1 } = {}) {
    return this.get(
      `/api/navigation/bag-slam/cloud?max_points=${encodeURIComponent(maxPoints)}&since=${encodeURIComponent(since)}&rev=${encodeURIComponent(rev)}`
    );
  }

  saveBagSlamMap(payload = {}) {
    return this.post("/api/navigation/bag-slam/save", payload);
  }

  listPerceptionAssets() {
    return this.get(`/api/robots/${this.currentRobotId}/perception/assets`);
  }

  matchPerceptionAssets(prompt, limit = 8) {
    return this.post(`/api/robots/${this.currentRobotId}/perception/assets/match`, { prompt, limit });
  }

  fetchHeadPointcloud() {
    return this.get(`/api/robots/${this.currentRobotId}/perception/head-pointcloud`);
  }

  getWorkspaceCameraCalibration(camera = "cam_head") {
    return this.get(
      `/api/robots/${encodeURIComponent(this.currentRobotId)}/workspace/camera-calibration?camera=${encodeURIComponent(camera)}`
    );
  }

  cameraFrameUrl(streamKey = "cam_head") {
    return `/api/robots/${encodeURIComponent(this.currentRobotId)}/camera/${encodeURIComponent(streamKey)}?t=${Date.now()}`;
  }

  getPc10NativeLibrary() {
    return this.get(`/api/robots/${this.currentRobotId}/r1pro-native/library`);
  }

  controlPc10NativeAction(action, payload = {}) {
    return this.post(`/api/robots/${this.currentRobotId}/r1pro-native/actions/${encodeURIComponent(action)}`, payload);
  }

  controlPc10NativeSequence(action, payload = {}) {
    return this.post(`/api/robots/${this.currentRobotId}/r1pro-native/sequences/${encodeURIComponent(action)}`, payload);
  }

  sendEEAxialStep(payload) {
    return this.post(`/api/robots/${this.currentRobotId}/ee/axial-step`, payload);
  }

  stopEEAxial(arm = "right") {
    return this.post(`/api/robots/${this.currentRobotId}/ee/axial-stop`, { arm });
  }

  getControlProfiles() {
    return this.get(`/api/robots/${this.currentRobotId}/control-profiles`);
  }

  selectControlProfile(profile) {
    return this.post(`/api/robots/${this.currentRobotId}/control-profiles/select`, { profile });
  }

  probeR1ProBridge(baseUrl, controlToken = "") {
    return this.post("/api/robots/r1pro/probe", { base_url: baseUrl, control_token: controlToken });
  }

  probeEdgeBridge(baseUrl) {
    return this.post("/api/robots/edge/probe", { base_url: baseUrl });
  }

  // Unitree G1 Orin NX Robust-SLAM + Stack Launcher
  probeG1Stack(baseUrl, launcherUrl = "") {
    return this.post("/api/robots/g1/probe", { base_url: baseUrl, launcher_url: launcherUrl });
  }

  getG1StackStatus() {
    return this.get(`/api/robots/${encodeURIComponent(this.currentRobotId)}/g1-stack/status`);
  }

  getG1StackLogs(tail = 80) {
    return this.get(`/api/robots/${encodeURIComponent(this.currentRobotId)}/g1-stack/logs?tail=${encodeURIComponent(tail)}`);
  }

  getG1Sessions() {
    return this.get(`/api/robots/${encodeURIComponent(this.currentRobotId)}/g1-stack/sessions`);
  }

  startG1Stack(payload = {}) {
    return this.post(`/api/robots/${encodeURIComponent(this.currentRobotId)}/g1-stack/start`, payload);
  }

  stopG1Stack() {
    return this.post(`/api/robots/${encodeURIComponent(this.currentRobotId)}/g1-stack/stop`, {});
  }

  runG1StackAction(action, arg = "") {
    return this.post(`/api/robots/${encodeURIComponent(this.currentRobotId)}/g1-stack/action`, { action, arg });
  }

  registerLiveBridge(payload) {
    return this.post("/api/robots/bridges/register", payload);
  }

  unregisterLiveBridge(robotId) {
    return this.delete(`/api/robots/bridges/${encodeURIComponent(robotId)}`);
  }

  resetEdgeSafeStop() {
    return this.post(`/api/robots/${this.currentRobotId}/edge/reset`, {});
  }

  getEdgeStatus() {
    return this.get(`/api/robots/${this.currentRobotId}/edge/status`);
  }

  edgeWebRtcOffer(sdp, type = "offer") {
    return this.post(`/api/robots/${this.currentRobotId}/edge/webrtc/offer`, { sdp, type });
  }

  listCodeWorkflows() {
    return this.get(`/api/robots/${this.currentRobotId}/code-workflows`);
  }

  controlCodeWorkflow(action, payload = {}) {
    return this.post(`/api/robots/${this.currentRobotId}/code-workflows/${encodeURIComponent(action)}`, payload);
  }

  runRobustNavSim(payload) {
    return this.post(`/api/robots/${this.currentRobotId}/navigation/robust-sim`, payload);
  }

  // Perception
  controlPerception(action, payload = {}) {
    return this.post(`/api/robots/${this.currentRobotId}/perception/${action}`, payload);
  }

  // Policy & Inference
  controlPolicy(action, payload = {}) {
    return this.post(`/api/robots/${this.currentRobotId}/policy/${action}`, payload);
  }

  // Fault injection drills
  injectFault(faultType) {
    return this.post(`/api/robots/${this.currentRobotId}/faults/${faultType}`);
  }

  // Actions & Workflows
  listActions() {
    return this.get(`/api/actions?robot_id=${encodeURIComponent(this.currentRobotId)}`);
  }

  saveAction(data) {
    return this.post("/api/actions", data);
  }

  deleteAction(actionId) {
    return this.delete(`/api/actions/${actionId}`);
  }

  executeAction(actionId, dryRun = false) {
    return this.post(`/api/actions/${actionId}/execute`, { dry_run: dryRun });
  }

  importR1Actions(payload) {
    return this.post(`/api/actions/import-r1pro?robot_id=${encodeURIComponent(this.currentRobotId)}`, payload);
  }

  syncR1ProSnapshot() {
    return this.post(`/api/actions/sync-r1pro-snapshot?robot_id=${encodeURIComponent(this.currentRobotId)}`, {});
  }

  listWorkflows() {
    return this.get(`/api/workflows?robot_id=${encodeURIComponent(this.currentRobotId)}`);
  }

  saveWorkflow(data) {
    return this.post("/api/workflows", data);
  }

  deleteWorkflow(workflowId) {
    return this.delete(`/api/workflows/${workflowId}`);
  }

  validateWorkflow(payload) {
    return this.post("/api/workflows/validate", payload);
  }

  previewWorkflow(workflowId) {
    return this.post(`/api/workflows/${workflowId}/preview`, {});
  }

  runWorkflow(workflowId, dryRun = false, opts = {}) {
    return this.post(`/api/workflows/${workflowId}/run`, {
      dry_run: dryRun,
      step_mode: Boolean(opts && opts.stepMode),
    });
  }

  listJobs() {
    return this.get(`/api/jobs?robot_id=${encodeURIComponent(this.currentRobotId)}`);
  }

  getJob(jobId) {
    return this.get(`/api/jobs/${jobId}`);
  }

  pauseJob(jobId) {
    return this.post(`/api/jobs/${jobId}/pause`);
  }

  resumeJob(jobId) {
    return this.post(`/api/jobs/${jobId}/resume`);
  }

  stepJob(jobId) {
    return this.post(`/api/jobs/${jobId}/step`);
  }

  retryJob(jobId, dryRun = false) {
    return this.post(`/api/jobs/${jobId}/retry`, { dry_run: dryRun });
  }

  cancelJob(jobId) {
    return this.post(`/api/jobs/${jobId}/cancel`);
  }

  // Loop Records
  listLoopRecords() {
    return this.get(`/api/loop/records?robot_id=${encodeURIComponent(this.currentRobotId)}`);
  }

  saveLoopRecord(data) {
    return this.post("/api/loop/records", data);
  }

  deleteLoopRecord(recordId) {
    return this.delete(`/api/loop/records/${recordId}`);
  }
}

export const api = new RobotApi();
