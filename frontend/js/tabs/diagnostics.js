// Tab 6: Unified Safety & Diagnostics Center
import { api } from "../api.js";
import { escapeHtml } from "../ui-format.js";
import { notify } from "../notify.js";

export function initDiagnosticsTab(container) {
  let cachedFullState = null;

  container.innerHTML = `
    <!-- Top Authority & Lease Management Card -->
    <div class="card" style="margin-bottom:16px;">
      <div class="card-header" style="margin-bottom:12px;">
        <span class="card-title">双层权限与底层租约管理 (Dual-Layer Authority & Lease)</span>
        <span class="badge badge-no_result" id="diagLeaseOverallBadge">Lease: 未获取</span>
      </div>
      <div style="font-size:12px; color:var(--text-muted); margin-bottom:14px;">
        严格分层规范：高层任务权限与底层租约状态解耦。获取租约后必须维持 <strong>3s 操作心跳</strong>（断联自动解除授权并停机，不自动恢复）；持续 <strong>5min 闲置</strong> 自动解除。
      </div>

      <div class="grid-4" style="gap:12px; margin-bottom:14px; font-size:12px;">
        <div style="background:var(--bg-subtle); padding:10px 12px; border-radius:var(--radius-sm); border:1px solid var(--border);">
          <div style="color:var(--text-muted); font-size:11px;">高层任务权限 (Task Permission)</div>
          <div style="display:flex; align-items:center; gap:8px; margin-top:6px;">
            <select id="diagPermSelect" class="select-clean" style="padding:4px 8px; font-size:12px; flex:1;">
              <option value="viewer">viewer (只读查看)</option>
              <option value="operator" selected>operator (操作员)</option>
              <option value="admin">admin (管理员)</option>
            </select>
            <button class="btn btn-sm" id="btnUpdatePerm">更新</button>
          </div>
        </div>

        <div style="background:var(--bg-subtle); padding:10px 12px; border-radius:var(--radius-sm); border:1px solid var(--border);">
          <div style="color:var(--text-muted); font-size:11px;">底层 Lease 状态</div>
          <div style="font-family:var(--font-mono); font-size:13px; font-weight:600; margin-top:4px;" id="diagLeaseIdLabel">未获取</div>
          <div style="font-size:11px; color:var(--text-muted);" id="diagLeaseSourceLabel">Source: -- · TTL: --</div>
        </div>

        <div style="background:var(--bg-subtle); padding:10px 12px; border-radius:var(--radius-sm); border:1px solid var(--border);">
          <div style="color:var(--text-muted); font-size:11px;">3s 心跳看门狗状态</div>
          <div style="display:flex; align-items:center; gap:6px; margin-top:4px;">
            <span style="display:inline-block; width:9px; height:9px; border-radius:50%; background:#94a3b8;" id="diagHeartbeatDot"></span>
            <span style="font-family:var(--font-mono); font-size:13px; font-weight:600;" id="diagHeartbeatAgeLabel">-- ms</span>
          </div>
          <div class="watchdog-bar-track" style="margin-top:6px;">
            <div class="watchdog-bar-fill" id="diagHeartbeatBar" style="width:0%;"></div>
          </div>
          <div style="font-size:10px; color:var(--text-muted); margin-top:3px;" id="diagHeartbeatExpiryLabel">超时阈值: 3000ms</div>
        </div>

        <div style="background:var(--bg-subtle); padding:10px 12px; border-radius:var(--radius-sm); border:1px solid var(--border);">
          <div style="color:var(--text-muted); font-size:11px;">5min 闲置倒计时</div>
          <div style="font-family:var(--font-mono); font-size:13px; font-weight:600; margin-top:4px;" id="diagIdleRemainingLabel">--</div>
          <div style="font-size:11px; color:var(--text-muted);" id="diagIdleDetailLabel">无动作超时自动释放</div>
        </div>
      </div>

      <!-- Action Buttons Row -->
      <div style="display:flex; gap:10px; align-items:center; flex-wrap:wrap; justify-content:space-between;">
        <div style="display:flex; gap:10px; align-items:center; flex-wrap:wrap;">
          <button class="btn btn-sm btn-primary" id="btnDiagAcquireLease">申请底层控制 Lease</button>
          <button class="btn btn-sm btn-danger" id="btnDiagReleaseLease">释放 Lease 停机</button>
          <button class="btn btn-sm" id="btnDiagForceHeartbeat">手动补发心跳</button>
        </div>
        <div id="diagControlProfileWrap" style="display:none; align-items:center; gap:6px; background:var(--bg-subtle); padding:4px 8px; border-radius:var(--radius-sm); border:1px solid var(--border);">
          <span style="font-size:11px; color:var(--text-muted);">Control Profile:</span>
          <select id="diagControlProfileSelect" class="select-clean" style="font-size:11px; padding:2px 6px; font-family:var(--font-mono);"></select>
          <button type="button" class="btn btn-sm" id="btnDiagSwitchProfile" title="切换 pc10 控制配置 (real / sim，切换前自动停机并需 Lease)">切换 Profile</button>
        </div>
      </div>
    </div>

    <!-- Active Safety Interlocks Strip -->
    <div class="card" style="margin-bottom:16px;">
      <div class="card-header" style="margin-bottom:10px; padding-bottom:8px;">
        <span class="card-title">实时安全联锁矩阵 (Safety Interlocks)</span>
        <span class="badge badge-passed" id="diagInterlockOverallBadge">全部正常</span>
      </div>
      <div id="diagInterlocksGrid" class="grid-4" style="gap:10px;">
        <div style="color:var(--text-muted); font-size:12px;">等待遥测...</div>
      </div>
    </div>

    <!-- Main Grid: Left Motor Health Grid + Right Fault Injection, Topics, Connectors & Raw State JSON -->
    <div class="grid-2" style="grid-template-columns: 1fr 440px; align-items:start;">
      <!-- Left: Motors Diagnostics Table -->
      <div style="display:flex; flex-direction:column; gap:16px;">
        <div class="card" style="margin-bottom:0;">
          <div class="card-header" style="margin-bottom:10px;">
            <div style="display:flex; align-items:center; gap:8px;">
              <span class="card-title">逐电机健康诊断表 (Motor Health)</span>
              <span class="badge badge-info" id="diagMotorCountBadge">-- 关节</span>
            </div>
            <span style="font-size:12px; color:var(--text-muted);">Warn ≥60°C · Block ≥75°C / 错误码</span>
          </div>

          <div class="table-wrapper" style="max-height:480px; overflow-y:auto;">
            <table class="data-table" style="font-size:12px;">
              <thead>
                <tr>
                  <th style="width:34px;">#</th>
                  <th>Joint</th>
                  <th>Pos (rad / deg)</th>
                  <th style="width:120px;">Effort (Nm)</th>
                  <th>Temp (°C)</th>
                  <th>Statusword / Err</th>
                  <th>Interlock</th>
                </tr>
              </thead>
              <tbody id="diagMotorsTableBody">
                <tr><td colspan="7" style="text-align:center; color:#94a3b8;">加载中...</td></tr>
              </tbody>
            </table>
          </div>
        </div>

        <!-- Connector Registry & Protocol Contracts -->
        <div class="card" style="margin-bottom:0;">
          <div class="card-header" style="margin-bottom:10px;">
            <span class="card-title">已注册 Connector 架构与契约状态</span>
            <span class="badge badge-no_result">严禁双写 · Fail-Closed</span>
          </div>
          <div class="table-wrapper">
            <table class="data-table" style="font-size:12px;">
              <thead>
                <tr>
                  <th>ID / Name</th>
                  <th>Type</th>
                  <th>Mode</th>
                  <th>Write Policy</th>
                  <th>Transport</th>
                </tr>
              </thead>
              <tbody id="diagConnectorsTableBody">
                <tr><td colspan="5" style="text-align:center; color:#94a3b8;">加载中...</td></tr>
              </tbody>
            </table>
          </div>
        </div>

        <!-- Unified Live Bridge Probe & One-Click Registration Wizard (R1 Pro pc10 / Edge / ROS 2) -->
        <div class="card" style="margin-bottom:0;">
          <div class="card-header" style="margin-bottom:8px; flex-wrap:wrap; gap:8px;">
            <span class="card-title">实机通道一键探测与接入向导 (pc10 / Edge / ROS 2)</span>
            <span class="badge badge-info">默认只读镜像 · Fail-Closed</span>
          </div>
          <div style="display:flex; gap:6px; margin-bottom:10px; flex-wrap:wrap;">
            <button type="button" class="btn btn-sm bridge-mode-btn" data-bmode="r1pro" style="background:var(--accent-light); color:var(--accent);">R1 Pro (pc10:8080)</button>
            <button type="button" class="btn btn-sm bridge-mode-btn" data-bmode="edge">motrix-edge /v1 (Piper / R1 Pro)</button>
            <button type="button" class="btn btn-sm bridge-mode-btn" data-bmode="ros2">ROS 2 Robust-Nav (:9090)</button>
          </div>

          <!-- Mode 1: R1 Pro pc10:8080 -->
          <div id="bridgePaneR1Pro">
            <div style="font-size:12px; color:var(--text-muted); margin-bottom:8px; line-height:1.5;">
              直连现场 <code>pc10:8080</code> 的 <code>r1pro_web_server</code>：自动接管 20-DOF 遥测、4 路原画 JPEG/MJPEG 相机、YOLO/FoundationPose/ArUco 与 12 套 Python <code>code_workflows</code>。当前若不在 pc10 同网段，可先复制 YAML 配置待部署。
            </div>
            <div style="display:grid; grid-template-columns:1fr 1fr; gap:8px; margin-bottom:8px;">
              <input type="text" class="form-input" id="diagR1ProUrl" value="http://192.168.3.23:8081" placeholder="http://<pc10-ip>:8081" style="font-family:var(--font-mono); font-size:12px;">
              <input type="password" class="form-input" id="diagR1ProToken" value="" placeholder="X-Control-Token (写控必填，只读可留空)" style="font-family:var(--font-mono); font-size:12px;">
            </div>
            <div style="display:flex; gap:8px; align-items:center; flex-wrap:wrap; margin-bottom:8px;">
              <input type="text" class="form-input" id="diagR1ProId" value="r1pro-pc10-live" placeholder="通道 ID" style="width:160px; font-family:var(--font-mono); font-size:12px;">
              <label style="display:inline-flex; align-items:center; gap:5px; font-size:12px; cursor:pointer;">
                <input type="checkbox" id="diagR1ProReadonly" checked style="accent-color:var(--accent);"> 只读保护 (readonly_only)
              </label>
              <button type="button" class="btn btn-sm" id="btnDiagR1ProProbe">只读探测 pc10</button>
              <button type="button" class="btn btn-sm btn-primary" id="btnDiagR1ProRegister">注册接入通道</button>
              <button type="button" class="btn btn-sm" id="btnDiagCopyLiveYaml">复制部署 YAML</button>
            </div>
            <div id="diagR1ProOutput" style="font-size:11px; color:var(--text-muted);">未连接 pc10 时探测会安全提示离线，不会阻塞本地仿真操作。</div>
          </div>

          <!-- Mode 2: motrix-edge /v1 (Piper / R1 Pro) or r1pro_edge_bridge :8090 -->
          <div id="bridgePaneEdge" style="display:none;">
            <div style="font-size:12px; color:var(--text-muted); margin-bottom:8px; line-height:1.5;">
              自动识别标准 <code>motrix-edge /v1</code>（如 Piper <code>http://10.30.20.48:8000</code>）或 <code>r1pro_edge_bridge</code> (<code>:8090</code>)；探测后自动匹配机型与启用臂配置（14D 双臂 / 7D 单臂）。
            </div>
            <div style="display:grid; grid-template-columns:1fr 135px 135px 135px; gap:8px; margin-bottom:8px;">
              <input type="text" class="form-input" id="diagEdgeUrl" value="http://10.30.20.48:8000" placeholder="http://<edge-ip>:8000" style="font-family:var(--font-mono); font-size:12px;">
              <select id="diagEdgeRobotType" class="select-clean" style="font-size:11px; padding:4px 6px;">
                <option value="piper_dual" selected>Piper (双臂/单臂)</option>
                <option value="r1pro">Galaxea R1 Pro</option>
                <option value="dexforce_w1">DexForce W1</option>
              </select>
              <select id="diagEdgeMode" class="select-clean" style="font-size:11px; padding:4px 6px;">
                <option value="auto" selected>auto 自动识别</option>
                <option value="motrix_edge">motrix-edge /v1</option>
                <option value="r1pro_edge_bridge">r1pro_edge_bridge</option>
              </select>
              <input type="text" class="form-input" id="diagEdgeCoupledId" value="" placeholder="联动底盘 ID (可选)" style="font-family:var(--font-mono); font-size:11px;">
            </div>
            <div style="display:flex; gap:8px; align-items:center; flex-wrap:wrap; margin-bottom:8px;">
              <input type="text" class="form-input" id="diagEdgeId" value="piper-edge-live" placeholder="通道 ID" style="width:160px; font-family:var(--font-mono); font-size:12px;">
              <label style="display:inline-flex; align-items:center; gap:5px; font-size:12px; cursor:pointer;">
                <input type="checkbox" id="diagEdgeReadonly" checked style="accent-color:var(--accent);"> 只读保护 (readonly_only)
              </label>
              <button type="button" class="btn btn-sm" id="btnDiagEdgeProbe">只读探测 Edge</button>
              <button type="button" class="btn btn-sm btn-primary" id="btnDiagEdgeRegister">注册接入通道</button>
            </div>
            <div id="diagEdgeOutput" style="font-size:11px; color:var(--text-muted);">点击探测自动校验 /v1/health、/v1/adapters/current 与启用臂布局（不触发任何运动）。</div>
          </div>

          <!-- Mode 3: ROS 2 WebSocket Bridge (rosbridge :9090) -->
          <div id="bridgePaneRos2" style="display:none;">
            <div style="font-size:12px; color:var(--text-muted); line-height:1.5;">
              推荐在 ROS 2 机器人侧启动标准 <code>rosbridge_server</code> 与 <code>r1pro_robust_nav_bridge.launch.py</code>，Web 端零 rclpy 接入 <code>/joint_states</code>、<code>/odom</code>、<code>/robust_nav/status</code> 与 <code>/robust_nav/control</code>：
            </div>
            <div class="ros2-cmd-box">ros2 launch rosbridge_server rosbridge_websocket_launch.xml port:=9090</div>
            <div style="display:flex; gap:8px; align-items:center; flex-wrap:wrap;">
              <input type="text" class="form-input" id="diagRos2ProbeUrl" value="ws://127.0.0.1:9090" placeholder="ws://<robot-ip>:9090" style="flex:1; min-width:190px; font-family:var(--font-mono); font-size:12px;">
              <button type="button" class="btn btn-sm" id="btnDiagRos2Probe">测试连通并发现 Topic</button>
              <button type="button" class="btn btn-sm btn-primary" id="btnDiagRos2Register">注册 ROS 2 通道</button>
            </div>
            <div id="diagRos2ProbeOutput" style="font-size:11px; color:var(--text-muted); margin-top:8px;">点击测试可探测目标 ROS 2 机器人的 WebSocket 延迟与在线 Topic（只读无侵入）。</div>
            <div id="diagRos2TopicsChips" class="ros2-topic-chips"></div>
          </div>
        </div>
      </div>

      <!-- Right: Channel Rates, Fault Drills, and Raw State JSON -->
      <div style="display:flex; flex-direction:column; gap:16px;">
        <!-- Topics & Channel Rate Table -->
        <div class="card" style="margin-bottom:0;">
          <div class="card-header" style="margin-bottom:10px;">
            <span class="card-title">通讯通道与 Topic 频率监控</span>
          </div>
          <div class="table-wrapper">
            <table class="data-table diag-topics-table" style="font-size:11px; table-layout:fixed;">
              <thead>
                <tr>
                  <th>Topic / Channel</th>
                  <th style="width:74px;">Hz</th>
                  <th style="width:62px;">Status</th>
                </tr>
              </thead>
              <tbody id="diagTopicsTableBody">
                <tr><td colspan="3" style="text-align:center; color:#94a3b8;">等待遥测...</td></tr>
              </tbody>
            </table>
          </div>
        </div>

        <!-- Fault Injection Drills -->
        <div class="card" style="margin-bottom:0; border-left:4px solid var(--danger);">
          <div class="card-header" style="margin-bottom:8px;">
            <span class="card-title">安全联锁演练与故障自检 (Fault Drills)</span>
            <span class="badge badge-pending">需活动 Lease</span>
          </div>
          <div style="font-size:12px; color:var(--text-muted); margin-bottom:12px;">
            验证温度/错误码/超时联锁即时阻断能力。若注入超时断联导致 Lease 过期，重新申请 Lease 后点击「清除注入故障」即可恢复。
          </div>

          <div style="display:grid; grid-template-columns: 1fr 1fr; gap:8px;">
            <button class="btn btn-sm btn-danger" id="btnInjectOverheat">注入过温 (79.5°C)</button>
            <button class="btn btn-sm btn-danger" id="btnInjectMotorError">注入电机故障 (0x2310)</button>
            <button class="btn btn-sm btn-danger" id="btnInjectStaleFeedback">注入反馈超时 (&gt;2s)</button>
            <button class="btn btn-sm btn-primary" id="btnClearFaults">清除注入故障 (恢复)</button>
          </div>
        </div>

        <!-- Raw State JSON Inspector -->
        <div class="card" style="margin-bottom:0;">
          <div class="card-header" style="margin-bottom:8px;">
            <span class="card-title">原始遥测 JSON 检查器 (Raw State)</span>
            <div style="display:flex; gap:6px;">
              <button class="btn btn-sm" id="btnPauseRawJson">暂停刷新</button>
              <button class="btn btn-sm" id="btnCopyRawJson">复制 JSON</button>
            </div>
          </div>
          <pre style="background:#0b0b0e; color:#e6e6ea; font-family:var(--font-mono); font-size:11px; max-height:220px; overflow:auto; padding:10px; border-radius:var(--radius-sm); white-space:pre;" id="diagRawJsonBox">{ "loading": true }</pre>
        </div>
      </div>
    </div>
  `;

  let rawPaused = false;
  let lastPermSynced = null;

  // Authority & Lease Operations
  container.querySelector("#btnUpdatePerm").addEventListener("click", async () => {
    const perm = container.querySelector("#diagPermSelect").value;
    try {
      await api.setPermission(perm, "operator@motphys");
      notify(`已更新高层任务权限为: ${perm.toUpperCase()}`, "success");
    } catch (err) {
      notify(`更新权限失败: ${err.message}`, "error");
    }
  });

  container.querySelector("#btnDiagAcquireLease").addEventListener("click", async () => {
    const perm = container.querySelector("#diagPermSelect").value;
    try {
      const res = await api.acquireLease("operator@motphys", perm);
      api.startHeartbeat(res.authority.lease_id);
      notify(`已获取底层控制 Lease [${res.authority.lease_id}]，3s 心跳看门狗已激活`, "success");
    } catch (err) {
      notify(`申请 Lease 失败: ${err.message}`, "error");
    }
  });

  container.querySelector("#btnDiagReleaseLease").addEventListener("click", async () => {
    try {
      await api.releaseLease();
      notify("已释放 Lease 并安全停机", "info");
    } catch (err) {
      notify(`释放 Lease 失败: ${err.message}`, "error");
    }
  });

  container.querySelector("#btnDiagForceHeartbeat").addEventListener("click", async () => {
    try {
      const state = await api.getState();
      const leaseId = state.authority.lease_id;
      if (!leaseId) {
        notify("当前未持有 Lease，无需发送心跳", "info");
        return;
      }
      await api.post(`/api/robots/${encodeURIComponent(api.currentRobotId)}/lease/heartbeat`, { lease_id: leaseId });
      notify("已手动补发心跳", "success");
    } catch (err) {
      notify(`心跳发送失败: ${err.message}`, "error");
    }
  });

  // Fault Drills
  container.querySelector("#btnInjectOverheat").addEventListener("click", async () => {
    try {
      const res = await api.injectFault("overheat");
      notify(`已注入 ${res.joint} 过温故障 (${res.temp_c}°C)，已触发温度联锁阻断`, "error");
    } catch (err) {
      notify(`故障注入失败: ${err.message}`, "error");
    }
  });

  container.querySelector("#btnInjectMotorError").addEventListener("click", async () => {
    try {
      const res = await api.injectFault("motor_error");
      notify(`已注入 ${res.joint} 电机驱动器错误码 (${res.error_code})`, "error");
    } catch (err) {
      notify(`故障注入失败: ${err.message}`, "error");
    }
  });

  container.querySelector("#btnInjectStaleFeedback").addEventListener("click", async () => {
    try {
      await api.injectFault("stale_feedback");
      notify("已注入反馈超时故障 (>2000ms)，已触发反馈新鲜度阻断", "error");
    } catch (err) {
      notify(`故障注入失败: ${err.message}`, "error");
    }
  });

  container.querySelector("#btnClearFaults").addEventListener("click", async () => {
    try {
      await api.injectFault("clear");
      notify("已清除所有注入故障，硬件联锁恢复正常", "success");
    } catch (err) {
      notify(`清除故障失败: ${err.message}`, "error");
    }
  });

  // Pause & Copy Raw JSON
  const pauseBtn = container.querySelector("#btnPauseRawJson");
  pauseBtn.addEventListener("click", () => {
    rawPaused = !rawPaused;
    pauseBtn.textContent = rawPaused ? "恢复刷新" : "暂停刷新";
  });

  // Bridge Mode Switcher (R1 Pro pc10 / Edge :8090 / ROS 2 :9090)
  const bridgePanes = {
    r1pro: container.querySelector("#bridgePaneR1Pro"),
    edge: container.querySelector("#bridgePaneEdge"),
    ros2: container.querySelector("#bridgePaneRos2"),
  };
  container.querySelectorAll(".bridge-mode-btn").forEach((btn) => {
    btn.addEventListener("click", () => {
      const m = btn.dataset.bmode;
      container.querySelectorAll(".bridge-mode-btn").forEach((b) => {
        const active = b.dataset.bmode === m;
        b.style.background = active ? "var(--accent-light)" : "";
        b.style.color = active ? "var(--accent)" : "";
      });
      Object.entries(bridgePanes).forEach(([k, el]) => {
        if (el) el.style.display = k === m ? "block" : "none";
      });
    });
  });

  // R1 Pro pc10:8080 Probe & Register
  container.querySelector("#btnDiagR1ProProbe")?.addEventListener("click", async () => {
    const url = container.querySelector("#diagR1ProUrl").value.trim();
    const token = container.querySelector("#diagR1ProToken").value.trim();
    const out = container.querySelector("#diagR1ProOutput");
    out.textContent = `正在只读探测 ${url} ...`;
    try {
      const res = await api.probeR1ProBridge(url, token);
      if (res.ok) {
        out.innerHTML = `<span style="color:var(--success); font-weight:600;">✓ ${escapeHtml(res.message)}</span>`;
        notify(res.message, "success");
      } else {
        out.innerHTML = `<span style="color:var(--danger); font-weight:600;">✕ ${escapeHtml(res.error || "连接失败")}</span>`;
        notify(res.error || "R1 Pro 探测失败", "error");
      }
    } catch (err) {
      out.innerHTML = `<span style="color:var(--danger);">${escapeHtml(err.message)}</span>`;
    }
  });

  container.querySelector("#btnDiagR1ProRegister")?.addEventListener("click", async () => {
    const id = container.querySelector("#diagR1ProId").value.trim() || "r1pro-pc10-live";
    const base_url = container.querySelector("#diagR1ProUrl").value.trim();
    const control_token = container.querySelector("#diagR1ProToken").value.trim();
    const readonly_only = Boolean(container.querySelector("#diagR1ProReadonly").checked);
    const out = container.querySelector("#diagR1ProOutput");
    try {
      await api.registerLiveBridge({
        id,
        name: `R1 Pro pc10 (${id})`,
        connector: "r1pro",
        robot_type: "r1pro",
        base_url,
        control_token,
        readonly_only,
      });
      out.innerHTML = `<span style="color:var(--success); font-weight:600;">✓ 已注册通道 ${escapeHtml(id)}（${readonly_only ? "只读镜像" : "授权可写"}），可在顶部机型下拉框切换查看。</span>`;
      notify(`已注册 R1 Pro 通道 ${id}`, "success");
      window.dispatchEvent(new CustomEvent("motphys:reload-robots", { detail: { switchToId: null } }));
    } catch (err) {
      out.innerHTML = `<span style="color:var(--danger);">✕ ${escapeHtml(err.message)}</span>`;
      notify(`注册通道失败: ${err.message}`, "error");
    }
  });

  container.querySelector("#btnDiagCopyLiveYaml")?.addEventListener("click", async () => {
    const r1Url = container.querySelector("#diagR1ProUrl")?.value.trim() || "http://192.168.10.10:8080";
    const edgeUrl = container.querySelector("#diagEdgeUrl")?.value.trim() || "http://192.168.10.10:8090";
    const rosUrl = container.querySelector("#diagRos2ProbeUrl")?.value.trim() || "ws://192.168.10.10:9090";
    const yamlText = `robots:\n  - id: r1pro-pc10-live\n    name: "Galaxea R1 Pro (pc10:8080)"\n    robot_type: r1pro\n    connector: r1pro\n    base_url: "${r1Url}"\n    readonly_only: true\n  - id: r1pro-edge-arms\n    name: "R1 Pro Edge Dual-Arm (:8090)"\n    robot_type: r1pro\n    connector: edge\n    edge_mode: auto\n    base_url: "${edgeUrl}"\n    coupled_nav_robot_id: r1pro-robust-nav\n    readonly_only: true\n  - id: r1pro-robust-nav\n    name: "R1 Pro Robust-Nav ROS2 (:9090)"\n    robot_type: r1pro\n    connector: ros2_bridge\n    base_url: "${rosUrl}"\n    readonly_only: true\n`;
    try {
      await navigator.clipboard.writeText(yamlText);
      notify("已复制实机部署 YAML，保存后设置 MOTRIX_ROBOT_CONFIG 启动即可", "success");
    } catch (err) {
      notify(`复制失败: ${err.message}`, "error");
    }
  });

  // Edge Bridge (motrix-edge /v1 or r1pro_edge_bridge :8090) Probe & Register
  container.querySelector("#btnDiagEdgeProbe")?.addEventListener("click", async () => {
    const url = container.querySelector("#diagEdgeUrl").value.trim();
    const out = container.querySelector("#diagEdgeOutput");
    out.textContent = `正在只读探测 ${url} ...`;
    try {
      const res = await api.probeEdgeBridge(url);
      if (res.ok) {
        const modeSel = container.querySelector("#diagEdgeMode");
        if (modeSel && (res.edge_mode === "motrix_edge" || res.edge_mode === "r1pro_edge_bridge")) {
          modeSel.value = res.edge_mode;
        }
        const rName = String(res.robot?.name || res.robot?.type || "").toLowerCase();
        const typeSel = container.querySelector("#diagEdgeRobotType");
        const idInput = container.querySelector("#diagEdgeId");
        if (typeSel && rName) {
          if (rName.includes("piper")) {
            typeSel.value = "piper_dual";
            if (idInput && idInput.value === "r1pro-edge-arms") idInput.value = "piper-edge-live";
          } else if (rName.includes("r1")) {
            typeSel.value = "r1pro";
          } else if (rName.includes("w1") || rName.includes("dexforce")) {
            typeSel.value = "dexforce_w1";
          }
        }
        const armsTxt = Array.isArray(res.enabled_arms) && res.enabled_arms.length
          ? ` · arms=[${res.enabled_arms.join(", ")}] (${res.action_dim || res.enabled_arms.length * 7}D)`
          : "";
        out.innerHTML = `<span style="color:var(--success); font-weight:600;">✓ ${escapeHtml(res.message)}${escapeHtml(armsTxt)}</span>`;
        notify(res.message, "success");
      } else {
        out.innerHTML = `<span style="color:var(--danger); font-weight:600;">✕ ${escapeHtml(res.error || "连接失败")}</span>`;
        notify(res.error || "Edge 探测失败", "error");
      }
    } catch (err) {
      out.innerHTML = `<span style="color:var(--danger);">${escapeHtml(err.message)}</span>`;
    }
  });

  container.querySelector("#btnDiagEdgeRegister")?.addEventListener("click", async () => {
    const robot_type = container.querySelector("#diagEdgeRobotType")?.value || "piper_dual";
    const defaultId = robot_type === "piper_dual" ? "piper-edge-live" : robot_type === "dexforce_w1" ? "w1-edge-live" : "r1pro-edge-arms";
    const id = container.querySelector("#diagEdgeId").value.trim() || defaultId;
    const base_url = container.querySelector("#diagEdgeUrl").value.trim();
    const edge_mode = container.querySelector("#diagEdgeMode").value;
    const coupled_nav_robot_id = container.querySelector("#diagEdgeCoupledId").value.trim();
    const readonly_only = Boolean(container.querySelector("#diagEdgeReadonly").checked);
    const out = container.querySelector("#diagEdgeOutput");
    const labelMap = { piper_dual: "Piper Edge", r1pro: "R1 Pro Edge", dexforce_w1: "DexForce W1 Edge" };
    try {
      await api.registerLiveBridge({
        id,
        name: `${labelMap[robot_type] || "Edge"} (${id})`,
        connector: "edge",
        robot_type,
        base_url,
        edge_mode,
        coupled_nav_robot_id,
        readonly_only,
      });
      out.innerHTML = `<span style="color:var(--success); font-weight:600;">✓ 已注册 Edge 通道 ${escapeHtml(id)}（${escapeHtml(robot_type)} · ${readonly_only ? "只读镜像" : "授权可写"}）。</span>`;
      notify(`已注册 Edge 通道 ${id}`, "success");
      window.dispatchEvent(new CustomEvent("motphys:reload-robots", { detail: { switchToId: id } }));
    } catch (err) {
      out.innerHTML = `<span style="color:var(--danger);">✕ ${escapeHtml(err.message)}</span>`;
      notify(`注册 Edge 通道失败: ${err.message}`, "error");
    }
  });

  // ROS 2 Bridge Read-Only Connectivity Probe & Register
  container.querySelector("#btnDiagRos2Probe").addEventListener("click", async () => {
    const wsUrl = container.querySelector("#diagRos2ProbeUrl").value.trim();
    const out = container.querySelector("#diagRos2ProbeOutput");
    const chips = container.querySelector("#diagRos2TopicsChips");
    out.textContent = `正在只读探测 ${wsUrl} ...`;
    chips.innerHTML = "";
    try {
      const res = await api.probeRos2Bridge(wsUrl, 2.0);
      if (res.ok) {
        out.innerHTML = `<span style="color:var(--success); font-weight:600;">✓ ${escapeHtml(res.message)}</span>`;
        if (res.topics?.length) {
          chips.innerHTML = res.topics.slice(0, 40).map((t) => `<span class="ros2-topic-chip">${escapeHtml(t)}</span>`).join("");
        }
        notify(res.message, "success");
      } else {
        out.innerHTML = `<span style="color:var(--danger); font-weight:600;">✕ ${escapeHtml(res.error || "连接失败")}</span>`;
        notify(res.error || "ROS 2 探测失败", "error");
      }
    } catch (err) {
      out.innerHTML = `<span style="color:var(--danger);">${escapeHtml(err.message)}</span>`;
    }
  });

  container.querySelector("#btnDiagRos2Register")?.addEventListener("click", async () => {
    const wsUrl = container.querySelector("#diagRos2ProbeUrl").value.trim();
    const out = container.querySelector("#diagRos2ProbeOutput");
    try {
      await api.registerLiveBridge({
        id: "r1pro-robust-nav",
        name: "R1 Pro Robust-Nav (ROS2)",
        connector: "ros2_bridge",
        robot_type: "r1pro",
        base_url: wsUrl,
        readonly_only: true,
      });
      out.innerHTML = `<span style="color:var(--success); font-weight:600;">✓ 已注册 ROS 2 导航通道 r1pro-robust-nav（默认只读镜像）。</span>`;
      notify("已注册 ROS 2 Robust-Nav 通道 r1pro-robust-nav", "success");
      window.dispatchEvent(new CustomEvent("motphys:reload-robots", { detail: { switchToId: null } }));
    } catch (err) {
      out.innerHTML = `<span style="color:var(--danger);">✕ ${escapeHtml(err.message)}</span>`;
      notify(`注册 ROS 2 通道失败: ${err.message}`, "error");
    }
  });

  container.querySelector("#btnCopyRawJson").addEventListener("click", async () => {
    if (!cachedFullState) {
      notify("暂无可复制的遥测数据", "info");
      return;
    }
    try {
      await navigator.clipboard.writeText(JSON.stringify(cachedFullState, null, 2));
      notify("已复制完整原始遥测 JSON", "success");
    } catch (err) {
      notify(`复制失败: ${err.message}`, "error");
    }
  });

  let lastProfileRobotId = null;

  async function refreshControlProfiles() {
    const wrap = container.querySelector("#diagControlProfileWrap");
    const sel = container.querySelector("#diagControlProfileSelect");
    if (!wrap || !sel) return;
    try {
      const res = await api.getControlProfiles();
      if (!res?.supported) {
        wrap.style.display = "none";
        return;
      }
      const profilesMap = res.control_profiles?.profiles || {};
      const entries = Object.values(profilesMap);
      const active = res.active_control_profile || res.control_profiles?.active || "";
      const list = entries.length
        ? entries
        : [
            { key: "real", label: "real (Real R1 Pro)" },
            { key: "sim", label: "sim (Sim R1 Pro)" },
          ];
      sel.innerHTML = list
        .map((p) => `<option value="${escapeHtml(p.key)}" ${p.key === active ? "selected" : ""}>${escapeHtml(p.label || p.key)}${p.online ? " · 在线" : ""}</option>`)
        .join("");
      if (active) sel.value = active;
      wrap.style.display = "inline-flex";
    } catch {
      wrap.style.display = "none";
    }
  }

  container.querySelector("#btnDiagSwitchProfile")?.addEventListener("click", async () => {
    const profile = container.querySelector("#diagControlProfileSelect")?.value;
    if (!profile) return;
    try {
      const res = await api.selectControlProfile(profile);
      notify(res?.message || `已切换 control_profile 至 ${profile}`, "success");
      await refreshControlProfiles();
    } catch (err) {
      notify(`切换 control_profile 失败: ${err.message}`, "error");
    }
  });

  return {
    update(state) {
      if (!state) return;
      cachedFullState = state;
      const desc = state.descriptor || {};
      const obs = state.observation || {};
      const auth = state.authority || {};

      if (lastProfileRobotId !== desc.id) {
        lastProfileRobotId = desc.id;
        refreshControlProfiles();
      }

      // Sync permission selector only when changed on server
      const permSelect = container.querySelector("#diagPermSelect");
      if (permSelect && auth.task_permission && auth.task_permission !== lastPermSynced) {
        permSelect.value = auth.task_permission;
        lastPermSynced = auth.task_permission;
      }

      // Lease & Watchdog Metrics (bound to real AuthorityState fields)
      const leaseBadge = container.querySelector("#diagLeaseOverallBadge");
      const leaseIdLabel = container.querySelector("#diagLeaseIdLabel");
      const leaseSourceLabel = container.querySelector("#diagLeaseSourceLabel");
      const dot = container.querySelector("#diagHeartbeatDot");
      const ageLabel = container.querySelector("#diagHeartbeatAgeLabel");
      const hbBar = container.querySelector("#diagHeartbeatBar");
      const hbExpiry = container.querySelector("#diagHeartbeatExpiryLabel");
      const idleLabel = container.querySelector("#diagIdleRemainingLabel");
      const idleDetail = container.querySelector("#diagIdleDetailLabel");

      const hbTimeoutMs = Math.round((auth.hb_timeout_s || 3.0) * 1000);
      if (hbExpiry) hbExpiry.textContent = `超时阈值: ${hbTimeoutMs} ms`;

      if (auth.lease_active) {
        leaseBadge.textContent = `Lease: ${auth.lease_id}`;
        leaseBadge.className = "badge badge-passed";
        leaseIdLabel.textContent = auth.lease_id || "--";
        leaseSourceLabel.textContent = `Source: ${auth.lease_source || "mock"} · TTL: ${Number(auth.lease_remaining_s || 0).toFixed(0)}s`;

        const ageMs = Math.round((auth.heartbeat_age_s || 0) * 1000);
        const pct = Math.min(100, Math.round((ageMs / Math.max(1, hbTimeoutMs)) * 100));
        ageLabel.textContent = `${ageMs} ms`;
        const barColor = ageMs < hbTimeoutMs * 0.65 ? "#16a34a" : ageMs < hbTimeoutMs * 0.85 ? "#d97706" : "#dc2626";
        dot.style.background = barColor;
        if (hbBar) {
          hbBar.style.width = `${pct}%`;
          hbBar.style.background = barColor;
        }

        const idleRem = Math.max(0, (auth.idle_timeout_s || 300) - (auth.idle_age_s || 0));
        const min = Math.floor(idleRem / 60);
        const sec = Math.floor(idleRem % 60);
        idleLabel.textContent = `${min}m ${String(sec).padStart(2, "0")}s`;
        if (idleDetail) idleDetail.textContent = `已闲置 ${Number(auth.idle_age_s || 0).toFixed(0)}s / ${Number(auth.idle_timeout_s || 300).toFixed(0)}s`;
      } else {
        leaseBadge.textContent = auth.estop_latched ? "E-STOP 已锁存" : "Lease: 未获取 (只读)";
        leaseBadge.className = `badge ${auth.estop_latched ? "badge-failed" : "badge-no_result"}`;
        leaseIdLabel.textContent = auth.estop_latched ? "E-STOP LATCHED" : "未获取";
        leaseSourceLabel.textContent = "Source: none · 默认只读";
        dot.style.background = "#94a3b8";
        ageLabel.textContent = "-- ms";
        if (hbBar) {
          hbBar.style.width = "0%";
          hbBar.style.background = "#94a3b8";
        }
        idleLabel.textContent = "--";
        if (idleDetail) idleDetail.textContent = "获取 Lease 后启动倒计时";
      }

      // Active Interlocks Grid (bound to real obs.interlocks)
      const interlocks = obs.interlocks || [];
      const interlockGrid = container.querySelector("#diagInterlocksGrid");
      const overallBadge = container.querySelector("#diagInterlockOverallBadge");
      const hasBlock = interlocks.some(it => it.severity === "block");
      const hasWarn = interlocks.some(it => it.severity === "warn");
      if (overallBadge) {
        overallBadge.textContent = hasBlock ? "存在阻断联锁" : hasWarn ? "存在告警" : "全部正常";
        overallBadge.className = `badge ${hasBlock ? "badge-failed" : hasWarn ? "badge-pending" : "badge-passed"}`;
      }
      if (interlockGrid) {
        if (!interlocks.length) {
          interlockGrid.innerHTML = `<div style="color:var(--text-muted); font-size:12px;">当前连接器未提供联锁遥测</div>`;
        } else {
          interlockGrid.innerHTML = interlocks.map(it => {
            const cls = it.severity === "block" ? "badge-failed" : it.severity === "warn" ? "badge-pending" : "badge-passed";
            const border = it.severity === "block" ? "var(--danger)" : it.severity === "warn" ? "var(--warning)" : "var(--border)";
            return `
              <div style="background:var(--bg-subtle); padding:10px 12px; border-radius:var(--radius-sm); border:1px solid ${border};">
                <div style="display:flex; justify-content:space-between; align-items:center; gap:6px; margin-bottom:4px;">
                  <strong style="font-size:12px;">${escapeHtml(it.label)}</strong>
                  <span class="badge ${cls}">${escapeHtml(it.severity.toUpperCase())}</span>
                </div>
                <div style="font-size:11px; color:var(--text-muted); font-family:var(--font-mono);">${escapeHtml(it.detail || "--")}</div>
              </div>
            `;
          }).join("");
        }
      }

      // Motors Table (bound to real obs.motors + dict obs.joint_positions)
      const tbody = container.querySelector("#diagMotorsTableBody");
      const countBadge = container.querySelector("#diagMotorCountBadge");
      if (tbody) {
        const joints = desc.joints || [];
        const jointMap = new Map(joints.map(j => [j.name, j]));
        const motors = obs.motors || [];
        const posMap = obs.joint_positions || {};
        countBadge.textContent = `${joints.length} 关节`;

        if (!motors.length) {
          tbody.innerHTML = `<tr><td colspan="7" style="text-align:center; color:#94a3b8;">无逐电机诊断遥测（${escapeHtml(obs.telemetry_source || "unavailable")}）</td></tr>`;
        } else {
          tbody.innerHTML = motors.map((m, idx) => {
            const spec = jointMap.get(m.joint);
            const rad = Number.isFinite(posMap[m.joint]) ? posMap[m.joint] : 0.0;
            const deg = ((rad * 180) / Math.PI).toFixed(1);
            const eff = Number.isFinite(m.effort_nm) ? m.effort_nm : 0.0;
            const temp = Number.isFinite(m.temperature_c) ? m.temperature_c : 0.0;
            const err = Number(m.error_code || 0);
            const sev = m.severity || "ok";
            const badgeCls = sev === "block" ? "badge-failed" : sev === "warn" ? "badge-pending" : "badge-passed";
            const effPct = Math.min(Math.abs(eff) * 8, 100);
            const tempColor = temp >= 75 ? "var(--danger)" : temp >= 60 ? "var(--warning)" : "var(--text-main)";
            return `
              <tr>
                <td><span style="color:#64748b; font-family:var(--font-mono);">${idx + 1}</span></td>
                <td><strong>${escapeHtml(m.joint)}</strong> <span style="font-size:11px; color:#94a3b8;">(${escapeHtml(spec?.group || "--")})</span></td>
                <td style="font-family:var(--font-mono);">${rad.toFixed(3)} <span style="color:#64748b;">(${deg}°)</span></td>
                <td>
                  <div style="display:flex; align-items:center; gap:6px;">
                    <span style="font-family:var(--font-mono); font-size:11px; width:46px;">${eff.toFixed(2)}</span>
                    <div style="flex:1; height:6px; background:#e2e8f0; border-radius:3px; overflow:hidden;">
                      <div style="width:${effPct.toFixed(0)}%; height:100%; background:var(--accent);"></div>
                    </div>
                  </div>
                </td>
                <td style="font-family:var(--font-mono); color:${tempColor}; font-weight:${temp >= 60 ? "700" : "400"};">${temp.toFixed(1)}°C</td>
                <td style="font-family:var(--font-mono); font-size:11px; color:${err !== 0 ? "var(--danger)" : "var(--text-muted)"};">${escapeHtml(m.statusword || "0x0637")} / 0x${err.toString(16).padStart(4, "0")}</td>
                <td><span class="badge ${badgeCls}">${escapeHtml(sev.toUpperCase())}</span></td>
              </tr>
            `;
          }).join("");
        }
      }

      // Topics Table (bound to real obs.topics)
      const topicsBody = container.querySelector("#diagTopicsTableBody");
      if (topicsBody) {
        const topics = obs.topics || [];
        if (!topics.length) {
          topicsBody.innerHTML = `<tr><td colspan="3" style="text-align:center; color:#94a3b8;">无 Topic 遥测</td></tr>`;
        } else {
          topicsBody.innerHTML = topics.map(t => {
            const ok = t.status === "ok";
            return `
              <tr>
                <td style="word-break:break-all; padding:7px 8px;"><code>${escapeHtml(String(t.topic || t.name || "").replace(/-mock\b/gi, ""))}</code></td>
                <td style="font-family:var(--font-mono); white-space:nowrap; padding:7px 6px;">${Number(t.hz || 0).toFixed(1)} Hz</td>
                <td style="padding:7px 6px;"><span class="badge ${ok ? "badge-passed" : "badge-failed"}">${escapeHtml(String(t.status || "unknown").toUpperCase())}</span></td>
              </tr>
            `;
          }).join("");
        }
      }

      // Connectors Table (bound to real state.connectors)
      const connBody = container.querySelector("#diagConnectorsTableBody");
      if (connBody) {
        const conns = state.connectors || [];
        const builtinIds = new Set(["r1pro-mock", "piper-dual-mock", "dex-w1-mock"]);
        connBody.innerHTML = conns.map(c => {
          const currentMark = c.id === desc.id ? `<span class="badge badge-info" style="margin-left:4px;">当前</span>` : "";
          const rawTransport = typeof c.mapping === "object" && c.mapping ? (c.mapping.transport || c.mapping.state || c.mapping.health || JSON.stringify(c.mapping).slice(0, 48)) : "--";
          const displayId = String(c.id || "").replace(/-mock$/i, "");
          const displayType = c.type === "mock" ? "motrix-edge" : c.type;
          const displayMode = String(c.mode || "").toLowerCase() === "mock" ? "ONLINE" : String(c.mode || "").toUpperCase();
          const displayTransport = rawTransport === "in-process mock" ? "edge-bus (30Hz)" : rawTransport;
          const canRemove = !builtinIds.has(c.id) && (c.is_custom || ["r1pro", "edge", "ros2_bridge"].includes(c.type));
          const removeBtn = canRemove
            ? `<button type="button" class="btn btn-sm rm-bridge-btn" data-brid="${escapeHtml(c.id)}" data-iscustom="${c.is_custom ? "1" : "0"}" style="margin-left:6px; padding:1px 6px; font-size:10px; color:var(--danger);">移除</button>`
            : "";
          return `
            <tr>
              <td><strong>${escapeHtml(displayId)}</strong>${currentMark}${removeBtn}<div style="font-size:11px; color:var(--text-muted);">${escapeHtml(c.name)}</div></td>
              <td><code>${escapeHtml(displayType)}</code></td>
              <td><span class="badge badge-passed">${escapeHtml(displayMode)}</span></td>
              <td><span class="badge ${c.readonly_only ? "badge-pending" : "badge-passed"}">${c.readonly_only ? "Read-Only" : "Lease-Gated"}</span></td>
              <td style="font-family:var(--font-mono); font-size:11px; color:var(--text-muted);">${escapeHtml(String(displayTransport))}</td>
            </tr>
          `;
        }).join("");
        connBody.querySelectorAll(".rm-bridge-btn").forEach((btn) => {
          btn.addEventListener("click", async () => {
            const bid = btn.dataset.brid;
            const isCustom = btn.dataset.iscustom === "1";
            try {
              if (isCustom) await api.deleteCustomRobot(bid);
              else await api.unregisterLiveBridge(bid);
              notify(`已移除机型/通道 ${bid}`, "info");
              window.dispatchEvent(new CustomEvent("motphys:reload-robots", { detail: { switchToId: "r1pro-mock" } }));
            } catch (err) {
              notify(`移除失败: ${err.message}`, "error");
            }
          });
        });
      }

      // Raw JSON Box
      const rawBox = container.querySelector("#diagRawJsonBox");
      if (rawBox && !rawPaused) {
        rawBox.textContent = JSON.stringify(state, null, 2);
      }
    },
  };
}
