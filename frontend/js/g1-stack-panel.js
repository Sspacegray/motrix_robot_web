// Unitree G1 (Orin NX · Robust-SLAM + WebRTC + Stack Launcher) Direction 3 Tactile Precision Panel
import { api } from "./api.js";
import { escapeHtml } from "./ui-format.js";
import { notify } from "./notify.js";

const MODE_LABELS = {
  lidar_mapping: "纯雷达建图 (lidar_mapping)",
  rgbd_mapping: "彩色建图 (rgbd_mapping)",
  localization_nav: "定位导航 (localization_nav)",
  lidar_explore: "纯雷达探索 (lidar_explore)",
  rgbd_explore: "彩色探索 (rgbd_explore)",
};

export function createG1StackPanel(mountEl, opts = {}) {
  if (!mountEl) return { update() {} };

  const uid = `g1p_${Math.random().toString(36).slice(2, 8)}`;
  const embedded = Boolean(opts.embedded);
  mountEl.hidden = true;
  mountEl.innerHTML = `
    <div class="card" style="margin-bottom:${embedded ? "0" : "12px"}; padding:12px 14px;">
      <div style="display:flex; align-items:center; justify-content:space-between; gap:6px; margin-bottom:8px; flex-wrap:wrap;">
        <div style="display:flex; align-items:center; gap:6px; flex-wrap:wrap;">
          <span class="card-title">Orin 运行栈</span>
          <span class="badge badge-no_result" id="${uid}_runBadge">检查中</span>
          <span class="badge badge-no_result" id="${uid}_bridgeBadge">Bridge: --</span>
        </div>
        <div style="display:flex; align-items:center; gap:4px;">
          <button type="button" class="btn btn-sm" id="${uid}_refreshBtn" style="padding:2px 8px;">刷新</button>
          <button type="button" class="btn btn-sm" id="${uid}_loadLogsBtn" style="padding:2px 8px;">日志</button>
        </div>
      </div>

      <!-- Status Pills Strip -->
      <div style="display:flex; flex-wrap:wrap; gap:4px; margin-bottom:8px;">
        <span class="badge badge-no_result" id="${uid}_webrtcBadge">WebRTC: 未连</span>
        <span class="badge badge-no_result" id="${uid}_outBadge">底盘: 锁定</span>
        <span class="badge badge-no_result" id="${uid}_d435Badge">D435i: --</span>
      </div>

      <!-- Mode Launcher Grid -->
      <div style="display:grid; grid-template-columns: 1fr auto; gap:6px; align-items:center; margin-bottom:7px;">
        <select id="${uid}_modeSel" class="select-clean" aria-label="运行模式" style="height:32px; font-size:12px; padding:0 8px; width:100%;">
          ${Object.entries(MODE_LABELS)
            .map(([k, lbl]) => `<option value="${k}">${escapeHtml(lbl)}</option>`)
            .join("")}
        </select>
        <button type="button" class="btn btn-primary" id="${uid}_startBtn" style="height:32px; padding:0 13px; white-space:nowrap;">启动</button>
      </div>

      <div id="${uid}_mapWrap" style="display:none; align-items:center; gap:6px; margin-bottom:7px;">
        <select id="${uid}_mapSel" class="select-clean" aria-label="已有地图会话" style="flex:1; height:28px; font-size:11px; padding:0 7px; font-family:var(--font-mono); min-width:0;">
          <option value="">点击刷新加载地图会话...</option>
        </select>
        <button type="button" class="btn btn-sm" id="${uid}_reloadMapsBtn" style="height:28px; padding:0 7px;">刷新</button>
      </div>

      <!-- WebRTC Opt-in + Foxglove + Stop Row -->
      <div style="display:flex; align-items:center; justify-content:space-between; gap:6px; flex-wrap:wrap; padding:6px 8px; background:var(--bg-subtle); border-radius:var(--radius-md); margin-bottom:8px;">
        <label style="display:inline-flex; align-items:center; gap:5px; font-size:11.5px; font-weight:600; color:var(--text-main); cursor:pointer;" title="默认不勾选：不连接 G1 WebRTC，手机 App 可随时正常控车；仅在需要由本网页控车或自主导航时手动勾选后再启动">
          <input type="checkbox" id="${uid}_connectWebRtcChk" style="accent-color:var(--accent);">
          <span>WebRTC 控车（手机可控）</span>
        </label>
        <div style="display:flex; align-items:center; gap:5px;">
          <select id="${uid}_fgSel" class="select-clean" aria-label="Foxglove 带宽档位" style="height:24px; font-size:10.5px; padding:0 5px;">
            <option value="ethernet" selected>有线</option>
            <option value="wifi">Wi-Fi</option>
          </select>
          <button type="button" class="btn btn-sm" id="${uid}_stopBtn" style="height:24px; padding:0 8px; font-size:11px; color:var(--danger); border-color:rgba(197,34,31,0.35);">停容器</button>
        </div>
      </div>

      <!-- Compact Live Pose Strip -->
      <div id="${uid}_metaStrip" style="display:flex; flex-wrap:wrap; gap:4px 10px; font-family:var(--font-mono); font-size:10.5px; font-variant-numeric:tabular-nums; color:var(--text-muted); margin-bottom:8px;">
        <span>定位: --</span>
        <span>位姿: --</span>
      </div>
      <span id="${uid}_fgLink" hidden></span>

      <!-- Clean Action Buttons (Zero Emojis) -->
      <div style="display:flex; flex-wrap:wrap; gap:5px; align-items:center;">
        ${embedded ? "" : `<button type="button" class="btn btn-sm btn-primary" id="${uid}_pullMapBtn">拉取实机 /map</button>`}
        <button type="button" class="btn btn-sm" data-g1-action="save_snapshot" style="padding:3px 8px; font-size:11.5px;">保存快照</button>
        <button type="button" class="btn btn-sm" data-g1-action="optimize_map" style="padding:3px 8px; font-size:11.5px;">PGO</button>
        <button type="button" class="btn btn-sm" data-g1-action="export_3dgs" style="padding:3px 8px; font-size:11.5px;">3DGS</button>
        <button type="button" class="btn btn-sm" data-g1-action="relocalize" style="padding:3px 8px; font-size:11.5px;">重定位</button>
        <button type="button" class="btn btn-sm" data-g1-action="explore_start" style="padding:3px 8px; font-size:11.5px;" title="需先获取控制 Lease 且授权底盘输出">探索</button>
        <button type="button" class="btn btn-sm" data-g1-action="explore_stop" style="padding:3px 8px; font-size:11.5px; color:var(--danger); border-color:rgba(197,34,31,0.32);">停探索</button>
      </div>

      <!-- Collapsible Container Logs (hidden until toggled) -->
      <details id="${uid}_logDetails" hidden style="margin-top:10px; background:var(--bg-subtle); border:1px solid var(--border); border-radius:var(--radius-md); padding:6px 10px;">
        <summary style="cursor:pointer; font-size:11.5px; font-weight:600; user-select:none;">Orin 容器实时日志 (docker logs robust_slam_g1)</summary>
        <pre id="${uid}_logPre" style="margin:6px 0 0; max-height:180px; overflow:auto; background:#14191f; color:#e2e8f0; padding:8px; border-radius:5px; font-size:11px; line-height:1.45; font-family:var(--font-mono);">点击「日志」查看最近 60 行...</pre>
      </details>
    </div>
  `;

  const $ = (suffix) => mountEl.querySelector(`#${uid}_${suffix}`);
  const modeSel = $("modeSel");
  const mapWrap = $("mapWrap");
  const mapSel = $("mapSel");
  const fgSel = $("fgSel");
  const connectWebRtcChk = $("connectWebRtcChk");
  const logPre = $("logPre");
  const logDetails = $("logDetails");

  let sessionsLoaded = false;
  let lastRobotId = "";
  let modeSynced = false;

  async function loadSessions() {
    try {
      const res = await api.getG1Sessions();
      const sessions = (res.sessions || []).filter((s) => s.has_map_pcd);
      if (!sessions.length) {
        mapSel.innerHTML = `<option value="">Orin 尚无已保存的 map.pcd（请先建图并保存快照）</option>`;
      } else {
        mapSel.innerHTML = sessions
          .map(
            (s) =>
              `<option value="${escapeHtml(s.map_pcd)}">${escapeHtml(s.name)} (${s.map_pcd_mb || 0} MB${s.has_colored_ply ? " RGB" : ""})</option>`
          )
          .join("");
      }
      sessionsLoaded = true;
    } catch (err) {
      mapSel.innerHTML = `<option value="">加载失败: ${escapeHtml(err.message)}</option>`;
    }
  }

  function syncModeDeps() {
    const isLoc = modeSel.value === "localization_nav";
    mapWrap.style.display = isLoc ? "flex" : "none";
    if (isLoc && !sessionsLoaded) {
      loadSessions();
    }
  }
  modeSel.addEventListener("change", syncModeDeps);
  $("reloadMapsBtn").addEventListener("click", loadSessions);

  $("refreshBtn").addEventListener("click", async () => {
    try {
      await api.getG1StackStatus();
      const st = await api.getState();
      api._notify(st);
      notify("已刷新 Orin NX 全栈状态", "info");
    } catch (err) {
      notify(`刷新状态失败: ${err.message}`, "danger");
    }
  });

  $("startBtn").addEventListener("click", async () => {
    const btn = $("startBtn");
    const mode = modeSel.value;
    const connectWebRtc = Boolean(connectWebRtcChk.checked);
    const payload = {
      mode,
      dry_run: !connectWebRtc,
      foxglove_profile: fgSel.value || "ethernet",
    };
    if (mode === "localization_nav") {
      const mapPcd = mapSel.value;
      if (!mapPcd) {
        notify("定位导航模式必须先选择一个已有 map.pcd 地图会话。", "danger");
        return;
      }
      payload.map_pcd = mapPcd;
    }
    try {
      btn.disabled = true;
      btn.textContent = "启动中";
      const res = await api.startG1Stack(payload);
      notify(
        connectWebRtc
          ? `已启动 G1 [${res.mode || mode}]（已手动连接 WebRTC，安全门控锁定）`
          : `已启动 G1 [${res.mode || mode}]（未连 WebRTC，手机 App 可正常控车）`,
        "success"
      );
      setTimeout(() => api.getG1StackStatus().catch(() => {}), 2500);
    } catch (err) {
      notify(`启动 G1 模式失败: ${err.message}`, "danger");
    } finally {
      btn.disabled = false;
      btn.textContent = "启动";
    }
  });

  $("stopBtn").addEventListener("click", async () => {
    if (!confirm("确认先触发急停并安全停止 Orin NX 上的 robust_slam_g1 容器？")) return;
    const btn = $("stopBtn");
    try {
      btn.disabled = true;
      await api.stopG1Stack();
      notify("已安全停止 robust_slam_g1 容器（已先下发 E-Stop）", "info");
      setTimeout(() => api.getG1StackStatus().catch(() => {}), 1000);
    } catch (err) {
      notify(`停止容器失败: ${err.message}`, "danger");
    } finally {
      btn.disabled = false;
    }
  });

  $("pullMapBtn")?.addEventListener("click", () => {
    if (typeof opts.onPullLiveMap === "function") {
      opts.onPullLiveMap();
      return;
    }
    const navTab = document.querySelector('[data-tab="navigation"]');
    if (navTab) navTab.click();
    setTimeout(() => {
      document.querySelector("#navFetchLiveMapBtn")?.click();
    }, 250);
  });

  mountEl.querySelectorAll("[data-g1-action]").forEach((btn) => {
    btn.addEventListener("click", async () => {
      const action = btn.getAttribute("data-g1-action");
      if (!action) return;
      try {
        btn.disabled = true;
        const res = await api.runG1StackAction(action);
        const ok = res?.ok !== false;
        notify(
          ok
            ? `已执行 G1 操作: ${action}${res?.target_dir ? ` (${res.target_dir})` : ""}`
            : `操作 ${action} 未就绪: ${res?.error || JSON.stringify(res?.result || res)}`,
          ok ? "success" : "danger"
        );
        if (action === "save_snapshot") {
          sessionsLoaded = false;
        }
      } catch (err) {
        notify(`执行 ${action} 失败: ${err.message}`, "danger");
      } finally {
        btn.disabled = false;
      }
    });
  });

  async function pullLogs() {
    try {
      logPre.textContent = "正在拉取容器日志...";
      const res = await api.getG1StackLogs(60);
      if (res.ok && Array.isArray(res.lines)) {
        logPre.textContent = res.lines.join("\n") || "(容器日志为空)";
        logPre.scrollTop = logPre.scrollHeight;
      } else {
        logPre.textContent = res.error || "容器未运行或无法读取日志";
      }
    } catch (err) {
      logPre.textContent = `拉取日志失败: ${err.message}`;
    }
  }

  $("loadLogsBtn").addEventListener("click", (e) => {
    e.preventDefault();
    e.stopPropagation();
    const shouldShow = logDetails.hidden || !logDetails.open;
    logDetails.hidden = !shouldShow;
    logDetails.open = shouldShow;
    if (shouldShow) pullLogs();
  });

  return {
    update(state) {
      const desc = state?.descriptor;
      const isG1 = desc?.connector_type === "g1_robust_slam";
      mountEl.hidden = !isG1;
      if (!isG1) return;

      if (lastRobotId !== desc.id) {
        lastRobotId = desc.id;
        sessionsLoaded = false;
        modeSynced = false;
      }

      const g1 = state.g1_stack || {};
      if (!modeSynced && g1.active_mode && MODE_LABELS[g1.active_mode]) {
        modeSel.value = g1.active_mode;
        syncModeDeps();
        modeSynced = true;
      }
      const br = g1.bridge || {};
      const sf = g1.safety || {};
      const loc = g1.localization || {};

      const runBadge = $("runBadge");
      if (g1.running) {
        runBadge.textContent = g1.active_mode || "运行中";
        runBadge.className = "badge badge-passed";
      } else if (g1.launcher_connected) {
        runBadge.textContent = "容器已停止";
        runBadge.className = "badge badge-no_result";
      } else {
        runBadge.textContent = "Orin 离线";
        runBadge.className = "badge badge-failed";
      }

      const webrtcBadge = $("webrtcBadge");
      const wrOk = Boolean(br.webrtc_connected);
      const isDryRun = Boolean(br.dry_run);
      const fsmTxt = br.fsm_id != null && br.fsm_id >= 0 ? `FSM=${br.fsm_id}` : "FSM=--";
      if (wrOk) {
        webrtcBadge.textContent = `WebRTC 在线 (${fsmTxt})`;
        webrtcBadge.className = "badge badge-passed";
      } else if (g1.bridge_connected && isDryRun) {
        webrtcBadge.textContent = "WebRTC 未连 (手机可控)";
        webrtcBadge.className = "badge badge-no_result";
      } else {
        webrtcBadge.textContent = `WebRTC 未连 (${fsmTxt})`;
        webrtcBadge.className = `badge ${g1.bridge_connected ? "badge-pending" : "badge-no_result"}`;
      }

      const bridgeBadge = $("bridgeBadge");
      const bState = br.state || (g1.bridge_connected ? "INIT" : "OFFLINE");
      bridgeBadge.textContent = `Bridge ${bState}${br.fault ? ` (${br.fault})` : ""}`;
      bridgeBadge.className = `badge ${
        bState === "READY" || bState === "ACTIVE"
          ? "badge-passed"
          : bState === "SAFETY_FAULT"
          ? "badge-failed"
          : "badge-pending"
      }`;

      const outBadge = $("outBadge");
      const outOn = Boolean(sf.nav_output_enabled);
      const estopSt = sf.estop_state || "NONE";
      if (estopSt !== "NONE") {
        outBadge.textContent = `急停锁存 (${estopSt})`;
        outBadge.className = "badge badge-failed";
      } else if (outOn) {
        outBadge.textContent = "底盘输出: 已授权";
        outBadge.className = "badge badge-running";
      } else {
        outBadge.textContent = "底盘输出: 锁定";
        outBadge.className = "badge badge-no_result";
      }

      const d435Badge = $("d435Badge");
      d435Badge.textContent = g1.d435i_detected ? "D435i 就绪" : "D435i 未检出";
      d435Badge.className = `badge ${g1.d435i_detected ? "badge-passed" : "badge-no_result"}`;

      $("fgLink").textContent = `Foxglove: ${g1.foxglove_preview_url || g1.foxglove_url || "ws://10.30.40.178:8766"}`;

      const x = Number(loc.x ?? 0).toFixed(3);
      const y = Number(loc.y ?? 0).toFixed(3);
      const z = Number(loc.z ?? 0).toFixed(3);
      const yawDeg = ((Number(loc.yaw ?? 0) * 180) / Math.PI).toFixed(1);
      $("metaStrip").innerHTML = `
        <span>定位 <strong>${escapeHtml(loc.state || "OFFLINE")}</strong></span>
        <span>位姿 <strong>(${x}, ${y}, ${z}) m / ${yawDeg}°</strong></span>
        <span>会话 <strong>${escapeHtml(g1.session_name || "--")}</strong></span>
      `;
    },
  };
}
