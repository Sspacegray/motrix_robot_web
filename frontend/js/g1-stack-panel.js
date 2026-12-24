// Unitree G1 (Orin NX · Robust-SLAM + WebRTC + Stack Launcher) Embedded Control Panel
import { api } from "./api.js";
import { escapeHtml } from "./ui-format.js";
import { notify } from "./notify.js";

const MODE_LABELS = {
  lidar_mapping: "纯 Mid-360 建图 (lidar_mapping · 推荐)",
  rgbd_mapping: "Mid-360 + D435i 彩色建图 (rgbd_mapping)",
  localization_nav: "载入已有地图定位导航 (localization_nav)",
  lidar_explore: "纯雷达自主探索 (lidar_explore)",
  rgbd_explore: "RGB-D 彩色自主探索 (rgbd_explore)",
};

export function createG1StackPanel(mountEl, opts = {}) {
  if (!mountEl) return { update() {} };

  const uid = `g1p_${Math.random().toString(36).slice(2, 8)}`;
  mountEl.hidden = true;
  mountEl.innerHTML = `
    <div class="card" style="border-left:4px solid #0284c7; margin-bottom:16px;">
      <div class="card-header" style="margin-bottom:10px; padding-bottom:8px; flex-wrap:wrap; gap:8px;">
        <div style="display:flex; align-items:center; gap:8px; flex-wrap:wrap;">
          <span class="card-title">Unitree G1 Orin NX · 一站式建图 / 观测 / 控制</span>
          <span class="badge badge-no_result" id="${uid}_runBadge">检查中...</span>
          <span class="badge badge-no_result" id="${uid}_webrtcBadge">WebRTC: --</span>
          <span class="badge badge-no_result" id="${uid}_bridgeBadge">Bridge: --</span>
          <span class="badge badge-no_result" id="${uid}_outBadge">底盘: 锁定</span>
          <span class="badge badge-no_result" id="${uid}_d435Badge">D435i: --</span>
        </div>
        <div style="display:flex; align-items:center; gap:6px; flex-wrap:wrap;">
          <span id="${uid}_fgLink" style="font-family:var(--font-mono); font-size:11px; color:var(--text-muted);">Foxglove: --</span>
          <button type="button" class="btn btn-sm" id="${uid}_refreshBtn">↻ 刷新状态</button>
        </div>
      </div>

      <!-- Mode Launcher Row -->
      <div style="display:flex; gap:8px; align-items:center; flex-wrap:wrap; padding:10px 12px; background:var(--bg-subtle); border-radius:var(--radius-sm); margin-bottom:10px;">
        <label style="display:inline-flex; align-items:center; gap:5px; font-size:12px;">
          <span style="color:var(--text-muted); font-weight:600;">运行模式</span>
          <select id="${uid}_modeSel" class="select-clean" style="font-size:12px; padding:4px 8px;">
            ${Object.entries(MODE_LABELS)
              .map(([k, lbl]) => `<option value="${k}">${escapeHtml(lbl)}</option>`)
              .join("")}
          </select>
        </label>

        <label id="${uid}_mapWrap" style="display:none; align-items:center; gap:5px; font-size:12px;">
          <span style="color:var(--text-muted);">已有地图</span>
          <select id="${uid}_mapSel" class="select-clean" style="font-size:11px; padding:4px 6px; max-width:240px; font-family:var(--font-mono);">
            <option value="">点击刷新加载地图会话...</option>
          </select>
          <button type="button" class="btn btn-sm" id="${uid}_reloadMapsBtn" style="padding:2px 6px;">↻</button>
        </label>

        <label style="display:inline-flex; align-items:center; gap:4px; font-size:12px;">
          <span style="color:var(--text-muted);">Foxglove</span>
          <select id="${uid}_fgSel" class="select-clean" style="font-size:11px; padding:3px 6px;">
            <option value="ethernet" selected>有线高画质</option>
            <option value="wifi">Wi-Fi 省带宽</option>
          </select>
        </label>

        <label style="display:inline-flex; align-items:center; gap:4px; font-size:12px; cursor:pointer;" title="默认不勾选：不连接 G1 WebRTC，手机 App 可随时正常控车；仅在需要由本网页控车或自主导航时手动勾选后再启动">
          <input type="checkbox" id="${uid}_connectWebRtcChk">
          <span>🔌 连接 WebRTC 控车（默认不连 · 手机可控）</span>
        </label>

        <div style="display:flex; gap:6px; margin-left:auto; flex-wrap:wrap;">
          <button type="button" class="btn btn-sm btn-primary" id="${uid}_startBtn">▶ 启动 / 切换模式</button>
          <button type="button" class="btn btn-sm btn-danger" id="${uid}_stopBtn">■ 安全停止容器</button>
        </div>
      </div>

      <!-- Live Telemetry Strip -->
      <div id="${uid}_metaStrip" style="display:flex; flex-wrap:wrap; gap:12px; font-family:var(--font-mono); font-size:11px; color:var(--text-muted); margin-bottom:10px; padding:0 2px;">
        <span>定位: --</span>
        <span>位姿: --</span>
        <span>会话: --</span>
        <span>Orin 链路: --</span>
      </div>

      <!-- Quick SLAM / Bridge / Safety Actions -->
      <div style="display:flex; flex-wrap:wrap; gap:6px; align-items:center; margin-bottom:10px;">
        <button type="button" class="btn btn-sm btn-primary" id="${uid}_pullMapBtn">🗺️ 拉取实机 /map</button>
        <button type="button" class="btn btn-sm" data-g1-action="save_snapshot">💾 保存地图快照</button>
        <button type="button" class="btn btn-sm" data-g1-action="optimize_map">🔄 全局 PGO 优化</button>
        <button type="button" class="btn btn-sm" data-g1-action="export_3dgs">🎨 导出 3DGS / COLMAP</button>
        <button type="button" class="btn btn-sm" data-g1-action="relocalize">🧭 触发重定位</button>
        <span style="width:1px; height:18px; background:var(--border); margin:0 2px;"></span>
        <button type="button" class="btn btn-sm" data-g1-action="clear_bridge_preempt" title="清除遥控器抢占或桥接故障锁存">🔓 复位桥接/遥控抢占</button>
        <button type="button" class="btn btn-sm" data-g1-action="clear_manual_override">✅ 恢复自动导航通道</button>
        <button type="button" class="btn btn-sm" data-g1-action="arm_release" title="硬件安全门两步解除第 1 步">1. 预备解急停</button>
        <button type="button" class="btn btn-sm" data-g1-action="confirm_release" title="硬件安全门两步解除第 2 步">2. 确认解急停</button>
        <span style="width:1px; height:18px; background:var(--border); margin:0 2px;"></span>
        <button type="button" class="btn btn-sm" data-g1-action="explore_start" title="需先获取控制 Lease 且授权底盘输出">🧭 启动自主探索</button>
        <button type="button" class="btn btn-sm btn-danger" data-g1-action="explore_stop">⏹ 停止探索</button>
      </div>

      <!-- Collapsible Container Logs -->
      <details id="${uid}_logDetails" style="background:var(--bg-subtle); border:1px solid var(--border); border-radius:var(--radius-sm); padding:6px 10px;">
        <summary style="cursor:pointer; font-size:12px; font-weight:500; user-select:none; display:flex; align-items:center; justify-content:space-between;">
          <span>Orin 容器实时日志 (docker logs robust_slam_g1)</span>
          <button type="button" class="btn btn-sm" id="${uid}_loadLogsBtn" style="padding:1px 8px; font-size:11px;">拉取最近 60 行</button>
        </summary>
        <pre id="${uid}_logPre" style="margin:8px 0 0; max-height:220px; overflow:auto; background:#0f172a; color:#e2e8f0; padding:10px; border-radius:6px; font-size:11px; line-height:1.45; font-family:var(--font-mono);">点击「拉取最近 60 行」查看容器日志...</pre>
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
              `<option value="${escapeHtml(s.map_pcd)}">${escapeHtml(s.name)} (${s.map_pcd_mb || 0} MB${s.has_colored_ply ? " · RGB" : ""})</option>`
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
    mapWrap.style.display = isLoc ? "inline-flex" : "none";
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
      btn.textContent = "启动中...";
      const res = await api.startG1Stack(payload);
      notify(
        connectWebRtc
          ? `已启动 G1 [${res.mode || mode}]（已手动连接 WebRTC，安全门控锁定 nav_output_enabled=false）`
          : `已启动 G1 [${res.mode || mode}]（未连 WebRTC，手机 App 可正常控车）`,
        "success"
      );
      setTimeout(() => api.getG1StackStatus().catch(() => {}), 2500);
    } catch (err) {
      notify(`启动 G1 模式失败: ${err.message}`, "danger");
    } finally {
      btn.disabled = false;
      btn.textContent = "▶ 启动 / 切换模式";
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

  $("pullMapBtn").addEventListener("click", () => {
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
    logDetails.open = true;
    pullLogs();
  });

  return {
    update(state) {
      const desc = state?.descriptor;
      const isG1 = desc?.connector_type === "g1_robust_slam";
      mountEl.hidden = !isG1;
      if (!isG1) {
        return;
      }

      if (lastRobotId !== desc.id) {
        lastRobotId = desc.id;
        sessionsLoaded = false;
      }

      const g1 = state.g1_stack || {};
      const br = g1.bridge || {};
      const sf = g1.safety || {};
      const loc = g1.localization || {};

      const runBadge = $("runBadge");
      if (g1.running) {
        runBadge.textContent = `运行中 · ${g1.active_mode || "active"}`;
        runBadge.className = "badge badge-passed";
      } else if (g1.launcher_connected) {
        runBadge.textContent = "容器已停止 (待启动)";
        runBadge.className = "badge badge-no_result";
      } else {
        runBadge.textContent = "Launcher :8095 离线";
        runBadge.className = "badge badge-failed";
      }

      const webrtcBadge = $("webrtcBadge");
      const wrOk = Boolean(br.webrtc_connected);
      const isDryRun = Boolean(br.dry_run);
      const fsmTxt = br.fsm_id != null && br.fsm_id >= 0 ? `FSM=${br.fsm_id}` : "FSM=--";
      if (wrOk) {
        webrtcBadge.textContent = `WebRTC 在线 · ${fsmTxt}`;
        webrtcBadge.className = "badge badge-passed";
      } else if (g1.bridge_connected && isDryRun) {
        webrtcBadge.textContent = "WebRTC 未连 (手机可控)";
        webrtcBadge.className = "badge badge-no_result";
      } else {
        webrtcBadge.textContent = `WebRTC 未连 · ${fsmTxt}`;
        webrtcBadge.className = `badge ${g1.bridge_connected ? "badge-pending" : "badge-no_result"}`;
      }

      const bridgeBadge = $("bridgeBadge");
      const bState = br.state || (g1.bridge_connected ? "INIT" : "OFFLINE");
      bridgeBadge.textContent = `Bridge: ${bState}${br.fault ? ` (${br.fault})` : ""}`;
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
        outBadge.textContent = "底盘输出: 安全锁定";
        outBadge.className = "badge badge-no_result";
      }

      const d435Badge = $("d435Badge");
      d435Badge.textContent = g1.d435i_detected ? "D435i: 已枚举" : "D435i: 未检测";
      d435Badge.className = `badge ${g1.d435i_detected ? "badge-passed" : "badge-no_result"}`;

      const fgLink = $("fgLink");
      fgLink.textContent = `Foxglove: ${g1.foxglove_preview_url || g1.foxglove_url || "ws://10.30.40.178:8766"}`;

      const metaStrip = $("metaStrip");
      const x = Number(loc.x ?? 0).toFixed(3);
      const y = Number(loc.y ?? 0).toFixed(3);
      const z = Number(loc.z ?? 0).toFixed(3);
      const yawDeg = ((Number(loc.yaw ?? 0) * 180) / Math.PI).toFixed(1);
      metaStrip.innerHTML = `
        <span>定位: <strong>${escapeHtml(loc.state || "OFFLINE")}</strong></span>
        <span>位姿: <strong>(${x}, ${y}, ${z}) m · ${yawDeg}°</strong></span>
        <span>会话: <strong>${escapeHtml(g1.session_name || "--")}</strong></span>
        <span>G1 机身 (${escapeHtml(g1.robot_ip || "192.168.123.161")}): <strong>${g1.robot_reachable ? "可达" : "未知/离线"}</strong></span>
      `;
    },
  };
}
