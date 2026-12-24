// Unitree G1 Live ROS 2 Dynamic Reconfigure Panel (rqt_reconfigure style)
import { api } from "./api.js";
import { escapeHtml } from "./ui-format.js";
import { notify } from "./notify.js";

const CTRL_DISPLAY = {
  pure_pursuit_ff: "前馈 Stanley (pure_pursuit_ff)",
  mpc: "轻量 SE(2) MPC (mpc)",
  mppi: "全向 MPPI-3D (mppi)",
};

const DEFAULT_OPEN_GROUPS = new Set(["core", "speed", "safety"]);

export function createG1ReconfigurePanel(mountEl) {
  if (!mountEl) return { update() {} };

  const uid = `g1rc_${Math.random().toString(36).slice(2, 8)}`;
  mountEl.hidden = true;
  mountEl.innerHTML = `
    <div class="card" style="margin-bottom:0; border-left:3px solid #0ea5e9;">
      <div class="card-header" style="margin-bottom:8px; flex-wrap:wrap; gap:6px;">
        <div style="display:flex; align-items:center; gap:6px; flex-wrap:wrap;">
          <span class="card-title">控制器与实机热调参</span>
          <span class="badge badge-passed" id="${uid}_ctrlBadge" style="font-family:var(--font-mono);">--</span>
        </div>
        <div style="display:flex; align-items:center; gap:4px;">
          <button type="button" class="btn btn-sm" id="${uid}_reloadBtn" style="padding:2px 7px;" title="从 Orin ROS 2 节点实时读取当前生效参数">↻ 读取</button>
          <button type="button" class="btn btn-sm" id="${uid}_clearCostBtn" style="padding:2px 7px;" title="清空动态障碍层与 ROG-Lite 滑窗">🧹 清动态</button>
        </div>
      </div>

      <!-- Active Controller & Config File Banner -->
      <div style="background:var(--bg-subtle); border:1px solid var(--border); border-radius:var(--radius-sm); padding:7px 9px; margin-bottom:8px; font-size:11px; line-height:1.5;">
        <div style="display:flex; justify-content:space-between; gap:6px; flex-wrap:wrap;">
          <span style="color:var(--text-muted);">配置文件:</span>
          <code id="${uid}_cfgFile" style="font-size:10.5px; color:var(--text); word-break:break-all;">/opt/robust_slam/config/g1_mid360_d435i.yaml</code>
        </div>
        <div id="${uid}_summaryLine" style="font-family:var(--font-mono); font-size:10.5px; color:var(--text-muted); margin-top:3px;">
          读取实机 ROS 2 参数中...
        </div>
      </div>

      <!-- rqt_reconfigure Toolbar: Live Toggle + Filter + Batch/Persist Actions -->
      <div style="display:flex; gap:6px; align-items:center; flex-wrap:wrap; margin-bottom:8px;">
        <label style="display:inline-flex; align-items:center; gap:4px; font-size:11.5px; cursor:pointer; user-select:none;" title="开启后拖动滑块松手或修改数值立即下发到 Orin 节点（类似 rqt_reconfigure）">
          <input type="checkbox" id="${uid}_liveChk" checked style="accent-color:var(--accent);">
          <span><strong>实时生效</strong> (Live)</span>
        </label>
        <input type="text" id="${uid}_filterInput" placeholder="过滤参数 (如 vx / yaw / rog)" style="flex:1; min-width:110px; padding:3px 7px; font-size:11px; border:1px solid var(--border); border-radius:var(--radius-sm); background:var(--surface);">
      </div>

      <div style="display:flex; gap:6px; align-items:center; flex-wrap:wrap; margin-bottom:8px;">
        <button type="button" class="btn btn-sm btn-primary" id="${uid}_applyBtn" style="flex:1; padding:4px 8px;">⚡ 热应用改动</button>
        <button type="button" class="btn btn-sm" id="${uid}_persistBtn" style="padding:4px 8px;" title="将当前全部参数热生效并写回 Orin 容器内 YAML 配置文件">💾 写入 YAML</button>
        <span id="${uid}_statusTxt" style="font-size:11px; font-family:var(--font-mono); color:var(--text-muted); width:100%;"></span>
      </div>

      <!-- Dynamic Parameter Groups -->
      <div id="${uid}_groupsWrap" style="display:flex; flex-direction:column; gap:6px; max-height:540px; overflow-y:auto; padding-right:2px;">
        <div style="font-size:12px; color:var(--text-muted); padding:10px; text-align:center;">正在从 Orin NX 读取实时参数...</div>
      </div>
    </div>
  `;

  const $ = (suffix) => mountEl.querySelector(`#${uid}_${suffix}`);
  const ctrlBadge = $("ctrlBadge");
  const cfgFileEl = $("cfgFile");
  const summaryLine = $("summaryLine");
  const liveChk = $("liveChk");
  const filterInput = $("filterInput");
  const applyBtn = $("applyBtn");
  const persistBtn = $("persistBtn");
  const statusTxt = $("statusTxt");
  const groupsWrap = $("groupsWrap");

  let loadedForRobot = "";
  let loading = false;
  let lastPayload = null;
  let pendingEdits = {};
  const openGroups = new Set(DEFAULT_OPEN_GROUPS);

  function fmtVal(val, type) {
    if (val === null || val === undefined) return "--";
    if (type === "bool") return val ? "true" : "false";
    if (type === "int") return String(Math.round(Number(val)));
    if (type === "float") {
      const n = Number(val);
      return Number.isFinite(n) ? Number(n.toFixed(3)).toString() : "--";
    }
    return String(val);
  }

  function updateHeaderSummary(payload) {
    const sm = payload?.summary || {};
    const ctrl = sm.controller_type || "pure_pursuit_ff";
    const route = sm.routing_mode || "FREE_SPACE";
    const pmode = (sm.planning_mode || "2d").toUpperCase();
    const kin = sm.kinematics || "omni";
    const hz = Number(sm.control_rate_hz || 20).toFixed(0);
    ctrlBadge.textContent = `${ctrl} · ${hz}Hz`;
    ctrlBadge.title = CTRL_DISPLAY[ctrl] || ctrl;
    if (payload?.config_file) {
      cfgFileEl.textContent = payload.config_file;
    }
    const vx = sm.max_vx_mps != null ? Number(sm.max_vx_mps).toFixed(2) : "--";
    const vy = sm.max_vy_mps != null ? Number(sm.max_vy_mps).toFixed(2) : "--";
    const wz = sm.max_wz_radps != null ? Number(sm.max_wz_radps).toFixed(2) : "--";
    const nodes = payload?.nodes || {};
    const okNodes = Object.values(nodes).filter(Boolean).length;
    const totalNodes = Object.keys(nodes).length || 3;
    summaryLine.textContent = `${pmode} ${route} (${kin}) · 限速 ${vx}/${vy} m/s · ${wz} rad/s · 节点 ${okNodes}/${totalNodes}`;
  }

  function updateDirtyState() {
    const cnt = Object.keys(pendingEdits).length;
    applyBtn.textContent = cnt > 0 ? `⚡ 热应用 (${cnt}项)` : "⚡ 热应用改动";
  }

  async function pushValues(values, persist = false) {
    const keys = Object.keys(values || {});
    if (!keys.length) return;
    statusTxt.textContent = persist ? "正在热应用并写入 YAML..." : `正在热更新 ${keys.length} 项参数...`;
    statusTxt.style.color = "var(--accent)";
    try {
      const res = await api.setNavLiveParams(values, persist);
      if (res && Array.isArray(res.params) && res.params.length) {
        lastPayload = res;
        for (const k of keys) delete pendingEdits[k];
        updateHeaderSummary(res);
        renderGroups();
      }
      if (res?.ok) {
        const msg = persist
          ? `✅ 已热生效并写入 ${res.config_file || "YAML"}`
          : `✅ 已实时热生效: ${keys.map((k) => `${k}=${values[k]}`).join(", ")}`;
        statusTxt.textContent = msg;
        statusTxt.style.color = "#15803d";
        if (persist) notify(msg, "success");
      } else {
        const err = res?.error || JSON.stringify(res?.node_results || {});
        statusTxt.textContent = `⚠️ 部分节点未生效: ${err}`;
        statusTxt.style.color = "#b91c1c";
        notify(`参数热更新异常: ${err}`, "error");
      }
      updateDirtyState();
    } catch (err) {
      statusTxt.textContent = `❌ 热更新失败: ${err.message}`;
      statusTxt.style.color = "#b91c1c";
      notify(`热调参被拒: ${err.message}`, "error");
    }
  }

  function handleFieldChange(spec, newVal, immediate) {
    pendingEdits[spec.id] = newVal;
    updateDirtyState();
    if (immediate && liveChk.checked) {
      pushValues({ [spec.id]: newVal }, false);
    }
  }

  function renderGroups() {
    const params = lastPayload?.params;
    if (!Array.isArray(params) || !params.length) {
      groupsWrap.innerHTML = `<div style="font-size:11.5px; color:var(--text-muted); padding:10px; text-align:center;">未获取到 ROS 2 参数（请确认 Orin 容器运行中，然后点击右上角「↻ 读取」）</div>`;
      return;
    }
    const q = (filterInput.value || "").trim().toLowerCase();
    const groups = [];
    const groupMap = new Map();
    for (const p of params) {
      if (q) {
        const hay = `${p.id} ${p.param} ${p.label} ${p.group_label} ${p.desc || ""}`.toLowerCase();
        if (!hay.includes(q)) continue;
      }
      if (!groupMap.has(p.group)) {
        const g = { id: p.group, label: p.group_label, items: [] };
        groupMap.set(p.group, g);
        groups.push(g);
      }
      groupMap.get(p.group).items.push(p);
    }

    if (!groups.length) {
      groupsWrap.innerHTML = `<div style="font-size:11.5px; color:var(--text-muted); padding:8px; text-align:center;">无匹配参数</div>`;
      return;
    }

    groupsWrap.innerHTML = "";
    for (const grp of groups) {
      const details = document.createElement("details");
      details.open = Boolean(q) || openGroups.has(grp.id);
      details.style.cssText =
        "border:1px solid var(--border); border-radius:var(--radius-sm); background:var(--surface); padding:5px 8px;";
      details.addEventListener("toggle", () => {
        if (!q) {
          if (details.open) openGroups.add(grp.id);
          else openGroups.delete(grp.id);
        }
      });

      const summary = document.createElement("summary");
      summary.style.cssText =
        "cursor:pointer; font-size:11.5px; font-weight:600; color:var(--text); user-select:none; display:flex; justify-content:space-between; align-items:center;";
      summary.innerHTML = `<span>${escapeHtml(grp.label)}</span><span style="font-size:10px; font-family:var(--font-mono); color:var(--text-muted);">${grp.items.length} 项</span>`;
      details.appendChild(summary);

      const list = document.createElement("div");
      list.style.cssText = "display:flex; flex-direction:column; gap:7px; margin-top:7px;";

      for (const spec of grp.items) {
        const curVal = spec.id in pendingEdits ? pendingEdits[spec.id] : spec.value;
        const isDirty = spec.id in pendingEdits;
        const row = document.createElement("div");
        row.title = `${spec.node}:${spec.param}${spec.desc ? " — " + spec.desc : ""}`;
        row.style.cssText = `padding:4px 6px; border-radius:4px; background:${isDirty ? "rgba(14,165,233,0.08)" : "var(--bg-subtle)"}; border:1px solid ${isDirty ? "#38bdf8" : "transparent"};`;

        if (spec.type === "enum") {
          row.innerHTML = `
            <div style="display:flex; justify-content:space-between; align-items:center; gap:6px; margin-bottom:3px;">
              <span style="font-size:11px; font-weight:600; color:var(--text);">${escapeHtml(spec.label)}</span>
              <code style="font-size:10px; color:var(--text-muted);">${escapeHtml(spec.param)}</code>
            </div>
          `;
          const sel = document.createElement("select");
          sel.className = "select-clean";
          sel.style.cssText = "width:100%; font-size:11px; padding:3px 6px;";
          for (const opt of spec.options || []) {
            const o = document.createElement("option");
            o.value = opt.value;
            o.textContent = opt.label;
            if (String(curVal) === String(opt.value)) o.selected = true;
            sel.appendChild(o);
          }
          sel.addEventListener("change", () => handleFieldChange(spec, sel.value, true));
          row.appendChild(sel);
        } else if (spec.type === "bool") {
          const lbl = document.createElement("label");
          lbl.style.cssText = "display:flex; justify-content:space-between; align-items:center; gap:6px; cursor:pointer; font-size:11px;";
          lbl.innerHTML = `
            <span><strong>${escapeHtml(spec.label)}</strong> <code style="font-size:10px; color:var(--text-muted);">${escapeHtml(spec.param)}</code></span>
          `;
          const cb = document.createElement("input");
          cb.type = "checkbox";
          cb.checked = Boolean(curVal);
          cb.style.accentColor = "var(--accent)";
          cb.addEventListener("change", () => handleFieldChange(spec, cb.checked, true));
          lbl.appendChild(cb);
          row.appendChild(lbl);
        } else {
          // float or int slider + numeric box
          const numVal = curVal != null ? Number(curVal) : Number(spec.min ?? 0);
          const top = document.createElement("div");
          top.style.cssText = "display:flex; justify-content:space-between; align-items:center; gap:6px; margin-bottom:3px;";
          top.innerHTML = `
            <span style="font-size:11px; font-weight:600; color:var(--text);">${escapeHtml(spec.label)}</span>
            <code style="font-size:9.5px; color:var(--text-muted);">${escapeHtml(spec.param)}</code>
          `;
          const ctl = document.createElement("div");
          ctl.style.cssText = "display:flex; align-items:center; gap:6px;";

          const range = document.createElement("input");
          range.type = "range";
          range.min = String(spec.min ?? 0);
          range.max = String(spec.max ?? 1);
          range.step = String(spec.step ?? (spec.type === "int" ? 1 : 0.01));
          range.value = String(numVal);
          range.style.cssText = "flex:1; accent-color:var(--accent); height:16px;";

          const num = document.createElement("input");
          num.type = "number";
          num.min = range.min;
          num.max = range.max;
          num.step = range.step;
          num.value = fmtVal(numVal, spec.type);
          num.style.cssText =
            "width:64px; padding:2px 4px; font-size:11px; font-family:var(--font-mono); text-align:right; border:1px solid var(--border); border-radius:4px; background:var(--surface);";

          const unit = document.createElement("span");
          unit.textContent = spec.unit || "";
          unit.style.cssText = "font-size:10px; color:var(--text-muted); min-width:24px; font-family:var(--font-mono);";

          range.addEventListener("input", () => {
            const v = spec.type === "int" ? Math.round(Number(range.value)) : Number(range.value);
            num.value = fmtVal(v, spec.type);
            pendingEdits[spec.id] = v;
            updateDirtyState();
          });
          range.addEventListener("change", () => {
            const v = spec.type === "int" ? Math.round(Number(range.value)) : Number(range.value);
            handleFieldChange(spec, v, true);
          });
          num.addEventListener("change", () => {
            const raw = Number(num.value);
            if (!Number.isFinite(raw)) return;
            const clamped = Math.max(Number(spec.min ?? -1e9), Math.min(Number(spec.max ?? 1e9), raw));
            const v = spec.type === "int" ? Math.round(clamped) : Number(clamped.toFixed(4));
            range.value = String(v);
            num.value = fmtVal(v, spec.type);
            handleFieldChange(spec, v, true);
          });

          ctl.appendChild(range);
          ctl.appendChild(num);
          ctl.appendChild(unit);
          row.appendChild(top);
          row.appendChild(ctl);
        }

        list.appendChild(row);
      }

      details.appendChild(list);
      groupsWrap.appendChild(details);
    }
  }

  async function reloadParams(silent = false) {
    if (loading) return;
    loading = true;
    try {
      const data = await api.getNavLiveParams();
      lastPayload = data;
      pendingEdits = {};
      updateHeaderSummary(data);
      renderGroups();
      updateDirtyState();
      if (!silent) {
        statusTxt.textContent = `↻ 已同步实机参数 (${new Date().toLocaleTimeString()})`;
        statusTxt.style.color = "var(--text-muted)";
      }
    } catch (err) {
      summaryLine.textContent = `参数读取失败: ${err.message}`;
      if (!silent) notify(`读取实机参数失败: ${err.message}`, "error");
    } finally {
      loading = false;
    }
  }

  $("reloadBtn").addEventListener("click", () => reloadParams(false));
  filterInput.addEventListener("input", renderGroups);

  applyBtn.addEventListener("click", () => {
    if (!Object.keys(pendingEdits).length) {
      notify("当前没有未下发的改动", "info");
      return;
    }
    pushValues({ ...pendingEdits }, false);
  });

  persistBtn.addEventListener("click", () => {
    const allCurrent = {};
    for (const p of lastPayload?.params || []) {
      if (p.available && p.value !== null && p.value !== undefined) {
        allCurrent[p.id] = p.id in pendingEdits ? pendingEdits[p.id] : p.value;
      }
    }
    Object.assign(allCurrent, pendingEdits);
    if (!Object.keys(allCurrent).length) {
      notify("尚无已读取的实机参数可保存", "info");
      return;
    }
    pushValues(allCurrent, true);
  });

  $("clearCostBtn").addEventListener("click", async () => {
    try {
      const res = await api.clearGlobalCostmap();
      notify(res?.message || "已清空 G1 动态障碍代价地图", "success");
    } catch (err) {
      notify(`清空代价地图失败: ${err.message}`, "error");
    }
  });

  return {
    update(state) {
      const desc = state?.descriptor;
      const isG1 = desc?.connector_type === "g1_robust_slam";
      mountEl.hidden = !isG1;
      if (!isG1) return;
      if (loadedForRobot !== desc.id) {
        loadedForRobot = desc.id;
        reloadParams(true);
      } else if (state?.g1_stack?.bridge_connected && (!lastPayload || !lastPayload.ok)) {
        reloadParams(true);
      }
    },
    reload: () => reloadParams(false),
  };
}
