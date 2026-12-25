// Unitree G1 Live ROS 2 Dynamic Reconfigure Panel (Direction 3 · Warm Tactile Precision Ledger)
import { api } from "./api.js";
import { escapeHtml } from "./ui-format.js";
import { notify } from "./notify.js";

const DEFAULT_OPEN_GROUPS = new Set(["core", "speed", "safety"]);

export function createG1ReconfigurePanel(mountEl) {
  if (!mountEl) return { update() {} };

  const uid = `g1rc_${Math.random().toString(36).slice(2, 8)}`;
  mountEl.hidden = true;
  mountEl.innerHTML = `
    <div class="card" style="margin-bottom:0;">
      <div class="card-header" style="margin-bottom:10px; padding-bottom:8px; flex-wrap:wrap; gap:6px;">
        <div style="display:flex; align-items:center; gap:8px; flex-wrap:wrap;">
          <span class="card-title" id="${uid}_title">导航参数热调 (rqt_reconfigure)</span>
        </div>
        <span id="${uid}_ctrlBadge" style="font-family:var(--font-mono); font-size:11px; color:var(--text-subtle); font-weight:600;">--</span>
      </div>

      <div class="dir3-yaml-bar" id="${uid}_cfgFile">/opt/robust_slam/config/g1_mid360_d435i.yaml</div>
      <div id="${uid}_summaryLine" style="font-family:var(--font-mono); font-size:11px; color:var(--text-muted); margin:7px 0 9px; font-variant-numeric:tabular-nums;">
        正在读取实机 ROS 2 参数...
      </div>

      <!-- Filter + Live Toggle + Clear Costmap -->
      <div style="display:flex; gap:6px; align-items:center; margin-bottom:10px;">
        <input type="text" id="${uid}_filterInput" placeholder="过滤参数 (vx / yaw / rog)" style="flex:1; min-width:0; height:30px; padding:0 9px; font-size:11.5px; border:1px solid var(--border-strong); border-radius:var(--radius-md); background:var(--bg-app);">
        <label style="display:inline-flex; align-items:center; gap:5px; font-size:11.5px; font-weight:600; color:var(--text-main); cursor:pointer; user-select:none; white-space:nowrap;" title="开启后松开滑块或改数值即刻下发到 Orin 节点">
          <input type="checkbox" id="${uid}_liveChk" checked style="accent-color:var(--accent);">
          <span>实时</span>
        </label>
        <button type="button" class="btn btn-sm" id="${uid}_clearCostBtn" style="height:30px; padding:0 9px; white-space:nowrap;" title="清空动态障碍代价层与 ROG-Lite 滑窗">清动态</button>
      </div>

      <!-- Hairline Parameter Groups -->
      <div id="${uid}_groupsWrap" style="display:flex; flex-direction:column; gap:8px; max-height:460px; overflow-y:auto; padding-right:2px;">
        <div style="font-size:12px; color:var(--text-muted); padding:10px; text-align:center;">正在从 Orin NX 读取实时参数...</div>
      </div>

      <div id="${uid}_statusTxt" style="font-size:11px; font-family:var(--font-mono); color:var(--text-subtle); margin-top:8px; min-height:15px;"></div>

      <!-- Precision Action Footer -->
      <div style="display:flex; gap:6px; margin-top:8px; padding-top:10px; border-top:1px solid var(--border);">
        <button type="button" class="btn btn-sm" id="${uid}_reloadBtn" style="height:32px; padding:0 10px;">重新读取</button>
        <button type="button" class="btn btn-sm" id="${uid}_applyBtn" style="height:32px; padding:0 10px;">热应用</button>
        <button type="button" class="btn btn-sm btn-primary" id="${uid}_persistBtn" style="flex:1; height:32px;">写入 YAML 配置文件</button>
      </div>
    </div>
  `;

  const $ = (suffix) => mountEl.querySelector(`#${uid}_${suffix}`);
  const titleEl = $("title");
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
  let currentIsG1 = false;
  let reqSeq = 0;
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
    ctrlBadge.textContent = `${ctrl} (${hz} Hz)`;
    if (payload?.config_file) {
      cfgFileEl.textContent = payload.config_file;
    }
    const vx = sm.max_vx_mps != null ? Number(sm.max_vx_mps).toFixed(2) : "--";
    const vy = sm.max_vy_mps != null ? Number(sm.max_vy_mps).toFixed(2) : "--";
    const wz = sm.max_wz_radps != null ? Number(sm.max_wz_radps).toFixed(2) : "--";
    const nodes = payload?.nodes || {};
    const okNodes = Object.values(nodes).filter(Boolean).length;
    const totalNodes = Object.keys(nodes).length || 3;
    summaryLine.textContent = `${pmode} ${route} (${kin}) | 限速 ${vx}/${vy} m/s, ${wz} rad/s | 节点 ${okNodes}/${totalNodes}`;
  }

  function updateDirtyState() {
    const cnt = Object.keys(pendingEdits).length;
    applyBtn.textContent = cnt > 0 ? `热应用 (${cnt})` : "热应用";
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
          ? `已热生效并写入 ${res.config_file || "YAML"}`
          : `已热生效: ${keys.map((k) => `${k}=${values[k]}`).join(", ")}`;
        statusTxt.textContent = msg;
        statusTxt.style.color = "var(--success)";
        if (persist) notify(msg, "success");
      } else {
        const err = res?.error || JSON.stringify(res?.node_results || {});
        statusTxt.textContent = `部分节点未生效: ${err}`;
        statusTxt.style.color = "var(--danger)";
        notify(`参数热更新异常: ${err}`, "error");
      }
      updateDirtyState();
    } catch (err) {
      statusTxt.textContent = `热更新失败: ${err.message}`;
      statusTxt.style.color = "var(--danger)";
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
      groupsWrap.innerHTML = currentIsG1
        ? `<div style="font-size:11.5px; color:var(--text-muted); padding:10px; text-align:center;">Orin 节点未在线（开机启动容器后点击「重新读取」）</div>`
        : `<div style="font-size:11.5px; color:var(--text-muted); padding:10px; text-align:center;">当前机型暂未提供在线可调参数，请点击「重新读取」重试</div>`;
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
        "border-top:1px solid var(--border); padding-top:7px;";
      details.addEventListener("toggle", () => {
        if (!q) {
          if (details.open) openGroups.add(grp.id);
          else openGroups.delete(grp.id);
        }
      });

      const summary = document.createElement("summary");
      summary.style.cssText =
        "cursor:pointer; font-size:11.5px; font-weight:700; color:var(--text-muted); user-select:none; display:flex; justify-content:space-between; align-items:center; padding-bottom:4px;";
      summary.innerHTML = `<span>${escapeHtml(grp.label)}</span><span style="font-size:10.5px; font-family:var(--font-mono); color:var(--text-subtle);">${grp.items.length} 项</span>`;
      details.appendChild(summary);

      const list = document.createElement("div");
      list.style.cssText = "display:flex; flex-direction:column;";

      for (const spec of grp.items) {
        const curVal = spec.id in pendingEdits ? pendingEdits[spec.id] : spec.value;
        const isDirty = spec.id in pendingEdits;
        const row = document.createElement("div");
        row.title = `${spec.node}:${spec.param}${spec.desc ? " — " + spec.desc : ""}`;

        if (spec.type === "enum") {
          row.style.cssText = `padding:6px 2px; border-bottom:1px solid var(--bg-subtle);`;
          row.innerHTML = `
            <div style="display:flex; justify-content:space-between; align-items:center; gap:6px; margin-bottom:4px;">
              <span class="dir3-param-name">${escapeHtml(spec.label)}</span>
              <span class="dir3-param-key" style="margin:0;">${escapeHtml(spec.param)}</span>
            </div>
          `;
          const sel = document.createElement("select");
          sel.className = "select-clean";
          sel.style.cssText = "width:100%; height:30px; font-size:11.5px; padding:0 8px;";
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
          row.style.cssText = `padding:7px 2px; border-bottom:1px solid var(--bg-subtle);`;
          const lbl = document.createElement("label");
          lbl.style.cssText = "display:flex; justify-content:space-between; align-items:center; gap:6px; cursor:pointer;";
          lbl.innerHTML = `<div><span class="dir3-param-name">${escapeHtml(spec.label)}</span><span class="dir3-param-key">${escapeHtml(spec.param)}</span></div>`;
          const cb = document.createElement("input");
          cb.type = "checkbox";
          cb.checked = Boolean(curVal);
          cb.style.accentColor = "var(--accent)";
          cb.addEventListener("change", () => handleFieldChange(spec, cb.checked, true));
          lbl.appendChild(cb);
          row.appendChild(lbl);
        } else {
          row.className = `dir3-param-row${isDirty ? " dirty" : ""}`;
          const numVal = curVal != null ? Number(curVal) : Number(spec.min ?? 0);
          const unitStr = spec.unit ? ` ${spec.unit}` : "";

          const meta = document.createElement("div");
          meta.innerHTML = `<span class="dir3-param-name">${escapeHtml(spec.label)}</span><span class="dir3-param-key">${escapeHtml(spec.param)}</span>`;

          const range = document.createElement("input");
          range.type = "range";
          range.min = String(spec.min ?? 0);
          range.max = String(spec.max ?? 1);
          range.step = String(spec.step ?? (spec.type === "int" ? 1 : 0.01));
          range.value = String(numVal);
          range.style.cssText = "width:100%; accent-color:var(--accent); cursor:pointer;";

          const valBox = document.createElement("input");
          valBox.type = "text";
          valBox.className = "dir3-param-val";
          valBox.value = `${fmtVal(numVal, spec.type)}${unitStr}`;
          valBox.setAttribute("aria-label", spec.label);

          range.addEventListener("input", () => {
            const v = spec.type === "int" ? Math.round(Number(range.value)) : Number(range.value);
            valBox.value = `${fmtVal(v, spec.type)}${unitStr}`;
            pendingEdits[spec.id] = v;
            row.classList.add("dirty");
            updateDirtyState();
          });
          range.addEventListener("change", () => {
            const v = spec.type === "int" ? Math.round(Number(range.value)) : Number(range.value);
            handleFieldChange(spec, v, true);
          });
          valBox.addEventListener("change", () => {
            const raw = parseFloat(String(valBox.value).replace(/[^\d.\-]/g, ""));
            if (!Number.isFinite(raw)) {
              valBox.value = `${fmtVal(numVal, spec.type)}${unitStr}`;
              return;
            }
            const clamped = Math.max(Number(spec.min ?? -1e9), Math.min(Number(spec.max ?? 1e9), raw));
            const v = spec.type === "int" ? Math.round(clamped) : Number(clamped.toFixed(4));
            range.value = String(v);
            valBox.value = `${fmtVal(v, spec.type)}${unitStr}`;
            handleFieldChange(spec, v, true);
          });

          row.appendChild(meta);
          row.appendChild(range);
          row.appendChild(valBox);
        }

        list.appendChild(row);
      }

      details.appendChild(list);
      groupsWrap.appendChild(details);
    }
  }

  async function reloadParams(silent = false) {
    const seq = ++reqSeq;
    const isG1AtCall = currentIsG1;
    try {
      const data = await api.getNavLiveParams();
      if (seq !== reqSeq) return;
      lastPayload = data;
      pendingEdits = {};
      updateHeaderSummary(data);
      renderGroups();
      updateDirtyState();
      if (!silent) {
        statusTxt.textContent = `已同步参数 (${new Date().toLocaleTimeString()})`;
        statusTxt.style.color = "var(--text-muted)";
      }
    } catch (err) {
      if (seq !== reqSeq) return;
      summaryLine.textContent = isG1AtCall
        ? "Orin 离线（开机后点「重新读取」同步实机参数）"
        : `读取参数失败: ${err.message}`;
      if (!silent) notify(`读取导航参数失败: ${err.message}`, "error");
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
      const navCap = Boolean(desc?.capabilities?.navigation);
      currentIsG1 = isG1;
      mountEl.hidden = !navCap;
      if (!navCap) return;
      if (titleEl) {
        titleEl.textContent = isG1 ? "实机参数热调 (rqt_reconfigure)" : "导航参数热调 (rqt_reconfigure)";
      }
      if (loadedForRobot !== desc.id) {
        loadedForRobot = desc.id;
        lastPayload = null;
        pendingEdits = {};
        if (cfgFileEl) cfgFileEl.textContent = isG1 ? "/opt/robust_slam/config/g1_mid360_d435i.yaml" : "正在加载配置文件...";
        summaryLine.textContent = "正在读取导航参数...";
        reloadParams(true);
      } else if (isG1 && state?.g1_stack?.bridge_connected && (!lastPayload || !lastPayload.ok)) {
        reloadParams(true);
      }
    },
    reload: () => reloadParams(false),
  };
}
