// Motphys Robot Web — Main Application Controller
import { api } from "./api.js";
import { drawer } from "./drawer.js";
import { notify } from "./notify.js";
import { featureAvailability, applyFeatureNavigation } from "./navigation-state.js";
import { initRobotImportModal } from "./robot-import-modal.js";
import { initOverviewTab } from "./tabs/overview.js?v=dir3-precision-3";
import { initJointsTab } from "./tabs/joints.js?v=LOO1-20261124-cancel-map-v5";
import { initActionsTab } from "./tabs/actions.js";
import { initNavigationTab } from "./tabs/navigation.js?v=dir3-precision-3";
import { initPerceptionTab } from "./tabs/perception.js";
import { initPolicyTab } from "./tabs/policy.js";
import { initDiagnosticsTab } from "./tabs/diagnostics.js";

class MotphysRobotApp {
  constructor() {
    this.tabs = {};
    this.activeTabName = "actions";
    this.cachedState = null;
    this.allRobots = [];
  }

  async init() {
    console.log("Initializing Motphys Robot Web Console...");

    // 1. Initialize tabs
    this.tabs.overview = initOverviewTab(document.querySelector("#tabPaneOverview"));
    this.tabs.joints = initJointsTab(document.querySelector("#tabPaneJoints"));
    this.tabs.actions = initActionsTab(document.querySelector("#tabPaneActions"));
    this.tabs.navigation = initNavigationTab(document.querySelector("#tabPaneNavigation"));
    this.tabs.perception = initPerceptionTab(document.querySelector("#tabPanePerception"));
    this.tabs.policy = initPolicyTab(document.querySelector("#tabPanePolicy"));
    this.tabs.diagnostics = initDiagnosticsTab(document.querySelector("#tabPaneDiagnostics"));

    // 2. Setup tab navigation switching
    this._setupTabSwitching();
    const requestedTab = new URLSearchParams(window.location.search).get("tab");
    if (requestedTab && this.tabs[requestedTab]) this.switchTab(requestedTab);
    else this.switchTab("actions");

    // 3. Setup header controls (robot selector, auth pills, E-Stop)
    this._setupHeaderControls();

    // 4. Setup keyboard shortcuts (Space / Shift+Space for E-Stop)
    this._setupKeyboardShortcuts();

    // 5. Setup E-Stop modal, lease modal & dynamic Robot Import Wizard
    this._setupModals();
    this.importModal = initRobotImportModal({
      onRobotsChanged: async (switchToId = null, jumpToJoints = false) => {
        await this._loadRobots(switchToId);
        if (jumpToJoints) this.switchTab("joints");
      },
    });
    const importBtn = document.querySelector("#btnOpenRobotImport");
    if (importBtn) {
      importBtn.addEventListener("click", () => this.importModal.open());
    }

    // 6. Fetch robot registry and connect SSE
    await this._loadRobots();
    window.addEventListener("motphys:reload-robots", async (ev) => {
      const preferred = ev?.detail?.switchToId || null;
      await this._loadRobots(preferred);
    });

    // 7. Subscribe to real-time telemetry stream
    api.subscribe((state) => this._onTelemetry(state));

    console.log("Motphys Robot Web initialized successfully.");
  }

  _setupTabSwitching() {
    const tabBtns = document.querySelectorAll(".tab-btn");
    tabBtns.forEach((btn) => {
      btn.addEventListener("click", () => {
        const tabName = btn.getAttribute("data-tab");
        this.switchTab(tabName);
      });
    });
  }

  switchTab(tabName) {
    if (!this.tabs[tabName]) return;
    if (this.featureState?.[tabName]?.enabled === false) {
      this._showToast(this.featureState[tabName].reason, "info");
      return;
    }
    this.activeTabName = tabName;

    // Update buttons
    document.querySelectorAll(".tab-btn").forEach((b) => {
      const match = b.getAttribute("data-tab") === tabName;
      b.setAttribute("aria-selected", match ? "true" : "false");
    });

    // Update panels
    document.querySelectorAll(".tab-panel").forEach((p) => {
      p.classList.remove("active");
    });
    const activePanel = document.querySelector(`#tabPane${capitalize(tabName)}`);
    if (activePanel) {
      activePanel.classList.add("active");
    }

    const crumb = document.querySelector("#currentSectionCrumb");
    if (crumb) crumb.textContent = document.querySelector(`[data-tab="${tabName}"]`)?.textContent.trim() || tabName;

    // Trigger update on active tab if state is cached
    if (this.cachedState && this.tabs[tabName] && typeof this.tabs[tabName].update === "function") {
      this.tabs[tabName].update(this.cachedState);
    }
  }

  async _loadRobots(preferredRobotId = null) {
    try {
      const res = await api.getRobots();
      this.allRobots = res.robots || [];
      const selector = document.querySelector("#robotSelector");
      selector.innerHTML = "";

      this.allRobots.forEach((r) => {
        const opt = document.createElement("option");
        opt.value = r.id;
        const customTag = r.is_custom ? " [已导入]" : "";
        opt.textContent = `${r.name}${customTag} (${r.robot_type} · ${r.dof} DOF)`;
        selector.appendChild(opt);
      });

      window.dispatchEvent(new CustomEvent("motphys:robots-updated", { detail: { robots: this.allRobots } }));

      // Determine target robot (explicitly requested > URL param > current if still exists > live G1 real robot > r1pro-mock > first)
      const requestedRobot = preferredRobotId || new URLSearchParams(window.location.search).get("robot");
      const requestedTab = new URLSearchParams(window.location.search).get("tab");
      let targetId = null;
      if (requestedRobot && this.allRobots.some((r) => r.id === requestedRobot)) {
        targetId = requestedRobot;
      } else if (api.currentRobotId && this.allRobots.some((r) => r.id === api.currentRobotId) && preferredRobotId === null && this.cachedState) {
        targetId = api.currentRobotId;
      } else {
        const liveG1 = this.allRobots.find((r) => r.connector_type === "g1_robust_slam");
        targetId = liveG1
          ? liveG1.id
          : this.allRobots.find((r) => r.id === "r1pro-mock")
          ? "r1pro-mock"
          : this.allRobots[0]?.id;
      }
      if (targetId) {
        selector.value = targetId;
        const needSwitch = targetId !== api.currentRobotId || !api.sse;
        if (needSwitch) {
          await api.setRobotId(targetId, !this.allRobots.some((r) => r.id === api.currentRobotId));
          this.cachedState = null;
          drawer.close();
        }
        const robot = this.allRobots.find((r) => r.id === targetId);
        if (robot) {
          this._updateCapabilitiesUI(robot.capabilities);
          if (!requestedTab && robot.connector_type === "g1_robust_slam" && this.activeTabName !== "navigation") {
            this.switchTab("navigation");
          }
        }
        this._syncRemoveRobotButton(robot);
      }
    } catch (err) {
      console.error("Failed to load robots:", err);
      this._showToast(`加载机器人列表失败: ${err.message}`, "danger");
    }
  }

  _syncRemoveRobotButton(robot) {
    const btn = document.querySelector("#btnRemoveActiveCustomRobot");
    if (!btn) return;
    // Never place a destructive "remove live channel" button in the primary top bar
    // for configured real robots (live bridge management belongs in Diagnostics).
    const removable = Boolean(robot && robot.is_custom);
    btn.hidden = !removable;
    if (removable) {
      btn.dataset.robotId = robot.id;
      btn.dataset.isCustom = "1";
      btn.textContent = "移除机型";
    } else {
      delete btn.dataset.robotId;
      delete btn.dataset.isCustom;
    }
  }

  _setupHeaderControls() {
    // Contextual delete button for currently selected imported custom robot / runtime bridge
    const removeBtn = document.querySelector("#btnRemoveActiveCustomRobot");
    if (removeBtn) {
      removeBtn.addEventListener("click", async () => {
        const rid = removeBtn.dataset.robotId;
        const isCustom = removeBtn.dataset.isCustom === "1";
        if (!rid) return;
        const robot = this.allRobots.find((r) => r.id === rid);
        const label = robot?.name || rid;
        if (!confirm(`确定移除「${label}」(${rid})？移除后将自动切回 R1 Pro。`)) return;
        try {
          if (isCustom) await api.deleteCustomRobot(rid);
          else await api.unregisterLiveBridge(rid);
          this._showToast(`已移除机型: ${label}`, "info");
          await this._loadRobots("r1pro-mock");
        } catch (err) {
          this._showToast(`移除机型失败: ${err.message}`, "danger");
        }
      });
    }

    // Robot Selector change
    const selector = document.querySelector("#robotSelector");
    selector.addEventListener("change", async (e) => {
      const newId = e.target.value;
      const oldId = api.currentRobotId;
      selector.disabled = true;
      try {
        await api.setRobotId(newId);
        this.cachedState = null;
        drawer.close();
      } catch (err) {
        selector.value = oldId;
        this._showToast(`切换失败，旧机心跳已停止；未向新机授权: ${err.message}`, "danger");
        return;
      } finally {
        selector.disabled = false;
      }
      const switchedRobot = this.allRobots.find((r) => r.id === newId);
      this._showToast(`已切换至机器人: ${switchedRobot?.name || newId.replace(/-mock$/i, "")}`, "info");

      // Verify capabilities & auto switch away from navigation tab if unsupported
      const robot = this.allRobots.find((r) => r.id === newId);
      if (robot) {
        this._updateCapabilitiesUI(robot.capabilities);
      }
      this._syncRemoveRobotButton(robot);
    });

    // Task Permission Pill click -> quick switch
    const authPill = document.querySelector("#headerAuthPill");
    authPill.addEventListener("click", async () => {
      const current = authPill.getAttribute("data-perm") || "operator";
      const next = current === "viewer" ? "operator" : current === "operator" ? "admin" : "viewer";
      try {
        await api.setPermission(next, "operator@motphys");
        this._showToast(`已切换高层任务权限为: ${next}`, "info");
      } catch (err) {
        this._showToast(`权限切换失败: ${err.message}`, "danger");
      }
    });

    // Lease Pill click -> toggle lease
    const leasePill = document.querySelector("#headerLeasePill");
    leasePill.addEventListener("click", async () => {
      const isAcquired = leasePill.getAttribute("data-active") === "true";
      if (!isAcquired) {
        // Open lease acquire modal
        document.querySelector("#modalLeaseAcquire").classList.add("open");
      } else {
        const ok = confirm("确认主动释放底层控制 Lease 并停止所有任务？");
        if (ok) {
          try {
            await api.releaseLease();
            this._showToast("已释放底层 Lease 并安全停机", "info");
          } catch (err) {
            this._showToast(`释放 Lease 失败: ${err.message}`, "danger");
          }
        }
      }
    });

    // Header Global E-Stop / One-Click Clear Button
    const estopBtn = document.querySelector("#headerEstopBtn");
    estopBtn.addEventListener("click", async () => {
      if (estopBtn.dataset.locked === "true") {
        await this.clearEstopAndResume();
        return;
      }
      this.triggerEstop("Header E-Stop Button Clicked");
    });
  }

  async clearEstopAndResume() {
    const estopModal = document.querySelector("#modalEstopLatched");
    try {
      await api.clearEstop("operator@motphys");
      const desc = this.cachedState?.descriptor;
      const auth = this.cachedState?.authority;
      let leaseResumed = false;
      if (
        desc?.connector_type === "g1_robust_slam" &&
        !auth?.lease_active &&
        (auth?.task_permission || "operator") !== "viewer"
      ) {
        try {
          const lr = await api.acquireLease("operator@motphys", auth?.task_permission || "operator");
          if (lr?.authority?.lease_id) {
            api.startHeartbeat(lr.authority.lease_id);
            leaseResumed = true;
          }
        } catch (_e) {
          // Non-fatal: operator can still manually acquire lease if blocked by other interlock
        }
      }
      estopModal?.classList.remove("open");
      const st = await api.getState().catch(() => null);
      if (st) api._notify(st);
      this._showToast(
        leaseResumed
          ? "急停已解除（安全门、桥接与控制权限已同步恢复），现在可以直接运动"
          : "急停已解除（安全门与桥接已同步复位），现在可以正常运动",
        "success"
      );
    } catch (err) {
      this._showToast(`解除急停失败: ${err.message}`, "danger");
    }
  }

  _setupKeyboardShortcuts() {
    window.addEventListener("keydown", (e) => {
      // Space or Shift+Space for immediate E-Stop bypass
      if (e.code === "Space") {
        // If user is typing in input or textarea, only trigger if Shift/Ctrl/Alt is held
        const inInput = ["INPUT", "TEXTAREA", "SELECT"].includes(e.target.tagName);
        if (!inInput || e.shiftKey || e.ctrlKey || e.altKey) {
          e.preventDefault();
          this.triggerEstop("Keyboard Shortcut Space / Shift+Space");
        }
      }
    });
  }

  async triggerEstop(reason = "Manual Trigger") {
    try {
      const res = await api.triggerEstop(reason);
      this._showToast("软件急停已锁存，运动与工作流已立即停止（软件急停 ≠ 硬件断电）", "danger");
      document.querySelector("#modalEstopLatched").classList.add("open");
      document.querySelector("#estopReasonDetail").textContent = `原因: ${reason} (时间: ${new Date().toLocaleTimeString()})`;
    } catch (err) {
      console.error("E-Stop trigger failed:", err);
      this._showToast(`急停触发失败: ${err.message}`, "danger");
    }
  }

  _setupModals() {
    // E-Stop Latched Modal
    document.querySelector("#btnClearEstopModalBtn").addEventListener("click", async () => {
      await this.clearEstopAndResume();
    });

    // Lease Acquisition Modal
    const leaseModal = document.querySelector("#modalLeaseAcquire");
    document.querySelector("#btnCancelLeaseAcquire").addEventListener("click", () => {
      leaseModal.classList.remove("open");
    });

    document.querySelector("#btnConfirmLeaseAcquire").addEventListener("click", async () => {
      const operatorName = document.querySelector("#leaseOperatorInput").value.trim() || "operator@motphys";
      const taskPerm = document.querySelector("#leasePermSelect").value;
      const confirmCheck = document.querySelector("#chkConfirmLeaseSafety").checked;

      if (!confirmCheck) {
        this._showToast("请先勾选确认安全事项：已确认机器人周边 1.5 米无障碍与人员干涉。", "danger");
        return;
      }

      try {
        const res = await api.acquireLease(operatorName, taskPerm);
        const leaseId = res.authority.lease_id;
        api.startHeartbeat(leaseId);
        leaseModal.classList.remove("open");
        this._showToast(`已获取控制 Lease [${leaseId}]，3s 心跳看门狗已激活`, "success");
      } catch (err) {
        this._showToast(`申请 Lease 失败: ${err.message}`, "danger");
      }
    });
  }

  _updateCapabilitiesUI(caps) {
    if (!caps) return;
    this.featureState = featureAvailability(caps);
    applyFeatureNavigation(document.querySelectorAll(".primary-nav [data-tab]"), this.featureState);
    const note = document.querySelector("#featureAvailabilityNote");
    if (note) {
      const unavailable = Object.values(this.featureState).filter(feature => !feature.enabled);
      note.textContent = unavailable.length ? unavailable.map(feature => `${feature.label}：${feature.reason}`).join("；") : "全部功能入口可用 · 运动控制受安全权限与 Lease 租约门禁约束";
    }
    if (this.featureState[this.activeTabName]?.enabled === false) this.switchTab("overview");
  }

  _onTelemetry(state) {
    if (!state) return;
    this.cachedState = state;
    const desc = state.descriptor || {};
    const obs = state.observation || {};
    const auth = state.authority || {};

    if (!obs.connected) api.stopHeartbeat();

    // 1. Update Header Mode Pill (ONLINE / SIM / REAL)
    const modePill = document.querySelector("#headerModePill");
    const rawMode = desc.integration_status === "unimplemented" ? "OFFLINE" : (desc.mode || "mock").toUpperCase();
    const displayMode = rawMode === "MOCK" ? "ONLINE" : rawMode;
    if (modePill) {
      modePill.textContent = displayMode;
      modePill.className = `pill-badge ${displayMode === "ONLINE" ? "pill-online" : displayMode === "REAL" ? "pill-real" : displayMode === "SIM" ? "pill-sim" : "pill-mock"}`;
    }
    const modeDisclosure = document.querySelector("#workspaceModeDisclosure");
    if (modeDisclosure) {
      if (desc.connector_type === "g1_robust_slam") {
        const roTag = desc.readonly_only ? "只读镜像" : "安全门受控";
        modeDisclosure.textContent = `G1 ORIN SLAM (${obs.connected ? "在线" : "未连"}) · ${roTag} · ${desc.endpoint || ""}`;
      } else if (desc.connector_type === "ros2_bridge") {
        const roTag = desc.readonly_only ? "只读镜像" : "受控连接";
        modeDisclosure.textContent = `ROS 2 BRIDGE (${obs.connected ? "在线" : "未连"}) · ${roTag} · ${desc.endpoint || ""}`;
      } else if (desc.integration_status === "unimplemented") {
        modeDisclosure.textContent = `OFFLINE · 连接器未就绪`;
      } else {
        modeDisclosure.textContent = `EDGE SYNC · 实时遥测在线`;
      }
    }

    // 2. Update Header Auth Pill
    const authPill = document.querySelector("#headerAuthPill");
    const perm = auth.task_permission || "operator";
    if (authPill) {
      authPill.setAttribute("data-perm", perm);
      authPill.textContent = `角色: ${perm.toUpperCase()}`;
    }

    // 3. Update Header Lease Pill
    const leasePill = document.querySelector("#headerLeasePill");
    if (leasePill) {
      if (auth.lease_active) {
        leasePill.setAttribute("data-active", "true");
        leasePill.className = "pill-badge pill-auth active";
        leasePill.innerHTML = `<span class="lease-dot" style="background:var(--success);"></span> Lease: ${auth.lease_id || "Active"}`;
      } else {
        leasePill.setAttribute("data-active", "false");
        leasePill.className = "pill-badge pill-auth";
        leasePill.innerHTML = `<span class="lease-dot"></span> 租约: 只读`;
      }
    }

    // 4. Update Header E-Stop / One-Click Clear Button state (covers both web E-Stop and Orin safety/bridge lock)
    const estopBtn = document.querySelector("#headerEstopBtn");
    if (estopBtn) {
      const g1 = state.g1_stack || {};
      const g1Locked = Boolean(
        desc.connector_type === "g1_robust_slam" &&
          g1.bridge_connected &&
          ((g1.safety?.estop_state && g1.safety.estop_state !== "NONE") ||
            g1.bridge?.state === "SAFETY_FAULT" ||
            g1.bridge?.state === "REMOTE_PREEMPTED")
      );
      const anyLocked = Boolean(auth.estop_latched || g1Locked);
      estopBtn.dataset.locked = anyLocked ? "true" : "false";
      if (anyLocked) {
        estopBtn.classList.add("latched");
        estopBtn.style.background = "";
        estopBtn.style.borderColor = "";
        estopBtn.innerHTML = `
          <svg width="14" height="14" viewBox="0 0 24 24" fill="none" stroke="currentColor" stroke-width="2.3" stroke-linecap="round" stroke-linejoin="round">
            <rect x="3" y="11" width="18" height="11" rx="2"></rect>
            <path d="M7 11V7a5 5 0 0 1 9.9-1"></path>
          </svg>
          解除急停 (恢复运动)
        `;
        estopBtn.title = "点击一键解除网页急停、Orin 安全门锁存与桥接抢占，恢复正常运动";
      } else {
        estopBtn.classList.remove("latched");
        estopBtn.style.background = "";
        estopBtn.style.borderColor = "";
        estopBtn.title = "免租约全局急停 (快捷键 Space / Shift+Space)。注意：软件急停 ≠ 硬件断电急停";
        estopBtn.innerHTML = `
          <svg width="14" height="14" viewBox="0 0 24 24" fill="none" stroke="currentColor" stroke-width="2.3" stroke-linecap="round" stroke-linejoin="round">
            <circle cx="12" cy="12" r="9"></circle>
            <line x1="12" y1="8" x2="12" y2="12"></line>
            <line x1="12" y1="16" x2="12.01" y2="16"></line>
          </svg>
          软件急停 (Space)
        `;
      }
    }

    // 5. Update Connection & Age Indicator (1Hz rolling-average display with tabular-nums to prevent flicker)
    const ageEl = document.querySelector("#headerConnAge");
    if (ageEl) {
      if (!ageEl.dataset.styled) {
        ageEl.style.fontVariantNumeric = "tabular-nums";
        ageEl.style.display = "inline-block";
        ageEl.style.minWidth = "86px";
        ageEl.style.textAlign = "right";
        ageEl.dataset.styled = "1";
      }
      const rid = desc.id || "";
      const connFlag = Boolean(obs.connected);
      const nowMs = Date.now();
      if (this._connStatRobot !== rid || this._connStatOnline !== connFlag) {
        this._connStatRobot = rid;
        this._connStatOnline = connFlag;
        this._connStatLastRender = 0;
        this._connAgeSamples = [];
        this._connHzSamples = [];
      }
      if (Number.isFinite(obs.feedback_age_ms)) this._connAgeSamples.push(Number(obs.feedback_age_ms));
      if (Number.isFinite(obs.measured_hz)) this._connHzSamples.push(Number(obs.measured_hz));
      if (!this._connStatLastRender || nowMs - this._connStatLastRender >= 1000) {
        this._connStatLastRender = nowMs;
        const avgAge = this._connAgeSamples.length
          ? Math.round(this._connAgeSamples.reduce((a, b) => a + b, 0) / this._connAgeSamples.length)
          : Math.round(obs.feedback_age_ms || 18);
        const avgHz = this._connHzSamples.length
          ? Math.round(this._connHzSamples.reduce((a, b) => a + b, 0) / this._connHzSamples.length)
          : Math.round(obs.measured_hz || 30);
        this._connAgeSamples = [];
        this._connHzSamples = [];
        if (connFlag) {
          ageEl.textContent = `${avgAge}ms · ${avgHz}Hz`;
          ageEl.style.color = "var(--success)";
        } else {
          ageEl.textContent = `断联 · ${avgAge}ms`;
          ageEl.style.color = "var(--danger)";
        }
      }
    }

    // 6. Update Capabilities visibility
    this._updateCapabilitiesUI(desc.capabilities);

    // 7. Route update to active tab
    if (this.tabs[this.activeTabName] && typeof this.tabs[this.activeTabName].update === "function") {
      this.tabs[this.activeTabName].update(state);
    }
  }

  _showToast(msg, type = "info") {
    notify(msg, type);
  }
}

function capitalize(s) {
  if (!s) return "";
  return s.charAt(0).toUpperCase() + s.slice(1);
}

// Instantiate and boot on DOM ready
document.addEventListener("DOMContentLoaded", () => {
  const app = new MotphysRobotApp();
  window.__MOTPHYS_ROBOT_APP__ = app;
  app.init();
});
