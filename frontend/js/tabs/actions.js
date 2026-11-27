// Tab 3: Atomic Actions, Workflow Sequences & Loop Execution Jobs
import { api } from "../api.js";
import { drawer } from "../drawer.js";
import { escapeHtml, formatLocalTime, filterJobs } from "../ui-format.js";
import { notify, enableDialogLightDismiss } from "../notify.js";

export function initActionsTab(container) {
  let jobsRequest = 0;
  let lastJobsSignature = "";
  let activeSub = "jobs";
  let lastRobotId = api.currentRobotId;
  let cachedActions = [];
  let cachedWorkflows = [];
  let editingActionId = null;
  let editingWorkflowId = null;
  let wfDraftSteps = [];

  container.innerHTML = `
    <section class="execution-heading-card">
      <div class="execution-title-row"><div><h1>Loop Actions · 动作与工作流</h1></div><span class="workspace-readonly">受控执行 · 默认只读</span></div>
    <!-- Sub navigation for Actions Tab -->
    <div class="execution-subtabs">
      <div style="display:flex; gap:8px; flex-wrap:wrap;">
        <button class="btn btn-sm sub-tab-btn" data-sub="jobs" aria-selected="true" style="background:var(--accent-light); color:var(--accent);">执行任务记录</button>
        <button class="btn btn-sm sub-tab-btn" data-sub="workflows">工作流编排</button>
        <button class="btn btn-sm sub-tab-btn" data-sub="actions">原子动作</button>
        <button class="btn btn-sm sub-tab-btn" data-sub="code_workflows">现场代码工作流 (12)</button>
        <button class="btn btn-sm sub-tab-btn" data-sub="r1pro">R1 导入导出 / pc10 原生库</button>
      </div>
      <div style="display:flex; gap:8px;">
        <button class="btn btn-sm" id="headerNewWorkflowBtn">+ 新建工作流</button>
        <button class="btn btn-sm btn-primary" id="newActionOrWfBtn">+ 新建原子动作</button>
      </div>
    </div>

    </section>

    <!-- Section 1: Jobs Table (Motphys Loop Layout) -->
    <div id="subViewJobs" class="card jobs-card">
      <div class="card-header">
        <span class="card-title">Jobs <span class="job-count" id="jobCount">0</span></span>
        <div class="jobs-filters">
          <input type="search" id="jobSearch" class="job-search" aria-label="搜索任务" placeholder="搜索 Flow / Run / Operator…">
          <select class="select-clean" id="jobStateFilter" style="font-size:12px; padding:3px 8px;">
            <option value="ALL">全部状态 (All States)</option>
            <option value="Running">Running</option>
            <option value="Paused">Paused</option>
            <option value="Succeeded">Succeeded</option>
            <option value="Failed">Failed</option>
            <option value="Canceled">Canceled</option>
          </select>
          <button class="btn btn-sm" id="refreshJobsBtn">↻ 刷新</button>
          <button class="btn btn-sm btn-primary" id="previewDryRunBtn">+ 试运行验证 (Dry-run)</button>
        </div>
      </div>
      <div class="table-wrapper">
        <table class="data-table">
          <thead>
            <tr>
              <th style="width:110px;">State</th>
              <th style="width:110px;">Kind</th>
              <th>Flow</th>
              <th>Run</th>
              <th>Pipeline</th>
              <th>Created</th>
              <th>Operator</th>
              <th style="text-align:right;">Action</th>
            </tr>
          </thead>
          <tbody id="jobsListBody">
            <tr><td colspan="8" style="text-align:center; color:#94a3b8;">加载中...</td></tr>
          </tbody>
        </table>
      </div>
    </div>

    <!-- Section 2: Workflows List -->
    <div id="subViewWorkflows" class="card" style="display:none;">
      <div class="card-header">
        <span class="card-title">工作流编排库 (Workflow Sequences)</span>
        <button class="btn btn-sm btn-primary" id="createWorkflowBtn">+ 新建工作流</button>
      </div>
      <div id="workflowsListContainer" style="display:grid; grid-template-columns:repeat(auto-fill, minmax(360px, 1fr)); gap:14px;">
        <!-- Workflows rendered dynamically -->
      </div>
    </div>

    <!-- Section 3: Atomic Actions -->
    <div id="subViewActions" class="card" style="display:none;">
      <div class="card-header">
        <span class="card-title">原子动作库 (Atomic Actions)</span>
        <button class="btn btn-sm btn-primary" id="createActionBtn">+ 新建动作</button>
      </div>
      <div class="table-wrapper">
        <table class="data-table">
          <thead>
            <tr>
              <th>Name</th>
              <th>Kind</th>
              <th>Description</th>
              <th>Params Summary</th>
              <th>Tags</th>
              <th style="text-align:right;">Actions</th>
            </tr>
          </thead>
          <tbody id="actionsListBody">
            <!-- Rendered dynamically -->
          </tbody>
        </table>
      </div>
    </div>

    <!-- Section 3.5: R1 Pro Python Code Workflows (12 Site Scripts) -->
    <div id="subViewCodeWorkflows" class="card" style="display:none;">
      <div class="card-header" style="flex-wrap:wrap; gap:10px;">
        <div style="display:flex; align-items:center; gap:8px; flex-wrap:wrap;">
          <span class="card-title">R1 Pro 现场 Python 代码工作流 (code_workflows)</span>
          <span class="badge badge-info" id="codeWfSourceBadge">加载中...</span>
          <span class="badge badge-no_result" id="codeWfStatusBadge">IDLE</span>
        </div>
        <div style="display:flex; gap:8px; flex-wrap:wrap; align-items:center;">
          <input type="search" id="codeWfSearch" class="job-search" placeholder="筛选工作流名称 / ID / 资源…" style="min-width:190px;">
          <button class="btn btn-sm" id="btnCodeWfRefresh">↻ 刷新</button>
          <button class="btn btn-sm" id="btnCodeWfReload" title="通知 pc10 热重载 code_workflows 目录（需 Lease）">热重载</button>
          <button class="btn btn-sm btn-danger" id="btnCodeWfStop" title="立即停止当前运行的 Python 代码工作流（免 Lease 安全通道）">停止代码工作流</button>
        </div>
      </div>
      <div style="font-size:12px; color:var(--text-muted); margin-bottom:10px;">
        与 <code>pc10:8080/api/code_workflows</code> 契约完全一致：接入实机后直接调度现场 12 套 Python 闭环脚本；未连接 pc10 时可在 <code>r1pro-mock</code> 上进行全流程 Dry-Run 与参数校验。
      </div>
      <pre id="codeWfRuntimeLogs" class="terminal-logs" style="height:86px; margin-bottom:12px; font-size:11px;">等待 code_workflows 运行状态...</pre>
      <div id="codeWorkflowsGrid" style="display:grid; grid-template-columns:repeat(auto-fill, minmax(360px, 1fr)); gap:12px;">
        <div style="color:#94a3b8; font-size:12px;">加载中...</div>
      </div>
    </div>

    <!-- Section 4: R1 Pro Import / Export Compatibility & pc10 Native Engine Passthrough -->
    <div id="subViewR1Pro" class="card" style="display:none;">
      <div class="card-header">
        <span class="card-title">Galaxea R1 Pro 格式双向兼容 (actions.json &amp; sequences.json)</span>
        <button class="btn btn-sm btn-primary" id="syncR1SnapshotBtn" title="一键同步实机 pc10 快照（93 个原子动作 + 7 条工作流并校验参数依赖）">一键同步 R1 Pro 现场 93 动作 + 7 工作流</button>
      </div>
      <div class="grid-2">
        <div>
          <h4 style="font-size:13px; font-weight:700; margin-bottom:8px;">导入 R1 Pro actions.json / sequences.json 或直推 pc10 原生库</h4>
          <p style="font-size:12px; color:var(--text-muted); margin-bottom:8px;">
            本地导入自动将角度 (deg) 转换为弧度 (rad)；也可将单条动作/序列 JSON <strong>直接推送保存至 pc10 原生引擎</strong>。
          </p>
          <textarea class="form-textarea" id="r1ImportTextarea" rows="8" placeholder='粘贴 R1 Pro 的 actions.json / sequences.json 或单条动作/序列 JSON...' style="font-family:var(--font-mono); font-size:11px;"></textarea>
          <div style="margin-top:8px; display:flex; gap:6px; flex-wrap:wrap;">
            <button class="btn btn-sm btn-primary" id="importR1ActionsBtn">导入到本地原子动作</button>
            <button class="btn btn-sm" id="importR1SeqBtn">导入到本地工作流</button>
            <button class="btn btn-sm" id="pushNativeActionBtn" title="将上方 JSON 直接保存至 pc10 /api/actions/save（需 Lease）">直存至 pc10 动作库</button>
            <button class="btn btn-sm" id="pushNativeSeqBtn" title="将上方 JSON 直接保存至 pc10 /api/sequences/save（需 Lease）">直存至 pc10 序列库</button>
          </div>
        </div>
        <div>
          <h4 style="font-size:13px; font-weight:700; margin-bottom:8px;">导出兼容 Bundle</h4>
          <p style="font-size:12px; color:var(--text-muted); margin-bottom:8px;">
            将当前机器人库导出为标准 R1 Pro 规范的 JSON 结构。
          </p>
          <div style="display:flex; gap:8px;">
            <button class="btn btn-sm btn-primary" id="exportR1BundleBtn">生成导出 JSON</button>
            <button class="btn btn-sm" id="copyR1ExportBtn">复制 JSON</button>
          </div>
          <pre class="terminal-logs" id="exportR1OutputPre" style="height:180px; margin-top:8px; font-size:11px;">点击上方按钮生成导出数据...</pre>
        </div>
      </div>

      <!-- pc10 Native Actions & Sequences Engine Direct Control -->
      <div style="margin-top:18px; padding-top:16px; border-top:1px solid var(--border);">
        <div style="display:flex; justify-content:space-between; align-items:center; flex-wrap:wrap; gap:8px; margin-bottom:8px;">
          <div style="display:flex; align-items:center; gap:8px; flex-wrap:wrap;">
            <h4 style="font-size:14px; font-weight:700; margin:0;">pc10 原生动作与序列库直通控制 (actions.json / sequences.json)</h4>
            <span class="badge badge-info" id="nativeLibSourceBadge">未加载</span>
            <span class="badge badge-no_result" id="nativeSeqStatusBadge">SEQ: IDLE</span>
          </div>
          <div style="display:flex; gap:6px; flex-wrap:wrap;">
            <button type="button" class="btn btn-sm" id="btnNativeRefresh" title="从 pc10 重载原生动作与序列（只读免 Lease）">↻ 重载 pc10 库</button>
            <button type="button" class="btn btn-sm" id="btnNativeGenTemplates" title="调用 pc10 /api/actions/generate_templates（需 Lease）">生成模板动作</button>
            <button type="button" class="btn btn-sm btn-primary" id="btnNativeSeqContinue" title="在 waiting_operator 断点处确认继续执行（需 Lease）">继续执行 (Continue)</button>
            <button type="button" class="btn btn-sm btn-danger" id="btnNativeSeqStop" title="立即停止正在运行的原生序列与代码工作流（免 Lease 安全通道）">急停序列 (Stop)</button>
          </div>
        </div>
        <div style="font-size:12px; color:var(--text-muted); margin-bottom:8px;">
          双向直通 <code>pc10 /api/actions/*</code> 与 <code>/api/sequences/*</code>：支持只读重载与序列校验、单动作直发、序列运行、人工断点 <code>continue</code> 放行以及免 Lease 急停。
        </div>
        <pre id="nativeSeqLogs" class="terminal-logs" style="height:78px; margin-bottom:12px; font-size:11px;">切换至此页签后自动同步 pc10 原生动作与序列库...</pre>

        <div class="grid-2" style="align-items:start;">
          <div style="background:var(--bg-subtle); border:1px solid var(--border); border-radius:var(--radius-sm); padding:10px;">
            <div style="display:flex; justify-content:space-between; align-items:center; margin-bottom:8px;">
              <strong style="font-size:13px;">原生序列 (sequences.json)</strong>
              <span style="font-size:11px; color:var(--text-muted);" id="nativeSeqCountHint">0 条</span>
            </div>
            <div id="nativeSequencesList" style="display:flex; flex-direction:column; gap:8px; max-height:260px; overflow-y:auto;">
              <div style="font-size:12px; color:#94a3b8;">加载中...</div>
            </div>
          </div>

          <div style="background:var(--bg-subtle); border:1px solid var(--border); border-radius:var(--radius-sm); padding:10px;">
            <div style="display:flex; justify-content:space-between; align-items:center; gap:8px; margin-bottom:8px;">
              <strong style="font-size:13px;">原生动作 (actions.json)</strong>
              <input type="search" id="nativeActionsSearch" class="job-search" placeholder="筛选原生动作名…" style="min-width:140px; padding:3px 8px; font-size:11px;">
            </div>
            <div id="nativeActionsList" style="display:flex; flex-direction:column; gap:6px; max-height:260px; overflow-y:auto;">
              <div style="font-size:12px; color:#94a3b8;">加载中...</div>
            </div>
          </div>
        </div>
      </div>
    </div>

    <!-- Native Dialog: Edit/Create Action -->
    <dialog id="actionEditDialog" closedby="any" aria-labelledby="actionDialogTitle">
      <div class="dialog-content">
        <div class="dialog-header">
          <h1 class="dialog-title" id="actionDialogTitle">新建原子动作</h1>
          <button type="button" class="drawer-close-btn" id="closeActionDialogBtn" aria-label="关闭对话框">✕</button>
        </div>
        <div class="form-group">
          <label class="form-label" for="actFormName">动作名称 (Name)</label>
          <input type="text" class="form-input" id="actFormName" autofocus placeholder="例如: r1_safe_home">
        </div>
        <div class="grid-2" style="gap:10px;">
          <div class="form-group">
            <label class="form-label" for="actFormKind">动作类型 (Kind)</label>
            <select class="form-select" id="actFormKind">
              <option value="joint_targets">joint_targets (目标关节位姿)</option>
              <option value="ee_relative">ee_relative (末端相对位移)</option>
              <option value="ee_pose">ee_pose (末端绝对位姿)</option>
              <option value="ee_axial">ee_axial (末端绕轴旋转)</option>
              <option value="chassis_velocity">chassis_velocity (底盘速度)</option>
              <option value="navigate_to_pose">navigate_to_pose (导航目标)</option>
              <option value="perception_step">perception_step (感知/微调步骤)</option>
              <option value="policy_intent">policy_intent (策略意图)</option>
            </select>
          </div>
          <div class="form-group">
            <label class="form-label" for="actFormTags">标签 (逗号分隔)</label>
            <input type="text" class="form-input" id="actFormTags" placeholder="safe, home">
          </div>
        </div>
        <div class="form-group">
          <label class="form-label" for="actFormDesc">说明描述 (Description)</label>
          <input type="text" class="form-input" id="actFormDesc" placeholder="简要说明">
        </div>
        <div class="form-group">
          <label class="form-label" for="actFormParams">参数定义 (JSON Params)</label>
          <textarea class="form-textarea" id="actFormParams" rows="5" style="font-family:var(--font-mono); font-size:12px;"></textarea>
        </div>
        <div class="dialog-actions">
          <form method="dialog" style="display:inline;"><button type="submit" value="cancel" class="btn btn-sm" id="cancelActionDialogBtn">取消</button></form>
          <button type="button" class="btn btn-sm btn-primary" id="saveActionDialogBtn">保存动作</button>
        </div>
      </div>
    </dialog>

    <!-- Native Dialog: Visual Workflow Composer -->
    <dialog id="workflowEditDialog" closedby="any" aria-labelledby="wfDialogTitle" style="max-width:660px;">
      <div class="dialog-content">
        <div class="dialog-header">
          <h1 class="dialog-title" id="wfDialogTitle">新建可视化工作流</h1>
          <button type="button" class="drawer-close-btn" id="closeWfDialogBtn" aria-label="关闭对话框">✕</button>
        </div>
        <div class="grid-2" style="gap:10px;">
          <div class="form-group">
            <label class="form-label" for="wfFormName">工作流名称 (Flow Name)</label>
            <input type="text" class="form-input" id="wfFormName" autofocus placeholder="例如: r1_pick_and_place_flow">
          </div>
          <div class="form-group">
            <label class="form-label" for="wfFormKind">任务类型 (Kind)</label>
            <select class="form-select" id="wfFormKind">
              <option value="Workflow">Workflow (编排流程)</option>
              <option value="Eval">Eval (策略评测)</option>
              <option value="Calibration">Calibration (标定流程)</option>
              <option value="Manual">Manual (手动序列)</option>
            </select>
          </div>
        </div>
        <div class="form-group">
          <label class="form-label" for="wfFormDesc">说明描述 (Description)</label>
          <input type="text" class="form-input" id="wfFormDesc" placeholder="描述本工作流的步骤目标与安全前提">
        </div>

        <div class="form-group">
          <div style="display:flex; justify-content:space-between; align-items:center; margin-bottom:6px; gap:8px; flex-wrap:wrap;">
            <label class="form-label" style="margin:0;">步骤编排序列与参数覆盖 (Workflow Steps &amp; Overrides)</label>
            <div style="display:flex; gap:6px;">
              <button type="button" class="btn btn-sm" id="wfValidateBtn">✓ 校验参数依赖</button>
              <button type="button" class="btn btn-sm" id="wfAddStepBtn">+ 添加步骤</button>
            </div>
          </div>
          <div id="wfValidationBanner" style="display:none; font-size:11px; padding:6px 10px; border-radius:4px; margin-bottom:6px;"></div>
          <div id="wfStepsEditorList" style="display:flex; flex-direction:column; gap:8px; max-height:260px; overflow-y:auto; padding:8px; background:var(--bg-subtle); border:1px solid var(--border); border-radius:var(--radius-md);"></div>
        </div>

        <div class="dialog-actions">
          <form method="dialog" style="display:inline;"><button type="submit" value="cancel" class="btn btn-sm">取消</button></form>
          <button type="button" class="btn btn-sm btn-primary" id="saveWfDialogBtn">保存工作流</button>
        </div>
      </div>
    </dialog>
  `;

  // Subtab switching
  const subBtns = container.querySelectorAll(".sub-tab-btn");
  const subViews = {
    jobs: container.querySelector("#subViewJobs"),
    workflows: container.querySelector("#subViewWorkflows"),
    actions: container.querySelector("#subViewActions"),
    code_workflows: container.querySelector("#subViewCodeWorkflows"),
    r1pro: container.querySelector("#subViewR1Pro"),
  };

  function showSubView(sub) {
    if (!subViews[sub]) return;
    activeSub = sub;
    subBtns.forEach(button => {
      const selected = button.getAttribute("data-sub") === sub;
      button.setAttribute("aria-selected", String(selected));
      button.style.background = selected ? "var(--accent-light)" : "";
      button.style.color = selected ? "var(--accent)" : "";
    });
    Object.entries(subViews).forEach(([key, element]) => {
      element.style.display = key === sub ? "block" : "none";
    });
    if (sub === "jobs") _loadJobs();
    if (sub === "workflows") _loadWorkflows();
    if (sub === "actions") _loadActions();
    if (sub === "code_workflows") _loadCodeWorkflows();
    if (sub === "r1pro") _loadNativeLibrary();
  }
  subBtns.forEach(button => button.addEventListener("click", () => showSubView(button.getAttribute("data-sub"))));

  // ---- Atomic Action Dialog ----
  const actionDialog = container.querySelector("#actionEditDialog");
  enableDialogLightDismiss(actionDialog);
  container.querySelector("#newActionOrWfBtn").addEventListener("click", () => _openActionDialog());
  container.querySelector("#createActionBtn").addEventListener("click", () => _openActionDialog());
  container.querySelector("#closeActionDialogBtn").addEventListener("click", () => actionDialog.close("cancel"));

  container.querySelector("#saveActionDialogBtn").addEventListener("click", async () => {
    const name = container.querySelector("#actFormName").value.trim();
    const kind = container.querySelector("#actFormKind").value;
    const desc = container.querySelector("#actFormDesc").value.trim();
    const tags = container.querySelector("#actFormTags").value
      .split(",")
      .map(t => t.trim())
      .filter(Boolean);
    let params = {};
    try {
      params = JSON.parse(container.querySelector("#actFormParams").value || "{}");
    } catch (e) {
      notify("参数 JSON 格式非法: " + e.message, "error");
      return;
    }
    if (!name) {
      notify("请输入动作名称", "error");
      return;
    }
    try {
      const payload = {
        name,
        kind,
        description: desc,
        tags,
        robot_id: api.currentRobotId,
        params,
      };
      if (editingActionId) payload.id = editingActionId;
      await api.saveAction(payload);
      actionDialog.close("save");
      notify(editingActionId ? `已更新原子动作 '${name}'` : `已创建原子动作 '${name}'`, "success");
      await _loadActions();
    } catch (err) {
      notify("保存动作失败: " + err.message, "error");
    }
  });

  function _openActionDialog(action = null) {
    editingActionId = action ? action.id : null;
    container.querySelector("#actionDialogTitle").textContent = action ? "编辑原子动作" : "新建原子动作";
    container.querySelector("#actFormName").value = action ? action.name : "";
    container.querySelector("#actFormKind").value = action ? action.kind : "joint_targets";
    container.querySelector("#actFormTags").value = action ? (action.tags || []).join(", ") : "";
    container.querySelector("#actFormDesc").value = action ? (action.description || "") : "";
    container.querySelector("#actFormParams").value = action ? JSON.stringify(action.params, null, 2) : '{\n  "duration_s": 1.2\n}';
    actionDialog.showModal();
  }

  // ---- Visual Workflow Composer Dialog ----
  const wfDialog = container.querySelector("#workflowEditDialog");
  enableDialogLightDismiss(wfDialog);
  container.querySelector("#createWorkflowBtn").addEventListener("click", () => _openWorkflowDialog());
  container.querySelector("#headerNewWorkflowBtn").addEventListener("click", () => _openWorkflowDialog());
  container.querySelector("#closeWfDialogBtn").addEventListener("click", () => wfDialog.close("cancel"));

  function _renderWfStepRows() {
    const listEl = container.querySelector("#wfStepsEditorList");
    if (!wfDraftSteps.length) {
      listEl.innerHTML = `<div style="text-align:center; color:var(--text-muted); font-size:12px; padding:14px;">尚未添加步骤。点击右上「+ 添加步骤」编排动作序列。</div>`;
      return;
    }
    const actionNames = cachedActions.map(a => a.name);
    const actMap = new Map(cachedActions.map(a => [a.name, a]));
    listEl.innerHTML = wfDraftSteps.map((st, idx) => {
      const options = actionNames.includes(st.action_name) ? actionNames : [st.action_name, ...actionNames].filter(Boolean);
      const actMeta = actMap.get(st.action_name);
      const prodTags = (actMeta?.produces || []).map(k => `<span class="param-badge-produces">+${escapeHtml(k)}</span>`).join("");
      const reqTags = (actMeta?.requires || []).map(k => `<span class="param-badge-requires">需:${escapeHtml(k)}</span>`).join("");
      const ovText = st.overrides && Object.keys(st.overrides).length ? JSON.stringify(st.overrides) : "";
      return `
        <div class="wf-step-row" data-idx="${idx}" style="background:var(--bg-surface); padding:6px 8px; border:1px solid var(--border); border-radius:4px;">
          <div style="display:grid; grid-template-columns:28px 1fr 64px 64px 66px auto; gap:6px; align-items:center;">
            <span style="font-family:var(--font-mono); font-size:11px; color:var(--text-muted); text-align:center;">#${idx + 1}</span>
            <select class="form-select wf-step-action" style="padding:4px 6px; font-size:12px;">
              ${options.length
                ? options.map(n => `<option value="${escapeHtml(n)}" ${n === st.action_name ? "selected" : ""}>${escapeHtml(n)}</option>`).join("")
                : `<option value="">（当前机型无原子动作）</option>`}
            </select>
            <input type="number" class="form-input wf-step-delay" value="${Number(st.delay_s || 0)}" min="0" max="30" step="0.1" title="前置延时 (s)" placeholder="延时s" style="padding:4px 6px; font-size:11px; font-family:var(--font-mono);">
            <input type="number" class="form-input wf-step-dur" value="${Number(st.duration_s || 1.2)}" min="0.1" max="30" step="0.1" title="执行时长 (s)" placeholder="时长s" style="padding:4px 6px; font-size:11px; font-family:var(--font-mono);">
            <input type="number" class="form-input wf-step-timeout" value="${Number(st.timeout_s || 15)}" min="0.5" max="120" step="1" title="闭环到位超时熔断 (s)" placeholder="超时s" style="padding:4px 6px; font-size:11px; font-family:var(--font-mono);">
            <div style="display:flex; gap:4px;">
              <button type="button" class="btn btn-sm wf-step-up" ${idx === 0 ? "disabled" : ""} title="上移" style="padding:2px 6px;">↑</button>
              <button type="button" class="btn btn-sm wf-step-down" ${idx === wfDraftSteps.length - 1 ? "disabled" : ""} title="下移" style="padding:2px 6px;">↓</button>
              <button type="button" class="btn btn-sm wf-step-del" title="移除" style="padding:2px 6px; color:var(--danger);">✕</button>
            </div>
          </div>
          <div style="display:flex; gap:6px; align-items:center; margin-top:5px; padding-left:34px; flex-wrap:wrap;">
            ${prodTags}${reqTags}
            <label style="display:inline-flex; align-items:center; gap:4px; font-size:11px; color:#b45309; cursor:pointer; white-space:nowrap;" title="该步闭环到位后自动暂停，等待人工确认后继续">
              <input type="checkbox" class="wf-step-pause" ${st.pause_after ? "checked" : ""}> 步后断点
            </label>
            <input type="text" class="form-input wf-step-overrides" value="${escapeHtml(ovText)}" placeholder='可选 overrides JSON，如 {"xyz_source":"workflow_pose","offset_xyz_m":[0,0,0.1]}' style="flex:1; min-width:200px; padding:3px 6px; font-size:11px; font-family:var(--font-mono);">
          </div>
        </div>
      `;
    }).join("");

    listEl.querySelectorAll(".wf-step-row").forEach(row => {
      const idx = Number(row.dataset.idx);
      row.querySelector(".wf-step-action").addEventListener("change", e => {
        wfDraftSteps[idx].action_name = e.target.value;
        _renderWfStepRows();
      });
      row.querySelector(".wf-step-delay").addEventListener("change", e => { wfDraftSteps[idx].delay_s = Math.max(0, parseFloat(e.target.value) || 0); });
      row.querySelector(".wf-step-dur").addEventListener("change", e => { wfDraftSteps[idx].duration_s = Math.max(0.1, parseFloat(e.target.value) || 1.2); });
      row.querySelector(".wf-step-timeout").addEventListener("change", e => { wfDraftSteps[idx].timeout_s = Math.max(0.5, Math.min(120, parseFloat(e.target.value) || 15)); });
      row.querySelector(".wf-step-pause").addEventListener("change", e => { wfDraftSteps[idx].pause_after = Boolean(e.target.checked); });
      row.querySelector(".wf-step-overrides").addEventListener("change", e => {
        const raw = e.target.value.trim();
        if (!raw) {
          wfDraftSteps[idx].overrides = {};
          e.target.style.borderColor = "";
          return;
        }
        try {
          const parsed = JSON.parse(raw);
          if (typeof parsed !== "object" || Array.isArray(parsed) || !parsed) throw new Error("需为 JSON 对象");
          wfDraftSteps[idx].overrides = parsed;
          e.target.style.borderColor = "";
        } catch (err) {
          e.target.style.borderColor = "var(--danger)";
          notify(`步骤 #${idx + 1} overrides JSON 格式错误: ${err.message}`, "error");
        }
      });
      row.querySelector(".wf-step-up").addEventListener("click", () => {
        if (idx > 0) { [wfDraftSteps[idx - 1], wfDraftSteps[idx]] = [wfDraftSteps[idx], wfDraftSteps[idx - 1]]; _renderWfStepRows(); }
      });
      row.querySelector(".wf-step-down").addEventListener("click", () => {
        if (idx < wfDraftSteps.length - 1) { [wfDraftSteps[idx + 1], wfDraftSteps[idx]] = [wfDraftSteps[idx], wfDraftSteps[idx + 1]]; _renderWfStepRows(); }
      });
      row.querySelector(".wf-step-del").addEventListener("click", () => {
        wfDraftSteps.splice(idx, 1);
        _renderWfStepRows();
      });
    });
  }

  async function _openWorkflowDialog(wf = null) {
    try {
      const data = await api.listActions();
      cachedActions = data.actions || [];
    } catch {
      cachedActions = [];
    }
    editingWorkflowId = wf ? wf.id : null;
    container.querySelector("#wfDialogTitle").textContent = wf ? "编辑可视化工作流" : "新建可视化工作流";
    container.querySelector("#wfFormName").value = wf ? wf.name : "";
    container.querySelector("#wfFormKind").value = wf ? (wf.kind || "Workflow") : "Workflow";
    container.querySelector("#wfFormDesc").value = wf ? (wf.description || "") : "";
    const vb = container.querySelector("#wfValidationBanner");
    if (vb) vb.style.display = "none";
    wfDraftSteps = wf
      ? (wf.steps || []).map((s, i) => ({
          id: s.id || `st-${i + 1}`,
          action_name: s.action_name,
          delay_s: s.delay_s || 0,
          duration_s: s.duration_s || 1.2,
          timeout_s: s.timeout_s || 15.0,
          pause_after: Boolean(s.pause_after),
          overrides: { ...(s.overrides || {}) },
        }))
      : cachedActions.length ? [{ id: "st-1", action_name: cachedActions[0].name, delay_s: 0.0, duration_s: 1.2, timeout_s: 15.0, pause_after: false, overrides: {} }] : [];
    _renderWfStepRows();
    wfDialog.showModal();
  }

  container.querySelector("#wfValidateBtn").addEventListener("click", async () => {
    const vb = container.querySelector("#wfValidationBanner");
    try {
      const res = await api.validateWorkflow({
        robot_id: api.currentRobotId,
        name: container.querySelector("#wfFormName").value.trim() || "draft",
        steps: wfDraftSteps,
      });
      vb.style.display = "block";
      vb.style.background = res.ok ? "var(--success-bg)" : "var(--danger-bg)";
      vb.style.color = res.ok ? "var(--success)" : "var(--danger)";
      vb.textContent = (res.ok ? "✓ " : "✕ ") + res.message;
    } catch (err) {
      vb.style.display = "block";
      vb.style.background = "var(--danger-bg)";
      vb.style.color = "var(--danger)";
      vb.textContent = "✕ 校验失败: " + err.message;
    }
  });

  container.querySelector("#wfAddStepBtn").addEventListener("click", () => {
    const defaultAction = cachedActions[0]?.name || "";
    if (!defaultAction) {
      notify("当前机器人尚无原子动作，请先创建至少一个原子动作", "error");
      return;
    }
    wfDraftSteps.push({
      id: `st-${Date.now().toString(36)}`,
      action_name: defaultAction,
      delay_s: 0.0,
      duration_s: 1.2,
      timeout_s: 15.0,
      pause_after: false,
      overrides: {},
    });
    _renderWfStepRows();
  });

  container.querySelector("#saveWfDialogBtn").addEventListener("click", async () => {
    const name = container.querySelector("#wfFormName").value.trim();
    const kind = container.querySelector("#wfFormKind").value;
    const description = container.querySelector("#wfFormDesc").value.trim();
    if (!name) {
      notify("请输入工作流名称", "error");
      return;
    }
    if (!wfDraftSteps.length || wfDraftSteps.some(s => !s.action_name)) {
      notify("请至少编排 1 个有效的原子动作步骤", "error");
      return;
    }
    try {
      const payload = {
        name,
        kind,
        description,
        robot_id: api.currentRobotId,
        steps: wfDraftSteps,
      };
      if (editingWorkflowId) payload.id = editingWorkflowId;
      const saved = await api.saveWorkflow(payload);
      wfDialog.close("save");
      const valNote = saved.validation?.ok === false ? `（警告: ${saved.validation.message}）` : "";
      notify((editingWorkflowId ? `已更新工作流 '${name}'` : `已保存新工作流 '${name}'`) + valNote, saved.validation?.ok === false ? "info" : "success");
      showSubView("workflows");
    } catch (err) {
      notify("保存工作流失败: " + err.message, "error");
    }
  });

  // Jobs Loading
  async function _loadJobs() {
    const request = ++jobsRequest;
    const robotId = api.currentRobotId;
    const tbody = container.querySelector("#jobsListBody");
    const filter = container.querySelector("#jobStateFilter").value;
    try {
      const data = await api.listJobs();
      if (request !== jobsRequest || robotId !== api.currentRobotId) return;
      const jobs = filterJobs(data.jobs || [], filter, container.querySelector("#jobSearch").value);
      container.querySelector("#jobCount").textContent = jobs.length;
      if (jobs.length === 0) {
        tbody.innerHTML = `<tr><td colspan="8" style="text-align:center; color:#94a3b8;">暂无匹配的执行任务。点击「试运行验证 (Dry-run)」生成无运动验证记录。</td></tr>`;
        return;
      }
      tbody.innerHTML = jobs.map(j => `
        <tr data-job-id="${escapeHtml(j.job_id)}">
          <td><span class="badge badge-${escapeHtml(j.state.toLowerCase())}">${escapeHtml(j.state)}</span></td>
          <td><span style="font-weight:600; color:var(--text-muted);">${escapeHtml(j.kind)}</span></td>
          <td style="font-weight:600;">${escapeHtml(j.flow_name)}</td>
          <td style="font-family:var(--font-mono); font-size:12px; color:var(--text-muted);">${escapeHtml(j.run_id)}</td>
          <td style="font-family:var(--font-mono); font-size:11px; color:var(--text-muted);">${escapeHtml(j.pipeline_sha ? j.pipeline_sha.slice(0, 10) : "--")}</td>
          <td style="font-size:12px; color:var(--text-muted);">${formatLocalTime(j.created_at)}</td>
          <td style="font-size:12px;">${escapeHtml(j.operator || "--")}</td>
          <td style="text-align:right;">
            <button class="btn btn-sm open-drawer-btn" data-job="${escapeHtml(j.job_id)}">查看详情</button>
          </td>
        </tr>
      `).join("");

      tbody.querySelectorAll(".open-drawer-btn").forEach(btn => {
        btn.addEventListener("click", (e) => {
          e.stopPropagation();
          const jid = btn.getAttribute("data-job");
          drawer.open(jid);
        });
      });
      tbody.querySelectorAll("tr").forEach(tr => {
        tr.addEventListener("click", () => {
          const jid = tr.getAttribute("data-job-id");
          if (jid) drawer.open(jid);
        });
      });
    } catch (err) {
      tbody.innerHTML = `<tr><td colspan="8" style="color:var(--danger);">加载失败: ${escapeHtml(err.message)}</td></tr>`;
    }
  }

  container.querySelector("#refreshJobsBtn").addEventListener("click", _loadJobs);
  container.querySelector("#jobStateFilter").addEventListener("change", _loadJobs);
  container.querySelector("#jobSearch").addEventListener("input", _loadJobs);
  container.querySelector("#previewDryRunBtn").addEventListener("click", async (event) => {
    const button = event.currentTarget;
    button.disabled = true;
    try {
      const { workflows = [] } = await api.listWorkflows();
      if (!workflows.length) throw new Error("当前机器人尚无工作流，请先创建工作流");
      const { job } = await api.runWorkflow(workflows[0].id, true);
      await _loadJobs();
      await drawer.open(job.job_id);
    } catch (error) {
      notify("试运行验证失败: " + error.message, "error");
    } finally {
      button.disabled = false;
    }
  });

  // Workflows Loading
  async function _loadWorkflows() {
    const wrap = container.querySelector("#workflowsListContainer");
    try {
      const data = await api.listWorkflows();
      const list = data.workflows || [];
      cachedWorkflows = list;
      if (list.length === 0) {
        wrap.innerHTML = `<div style="grid-column:1/-1; text-align:center; color:#94a3b8; padding:30px;">暂无编排工作流。点击右上「+ 新建工作流」开始可视化编排。</div>`;
        return;
      }
      wrap.innerHTML = list.map(wf => {
        const val = wf.validation || { ok: true, step_contracts: [] };
        const contracts = val.step_contracts || [];
        return `
        <div class="card" style="margin-bottom:0; display:flex; flex-direction:column; justify-content:space-between;">
          <div>
            <div style="display:flex; justify-content:space-between; align-items:flex-start; margin-bottom:8px; gap:8px;">
              <span style="font-weight:700; font-size:14px; color:var(--text-main);">${escapeHtml(wf.name)}</span>
              <div style="display:flex; gap:4px; flex-wrap:wrap; justify-content:flex-end;">
                <span class="badge ${val.ok ? "badge-passed" : "badge-failed"}" title="${escapeHtml(val.message || "")}">${val.ok ? "依赖✓" : "缺依赖"}</span>
                <span class="badge badge-pending">${escapeHtml(wf.kind)}</span>
              </div>
            </div>
            <p style="font-size:12px; color:var(--text-muted); margin-bottom:10px;">${escapeHtml(wf.description || "无描述")}</p>
            <div style="background:var(--bg-subtle); border-radius:var(--radius-sm); padding:8px 10px; margin-bottom:12px;">
              <div style="font-size:11px; font-weight:700; color:var(--text-muted); margin-bottom:4px;">步骤与参数传递链 (${wf.steps.length} 步)</div>
              ${wf.steps.map((st, i) => {
                const c = contracts[i] || {};
                const prods = (c.produces || []).map(k => `<span class="param-badge-produces">+${escapeHtml(k)}</span>`).join("");
                const reqs = (c.requires || []).map(k => `<span class="param-badge-requires">←${escapeHtml(k)}</span>`).join("");
                const ovs = st.overrides && Object.keys(st.overrides).length
                  ? `<span class="param-badge-override" title="${escapeHtml(JSON.stringify(st.overrides))}">覆盖:${escapeHtml(Object.keys(st.overrides).join(","))}</span>`
                  : "";
                const bpTag = st.pause_after ? `<span class="badge badge-paused" style="font-size:10px; padding:1px 5px;">断点</span>` : "";
                return `
                <div style="font-size:12px; padding:3px 0; border-bottom:1px dashed rgba(148,163,184,0.2);">
                  <div style="display:flex; justify-content:space-between; gap:6px;">
                    <span>${i + 1}. ${escapeHtml(st.action_name)} ${bpTag}</span>
                    <span style="font-family:var(--font-mono); color:var(--text-subtle); white-space:nowrap;">${st.delay_s ? `+${st.delay_s}s / ` : ""}${st.duration_s}s</span>
                  </div>
                  ${(prods || reqs || ovs) ? `<div style="display:flex; gap:4px; flex-wrap:wrap; margin-top:2px;">${reqs}${prods}${ovs}</div>` : ""}
                </div>`;
              }).join("")}
            </div>
          </div>
          <div style="display:flex; gap:6px; justify-content:space-between; align-items:center; border-top:1px solid var(--border); padding-top:10px; flex-wrap:wrap;">
            <div style="display:flex; gap:6px;">
              <button class="btn btn-sm edit-wf-btn" data-wfid="${escapeHtml(wf.id)}">编辑</button>
              <button class="btn btn-sm del-wf-btn" data-wfid="${escapeHtml(wf.id)}" style="color:var(--danger);">删除</button>
            </div>
            <div style="display:flex; gap:6px; flex-wrap:wrap;">
              <button class="btn btn-sm preview-wf-btn" data-wfid="${escapeHtml(wf.id)}" style="border-color:#8b5cf6; color:#6d28d9; background:#f5f3ff;" title="在 3D 视口以紫色幽灵+霓虹轨迹预演整个工作流及参数传递（免 Lease）">3D 轨迹预演</button>
              <button class="btn btn-sm run-dry-btn" data-wfid="${escapeHtml(wf.id)}">试运行 (Dry-run)</button>
              <button class="btn btn-sm btn-step-debug run-step-btn" data-wfid="${escapeHtml(wf.id)}" title="单步调试：每步闭环到位后自动暂停，人工确认后再点「下一步」（需 Lease）">⏭ 单步调试</button>
              <button class="btn btn-sm btn-primary run-live-btn" data-wfid="${escapeHtml(wf.id)}">授权执行 (Live)</button>
            </div>
          </div>
        </div>`;
      }).join("");

      wrap.querySelectorAll(".preview-wf-btn").forEach(b => {
        b.addEventListener("click", async () => {
          const wfid = b.getAttribute("data-wfid");
          try {
            const res = await api.previewWorkflow(wfid);
            const jointsTabBtn = document.querySelector('.tab-btn[data-tab="joints"]');
            if (jointsTabBtn) jointsTabBtn.click();
            window.dispatchEvent(new CustomEvent("motphys:preview-plan", { detail: res }));
            notify(`已在 3D 视口加载工作流轨迹预演（${res.steps.length} 步 · 未下发执行）`, "success");
          } catch (err) {
            notify("工作流轨迹预演失败: " + err.message, "error");
          }
        });
      });

      wrap.querySelectorAll(".edit-wf-btn").forEach(b => {
        b.addEventListener("click", () => {
          const wf = cachedWorkflows.find(w => w.id === b.getAttribute("data-wfid"));
          if (wf) _openWorkflowDialog(wf);
        });
      });

      wrap.querySelectorAll(".del-wf-btn").forEach(b => {
        b.addEventListener("click", async () => {
          const wfid = b.getAttribute("data-wfid");
          if (confirm("确定删除该工作流序列？")) {
            try {
              await api.deleteWorkflow(wfid);
              notify("已删除工作流", "info");
              _loadWorkflows();
            } catch (err) {
              notify("删除工作流失败: " + err.message, "error");
            }
          }
        });
      });

      wrap.querySelectorAll(".run-dry-btn").forEach(b => {
        b.addEventListener("click", async () => {
          const wfid = b.getAttribute("data-wfid");
          try {
            const res = await api.runWorkflow(wfid, true);
            drawer.open(res.job.job_id);
          } catch (err) {
            notify("启动试运行失败: " + err.message, "error");
          }
        });
      });

      wrap.querySelectorAll(".run-step-btn").forEach(b => {
        b.addEventListener("click", async () => {
          const wfid = b.getAttribute("data-wfid");
          try {
            const res = await api.runWorkflow(wfid, false, { stepMode: true });
            drawer.open(res.job.job_id);
          } catch (err) {
            notify("启动单步调试失败（需持有 Lease）: " + err.message, "error");
          }
        });
      });

      wrap.querySelectorAll(".run-live-btn").forEach(b => {
        b.addEventListener("click", async () => {
          const wfid = b.getAttribute("data-wfid");
          try {
            const res = await api.runWorkflow(wfid, false);
            drawer.open(res.job.job_id);
          } catch (err) {
            notify("启动执行失败（需持有 Lease）: " + err.message, "error");
          }
        });
      });
    } catch (err) {
      wrap.innerHTML = `<div style="color:var(--danger);">加载失败: ${escapeHtml(err.message)}</div>`;
    }
  }

  // Actions Loading
  async function _loadActions() {
    const tbody = container.querySelector("#actionsListBody");
    try {
      const data = await api.listActions();
      const list = data.actions || [];
      cachedActions = list;
      if (list.length === 0) {
        tbody.innerHTML = `<tr><td colspan="6" style="text-align:center; color:#94a3b8;">暂无原子动作</td></tr>`;
        return;
      }
      tbody.innerHTML = list.map(a => `
        <tr>
          <td style="font-weight:700;">${escapeHtml(a.name)}</td>
          <td><span class="badge badge-pending">${escapeHtml(a.kind)}</span></td>
          <td style="font-size:12px; color:var(--text-muted);">${escapeHtml(a.description || "--")}</td>
          <td style="font-family:var(--font-mono); font-size:11px; color:var(--text-muted);">${escapeHtml(JSON.stringify(a.params).slice(0, 56))}</td>
          <td>${(a.tags || []).map(t => `<span class="badge badge-no_result" style="margin-right:2px;">${escapeHtml(t)}</span>`).join("")}</td>
          <td style="text-align:right; white-space:nowrap;">
            ${a.kind === "joint_targets" ? `<button class="btn btn-sm preview-act-btn" data-actid="${escapeHtml(a.id)}" title="在 3D 视图中本地预览姿态（不下发控制）">3D 预览</button>` : ""}
            <button class="btn btn-sm dryrun-act-btn" data-actid="${escapeHtml(a.id)}" title="安全试跑（免 Lease，不下发运动）">试跑</button>
            <button class="btn btn-sm btn-primary exec-act-btn" data-actid="${escapeHtml(a.id)}" title="单步授权执行（需持有 Lease，记录到执行抽屉）">执行</button>
            <button class="btn btn-sm edit-act-btn" data-actid="${escapeHtml(a.id)}">编辑</button>
            <button class="btn btn-sm delete-act-btn" data-actid="${escapeHtml(a.id)}" style="color:var(--danger);">删除</button>
          </td>
        </tr>
      `).join("");

      tbody.querySelectorAll(".preview-act-btn").forEach(b => {
        b.addEventListener("click", (e) => {
          e.stopPropagation();
          const act = cachedActions.find(a => a.id === b.getAttribute("data-actid"));
          if (!act) return;
          const jointsTabBtn = document.querySelector('.tab-btn[data-tab="joints"]');
          if (jointsTabBtn) jointsTabBtn.click();
          window.dispatchEvent(new CustomEvent("motphys:preview-action", { detail: { action: act } }));
        });
      });

      tbody.querySelectorAll(".dryrun-act-btn").forEach(b => {
        b.addEventListener("click", async (e) => {
          e.stopPropagation();
          const actid = b.getAttribute("data-actid");
          try {
            const res = await api.executeAction(actid, true);
            await _loadJobs();
            drawer.open(res.job.job_id);
          } catch (err) {
            notify("试跑动作失败: " + err.message, "error");
          }
        });
      });

      tbody.querySelectorAll(".exec-act-btn").forEach(b => {
        b.addEventListener("click", async (e) => {
          e.stopPropagation();
          const actid = b.getAttribute("data-actid");
          try {
            const res = await api.executeAction(actid, false);
            await _loadJobs();
            drawer.open(res.job.job_id);
          } catch (err) {
            notify("执行动作失败（需持有 Lease）: " + err.message, "error");
          }
        });
      });

      tbody.querySelectorAll(".edit-act-btn").forEach(b => {
        b.addEventListener("click", (e) => {
          e.stopPropagation();
          const act = cachedActions.find(a => a.id === b.getAttribute("data-actid"));
          if (act) _openActionDialog(act);
        });
      });

      tbody.querySelectorAll(".delete-act-btn").forEach(b => {
        b.addEventListener("click", async (e) => {
          e.stopPropagation();
          const actid = b.getAttribute("data-actid");
          if (confirm("确定删除该原子动作？")) {
            try {
              await api.deleteAction(actid);
              notify("已删除原子动作", "info");
              _loadActions();
            } catch (err) {
              notify("删除动作失败: " + err.message, "error");
            }
          }
        });
      });
    } catch (err) {
      tbody.innerHTML = `<tr><td colspan="6" style="color:var(--danger);">加载失败: ${escapeHtml(err.message)}</td></tr>`;
    }
  }

  // ---- R1 Pro Python Code Workflows (12 Site Scripts) ----
  let cachedCodeWorkflows = [];

  function _renderCodeWorkflowsRuntime(rt) {
    const statusBadge = container.querySelector("#codeWfStatusBadge");
    const logsPre = container.querySelector("#codeWfRuntimeLogs");
    const running = Boolean(rt?.running);
    const phase = String(rt?.phase || (running ? "running" : "idle"));
    if (statusBadge) {
      statusBadge.textContent = running
        ? `RUNNING: ${rt.workflow_id || ""}`
        : rt?.workflow_id
          ? `${phase.toUpperCase()} · ${rt.workflow_id}`
          : "IDLE";
      statusBadge.className = `badge ${running ? "badge-running" : phase.startsWith("succeeded") ? "badge-passed" : phase === "stopped" ? "badge-pending" : "badge-no_result"}`;
    }
    if (logsPre) {
      const logs = Array.isArray(rt?.logs) ? rt.logs : [];
      logsPre.textContent = logs.length
        ? logs.join("\n")
        : "就绪。选择下方任一 R1 Pro 代码工作流，可先点「安全 Dry-Run」校验参数与依赖，再授权运行。";
      logsPre.scrollTop = logsPre.scrollHeight;
    }
  }

  function _renderCodeWorkflowsCards() {
    const grid = container.querySelector("#codeWorkflowsGrid");
    if (!grid) return;
    const q = (container.querySelector("#codeWfSearch")?.value || "").trim().toLowerCase();
    const list = cachedCodeWorkflows.filter((w) => {
      if (!q) return true;
      const hay = `${w.id || ""} ${w.name || ""} ${w.description || ""} ${(w.resources || []).join(" ")}`.toLowerCase();
      return hay.includes(q);
    });
    if (!list.length) {
      grid.innerHTML = `<div style="grid-column:1/-1; text-align:center; color:#94a3b8; padding:24px;">当前机型无匹配的 R1 Pro 现场代码工作流（切换至 R1 Pro 实机或 r1pro-mock 查看完整 12 套脚本）。</div>`;
      return;
    }
    grid.innerHTML = list.map((w) => {
      const defaults = w.default_params || { dry_run: true };
      const resChips = (w.resources || []).map((r) => `<span class="badge badge-no_result" style="font-size:10px;">${escapeHtml(r)}</span>`).join(" ");
      const prodChips = (w.produces || []).map((p) => `<span class="param-badge-produces">+${escapeHtml(p)}</span>`).join(" ");
      return `
        <div class="card" style="margin-bottom:0; display:flex; flex-direction:column; justify-content:space-between; padding:12px;">
          <div>
            <div style="display:flex; justify-content:space-between; align-items:flex-start; gap:8px; margin-bottom:4px;">
              <strong style="font-size:13px; color:var(--text-main);">${escapeHtml(w.name || w.id)}</strong>
              <code style="font-size:10px; color:var(--text-muted); flex-shrink:0;">${escapeHtml(w.id)}</code>
            </div>
            <p style="font-size:12px; color:var(--text-muted); margin:0 0 8px; line-height:1.45;">${escapeHtml(w.description || "无说明")}</p>
            <div style="display:flex; gap:4px; flex-wrap:wrap; margin-bottom:8px;">${resChips}${prodChips}</div>
            <textarea class="form-textarea code-wf-params" data-wfid="${escapeHtml(w.id)}" rows="3" style="font-family:var(--font-mono); font-size:11px; padding:6px;">${escapeHtml(JSON.stringify(defaults, null, 2))}</textarea>
          </div>
          <div style="display:flex; gap:6px; justify-content:flex-end; margin-top:8px; padding-top:8px; border-top:1px solid var(--border);">
            <button type="button" class="btn btn-sm run-code-wf-dry" data-wfid="${escapeHtml(w.id)}" title="强制以 dry_run=true 运行校验（需 Lease）">安全 Dry-Run</button>
            <button type="button" class="btn btn-sm btn-primary run-code-wf-live" data-wfid="${escapeHtml(w.id)}" title="按上方参数运行现场代码工作流（需 Lease；真机运动需显式确认）">授权运行</button>
          </div>
        </div>
      `;
    }).join("");

    const runCodeWf = async (wfId, forceDryRun) => {
      const ta = grid.querySelector(`.code-wf-params[data-wfid="${CSS.escape(wfId)}"]`);
      let params = {};
      if (ta && ta.value.trim()) {
        try {
          params = JSON.parse(ta.value);
          if (typeof params !== "object" || Array.isArray(params) || !params) throw new Error("参数必须为 JSON 对象");
        } catch (err) {
          notify(`参数 JSON 格式错误: ${err.message}`, "error");
          return;
        }
      }
      if (forceDryRun) {
        params.dry_run = true;
      } else if (params.dry_run === false) {
        const ok = confirm(`确认以真机运动模式运行代码工作流「${wfId}」？请先确保现场无人员干涉且可随时急停。`);
        if (!ok) return;
      }
      try {
        const res = await api.controlCodeWorkflow("run", { workflow_id: wfId, params, dry_run: Boolean(params.dry_run) });
        if (res?.runtime) _renderCodeWorkflowsRuntime(res.runtime);
        notify(`已提交代码工作流 ${wfId} (${params.dry_run ? "Dry-Run" : "Live"})`, "success");
      } catch (err) {
        notify(`运行代码工作流被拒: ${err.message}`, "error");
      }
    };

    grid.querySelectorAll(".run-code-wf-dry").forEach((btn) =>
      btn.addEventListener("click", () => runCodeWf(btn.dataset.wfid, true))
    );
    grid.querySelectorAll(".run-code-wf-live").forEach((btn) =>
      btn.addEventListener("click", () => runCodeWf(btn.dataset.wfid, false))
    );
  }

  async function _loadCodeWorkflows() {
    const srcBadge = container.querySelector("#codeWfSourceBadge");
    try {
      const res = await api.listCodeWorkflows();
      cachedCodeWorkflows = Array.isArray(res?.workflows) ? res.workflows : [];
      if (srcBadge) {
        if (!res?.supported) {
          srcBadge.textContent = "当前机型不支持";
          srcBadge.className = "badge badge-no_result";
        } else if (res?.source === "mock_r1pro_catalog") {
          srcBadge.textContent = `本地仿真目录 (${cachedCodeWorkflows.length} 套 · 离线可用)`;
          srcBadge.className = "badge badge-info";
        } else {
          srcBadge.textContent = res.connected
            ? `pc10 实机在线 (${cachedCodeWorkflows.length} 套)`
            : "pc10 离线（待连接）";
          srcBadge.className = `badge ${res.connected ? "badge-passed" : "badge-pending"}`;
        }
      }
      _renderCodeWorkflowsRuntime(res?.runtime || {});
      _renderCodeWorkflowsCards();
    } catch (err) {
      if (srcBadge) srcBadge.textContent = "加载失败";
      notify(`加载代码工作流失败: ${err.message}`, "error");
    }
  }

  container.querySelector("#codeWfSearch")?.addEventListener("input", _renderCodeWorkflowsCards);
  container.querySelector("#btnCodeWfRefresh")?.addEventListener("click", _loadCodeWorkflows);
  container.querySelector("#btnCodeWfReload")?.addEventListener("click", async () => {
    try {
      const res = await api.controlCodeWorkflow("reload", {});
      if (res?.runtime) _renderCodeWorkflowsRuntime(res.runtime);
      notify("已触发 code_workflows 目录热重载", "success");
      await _loadCodeWorkflows();
    } catch (err) {
      notify(`热重载失败: ${err.message}`, "error");
    }
  });
  container.querySelector("#btnCodeWfStop")?.addEventListener("click", async () => {
    try {
      const res = await api.controlCodeWorkflow("stop", {});
      if (res?.runtime) _renderCodeWorkflowsRuntime(res.runtime);
      notify("已下发停止 code_workflow 指令（免 Lease）", "info");
    } catch (err) {
      notify(`停止代码工作流失败: ${err.message}`, "error");
    }
  });

  // R1 Pro Import / Export handlers
  container.querySelector("#syncR1SnapshotBtn")?.addEventListener("click", async () => {
    const btn = container.querySelector("#syncR1SnapshotBtn");
    try {
      if (btn) btn.disabled = true;
      const res = await api.syncR1ProSnapshot();
      const okCnt = (res.validations || []).filter((v) => v.ok).length;
      notify(
        `已同步 R1 Pro 现场快照：${res.imported_actions} 个原子动作 + ${res.imported_workflows} 条工作流（${okCnt}/${res.imported_workflows} 校验通过）`,
        res.all_valid ? "success" : "info"
      );
      await Promise.all([_loadActions(), _loadWorkflows()]);
    } catch (e) {
      notify("同步 R1 Pro 现场快照失败: " + e.message, "error");
    } finally {
      if (btn) btn.disabled = false;
    }
  });

  container.querySelector("#importR1ActionsBtn").addEventListener("click", async () => {
    const raw = container.querySelector("#r1ImportTextarea").value.trim();
    if (!raw) return notify("请先粘贴 JSON 内容", "info");
    try {
      const payload = JSON.parse(raw);
      const res = await api.importR1Actions(payload);
      notify(`成功导入 ${res.imported_count} 个原子动作`, "success");
      _loadActions();
    } catch (e) {
      notify("导入动作失败: " + e.message, "error");
    }
  });

  container.querySelector("#importR1SeqBtn").addEventListener("click", async () => {
    const raw = container.querySelector("#r1ImportTextarea").value.trim();
    if (!raw) return notify("请先粘贴 JSON 内容", "info");
    try {
      const payload = JSON.parse(raw);
      const res = await api.post(`/api/workflows/import-r1pro?robot_id=${encodeURIComponent(api.currentRobotId)}`, payload);
      notify(`成功导入 ${res.imported_count} 个工作流序列`, "success");
      _loadWorkflows();
    } catch (e) {
      notify("导入工作流失败: " + e.message, "error");
    }
  });

  container.querySelector("#exportR1BundleBtn").addEventListener("click", async () => {
    try {
      const bundle = await api.get(`/api/actions/export-r1pro?robot_id=${encodeURIComponent(api.currentRobotId)}`);
      container.querySelector("#exportR1OutputPre").textContent = JSON.stringify(bundle, null, 2);
      notify("已生成 R1 Pro 兼容导出 Bundle", "success");
    } catch (e) {
      notify("导出失败: " + e.message, "error");
    }
  });

  container.querySelector("#copyR1ExportBtn").addEventListener("click", async () => {
    const text = container.querySelector("#exportR1OutputPre").textContent;
    if (!text || text.startsWith("点击上方")) return notify("请先点击「生成导出 JSON」", "info");
    try {
      await navigator.clipboard.writeText(text);
      notify("已复制 R1 Pro 导出 JSON", "success");
    } catch (e) {
      notify("复制失败: " + e.message, "error");
    }
  });

  // ---- pc10 Native Actions & Sequences Direct Passthrough (`actions.json` / `sequences.json`) ----
  let cachedNativeLib = { supported: false, actions: [], sequences: [], action_runtime: {}, sequence_runtime: {} };

  function _renderNativeLibrary(lib) {
    if (lib) cachedNativeLib = lib;
    const srcBadge = container.querySelector("#nativeLibSourceBadge");
    const seqBadge = container.querySelector("#nativeSeqStatusBadge");
    const seqLogs = container.querySelector("#nativeSeqLogs");
    const seqCountHint = container.querySelector("#nativeSeqCountHint");
    const seqListEl = container.querySelector("#nativeSequencesList");
    const actListEl = container.querySelector("#nativeActionsList");
    const btnContinue = container.querySelector("#btnNativeSeqContinue");
    if (!seqListEl || !actListEl) return;

    const supported = Boolean(cachedNativeLib?.supported);
    const actions = Array.isArray(cachedNativeLib?.actions) ? cachedNativeLib.actions : [];
    const sequences = Array.isArray(cachedNativeLib?.sequences) ? cachedNativeLib.sequences : [];
    const seqRt = cachedNativeLib?.sequence_runtime || {};
    const actRt = cachedNativeLib?.action_runtime || {};

    if (srcBadge) {
      if (!supported) {
        srcBadge.textContent = "当前机型不支持";
        srcBadge.className = "badge badge-no_result";
      } else if (cachedNativeLib.source === "mock_pc10_native") {
        srcBadge.textContent = `本地 Mock 原生库 (${actions.length} 动作 / ${sequences.length} 序列)`;
        srcBadge.className = "badge badge-info";
      } else {
        srcBadge.textContent = cachedNativeLib.connected
          ? `pc10 实机直连 (${actions.length} 动作 / ${sequences.length} 序列)`
          : "pc10 离线（待连接）";
        srcBadge.className = `badge ${cachedNativeLib.connected ? "badge-passed" : "badge-pending"}`;
      }
    }

    const phase = String(seqRt.phase || (seqRt.running ? "running" : "idle")).toUpperCase();
    const waitingOp = Boolean(seqRt.waiting_operator || phase === "WAITING_OPERATOR");
    if (seqBadge) {
      seqBadge.textContent = seqRt.sequence_name
        ? `SEQ: ${seqRt.sequence_name} (${phase})`
        : `SEQ: ${phase}`;
      seqBadge.className = waitingOp
        ? "badge badge-paused"
        : seqRt.running
          ? "badge badge-running"
          : phase === "SUCCEEDED"
            ? "badge badge-passed"
            : "badge badge-no_result";
    }
    if (btnContinue) {
      btnContinue.style.outline = waitingOp ? "2px solid var(--warning)" : "";
    }
    if (seqLogs) {
      const mergedLogs = [
        ...(Array.isArray(actRt.logs) ? actRt.logs.slice(-5) : []),
        ...(Array.isArray(seqRt.logs) ? seqRt.logs.slice(-8) : []),
      ];
      seqLogs.textContent = mergedLogs.length
        ? mergedLogs.join("\n")
        : (supported ? "pc10 原生动作与序列库已就绪。可点击单条序列「校验/运行」或动作「执行」。" : "当前机器人无 pc10 原生动作/序列引擎（请切换至 R1 Pro）。");
    }

    if (seqCountHint) seqCountHint.textContent = `${sequences.length} 条`;

    if (!supported) {
      seqListEl.innerHTML = `<div style="font-size:12px; color:#94a3b8;">当前机型不支持 pc10 原生序列直通。</div>`;
      actListEl.innerHTML = `<div style="font-size:12px; color:#94a3b8;">当前机型不支持 pc10 原生动作直通。</div>`;
      return;
    }

    if (!sequences.length) {
      seqListEl.innerHTML = `<div style="font-size:12px; color:#94a3b8;">pc10 sequences.json 暂无序列条目。</div>`;
    } else {
      seqListEl.innerHTML = sequences.map((s) => {
        const sid = String(s.id || s.name || "");
        const sname = String(s.name || s.id || "");
        const stepsCount = Array.isArray(s.steps) ? s.steps.length : 0;
        return `
          <div style="background:var(--bg-surface); border:1px solid var(--border); border-radius:var(--radius-sm); padding:8px 10px;">
            <div style="display:flex; justify-content:space-between; align-items:center; gap:6px; margin-bottom:4px;">
              <strong style="font-size:12px; font-family:var(--font-mono);">${escapeHtml(sname)}</strong>
              <span class="badge badge-info" style="font-size:10px;">${stepsCount} 步</span>
            </div>
            <div style="font-size:11px; color:var(--text-muted); margin-bottom:6px;">${escapeHtml(s.description || "pc10 原生序列")}</div>
            <div style="display:flex; gap:4px; flex-wrap:wrap; justify-content:flex-end;">
              <button type="button" class="btn btn-sm native-seq-validate" data-key="${escapeHtml(sid)}" style="font-size:10px; padding:2px 6px;">校验</button>
              <button type="button" class="btn btn-sm btn-primary native-seq-run" data-key="${escapeHtml(sid)}" style="font-size:10px; padding:2px 6px;">运行</button>
              <button type="button" class="btn btn-sm native-seq-rename" data-key="${escapeHtml(sid)}" style="font-size:10px; padding:2px 6px;">重命名</button>
              <button type="button" class="btn btn-sm native-seq-del" data-key="${escapeHtml(sid)}" style="font-size:10px; padding:2px 6px; color:var(--danger);">删除</button>
            </div>
          </div>
        `;
      }).join("");
    }

    const q = (container.querySelector("#nativeActionsSearch")?.value || "").trim().toLowerCase();
    const filteredActions = actions.filter((a) =>
      !q || `${a.name || ""} ${a.id || ""} ${a.type || ""} ${a.description || ""}`.toLowerCase().includes(q)
    );
    if (!filteredActions.length) {
      actListEl.innerHTML = `<div style="font-size:12px; color:#94a3b8;">未匹配到原生动作条目。</div>`;
    } else {
      actListEl.innerHTML = filteredActions.map((a) => {
        const aid = String(a.id || a.name || "");
        const aname = String(a.name || a.id || "");
        return `
          <div style="background:var(--bg-surface); border:1px solid var(--border); border-radius:var(--radius-sm); padding:6px 8px; display:flex; justify-content:space-between; align-items:center; gap:6px;">
            <div style="min-width:0;">
              <div style="font-size:12px; font-weight:600; font-family:var(--font-mono); overflow:hidden; text-overflow:ellipsis; white-space:nowrap;">${escapeHtml(aname)}</div>
              <div style="font-size:10px; color:var(--text-muted);">${escapeHtml(a.type || "action")}${a.description ? ` · ${escapeHtml(a.description)}` : ""}</div>
            </div>
            <div style="display:flex; gap:4px; flex-shrink:0;">
              <button type="button" class="btn btn-sm btn-primary native-act-exec" data-key="${escapeHtml(aid)}" style="font-size:10px; padding:2px 6px;">执行</button>
              <button type="button" class="btn btn-sm native-act-rename" data-key="${escapeHtml(aid)}" style="font-size:10px; padding:2px 6px;">改名</button>
              <button type="button" class="btn btn-sm native-act-del" data-key="${escapeHtml(aid)}" style="font-size:10px; padding:2px 6px; color:var(--danger);">删</button>
            </div>
          </div>
        `;
      }).join("");
    }

    // Bind native sequence row actions
    seqListEl.querySelectorAll(".native-seq-validate").forEach((btn) =>
      btn.addEventListener("click", async () => {
        const key = btn.dataset.key;
        const seqObj = sequences.find((s) => String(s.id || s.name) === key) || { id: key, name: key };
        try {
          const res = await api.controlPc10NativeSequence("validate", { sequence: seqObj });
          notify(res.valid === false ? `序列校验未通过: ${(res.errors || []).join("; ")}` : `序列 '${key}' 校验通过 (${res.steps_checked ?? (seqObj.steps || []).length} 步)`, res.valid === false ? "error" : "success");
        } catch (err) {
          notify(`校验序列失败: ${err.message}`, "error");
        }
      })
    );
    seqListEl.querySelectorAll(".native-seq-run").forEach((btn) =>
      btn.addEventListener("click", async () => {
        const key = btn.dataset.key;
        try {
          const res = await api.controlPc10NativeSequence("run", { id: key, name: key });
          if (res?.library) _renderNativeLibrary(res.library);
          notify(`已启动 pc10 原生序列 '${key}'`, "success");
        } catch (err) {
          notify(`运行原生序列失败: ${err.message}`, "error");
        }
      })
    );
    seqListEl.querySelectorAll(".native-seq-rename").forEach((btn) =>
      btn.addEventListener("click", async () => {
        const key = btn.dataset.key;
        const next = prompt(`将 pc10 原生序列 '${key}' 重命名为:`, key);
        if (!next || next.trim() === key) return;
        try {
          const res = await api.controlPc10NativeSequence("rename", { id: key, name: key, new_name: next.trim() });
          if (res?.library) _renderNativeLibrary(res.library);
          notify(`已将序列重命名为 '${next.trim()}'`, "success");
        } catch (err) {
          notify(`重命名序列失败: ${err.message}`, "error");
        }
      })
    );
    seqListEl.querySelectorAll(".native-seq-del").forEach((btn) =>
      btn.addEventListener("click", async () => {
        const key = btn.dataset.key;
        if (!confirm(`确认从 pc10 sequences.json 删除原生序列 '${key}'？`)) return;
        try {
          const res = await api.controlPc10NativeSequence("delete", { id: key, name: key });
          if (res?.library) _renderNativeLibrary(res.library);
          notify(`已删除原生序列 '${key}'`, "info");
        } catch (err) {
          notify(`删除原生序列失败: ${err.message}`, "error");
        }
      })
    );

    // Bind native action row actions
    actListEl.querySelectorAll(".native-act-exec").forEach((btn) =>
      btn.addEventListener("click", async () => {
        const key = btn.dataset.key;
        try {
          const res = await api.controlPc10NativeAction("execute", { id: key, name: key });
          if (res?.library) _renderNativeLibrary(res.library);
          notify(`已执行 pc10 原生动作 '${key}'`, "success");
        } catch (err) {
          notify(`执行原生动作失败: ${err.message}`, "error");
        }
      })
    );
    actListEl.querySelectorAll(".native-act-rename").forEach((btn) =>
      btn.addEventListener("click", async () => {
        const key = btn.dataset.key;
        const next = prompt(`将 pc10 原生动作 '${key}' 重命名为:`, key);
        if (!next || next.trim() === key) return;
        try {
          const res = await api.controlPc10NativeAction("rename", { id: key, name: key, new_name: next.trim() });
          if (res?.library) _renderNativeLibrary(res.library);
          notify(`已将动作重命名为 '${next.trim()}'`, "success");
        } catch (err) {
          notify(`重命名动作失败: ${err.message}`, "error");
        }
      })
    );
    actListEl.querySelectorAll(".native-act-del").forEach((btn) =>
      btn.addEventListener("click", async () => {
        const key = btn.dataset.key;
        if (!confirm(`确认从 pc10 actions.json 删除原生动作 '${key}'？`)) return;
        try {
          const res = await api.controlPc10NativeAction("delete", { id: key, name: key });
          if (res?.library) _renderNativeLibrary(res.library);
          notify(`已删除原生动作 '${key}'`, "info");
        } catch (err) {
          notify(`删除原生动作失败: ${err.message}`, "error");
        }
      })
    );
  }

  async function _loadNativeLibrary() {
    try {
      const lib = await api.getPc10NativeLibrary();
      _renderNativeLibrary(lib);
    } catch (err) {
      notify(`加载 pc10 原生动作/序列库失败: ${err.message}`, "error");
    }
  }

  container.querySelector("#nativeActionsSearch")?.addEventListener("input", () => _renderNativeLibrary());
  container.querySelector("#btnNativeRefresh")?.addEventListener("click", async () => {
    try {
      await api.controlPc10NativeAction("reload", {}).catch(() => {});
      await api.controlPc10NativeSequence("reload", {}).catch(() => {});
      await _loadNativeLibrary();
      notify("已重载 pc10 原生动作与序列库", "success");
    } catch (err) {
      notify(`重载 pc10 原生库失败: ${err.message}`, "error");
    }
  });
  container.querySelector("#btnNativeGenTemplates")?.addEventListener("click", async () => {
    try {
      const res = await api.controlPc10NativeAction("generate_templates", {});
      if (res?.library) _renderNativeLibrary(res.library);
      notify(`已生成模板动作 (新增 ${res.added ?? 0} 条)`, "success");
    } catch (err) {
      notify(`生成模板动作失败: ${err.message}`, "error");
    }
  });
  container.querySelector("#btnNativeSeqContinue")?.addEventListener("click", async () => {
    try {
      const stepIdx = cachedNativeLib?.sequence_runtime?.current_step_index ?? 0;
      const res = await api.controlPc10NativeSequence("continue", { step_index: stepIdx });
      if (res?.library) _renderNativeLibrary(res.library);
      notify("已发送序列 Continue 放行确认", "success");
    } catch (err) {
      notify(`继续序列失败: ${err.message}`, "error");
    }
  });
  container.querySelector("#btnNativeSeqStop")?.addEventListener("click", async () => {
    try {
      const res = await api.controlPc10NativeSequence("stop", {});
      if (res?.library) _renderNativeLibrary(res.library);
      notify("已下发 pc10 原生序列急停（免 Lease）", "info");
    } catch (err) {
      notify(`停止原生序列失败: ${err.message}`, "error");
    }
  });
  container.querySelector("#pushNativeActionBtn")?.addEventListener("click", async () => {
    const raw = container.querySelector("#r1ImportTextarea").value.trim();
    if (!raw) return notify("请先在上方输入框粘贴单条动作 JSON", "info");
    try {
      const parsed = JSON.parse(raw);
      const res = await api.controlPc10NativeAction("save", parsed.action ? parsed : { action: parsed });
      if (res?.library) _renderNativeLibrary(res.library);
      notify("已保存动作至 pc10 原生 actions.json", "success");
    } catch (err) {
      notify(`保存至 pc10 动作库失败: ${err.message}`, "error");
    }
  });
  container.querySelector("#pushNativeSeqBtn")?.addEventListener("click", async () => {
    const raw = container.querySelector("#r1ImportTextarea").value.trim();
    if (!raw) return notify("请先在上方输入框粘贴单条序列 JSON", "info");
    try {
      const parsed = JSON.parse(raw);
      const res = await api.controlPc10NativeSequence("save", parsed.sequence ? parsed : { sequence: parsed });
      if (res?.library) _renderNativeLibrary(res.library);
      notify("已保存序列至 pc10 原生 sequences.json", "success");
    } catch (err) {
      notify(`保存至 pc10 序列库失败: ${err.message}`, "error");
    }
  });

  // Direct links preserve the independent catalog/workflow/jobs pages.
  const requestedSection = new URLSearchParams(window.location.search).get("section");
  showSubView(subViews[requestedSection] ? requestedSection : "jobs");

  return {
    update(state) {
      if (lastRobotId !== api.currentRobotId) {
        lastRobotId = api.currentRobotId;
        showSubView(activeSub);
      }
      const signature = JSON.stringify([state?.descriptor?.id, (state?.recent_jobs || []).map(j => [j.job_id, j.state])]);
      if (signature !== lastJobsSignature) {
        lastJobsSignature = signature;
        _loadJobs();
      }
    }
  };
}
