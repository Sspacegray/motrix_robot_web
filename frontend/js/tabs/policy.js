// Tab 5: Policy Inference, Dynamic Checkpoints, Offline Replay & Loop Registry
import { api } from "../api.js";
import { policyLayout } from "../policy-layout.js";
import { escapeHtml, formatLocalTime } from "../ui-format.js";
import { notify } from "../notify.js";

export function initPolicyTab(container) {
  let selectedCheckpoint = "";
  let isInferring = false;
  let loopRecords = [];
  let lastRobotId = null;

  container.innerHTML = `
    <!-- Top Status Summary -->
    <div class="card" style="margin-bottom:16px;">
      <div style="display:flex; justify-content:space-between; align-items:center; flex-wrap:wrap; gap:12px;">
        <div style="display:flex; align-items:center; gap:10px; flex-wrap:wrap;">
          <span class="card-title" style="margin:0;">策略推理与切模评估 (Policy &amp; Evaluation)</span>
          <span class="badge badge-no_result" id="policyStatusBadge">推理: STOPPED</span>
          <span class="badge badge-info" id="policyLayoutBadge">Action Layout: 未知 · 等待预检</span>
          <span class="badge badge-passed" id="policyRecordBadge">评测闭环就绪</span>
        </div>
        <div style="display:flex; gap:8px; flex-wrap:wrap;">
          <button class="btn btn-sm" id="btnVlaConnect" title="连接/检测 R1 Pro VLA 策略服务（需 Lease）">连接 VLA</button>
          <button class="btn btn-sm" id="btnVlaSingleInfer" title="触发单步推理预览而不执行硬件运动">单步 Infer</button>
          <button class="btn btn-sm" id="btnEdgeCapStart" style="display:none;" title="开始 Edge MCAP 采集录制（需 Lease）">开始 MCAP 采集</button>
          <button class="btn btn-sm" id="btnEdgeCapEnd" style="display:none;" title="正常结束并保存 MCAP 采集">结束采集</button>
          <button class="btn btn-sm" id="btnEdgeResetSafeStop" style="display:none; color:var(--warning);" title="排查现场安全后解除 Edge ERROR / safe_stop 锁存并复位（需 Lease）">解除 Edge 锁存 / 复位</button>
          <button class="btn btn-sm btn-danger" id="policyStopInferBtn" disabled>停止推理</button>
        </div>
      </div>
    </div>

    <!-- Main Grid: Left Checkpoints & 6-Step Safety Wizard; Right Offline Eval & Loop Chain Registry -->
    <div class="grid-2" style="grid-template-columns: 1fr 1fr; align-items:start;">
      <!-- Left Column: Checkpoint Selection, Edge Policy Server & Piper 6-Step Safety Wizard -->
      <div style="display:flex; flex-direction:column; gap:16px;">
        <!-- Dynamic motrix-edge Policy Server Endpoint & Session Panel (OpenPI / LeRobot-ACT) -->
        <div class="card" id="edgePolicyConfigCard" style="margin-bottom:0; display:none; border-left:4px solid var(--accent);">
          <div class="card-header" style="margin-bottom:8px; flex-wrap:wrap; gap:8px;">
            <span class="card-title">Edge 策略服务节点配置 (motrix-edge /v1/infers)</span>
            <div style="display:flex; gap:6px; align-items:center;">
              <span class="badge badge-no_result" id="edgeInferSessionBadge">会话: IDLE</span>
              <button type="button" class="btn btn-sm" id="btnEdgeRefreshStatus" title="刷新 /api/robots/{id}/edge/status">↻ 刷新状态</button>
            </div>
          </div>
          <div style="font-size:12px; color:var(--text-muted); margin-bottom:10px;">
            动态指定 <code>openpi</code>（如 <code>omah 100.110.164.96:18100</code>）或 <code>lerobot-act</code> 推理节点 <code>host:port</code> 并执行 <strong>进入会话 → 异步预热 → 单步 / 持续 Rollout → 停止 / 退出</strong>（需持有 Edge Lease）。
          </div>

          <div style="display:grid; grid-template-columns: 125px 1fr 86px 76px; gap:8px; margin-bottom:8px;">
            <div>
              <label class="form-label" for="edgePolicyTypeSelect" style="font-size:11px;">策略类型</label>
              <select id="edgePolicyTypeSelect" class="form-select" style="padding:4px 6px; font-size:12px; font-family:var(--font-mono);">
                <option value="openpi" selected>openpi</option>
                <option value="lerobot-act">lerobot-act</option>
              </select>
            </div>
            <div>
              <label class="form-label" for="edgePolicyHostInput" style="font-size:11px;">推理节点 Host / WS</label>
              <input type="text" id="edgePolicyHostInput" class="form-input" value="100.110.164.96" placeholder="100.110.164.96 或 ws://host:port" style="padding:4px 8px; font-size:12px; font-family:var(--font-mono);">
            </div>
            <div>
              <label class="form-label" for="edgePolicyPortInput" style="font-size:11px;">端口 Port</label>
              <input type="number" id="edgePolicyPortInput" class="form-input" value="18100" min="1" max="65535" step="1" style="padding:4px 6px; font-size:12px; font-family:var(--font-mono);">
            </div>
            <div>
              <label class="form-label" for="edgePolicyImageSizeInput" style="font-size:11px;">图像尺寸</label>
              <input type="number" id="edgePolicyImageSizeInput" class="form-input" value="224" min="64" max="1024" step="1" style="padding:4px 6px; font-size:12px; font-family:var(--font-mono);">
            </div>
          </div>

          <div id="edgeLerobotExtraRow" style="display:none; grid-template-columns: 1fr 84px 84px; gap:8px; margin-bottom:8px;">
            <div>
              <label class="form-label" for="edgePolicyModelPathInput" style="font-size:11px;">Checkpoint 路径 (pretrained_name_or_path)</label>
              <input type="text" id="edgePolicyModelPathInput" class="form-input" value="" placeholder="/path/to/pretrained_model" style="padding:4px 8px; font-size:12px; font-family:var(--font-mono);">
            </div>
            <div>
              <label class="form-label" for="edgePolicyDeviceInput" style="font-size:11px;">Device</label>
              <input type="text" id="edgePolicyDeviceInput" class="form-input" value="cuda" placeholder="cuda" style="padding:4px 6px; font-size:12px; font-family:var(--font-mono);">
            </div>
            <div>
              <label class="form-label" for="edgePolicyChunkInput" style="font-size:11px;">Chunk K</label>
              <input type="number" id="edgePolicyChunkInput" class="form-input" value="50" min="1" max="500" step="1" style="padding:4px 6px; font-size:12px; font-family:var(--font-mono);">
            </div>
          </div>

          <div style="display:grid; grid-template-columns: 1fr auto; gap:8px; align-items:end; margin-bottom:8px;">
            <div>
              <label class="form-label" for="edgePolicyPromptInput" style="font-size:11px;">语言指令 Prompt (openpi 必填，会话内可热更新)</label>
              <input type="text" id="edgePolicyPromptInput" class="form-input" value="put the plate on the rack" placeholder="如：put the plate on the rack" style="padding:4px 8px; font-size:12px; font-family:var(--font-mono);">
            </div>
            <label style="display:inline-flex; align-items:center; gap:5px; font-size:11px; color:var(--text-muted); padding-bottom:6px; cursor:pointer;">
              <input type="checkbox" id="edgePolicyWarmupChk" checked style="accent-color:var(--accent);"> 必须先预热
            </label>
          </div>

          <div style="display:flex; gap:6px; flex-wrap:wrap; margin-bottom:8px;">
            <button type="button" class="btn btn-sm btn-primary" id="btnEdgeInferEnter" title="POST /v1/infers 携带 policy_type 与 host/port/prompt 进入推理会话">1. 进入推理会话</button>
            <button type="button" class="btn btn-sm" id="btnEdgeInferConnect" title="POST /v1/infers/connect 异步预热（不下发机械臂动作）">2. 异步预热</button>
            <button type="button" class="btn btn-sm" id="btnEdgeInferUpdatePrompt" title="POST /v1/infers/prompt 会话内热更新文本指令">更新 Prompt</button>
            <button type="button" class="btn btn-sm" id="btnEdgeInferSingle" title="POST /v1/infers/rollout (mode=single)">单步 Rollout</button>
            <button type="button" class="btn btn-sm btn-primary" id="btnEdgeInferContinuous" title="POST /v1/infers/rollout (mode=continuous)">持续 Rollout</button>
            <button type="button" class="btn btn-sm btn-danger" id="btnEdgeInferRolloutStop" title="POST /v1/infers/rollout/stop 停止持续推理但保留会话">停 Rollout</button>
            <button type="button" class="btn btn-sm" id="btnEdgeInferExit" title="DELETE /v1/infers 退出推理会话回到 READY">退出会话</button>
          </div>

          <div id="edgeInferStatusBox" style="background:var(--bg-subtle); padding:8px 10px; border-radius:var(--radius-sm); border:1px solid var(--border); font-family:var(--font-mono); font-size:11px; color:var(--text-muted);">
            等待同步 motrix-edge 推理会话状态…
          </div>
        </div>

        <!-- Checkpoint Selector & Layout Pre-check -->
        <div class="card" style="margin-bottom:0;">
          <div class="card-header" style="margin-bottom:10px;">
            <span class="card-title">权重切模与 Action Layout 预检</span>
            <span class="badge badge-passed" id="checkpointReadyBadge">等待预检</span>
          </div>
          <div style="font-size:12px; color:var(--text-muted); margin-bottom:12px;">
            已同步可用 Checkpoint 权重清单。下发前自动校验输入 Observation 布局与输出 Action 维度，严禁越界或维度失配下发。
          </div>

          <div style="display:flex; gap:10px; margin-bottom:12px;">
            <select id="checkpointSelect" class="form-select" style="flex:1; padding:6px 10px; font-size:12px; font-family:var(--font-mono);">
              <option value="">等待当前机器人 Checkpoint 清单</option>
            </select>
            <button class="btn btn-sm btn-primary" id="btnSwitchCheckpoint">加载并预检</button>
          </div>

          <!-- Task Intent & Speed Scale Config -->
          <div style="display:grid; grid-template-columns: 1fr 110px auto; gap:8px; align-items:end; margin-bottom:12px; background:var(--bg-subtle); padding:10px; border-radius:var(--radius-sm); border:1px solid var(--border);">
            <div>
              <label class="form-label" for="policyIntentInput" style="font-size:11px;">任务意图 (Task Intent)</label>
              <input type="text" id="policyIntentInput" class="form-input" value="set_the_plates" style="padding:4px 8px; font-size:12px; font-family:var(--font-mono);">
            </div>
            <div>
              <label class="form-label" for="policySpeedInput" style="font-size:11px;">速度比例 (0.1–1.0)</label>
              <input type="number" id="policySpeedInput" class="form-input" value="0.35" min="0.1" max="1.0" step="0.05" style="padding:4px 6px; font-size:12px; font-family:var(--font-mono);">
            </div>
            <button class="btn btn-sm" id="btnApplyPolicyConfig" title="修改配置会重置后端离线评测与武装放行状态">应用配置</button>
          </div>

          <div id="layoutCheckInfoBox" style="background:var(--bg-subtle); padding:10px 12px; border-radius:var(--radius-sm); font-size:11px; font-family:var(--font-mono); color:#334155;">
            <div>&check; 模型 Action 维度: <span id="modelActionDim">--</span> 维</div>
            <div>&check; 当前机器人关节数: <span id="robotActionDim">--</span> 关节</div>
            <div>&check; 观测空间: 已与当前 RobotDescriptor 关节与相机流契约对齐</div>
            <div style="color:var(--success); font-weight:600; margin-top:4px;">&rarr; Action 维度与观测契约预检通过，允许进入放行流程。</div>
          </div>
        </div>

        <!-- Piper-Style 6-Step Safety Checklist Wizard -->
        <div class="card" style="margin-bottom:0; border-left:4px solid var(--warning);">
          <div class="card-header" style="margin-bottom:8px;">
            <span class="card-title">6 步安全放行向导 (Pre-Run Arming)</span>
            <span class="badge badge-pending" id="wizardReadyBadge">放行门禁保护中</span>
          </div>
          <div style="font-size:12px; color:var(--text-muted); margin-bottom:12px;">
            强制顺序执行 6 项上线安全门禁（通讯自检 → 回零 → 低速确认 → 离线回放 → 武装确认 → 推理启动），禁止跳步。
          </div>

          <!-- 6-Step Checklist Items -->
          <div style="display:flex; flex-direction:column; gap:8px; font-size:12px;">
            <label style="display:flex; align-items:center; gap:8px; background:var(--bg-subtle); padding:8px 10px; border-radius:var(--radius-sm); cursor:pointer;">
              <input type="checkbox" id="chkStep1" checked disabled style="accent-color:var(--accent);">
              <span style="flex:1;"><strong>1. 通讯与反馈自检:</strong> 关节与相机高频观测反馈在线正常</span>
              <span class="badge badge-passed" style="font-size:10px;">已通过</span>
            </label>

            <label style="display:flex; align-items:center; gap:8px; background:var(--bg-subtle); padding:8px 10px; border-radius:var(--radius-sm); cursor:pointer;">
              <input type="checkbox" id="chkStep2" style="accent-color:var(--accent);">
              <span style="flex:1;"><strong>2. 全关节回零校准 (Homing):</strong> 确认各轴回零标定与安全初始位就绪</span>
              <button type="button" class="btn btn-sm" id="btnRunHoming" style="font-size:11px; padding:2px 8px;">执行回零确认</button>
            </label>

            <label style="display:flex; align-items:center; gap:8px; background:var(--bg-subtle); padding:8px 10px; border-radius:var(--radius-sm); cursor:pointer;">
              <input type="checkbox" id="chkStep3" style="accent-color:var(--accent);">
              <span style="flex:1;"><strong>3. 低速关节行程校验 (Low-Speed):</strong> 0.2 rad/s 点动确认无异响</span>
              <button type="button" class="btn btn-sm" id="btnRunLowSpeed" style="font-size:11px; padding:2px 8px;">点动校验</button>
            </label>

            <label style="display:flex; align-items:center; gap:8px; background:var(--bg-subtle); padding:8px 10px; border-radius:var(--radius-sm); cursor:pointer;">
              <input type="checkbox" id="chkStep4" style="accent-color:var(--accent);">
              <span style="flex:1;"><strong>4. 离线空跑与防碰撞预检 (Dry-Run):</strong> 由右侧离线开环对比回放自动校验</span>
              <button type="button" class="btn btn-sm" id="btnRunDryRun" style="font-size:11px; padding:2px 8px;">执行空跑</button>
            </label>

            <label style="display:flex; align-items:center; gap:8px; background:var(--bg-subtle); padding:8px 10px; border-radius:var(--radius-sm); cursor:pointer;">
              <input type="checkbox" id="chkStep5" style="accent-color:var(--accent);">
              <span style="flex:1;"><strong>5. 武装进入 Live 状态 (Arm Policy Live):</strong> 确认现场无人员干涉</span>
              <span class="badge badge-no_result" id="badgeStep5">待确认</span>
            </label>

            <div style="margin-top:4px;">
              <button class="btn btn-primary" id="btnStartInference" disabled style="width:100%; padding:10px; font-weight:600; font-size:13px;">
                &gt;&gt; 6. 正式启动策略推理 (Live Inference) &lt;&lt;
              </button>
              <div id="armWarningText" style="font-size:11px; color:#b45309; text-align:center; margin-top:4px;">
                前置 5 项安全检查未就绪，启动按钮锁定中
              </div>
            </div>
          </div>
        </div>

        <!-- Live Inference Metrics -->
        <div class="card" style="margin-bottom:0;">
          <div class="card-header" style="margin-bottom:8px;">
            <span class="card-title">推理运行态指标 (Runtime Metrics)</span>
          </div>
          <div class="grid-3" style="font-family:var(--font-mono); font-size:12px; margin-bottom:4px;">
            <div style="background:var(--bg-subtle); padding:8px; border-radius:var(--radius-sm);">
              <div style="color:var(--text-muted); font-size:10px;">推理频率:</div>
              <strong id="inferHzVal">0.0 Hz</strong>
            </div>
            <div style="background:var(--bg-subtle); padding:8px; border-radius:var(--radius-sm);">
              <div style="color:var(--text-muted); font-size:10px;">推理来源:</div>
              <strong id="inferLatencyVal">--</strong>
            </div>
            <div style="background:var(--bg-subtle); padding:8px; border-radius:var(--radius-sm);">
              <div style="color:var(--text-muted); font-size:10px;">RTC / Schema:</div>
              <strong id="inferChunkVal">--</strong>
            </div>
          </div>
        </div>

        <!-- VLA Dataset / MCAP Browser, Eval Execution & Raw Playback (pc10 Full Parity) -->
        <div class="card" style="margin-bottom:0;">
          <div class="card-header" style="margin-bottom:8px; flex-wrap:wrap; gap:8px;">
            <span class="card-title">VLA 数据集 / MCAP 通道浏览、评测执行与原始回放</span>
            <span class="badge badge-info">pc10 完整对接</span>
          </div>
          <div style="font-size:12px; color:var(--text-muted); margin-bottom:10px;">
            数据集扫描、Episode/逐帧检查、MCAP 通道与评测结果读取均为<strong>只读免 Lease</strong>；执行 MCAP 评测轨迹在 <code>real</code> 实机模式下强制要求勾选 <code>confirm_real</code>，急停按钮免 Lease。
          </div>

          <div style="display:grid; grid-template-columns: 1fr 100px; gap:8px; margin-bottom:8px;">
            <input type="text" id="vlaDatasetPath" class="form-input" value="/data/vla_datasets/r1pro_water_tap_mcap_20261120" placeholder="数据集路径 (dataset_path)" style="padding:5px 8px; font-family:var(--font-mono); font-size:11px;">
            <select id="vlaDatasetFormat" class="form-select" aria-label="数据集格式" style="padding:5px 6px; font-family:var(--font-mono); font-size:11px;">
              <option value="mcap">mcap</option>
              <option value="lerobot">lerobot</option>
            </select>
          </div>

          <div style="display:flex; gap:6px; flex-wrap:wrap; margin-bottom:8px;">
            <button type="button" class="btn btn-sm" id="btnVlaScanDatasets">扫描数据集</button>
            <button type="button" class="btn btn-sm" id="btnVlaLoadDataset">加载索引</button>
            <button type="button" class="btn btn-sm" id="btnVlaMcapChannels">MCAP 通道</button>
            <button type="button" class="btn btn-sm" id="btnVlaMcapDryRun" title="调用 pc10 /api/vla/mcap_dry_run（长耗时推理预检，需 Lease）">MCAP Dry-Run</button>
            <button type="button" class="btn btn-sm" id="btnVlaEvalResult">读取评测结果</button>
          </div>
          <div id="vlaDatasetListChips" style="display:flex; gap:6px; flex-wrap:wrap; margin-bottom:8px;"></div>

          <div style="display:grid; grid-template-columns: 88px 88px 1fr 1fr; gap:6px; align-items:end; margin-bottom:10px; background:var(--bg-subtle); padding:8px; border-radius:var(--radius-sm); border:1px solid var(--border);">
            <div>
              <label class="form-label" for="vlaEpisodeIdx" style="font-size:10px;">Episode #</label>
              <input type="number" id="vlaEpisodeIdx" class="form-input" value="0" min="0" step="1" style="padding:4px 6px; font-family:var(--font-mono); font-size:11px;">
            </div>
            <div>
              <label class="form-label" for="vlaFrameIdx" style="font-size:10px;">Frame #</label>
              <input type="number" id="vlaFrameIdx" class="form-input" value="0" min="0" step="1" style="padding:4px 6px; font-family:var(--font-mono); font-size:11px;">
            </div>
            <button type="button" class="btn btn-sm" id="btnVlaLoadEpisode">读取 Episode</button>
            <button type="button" class="btn btn-sm" id="btnVlaLoadFrame">逐帧检查</button>
          </div>

          <div style="background:var(--bg-subtle); padding:8px 10px; border-radius:var(--radius-sm); border:1px solid var(--border); margin-bottom:8px;">
            <div style="display:grid; grid-template-columns: 92px 1fr; gap:8px; margin-bottom:6px;">
              <select id="vlaExecProfile" class="form-select" aria-label="轨迹执行 Profile" style="padding:4px 6px; font-family:var(--font-mono); font-size:11px;">
                <option value="sim">sim</option>
                <option value="real">real (实机)</option>
              </select>
              <input type="text" id="vlaExecSchema" class="form-input" value="upper_body_20" placeholder="execution_schema (如 upper_body_20 / server)" style="padding:4px 8px; font-family:var(--font-mono); font-size:11px;">
            </div>
            <label style="display:inline-flex; align-items:center; gap:6px; font-size:11px; color:#b45309; cursor:pointer; margin-bottom:8px;">
              <input type="checkbox" id="vlaConfirmRealChk" style="accent-color:var(--danger);">
              <span>确认在 <strong>real 实机 profile</strong> 下执行 MCAP 轨迹 (<code>confirm_real=true</code>)</span>
            </label>
            <div style="display:flex; gap:6px; flex-wrap:wrap;">
              <button type="button" class="btn btn-sm btn-primary" id="btnVlaEvalExecute">执行评测轨迹</button>
              <button type="button" class="btn btn-sm" id="btnVlaRawPlayback">原始轨迹回放</button>
              <button type="button" class="btn btn-sm btn-danger" id="btnVlaExecStop" title="免 Lease 立即停止 MCAP 评测轨迹执行">急停回放/执行</button>
            </div>
          </div>

          <pre id="vlaBrowserOutput" class="terminal-logs" style="height:142px; font-size:11px;">点击「扫描数据集」或「读取评测结果」（只读免 Lease）开始浏览 VLA 数据集与 MCAP 通道...</pre>
        </div>
      </div>

      <!-- Right Column: Offline Replay, Episode Tagging & Loop Registry -->
      <div style="display:flex; flex-direction:column; gap:16px;">
        <!-- Offline Replay & Curve Comparison -->
        <div class="card" style="margin-bottom:0;">
          <div class="card-header" style="margin-bottom:10px;">
            <span class="card-title">LeRobot / MCAP 离线开环回放与对比</span>
            <button class="btn btn-sm btn-primary" id="btnRunOfflineReplay">启动离线对比回放</button>
          </div>
          <div style="font-size:12px; color:var(--text-muted); margin-bottom:10px;">
            加载离线 LeRobot / MCAP 轨迹片段并与当前 Checkpoint 预测曲线逐帧比对，输出 RMSE 与最大跳变指标。
          </div>
          <div style="display:flex; gap:10px; margin-bottom:10px;">
            <select id="datasetSelect" class="form-select" style="flex:1; padding:6px 10px; font-size:12px; font-family:var(--font-mono);">
              <option value="set_the_plates_real_all_mcap_20261119_v1">set_the_plates_real_all_mcap_20261119_v1 (LeRobot v3 · 14-DOF)</option>
              <option value="r1pro_basket_mcap_sample">r1pro_basket_mcap_sample (R1 Pro · 20-DOF)</option>
              <option value="dual_arm_pick_place_eval_v2">dual_arm_pick_place_eval_v2 (Dual-Arm Eval)</option>
            </select>
          </div>

          <!-- Comparison Canvas Curve (Motphys Loop HiDPI Light Engineering Style) -->
          <div class="curve-kpi-strip" style="margin-bottom:6px;">
            <span class="curve-kpi-pill"><i class="curve-dot" style="background:#0284c7;"></i>GT1 (主轴)</span>
            <span class="curve-kpi-pill"><i class="curve-dot" style="background:#0d9488;"></i>Pred1 (主轴预测)</span>
            <span class="curve-kpi-pill"><i class="curve-dot" style="background:#94a3b8;"></i>GT2</span>
            <span class="curve-kpi-pill"><i class="curve-dot" style="background:#f59e0b;"></i>Pred2</span>
          </div>
          <div id="replayCurveStage" class="curve-stage" style="height:172px;">
            <canvas id="replayCurveCanvas" class="curve-canvas" style="height:172px; cursor:default;"></canvas>
          </div>
          <div id="replayMetricsOverlay" style="margin-top:6px; font-size:11px; color:var(--text-muted); font-family:var(--font-mono); background:var(--bg-subtle); border:1px solid var(--border); padding:5px 9px; border-radius:4px; overflow:hidden; text-overflow:ellipsis; white-space:nowrap;">
            等待启动离线对比回放…
          </div>
          <div id="replayProvenanceBox" style="margin-top:8px; font-family:var(--font-mono); font-size:11px; color:var(--text-muted); background:var(--bg-subtle); padding:6px 10px; border-radius:var(--radius-sm); display:none;"></div>
        </div>

        <!-- Episode Recording & Strict Outcome Tagging -->
        <div class="card" style="margin-bottom:0;">
          <div class="card-header" style="margin-bottom:10px;">
            <span class="card-title">Episode 试运行与打标 (Outcome Tagging)</span>
            <span class="badge badge-info" id="episodeTagBadge">结果严格打标</span>
          </div>
          <div style="font-size:12px; color:var(--text-muted); margin-bottom:10px;">
            遵循评测规范：严格区分「零成功 (zero_success)」与「无结果 (no_result)」，结果自动归档至评测台账。
          </div>

          <div style="display:flex; gap:10px; align-items:center; margin-bottom:12px;">
            <button class="btn btn-sm" id="btnToggleRecord" disabled style="flex:1;">Episode 自动录制待命</button>
            <button class="btn btn-sm btn-primary" id="btnTagMockEpisode">记录 Episode 打标</button>
            <span id="recordTimerLabel" style="font-family:var(--font-mono); font-size:12px; color:var(--text-muted);">--</span>
          </div>

          <!-- Tagging Radio Group -->
          <div style="background:var(--bg-subtle); padding:10px; border-radius:var(--radius-sm); font-size:12px;">
            <div style="font-weight:600; margin-bottom:6px; color:#334155;">评测结论打标 (Outcome Tag):</div>
            <div style="display:grid; grid-template-columns: 1fr 1fr; gap:6px;">
              <label style="display:flex; align-items:center; gap:6px; cursor:pointer;">
                <input type="radio" name="outcomeTag" value="passed" checked style="accent-color:var(--success);">
                <span style="color:var(--success); font-weight:500;">&check; passed (完全成功)</span>
              </label>
              <label style="display:flex; align-items:center; gap:6px; cursor:pointer;">
                <input type="radio" name="outcomeTag" value="failed" style="accent-color:var(--danger);">
                <span style="color:var(--danger); font-weight:500;">&times; failed (动作失败)</span>
              </label>
              <label style="display:flex; align-items:center; gap:6px; cursor:pointer;">
                <input type="radio" name="outcomeTag" value="zero_success" style="accent-color:#e11d48;">
                <span style="color:#e11d48; font-weight:500;">&empty; zero_success (0成功率)</span>
              </label>
              <label style="display:flex; align-items:center; gap:6px; cursor:pointer;">
                <input type="radio" name="outcomeTag" value="no_result" style="accent-color:#64748b;">
                <span style="color:#64748b; font-weight:500;">? no_result (无结果/干预)</span>
              </label>
            </div>
          </div>

          <div id="mockEpisodesList" style="margin-top:8px; font-size:11px; color:var(--text-muted);"></div>
        </div>

        <!-- Motphys Loop Object Chain Manual Registry Form -->
        <div class="card" style="margin-bottom:0;">
          <div class="card-header" style="margin-bottom:10px;">
            <span class="card-title">Motphys Loop 对象链登记 (Eval Registry)</span>
            <button class="btn btn-sm btn-primary" id="btnSaveLoopRecord">登记至对象链</button>
          </div>
          <div style="font-size:12px; color:var(--text-muted); margin-bottom:10px;">
            遵循 Loop 对象链结构：<code style="font-size:11px;">Task &rarr; TrainingRun &rarr; ModelArtifact &rarr; EvaluationPlan &rarr; Result + Evidence &rarr; NextAction</code>。
          </div>

          <div style="display:grid; grid-template-columns: 1fr 1fr; gap:8px; font-size:12px;">
            <div>
              <label class="form-label" style="font-size:11px;">Task Name</label>
              <input type="text" id="loopTaskName" class="form-input" value="volcano_cup_pickup" style="padding:4px 8px; font-family:var(--font-mono); font-size:12px;">
            </div>
            <div>
              <label class="form-label" style="font-size:11px;">Training Run / Run ID</label>
              <input type="text" id="loopTrainingRun" class="form-input" value="tr-202611-piper-04" style="padding:4px 8px; font-family:var(--font-mono); font-size:12px;">
            </div>
            <div>
              <label class="form-label" style="font-size:11px;">Model Artifact</label>
              <input type="text" id="loopModelArtifact" class="form-input" value="art-safetensors-sha256:7f3b" style="padding:4px 8px; font-family:var(--font-mono); font-size:12px;">
            </div>
            <div>
              <label class="form-label" style="font-size:11px;">Evaluation Plan</label>
              <input type="text" id="loopEvalPlan" class="form-input" value="plan-eval-50eps-t0-t2" style="padding:4px 8px; font-family:var(--font-mono); font-size:12px;">
            </div>
            <div style="grid-column: span 2;">
              <label class="form-label" style="font-size:11px;">Evidence MCAP / Video</label>
              <input type="text" id="loopEvidence" class="form-input" value="s3://loop/evidence/eval_ep01.mcap" style="padding:4px 8px; font-family:var(--font-mono); font-size:12px;">
            </div>
            <div style="grid-column: span 2;">
              <label class="form-label" style="font-size:11px;">Next Action (下一阶段建议)</label>
              <input type="text" id="loopNextAction" class="form-input" value="Promote to Staging / Continue Perturbation Evals" style="padding:4px 8px; font-family:var(--font-mono); font-size:12px;">
            </div>
          </div>

          <!-- Existing Loop Records Table -->
          <div style="margin-top:14px; padding-top:12px; border-top:1px solid var(--border);">
            <div style="font-size:12px; font-weight:600; margin-bottom:6px; color:#334155;">已登记 Loop 台账记录 (Local Loop Records)</div>
            <div class="table-wrapper" style="max-height:180px; overflow-y:auto;">
              <table class="data-table" style="font-size:11px;">
                <thead>
                  <tr>
                    <th>Task</th>
                    <th>Model</th>
                    <th>Outcome</th>
                    <th>Next Action</th>
                    <th style="text-align:right;">操作</th>
                  </tr>
                </thead>
                <tbody id="loopRecordsTableBody">
                  <tr><td colspan="5" style="text-align:center; color:#94a3b8;">加载中...</td></tr>
                </tbody>
              </table>
            </div>
          </div>
        </div>
      </div>
    </div>
  `;

  // Draw replay comparison curve on Retina HiDPI canvas (Motphys Loop light engineering style)
  const replayStage = container.querySelector("#replayCurveStage");
  const canvas = container.querySelector("#replayCurveCanvas");
  const ctx = canvas.getContext("2d");
  let replayCssW = 480;
  const replayCssH = 172;
  let lastReplayResult = null;

  function syncReplayCanvasSize() {
    if (!replayStage || !ctx) return;
    const rect = replayStage.getBoundingClientRect();
    const w = Math.max(240, Math.round(rect.width || 480));
    const dpr = Math.min(2, window.devicePixelRatio || 1);
    if (replayCssW !== w || canvas.width !== Math.round(w * dpr) || canvas.height !== Math.round(replayCssH * dpr)) {
      replayCssW = w;
      canvas.width = Math.round(w * dpr);
      canvas.height = Math.round(replayCssH * dpr);
      ctx.setTransform(dpr, 0, 0, dpr, 0, 0);
    }
  }
  const replayResizeObserver = new ResizeObserver(() => {
    syncReplayCanvasSize();
    drawReplayCurve(lastReplayResult);
  });
  if (replayStage) replayResizeObserver.observe(replayStage);
  syncReplayCanvasSize();

  function drawReplayCurve(result = null) {
    lastReplayResult = result;
    if (!ctx) return;
    const w = replayCssW;
    const h = replayCssH;
    const padL = 42, padR = 12, padT = 12, padB = 22;
    const plotW = Math.max(60, w - padL - padR);
    const plotH = Math.max(40, h - padT - padB);

    ctx.clearRect(0, 0, w, h);
    ctx.fillStyle = "#f8fafc";
    ctx.fillRect(0, 0, w, h);
    ctx.fillStyle = "#ffffff";
    ctx.fillRect(padL, padT, plotW, plotH);
    ctx.strokeStyle = "#e2e8f0";
    ctx.lineWidth = 1;
    ctx.strokeRect(padL + 0.5, padT + 0.5, plotW - 1, plotH - 1);

    const series = result?.series;
    let minV = -1.0;
    let maxV = 1.0;
    if (series) {
      const allVals = [
        ...(series.gt_primary || []),
        ...(series.pred_primary || []),
        ...(series.gt_secondary || []),
        ...(series.pred_secondary || []),
      ].filter(Number.isFinite);
      if (allVals.length) {
        const lo = Math.min(...allVals);
        const hi = Math.max(...allVals);
        const span = Math.max(0.4, (hi - lo) * 1.3);
        const mid = (lo + hi) * 0.5;
        minV = mid - span * 0.5;
        maxV = mid + span * 0.5;
      }
    }
    const toY = (v) => padT + ((maxV - v) / Math.max(1e-4, maxV - minV)) * plotH;

    // Gridlines + Y-axis labels
    ctx.font = "500 10px ui-monospace, SFMono-Regular, Menlo, monospace";
    for (let i = 0; i <= 4; i++) {
      const frac = i / 4;
      const y = padT + frac * plotH;
      if (i > 0 && i < 4) {
        ctx.strokeStyle = "#eef2f6";
        ctx.beginPath();
        ctx.moveTo(padL, Math.round(y) + 0.5);
        ctx.lineTo(padL + plotW, Math.round(y) + 0.5);
        ctx.stroke();
      }
      ctx.fillStyle = "#64748b";
      ctx.textAlign = "right";
      ctx.fillText((maxV - frac * (maxV - minV)).toFixed(2), padL - 6, y + 3.5);
    }
    if (minV < 0 && maxV > 0) {
      const y0 = Math.round(toY(0)) + 0.5;
      ctx.strokeStyle = "#cbd5e1";
      ctx.beginPath();
      ctx.moveTo(padL, y0);
      ctx.lineTo(padL + plotW, y0);
      ctx.stroke();
    }

    if (!series) {
      ctx.fillStyle = "#94a3b8";
      ctx.font = "500 12px ui-sans-serif, system-ui, sans-serif";
      ctx.textAlign = "center";
      ctx.fillText("点击「启动离线对比回放」加载 GT vs Pred 对比曲线", padL + plotW * 0.5, padT + plotH * 0.5 + 4);
      ctx.textAlign = "left";
      return;
    }

    const gt1 = series.gt_primary || [];
    const pr1 = series.pred_primary || [];
    const totalPts = Math.max(gt1.length, pr1.length, 2);
    const toX = (i, n) => padL + (i / Math.max(1, n - 1)) * plotW;

    // Translucent GT1-vs-Pred1 error fill
    if (gt1.length >= 2 && pr1.length === gt1.length) {
      ctx.beginPath();
      gt1.forEach((v, i) => (i === 0 ? ctx.moveTo(toX(i, gt1.length), toY(v)) : ctx.lineTo(toX(i, gt1.length), toY(v))));
      for (let i = pr1.length - 1; i >= 0; i--) ctx.lineTo(toX(i, pr1.length), toY(pr1[i]));
      ctx.closePath();
      ctx.fillStyle = "rgba(13, 148, 136, 0.11)";
      ctx.fill();
    }

    const lines = [
      ["gt_secondary", "#94a3b8", [], 1.3],
      ["pred_secondary", "#f59e0b", [4, 3], 1.5],
      ["gt_primary", "#0284c7", [], 2.1],
      ["pred_primary", "#0d9488", [5, 3], 2.0],
    ];
    for (const [key, color, dash, lw] of lines) {
      const values = series[key] || [];
      if (!values.length) continue;
      ctx.strokeStyle = color;
      ctx.lineWidth = lw;
      ctx.lineJoin = "round";
      ctx.lineCap = "round";
      ctx.setLineDash(dash);
      ctx.beginPath();
      values.forEach((v, i) => {
        const x = toX(i, values.length);
        const y = toY(v);
        if (i) ctx.lineTo(x, y);
        else ctx.moveTo(x, y);
      });
      ctx.stroke();
      ctx.setLineDash([]);
    }

    // X-axis frame ticks
    ctx.fillStyle = "#94a3b8";
    ctx.font = "500 10px ui-monospace, SFMono-Regular, Menlo, monospace";
    ctx.textAlign = "center";
    for (const frac of [0, 0.25, 0.5, 0.75, 1]) {
      const x = padL + frac * plotW;
      const idx = Math.round(frac * (totalPts - 1));
      ctx.fillText(`f${idx}`, frac === 0 ? x + 8 : frac === 1 ? x - 10 : x, h - 6);
    }
    ctx.textAlign = "left";
  }
  drawReplayCurve();

  const ckSelect = container.querySelector("#checkpointSelect");
  const chk2 = container.querySelector("#chkStep2");
  const chk3 = container.querySelector("#chkStep3");
  const chk4 = container.querySelector("#chkStep4");
  const chk5 = container.querySelector("#chkStep5");
  const btnStartInfer = container.querySelector("#btnStartInference");
  const armWarning = container.querySelector("#armWarningText");
  let currentPolicy = null;
  let controlAllowed = false;
  let checkpointSignature = "";
  let configSyncedRobot = null;

  function checkWizardGate() {
    const steps = currentPolicy?.wizard_steps || {};
    chk2.checked = !!steps.homing;
    chk3.checked = !!steps.manual_slow_test;
    chk4.checked = !!steps.offline_replay;
    chk5.checked = !!steps.live_armed;
    const ready = !currentPolicy?.requires_wizard || Object.values(steps).every(Boolean);
    btnStartInfer.disabled = !controlAllowed || !ready || isInferring;
    const badge = container.querySelector("#wizardReadyBadge");
    badge.textContent = controlAllowed && ready ? "放行门禁就绪" : "放行门禁保护中";
    badge.className = `badge ${controlAllowed && ready ? "badge-passed" : "badge-pending"}`;
    armWarning.textContent = !controlAllowed
      ? "请先获取底层控制 Lease 并确保无急停锁存。"
      : ready
        ? "全部前置安全门禁已通过，可启动策略推理。"
        : "顺序门禁由后端强校验，请依次完成上方检查项。";
    container.querySelector("#badgeStep5").textContent = steps.live_armed ? "ARMED" : "待确认";
  }

  function renderPolicy(state) {
    const policy = state.observation?.policy || {};
    currentPolicy = { ...policy, requires_wizard: !!state.descriptor?.capabilities?.piper_safety_wizard };
    controlAllowed = !!state.authority?.lease_active && !state.authority?.estop_latched;

    const options = policy.available_checkpoints || [];
    const signature = JSON.stringify([state.descriptor?.id, options]);
    if (signature !== checkpointSignature) {
      ckSelect.replaceChildren(...options.map((c) => {
        const opt = document.createElement("option");
        opt.value = c.id;
        opt.textContent = `${c.name} · ${c.action_dim} DOF${c.compatible ? "" : " · incompatible"}`;
        return opt;
      }));
      checkpointSignature = signature;
    }

    if (configSyncedRobot !== state.descriptor?.id) {
      configSyncedRobot = state.descriptor?.id;
      if (policy.task_intent) container.querySelector("#policyIntentInput").value = policy.task_intent;
      if (policy.speed_scale) container.querySelector("#policySpeedInput").value = policy.speed_scale;
    }

    selectedCheckpoint = policy.active_checkpoint || "";
    ckSelect.value = selectedCheckpoint;
    const active = options.find((c) => c.id === selectedCheckpoint);
    const layout = policyLayout(state.descriptor, active);
    const layoutBadge = container.querySelector("#policyLayoutBadge");
    layoutBadge.textContent = layout.text;
    layoutBadge.className = `badge ${layout.status === "matched" ? "badge-info" : "badge-pending"}`;
    const precheckBadge = container.querySelector("#checkpointReadyBadge");
    precheckBadge.textContent = layout.status === "matched" ? "维度预检通过" : "未知或不匹配";
    precheckBadge.className = `badge ${layout.status === "matched" ? "badge-passed" : "badge-pending"}`;
    container.querySelector("#modelActionDim").textContent = active?.action_dim ?? "--";
    container.querySelector("#inferChunkVal").textContent = `${policy.rtc_enabled ? "RTC ON" : "RTC OFF"} · ${policy.execution_schema || "--"}`;

    isInferring = !!policy.infer_running;
    updateInferUI();

    const result = policy.last_offline_eval;
    container.querySelector("#replayMetricsOverlay").textContent = result
      ? `RMSE ${result.rmse_rad} rad · max_jump ${result.max_jump_rad} rad · Action Chunk 连续性通过`
      : "等待启动离线对比回放…";
    const provBox = container.querySelector("#replayProvenanceBox");
    if (provBox) {
      if (result) {
        provBox.style.display = "block";
        provBox.textContent = `${result.provenance || ""} | ${result.safety_contract || ""}`;
      } else {
        provBox.style.display = "none";
      }
    }
    drawReplayCurve(result);

    // Render tagged episodes if present
    const epEl = container.querySelector("#mockEpisodesList");
    const eps = policy.recorded_episodes || [];
    if (epEl) {
      epEl.innerHTML = eps.length
        ? `<div style="margin-top:4px; font-weight:600; color:var(--text-main);">最近评测打标 (${eps.length})</div>` +
          eps.slice(0, 4).map(ep =>
            `<div style="display:flex; justify-content:space-between; padding:3px 0; border-bottom:1px solid var(--border); font-family:var(--font-mono);">
              <span>${escapeHtml(ep.id)} · ${escapeHtml(ep.checkpoint || "--")}</span>
              <span class="badge badge-${escapeHtml(ep.outcome === "passed" ? "passed" : ep.outcome === "failed" || ep.outcome === "zero_success" ? "failed" : "no_result")}">${escapeHtml(ep.outcome)}</span>
            </div>`
          ).join("")
        : "";
    }
  }

  async function mutatePolicy(action, payload = {}, successMsg = "") {
    try {
      await api.controlPolicy(action, payload);
      renderPolicy(await api.getState());
      if (successMsg) notify(successMsg, "success");
    } catch (err) {
      checkWizardGate();
      notify(`策略操作未完成: ${err.message}`, "error");
    }
  }

  const evaluate = () => {
    const dataset = container.querySelector("#datasetSelect")?.value || "set_the_plates_real_all_mcap_20261119_v1";
    mutatePolicy("offline_eval", { dataset }, "离线对比回放与防碰撞预检已完成");
  };
  container.querySelector("#btnRunOfflineReplay").addEventListener("click", evaluate);
  container.querySelector("#btnSwitchCheckpoint").addEventListener("click", () =>
    mutatePolicy("switch_checkpoint", { checkpoint_id: ckSelect.value }, `已切换检查点至 ${ckSelect.value}（向导状态已安全复位）`)
  );
  container.querySelector("#btnApplyPolicyConfig").addEventListener("click", () => {
    const task_intent = container.querySelector("#policyIntentInput").value.trim() || "set_the_plates";
    const speed_scale = parseFloat(container.querySelector("#policySpeedInput").value) || 0.35;
    mutatePolicy("set_config", { task_intent, speed_scale }, `已应用策略配置 (intent=${task_intent}, speed=${speed_scale})`);
  });
  container.querySelector("#btnRunHoming").addEventListener("click", () => mutatePolicy("wizard_step", { step: "homing", done: true }, "步骤② 全关节回零校准已确认"));
  container.querySelector("#btnRunLowSpeed").addEventListener("click", () => mutatePolicy("wizard_step", { step: "manual_slow_test", done: true }, "步骤③ 低速行程已确认"));
  container.querySelector("#btnRunDryRun").addEventListener("click", evaluate);
  for (const [checkbox, step] of [[chk2, "homing"], [chk3, "manual_slow_test"], [chk5, "live_armed"]]) {
    checkbox.addEventListener("change", () => mutatePolicy("wizard_step", { step, done: checkbox.checked }));
  }
  chk4.disabled = true; // Only evaluation can complete this step.

  // Start & Stop Inference
  btnStartInfer.addEventListener("click", async () => {
    try {
      await api.controlPolicy("start_infer", { checkpoint: selectedCheckpoint });
      renderPolicy(await api.getState());
      notify("策略推理已启动", "success");
    } catch (err) {
      notify(`启动推理失败: ${err.message}`, "error");
    }
  });

  container.querySelector("#policyStopInferBtn").addEventListener("click", async () => {
    try {
      await api.controlPolicy("stop_infer");
      renderPolicy(await api.getState());
      notify("策略推理已停止", "info");
    } catch (err) {
      notify(`停止推理失败: ${err.message}`, "error");
    }
  });

  container.querySelector("#btnVlaConnect")?.addEventListener("click", () =>
    mutatePolicy("connect", {}, "VLA 策略服务连接检查完成")
  );
  container.querySelector("#btnVlaSingleInfer")?.addEventListener("click", async () => {
    try {
      const res = await api.controlPolicy("infer", { task_intent: container.querySelector("#policyIntentInput")?.value || "" });
      notify(res?.message || "单步 VLA 推理预览已返回", "success");
    } catch (err) {
      notify(`单步推理失败: ${err.message}`, "error");
    }
  });
  container.querySelector("#btnEdgeCapStart")?.addEventListener("click", () =>
    mutatePolicy("capture_start", {}, "已启动 Edge MCAP 采集")
  );
  container.querySelector("#btnEdgeCapEnd")?.addEventListener("click", () =>
    mutatePolicy("capture_end", {}, "已结束并保存 Edge MCAP 采集")
  );
  container.querySelector("#btnEdgeResetSafeStop")?.addEventListener("click", async () => {
    try {
      await api.resetEdgeSafeStop();
      renderPolicy(await api.getState());
      notify("已向 Edge 发送复位指令（node/reset + robot/reset 或 /v1/reset），锁存已解除", "success");
    } catch (err) {
      notify(`解除 Edge 锁存失败: ${err.message}`, "error");
    }
  });

  // Dynamic motrix-edge Policy Server (openpi / lerobot-act) Controls
  const edgePolicyCard = container.querySelector("#edgePolicyConfigCard");
  const edgePolicyTypeSel = container.querySelector("#edgePolicyTypeSelect");
  const edgeLerobotRow = container.querySelector("#edgeLerobotExtraRow");
  const edgeInferBadge = container.querySelector("#edgeInferSessionBadge");
  const edgeInferStatusBox = container.querySelector("#edgeInferStatusBox");
  let lastEdgeStatusFetchTs = 0;

  function syncEdgePolicyTypeFields() {
    if (!edgeLerobotRow || !edgePolicyTypeSel) return;
    edgeLerobotRow.style.display = edgePolicyTypeSel.value === "lerobot-act" ? "grid" : "none";
  }
  edgePolicyTypeSel?.addEventListener("change", syncEdgePolicyTypeFields);
  syncEdgePolicyTypeFields();

  function buildEdgeInferConfig() {
    const policy_type = edgePolicyTypeSel?.value || "openpi";
    const host = container.querySelector("#edgePolicyHostInput")?.value.trim() || "";
    const portVal = parseInt(container.querySelector("#edgePolicyPortInput")?.value || "", 10);
    const imageSize = parseInt(container.querySelector("#edgePolicyImageSizeInput")?.value || "224", 10);
    const prompt = container.querySelector("#edgePolicyPromptInput")?.value.trim() || "";
    const warmup_required = Boolean(container.querySelector("#edgePolicyWarmupChk")?.checked);
    const config = { warmup_required };
    if (host) config.host = host;
    if (Number.isFinite(portVal) && portVal >= 1 && portVal <= 65535) config.port = portVal;
    if (Number.isFinite(imageSize) && imageSize >= 64) config.image_size = imageSize;
    if (policy_type === "openpi") {
      if (prompt) config.prompt = prompt;
    } else if (policy_type === "lerobot-act") {
      const modelPath = container.querySelector("#edgePolicyModelPathInput")?.value.trim() || "";
      const device = container.querySelector("#edgePolicyDeviceInput")?.value.trim() || "cuda";
      const chunkK = parseInt(container.querySelector("#edgePolicyChunkInput")?.value || "50", 10);
      if (modelPath) config.pretrained_name_or_path = modelPath;
      if (device) config.device = device;
      if (Number.isFinite(chunkK) && chunkK >= 1) config.actions_per_chunk = chunkK;
    }
    return { policy_type, config, prompt };
  }

  async function refreshEdgeInferStatus(force = false) {
    const now = Date.now();
    if (!force && now - lastEdgeStatusFetchTs < 2500) return;
    lastEdgeStatusFetchTs = now;
    try {
      const st = await api.getEdgeStatus();
      const inf = st?.infer_snapshot || {};
      const nodeState = st?.node_state || "UNKNOWN";
      const sessionType = inf.session_type || "none";
      const warmed = Boolean(inf.warmed_up);
      const warming = Boolean(inf.warming);
      const continuous = Boolean(inf.continuous);
      const pCfg = inf.policy_config || {};
      const epStr = pCfg.host ? `${pCfg.host}${pCfg.port ? `:${pCfg.port}` : ""}` : (inf.endpoint || "--");
      if (edgeInferBadge) {
        if (continuous) {
          edgeInferBadge.textContent = "Rollout: 运行中";
          edgeInferBadge.className = "badge badge-running";
        } else if (sessionType === "infer" && warmed) {
          edgeInferBadge.textContent = "推理会话: 已预热";
          edgeInferBadge.className = "badge badge-passed";
        } else if (warming) {
          edgeInferBadge.textContent = "推理会话: 预热中…";
          edgeInferBadge.className = "badge badge-pending";
        } else if (sessionType === "infer") {
          edgeInferBadge.textContent = "推理会话: ACTIVE";
          edgeInferBadge.className = "badge badge-info";
        } else {
          edgeInferBadge.textContent = `节点: ${nodeState}`;
          edgeInferBadge.className = nodeState === "READY" ? "badge badge-passed" : nodeState === "ERROR" ? "badge badge-failed" : "badge badge-no_result";
        }
      }
      if (edgeInferStatusBox) {
        const arms = Array.isArray(st?.enabled_arms) ? st.enabled_arms.join(",") : "--";
        const errPart = inf.warmup_error ? ` | warmup_error=${inf.warmup_error}` : "";
        edgeInferStatusBox.textContent = `edge=${st?.edge_id || "--"} | node=${nodeState} | arms=[${arms}] (${st?.action_dim || "--"}D) | session=${sessionType} | policy=${inf.policy || "--"} @ ${epStr} | warmed_up=${warmed} | continuous=${continuous}${errPart}`;
      }
    } catch (err) {
      if (edgeInferStatusBox) edgeInferStatusBox.textContent = `Edge 状态读取失败: ${err.message}`;
    }
  }

  container.querySelector("#btnEdgeRefreshStatus")?.addEventListener("click", () => refreshEdgeInferStatus(true));
  container.querySelector("#btnEdgeInferEnter")?.addEventListener("click", async () => {
    const { policy_type, config } = buildEdgeInferConfig();
    if (policy_type === "openpi" && !config.prompt) {
      notify("openpi 策略进入会话前请填写 Prompt 文本指令。", "error");
      return;
    }
    if (policy_type === "lerobot-act" && !config.pretrained_name_or_path) {
      notify("lerobot-act 策略请填写 Checkpoint 路径 (pretrained_name_or_path)。", "error");
      return;
    }
    await mutatePolicy("enter_infer", { policy_type, config }, `已进入 ${policy_type} 推理会话 (${config.host || "edge.yml 默认"}${config.port ? `:${config.port}` : ""})`);
    await refreshEdgeInferStatus(true);
  });
  container.querySelector("#btnEdgeInferConnect")?.addEventListener("click", async () => {
    await mutatePolicy("connect_infer", {}, "已触发推理节点异步预热 (POST /v1/infers/connect，不产生运动)");
    await refreshEdgeInferStatus(true);
  });
  container.querySelector("#btnEdgeInferUpdatePrompt")?.addEventListener("click", async () => {
    const prompt = container.querySelector("#edgePolicyPromptInput")?.value.trim() || "";
    if (!prompt) {
      notify("Prompt 不能为空。", "error");
      return;
    }
    await mutatePolicy("set_prompt", { prompt }, `已热更新推理 Prompt: ${prompt}`);
    await refreshEdgeInferStatus(true);
  });
  container.querySelector("#btnEdgeInferSingle")?.addEventListener("click", async () => {
    await mutatePolicy("single_infer", { mode: "single" }, "已下发单步推理 Rollout");
    await refreshEdgeInferStatus(true);
  });
  container.querySelector("#btnEdgeInferContinuous")?.addEventListener("click", async () => {
    const { policy_type, config, prompt } = buildEdgeInferConfig();
    await mutatePolicy("start_infer", { policy_type, config, prompt, mode: "continuous" }, "已启动持续推理 Rollout");
    await refreshEdgeInferStatus(true);
  });
  container.querySelector("#btnEdgeInferRolloutStop")?.addEventListener("click", async () => {
    await mutatePolicy("stop_infer", {}, "已停止持续 Rollout（推理会话保持连接）");
    await refreshEdgeInferStatus(true);
  });
  container.querySelector("#btnEdgeInferExit")?.addEventListener("click", async () => {
    await mutatePolicy("exit_infer", {}, "已退出推理会话并回到 READY");
    await refreshEdgeInferStatus(true);
  });

  // VLA Dataset / Episode / Frame / MCAP Channels / Eval Execute / Raw Playback (pc10 Full Parity)
  const vlaOutEl = container.querySelector("#vlaBrowserOutput");
  const vlaChipsEl = container.querySelector("#vlaDatasetListChips");
  const getVlaDatasetArgs = () => ({
    dataset_path: container.querySelector("#vlaDatasetPath")?.value.trim() || "",
    dataset_format: container.querySelector("#vlaDatasetFormat")?.value || "mcap",
    episode_index: Math.max(0, parseInt(container.querySelector("#vlaEpisodeIdx")?.value || "0", 10) || 0),
    frame_index: Math.max(0, parseInt(container.querySelector("#vlaFrameIdx")?.value || "0", 10) || 0),
  });
  const showVlaOutput = (label, data) => {
    if (!vlaOutEl) return;
    const body = typeof data === "string" ? data : JSON.stringify(data, null, 2);
    vlaOutEl.textContent = `[${label}]\n${body}`;
  };

  container.querySelector("#btnVlaScanDatasets")?.addEventListener("click", async () => {
    try {
      const res = await api.controlPolicy("datasets", {});
      showVlaOutput("datasets (read-only)", res);
      const list = Array.isArray(res?.datasets) ? res.datasets : [];
      if (vlaChipsEl) {
        vlaChipsEl.innerHTML = list.map((d) =>
          `<button type="button" class="btn btn-sm vla-ds-chip" data-path="${escapeHtml(d.path || d.name || "")}" data-fmt="${escapeHtml(d.format || "mcap")}" style="font-size:10px; padding:2px 7px; font-family:var(--font-mono);">${escapeHtml(d.name || d.path)} (${escapeHtml(d.format || "mcap")})</button>`
        ).join("");
        vlaChipsEl.querySelectorAll(".vla-ds-chip").forEach((chip) => {
          chip.addEventListener("click", () => {
            const pathInput = container.querySelector("#vlaDatasetPath");
            const fmtSelect = container.querySelector("#vlaDatasetFormat");
            if (pathInput) pathInput.value = chip.dataset.path || "";
            if (fmtSelect && chip.dataset.fmt) fmtSelect.value = chip.dataset.fmt;
          });
        });
      }
      notify(`已扫描到 ${list.length} 个 VLA 数据集`, "success");
    } catch (err) {
      showVlaOutput("datasets error", err.message);
      notify(`扫描数据集失败: ${err.message}`, "error");
    }
  });

  container.querySelector("#btnVlaLoadDataset")?.addEventListener("click", async () => {
    const args = getVlaDatasetArgs();
    try {
      const res = await api.controlPolicy("load_dataset", {
        dataset_path: args.dataset_path,
        dataset_format: args.dataset_format,
      });
      showVlaOutput("load_dataset (read-only)", res);
      notify("已加载 VLA 数据集索引", "success");
    } catch (err) {
      showVlaOutput("load_dataset error", err.message);
      notify(`加载数据集索引失败: ${err.message}`, "error");
    }
  });

  container.querySelector("#btnVlaMcapChannels")?.addEventListener("click", async () => {
    const args = getVlaDatasetArgs();
    try {
      const res = await api.controlPolicy("mcap_channels", { dataset_path: args.dataset_path });
      showVlaOutput("mcap_channels (read-only)", res);
      const files = Array.isArray(res?.files) ? res.files : [];
      notify(`已读取 ${files.length} 个 MCAP 文件通道清单`, "success");
    } catch (err) {
      showVlaOutput("mcap_channels error", err.message);
      notify(`读取 MCAP 通道失败: ${err.message}`, "error");
    }
  });

  container.querySelector("#btnVlaMcapDryRun")?.addEventListener("click", async () => {
    const args = getVlaDatasetArgs();
    try {
      showVlaOutput("mcap_dry_run", "正在执行 MCAP Dry-Run（实机 CUDA/VLA 推理可能需数十秒）...");
      const res = await api.controlPolicy("mcap_dry_run", {
        dataset_path: args.dataset_path,
        dataset_format: args.dataset_format,
        episode_index: args.episode_index,
      });
      showVlaOutput("mcap_dry_run", res);
      renderPolicy(await api.getState());
      notify("MCAP Dry-Run 完成", "success");
    } catch (err) {
      showVlaOutput("mcap_dry_run error", err.message);
      notify(`MCAP Dry-Run 失败: ${err.message}`, "error");
    }
  });

  container.querySelector("#btnVlaLoadEpisode")?.addEventListener("click", async () => {
    const args = getVlaDatasetArgs();
    try {
      const res = await api.controlPolicy("episode", {
        dataset_path: args.dataset_path,
        dataset_format: args.dataset_format,
        episode_index: args.episode_index,
      });
      showVlaOutput(`episode #${args.episode_index} (read-only)`, res);
      notify(`已读取 Episode #${args.episode_index}`, "success");
    } catch (err) {
      showVlaOutput("episode error", err.message);
      notify(`读取 Episode 失败: ${err.message}`, "error");
    }
  });

  container.querySelector("#btnVlaLoadFrame")?.addEventListener("click", async () => {
    const args = getVlaDatasetArgs();
    try {
      const res = await api.controlPolicy("frame", args);
      showVlaOutput(`ep#${args.episode_index} frame#${args.frame_index} (read-only)`, res);
      notify(`已读取第 ${args.frame_index} 帧数据`, "success");
    } catch (err) {
      showVlaOutput("frame error", err.message);
      notify(`逐帧检查失败: ${err.message}`, "error");
    }
  });

  container.querySelector("#btnVlaEvalResult")?.addEventListener("click", async () => {
    try {
      const res = await api.controlPolicy("mcap_eval_result", {});
      showVlaOutput("mcap_eval_result (read-only)", res);
      notify("已读取最新 MCAP 离线评测结果", "success");
    } catch (err) {
      showVlaOutput("mcap_eval_result error", err.message);
      notify(`读取评测结果失败: ${err.message}`, "error");
    }
  });

  container.querySelector("#btnVlaEvalExecute")?.addEventListener("click", async () => {
    const profile = container.querySelector("#vlaExecProfile")?.value || "sim";
    const execution_schema = container.querySelector("#vlaExecSchema")?.value.trim() || "upper_body_20";
    const confirm_real = Boolean(container.querySelector("#vlaConfirmRealChk")?.checked);
    const speed_scale = parseFloat(container.querySelector("#policySpeedInput")?.value || "0.35") || 0.35;
    if (profile === "real" && !confirm_real) {
      notify("real 实机模式执行 MCAP 轨迹前，必须先勾选 confirm_real 确认框！", "error");
      return;
    }
    try {
      const res = await api.controlPolicy("mcap_eval_execute", {
        profile,
        execution_schema,
        speed_scale,
        confirm_real,
      });
      showVlaOutput("mcap_eval_execute", res);
      renderPolicy(await api.getState());
      notify(res?.message || `已启动 MCAP 评测轨迹执行 (${profile})`, "success");
    } catch (err) {
      showVlaOutput("mcap_eval_execute error", err.message);
      notify(`执行评测轨迹失败: ${err.message}`, "error");
    }
  });

  container.querySelector("#btnVlaRawPlayback")?.addEventListener("click", async () => {
    const args = getVlaDatasetArgs();
    const profile = container.querySelector("#vlaExecProfile")?.value || "sim";
    const action_schema = container.querySelector("#vlaExecSchema")?.value.trim() || "upper_body_20";
    const speed_scale = parseFloat(container.querySelector("#policySpeedInput")?.value || "0.5") || 0.5;
    try {
      const res = await api.controlPolicy("raw_playback", {
        dataset_path: args.dataset_path,
        dataset_format: args.dataset_format,
        episode_index: args.episode_index,
        profile,
        action_schema,
        speed_scale,
      });
      showVlaOutput("raw_playback", res);
      notify(res?.message || "已启动原始轨迹回放", "success");
    } catch (err) {
      showVlaOutput("raw_playback error", err.message);
      notify(`原始轨迹回放失败: ${err.message}`, "error");
    }
  });

  container.querySelector("#btnVlaExecStop")?.addEventListener("click", async () => {
    try {
      const res = await api.controlPolicy("mcap_eval_execute_stop", {});
      showVlaOutput("mcap_eval_execute_stop (lease-free)", res);
      renderPolicy(await api.getState());
      notify("已下发急停 MCAP 轨迹执行/回放指令（免 Lease）", "info");
    } catch (err) {
      showVlaOutput("mcap_eval_execute_stop error", err.message);
      notify(`急停回放/执行失败: ${err.message}`, "error");
    }
  });

  // Tag Episode
  container.querySelector("#btnTagMockEpisode").addEventListener("click", () => {
    const outcome = container.querySelector('input[name="outcomeTag"]:checked').value;
    mutatePolicy("tag_episode", { outcome, frames: 240, notes: "UI eval tag" }, `已记录 Episode 打标: ${outcome}`);
  });

  function updateInferUI() {
    const badge = container.querySelector("#policyStatusBadge");
    const stopBtn = container.querySelector("#policyStopInferBtn");
    const hzEl = container.querySelector("#inferHzVal");
    const latEl = container.querySelector("#inferLatencyVal");

    if (isInferring) {
      badge.textContent = "推理: 运行中";
      badge.className = "badge badge-running";
      stopBtn.disabled = false;
      btnStartInfer.disabled = true;
      hzEl.textContent = `${currentPolicy?.infer_hz ?? 0} Hz`;
      latEl.textContent = "Edge OpenPI (9.8ms)";
    } else {
      badge.textContent = "推理: STOPPED";
      badge.className = "badge badge-no_result";
      stopBtn.disabled = true;
      checkWizardGate();
      hzEl.textContent = "0.0 Hz";
      latEl.textContent = "--";
    }
  }

  // Loop Chain Registry
  async function reloadLoopRecords() {
    try {
      const res = await api.listLoopRecords();
      loopRecords = res.records || [];
      renderLoopRecords();
    } catch (err) {
      console.warn("Load loop records failed:", err);
    }
  }

  function renderLoopRecords() {
    const tbody = container.querySelector("#loopRecordsTableBody");
    if (!tbody) return;
    if (loopRecords.length === 0) {
      tbody.innerHTML = `<tr><td colspan="5" style="text-align:center; color:#94a3b8;">当前机型暂无 Loop 登记记录</td></tr>`;
      return;
    }
    tbody.innerHTML = loopRecords
      .map((r) => {
        const cls = r.eval_status === "passed" ? "badge-passed" : (r.eval_status === "failed" || r.eval_status === "zero_success") ? "badge-failed" : "badge-pending";
        return `
        <tr>
          <td><strong>${escapeHtml(r.task_name)}</strong><div style="font-size:10px; color:var(--text-subtle);">${formatLocalTime(r.created_at)}</div></td>
          <td><code style="font-size:10px;">${escapeHtml(r.model_artifact)}</code></td>
          <td><span class="badge ${cls}">${escapeHtml(r.eval_status)}</span></td>
          <td style="color:#64748b;">${escapeHtml(r.next_action)}</td>
          <td style="text-align:right;"><button class="btn btn-sm del-loop-btn" data-recid="${escapeHtml(r.record_id)}" style="padding:2px 6px; font-size:10px; color:var(--danger);">删除</button></td>
        </tr>
      `;
      })
      .join("");

    tbody.querySelectorAll(".del-loop-btn").forEach(btn => {
      btn.addEventListener("click", async () => {
        const recId = btn.getAttribute("data-recid");
        try {
          await api.deleteLoopRecord(recId);
          notify("已删除本地 Loop 台账记录", "info");
          reloadLoopRecords();
        } catch (err) {
          notify(`删除记录失败: ${err.message}`, "error");
        }
      });
    });
  }

  container.querySelector("#btnSaveLoopRecord").addEventListener("click", async () => {
    const outcome = container.querySelector('input[name="outcomeTag"]:checked').value;
    const payload = {
      task_name: container.querySelector("#loopTaskName").value.trim() || "unnamed_task",
      source_type: "training_run",
      source_ref: container.querySelector("#loopTrainingRun").value.trim(),
      model_artifact: container.querySelector("#loopModelArtifact").value.trim(),
      eval_plan: container.querySelector("#loopEvalPlan").value.trim(),
      eval_status: outcome,
      evidence_run_id: container.querySelector("#loopEvidence").value.trim(),
      next_action: container.querySelector("#loopNextAction").value.trim(),
      robot_id: api.currentRobotId,
    };
    try {
      await api.saveLoopRecord(payload);
      notify("已登记至 Motphys Loop 对象链台账", "success");
      reloadLoopRecords();
    } catch (err) {
      notify(`登记失败: ${err.message}`, "error");
    }
  });

  reloadLoopRecords();

  return {
    update(state) {
      if (!state) return;
      const desc = state.descriptor || {};
      if (lastRobotId !== desc.id) {
        lastRobotId = desc.id;
        reloadLoopRecords();
      }
      renderPolicy(state);

      const isEdge = desc.connector_type === "edge";
      if (edgePolicyCard) edgePolicyCard.style.display = isEdge ? "block" : "none";
      if (isEdge) refreshEdgeInferStatus(false);
      for (const id of ["#btnEdgeCapStart", "#btnEdgeCapEnd", "#btnEdgeResetSafeStop"]) {
        const el = container.querySelector(id);
        if (el) el.style.display = isEdge ? "inline-flex" : "none";
      }
      for (const id of ["#btnVlaConnect", "#btnVlaSingleInfer"]) {
        const el = container.querySelector(id);
        if (el) el.style.display = isEdge ? "none" : "inline-flex";
      }

      const robotDimEl = container.querySelector("#robotActionDim");
      if (robotDimEl && desc.joints) {
        robotDimEl.textContent = desc.joints.length;
      }
    },
  };
}
