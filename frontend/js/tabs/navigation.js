// Tab 3: R1 Pro Real 2D Occupancy Maps, Real 3D LiDAR Point Cloud (.pcd), Waypoints & Chassis Teleop
import { api } from "../api.js";
import { occupancyToPointCloud, lumaFromRgba, MOCK_CLOUD_LABEL } from "../map-cloud.js";
import { parsePcdBuffer, filterDynamicObstacles3D, buildColoredPcdCloud, RECORDED_PCD_LABEL } from "../pcd-loader.js?v=g1-dyn-1";
import { createMapCloudViewer } from "../map-cloud-viewer.js?v=dir3-precision-3";
import { bindMapInteractions } from "../map-interactions.js";
import {
  analyzeOccupancyGrid,
  exportNav2OccupancyRgba,
  queryCellInfo,
  castLidarScan,
  planGridPathAStar,
} from "../map-planner-2d.js";
import {
  buildCloudTraversabilityGrid,
  planCloudWaypointsAStar,
} from "../cloud-planner-3d.js";
import {
  evalCubicBezier2D,
  makeSmoothControlPoints,
  findNearestRoadNode,
  findNearestRoadEdge,
  computeRoadNetworkStats,
  formatRecoveryBadge,
  applyFocusgroupFallback,
} from "../robust-nav-studio.js";
import { escapeHtml } from "../ui-format.js";
import { createG1StackPanel } from "../g1-stack-panel.js?v=dir3-precision-5";
import { createG1ReconfigurePanel } from "../g1-reconfigure-panel.js?v=dir3-precision-5";
import { notify, enableDialogLightDismiss } from "../notify.js";

export function initNavigationTab(container) {
  let mapImage = null;
  let bagSlamLive3DActive = false;
  let pullBagSlamLive3DCloud = async () => {};
  // MotrixSim keyboard router: returns true when a key was consumed by the simulator (never reaches the real chassis)
  let simKeyRouter = (_e, _down) => false;
  let mapCatalog = [];
  let activeMap = {
    id: "fast_slam_20260914",
    name: "R1 Pro Fast-SLAM Plus 高精地图 (bag_20260914 · 0.05m/pix + 98.1万点 3D 点云)",
    image_url: "/assets/maps/fast_slam_20260914/bag_20260914_map.png",
    yaml: { resolution: 0.05, origin: [-14.8, -29.1, 0], width: 709, height: 755 },
    pointcloud: {
      available: true,
      live: false,
      source: "recorded_lidar_pcd",
      pcd_url: "/assets/maps/fast_slam_20260914/virtual_machine_map.pcd",
      label: "R1 Pro 离线示例点云 (bag_20260914 · G1 Orin 离线时的本地兜底视图，开机后自动切回 G1 实机点云)",
    },
  };
  let mapYaml = { ...activeMap.yaml };
  let parsedPcdCache = new Map();
  let currentParsedPcd = null;
  let cloudColorMode = "height";
  let cloudZMax = 2.0;
  let cloudCleanDynamic = true;
  let cloudHideGround = true;
  let goalPose = null; // { x, y, yaw }
  let isDraggingGoal = false;
  let dragStartPos = null;
  let currentNavMode = "MANUAL";
  let mapSupported = false;
  let mapCatalogLoadedFor = null;
  let waypoints = [];
  let holdTimer = null;

  container.innerHTML = `
    <!-- Non-navigation Robot Banner -->
    <div id="navNotSupportedCard" class="card" style="display:none; border-left: 4px solid var(--warning); background:#fffbeb;">
      <div style="font-weight:600; color:#b45309; margin-bottom:4px;">机型未装配移动底盘与导航套件</div>
      <div style="font-size:13px; color:#78350f;">
        当前选中机型（如 Piper 双臂台架或 Dexforce W1 人形）未配置移动底盘。2D 占用栅格与 3D 点云入口保留可见，但按能力禁用，不把 R1 的地图数据当作本机采集。
      </div>
    </div>

    <div id="navMainWrapper" class="dir3-nav-grid">
      <!-- Right Column (Direction 3): Expansive 2D+3D Spatial Verification Stage & Waypoints -->
      <div class="dir3-stage-col">
        <div class="card" style="margin-bottom:0;">
          <div class="card-header" style="padding-bottom:10px; flex-wrap:wrap; gap:8px;">
            <div style="display:flex; align-items:center; gap:10px; flex-wrap:wrap;">
              <div class="map-view-tabs dir3-seg" role="tablist" aria-label="地图视图" style="margin:0;">
                <button type="button" class="btn btn-sm sub-tab-btn" data-map-view="cloud3d" aria-selected="true">2D+3D 合成点云</button>
                <button type="button" class="btn btn-sm sub-tab-btn" data-map-view="occupancy2d" aria-selected="false">2D 纯栅格地图</button>
              </div>
              <select id="navMapSelect" class="select-clean" aria-label="选择地图数据集" style="font-size:12px; height:30px; padding:0 8px; max-width:300px;">
                <option value="fast_slam_20260914">R1 Pro Fast-SLAM Plus 高精地图 (bag_20260914 · 0.05m/pix + 98.1万点)</option>
                <option value="mx_map">R1 Pro pc10 Web 现场 2D 地图 (mx_map · 0.05m/pix)</option>
                <option value="r1pro_20260918">R1 Pro Robust-SLAM 压缩对照图 (r1pro_20260918 · 0.15m/pix)</option>
              </select>
              <span class="badge badge-info" id="navResolutionBadge">0.05 m/pix</span>
            </div>
            <div style="display:flex; align-items:center; gap:6px; flex-wrap:wrap;">
              <button type="button" class="btn btn-sm" id="navFetchLiveMapBtn" title="免 Lease 只读从实机拉取当前运行的 ROS 2 /map 动态栅格并切换显示">拉取实机 /map</button>
              <button type="button" class="btn btn-sm" id="navSaveLiveMapBtn" hidden title="将刚拉取的实机 /map 永久固化保存到 Web 地图库并绑定当前机器人">固化 /map</button>
              <button type="button" class="btn btn-sm" id="navOpenMapManagerBtn" title="导入 .pcd 点云（自动切 2D 栅格）或 .png/.pgm/.zip 地图，管理多机场景绑定与实机下发">管理地图</button>
              <button type="button" class="btn btn-sm" id="navDeployMapBtn" title="将当前地图（含虚拟墙/擦除与路网）安全热切下发至实机 Nav2 / Robust-Nav（需 Lease 且静止确认）">下发地图</button>
              <button class="btn btn-sm" id="navResetViewBtn">重置视角</button>
              <button class="btn btn-sm btn-danger" id="navCancelGoalBtn">取消导航</button>
            </div>
          </div>

          <!-- 3D Point Cloud Controls & Direct 3D Planning Strip (visible only in 3D view) -->
          <div id="navCloudControls" class="cloud-controls-strip">
            <div class="cloud-mode-group" role="group" aria-label="3D 点云交互模式">
              <button type="button" class="cloud-mode-btn" data-cloud-mode="orbit" aria-pressed="false" title="仅旋转/平移/缩放观察点云，不会修改导航目标">视角观察</button>
              <button type="button" class="cloud-mode-btn active" data-cloud-mode="pick_goal" aria-pressed="true" title="左键点击 2D+3D 合成点云地面设目标并生成避障路径（按住拖拽仍可自由旋转视角）">点云选目标</button>
              <button type="button" class="cloud-mode-btn" data-cloud-mode="plan_waypoints" aria-pressed="false" title="依次左键点击 3D 点云规划多航点路径 P1→P2→P3">点云多点规划</button>
            </div>
            <div class="cloud-plan-actions">
              <button type="button" class="btn btn-sm" id="cloudFloorOverlayBtn" aria-pressed="true" title="在 3D 点云下方按真实世界坐标 1:1 叠加 2D 栅格走廊/墙体底图">2D底图叠加 ✓</button>
              <button type="button" class="btn btn-sm" id="cloudCleanDynamicBtn" aria-pressed="true" title="基于 3D 密度/连通域 + 2D 走廊自由空间雕刻，自动消除建图时残留的行人/移动物体鬼影">消除动态障碍 ✓</button>
              <button type="button" class="btn btn-sm" id="cloudHideGroundBtn" aria-pressed="true" title="按局部自适应地面高程剔除地板点云，仅显示干净墙体与结构（不影响地面选点与规划）">剔除地面 ✓</button>
              <button type="button" class="btn btn-sm" id="cloudUndoWpBtn" disabled title="撤销最近一个 3D 点云航点">撤销点</button>
              <button type="button" class="btn btn-sm" id="cloudClearWpBtn" disabled title="清空当前 3D 点云规划航点">清空</button>
              <button type="button" class="btn btn-sm btn-primary" id="cloudDispatchNavBtn" disabled title="直接按当前 3D 点云规划路径与航点序列下发导航">按点云路径导航</button>
            </div>
            <div id="cloudPcdStyleGroup" class="cloud-pcd-style-group">
              <label style="display:inline-flex; align-items:center; gap:6px; font-size:12px;">
                着色模式
                <select id="cloudColorModeSelect" class="select-clean" style="font-size:11px; padding:2px 6px;">
                  <option value="height" selected>高程色谱 (Height)</option>
                  <option value="intensity">反射强度 (Intensity)</option>
                  <option value="semantic">地面/墙体/顶棚分层</option>
                </select>
              </label>
              <label style="display:inline-flex; align-items:center; gap:6px; font-size:12px;">
                顶棚切片 Z≤<strong id="cloudZMaxVal" style="font-family:var(--font-mono);">2.0m</strong>
                <input type="range" id="cloudZMaxSlider" min="0.4" max="5.2" step="0.1" value="2.0" style="width:96px; accent-color:var(--accent);">
              </label>
              <label style="display:inline-flex; align-items:center; gap:6px; font-size:12px;">
                点大小
                <input type="range" id="cloudPointSizeSlider" min="0.04" max="0.26" step="0.01" value="0.13" style="width:76px; accent-color:var(--accent);">
              </label>
            </div>
          </div>

          <!-- Canvas Container -->
          <p class="preview-field-note" id="mapCloudNote">2D 战术导航图 · 实时 Nav2 代价膨胀 + 激光扫描 + A* 避障路径预览；下发仍需显式操作与 Lease。</p>
          <div id="navMapStage" class="nav-map-stage">
            <canvas id="navMapCanvas" width="760" height="540" style="width:100%; height:100%; display:block; cursor:crosshair;"></canvas>
            <canvas id="navCloudCanvas" class="nav-cloud-canvas" width="760" height="540" hidden></canvas>
            <div id="nav2dToolbar" class="nav-2d-toolbar" role="toolbar" focusgroup="toolbar wrap" aria-label="2D 地图视图控制" aria-controls="navMapCanvas">
              <div class="nav-tool-group" role="group" aria-label="缩放视图">
                <button type="button" class="nav-map-tool-btn" id="navZoomInBtn" aria-label="放大地图" title="放大地图 (+)">＋</button>
                <button type="button" class="nav-map-tool-btn" id="navZoomOutBtn" aria-label="缩小地图" title="缩小地图 (-)">－</button>
                <button type="button" class="nav-map-tool-btn" id="navFitMapBtn" title="1:1 等比自适应完整建图区域">适应</button>
              </div>
              <span class="nav-tool-sep" role="separator" aria-orientation="vertical"></span>
              <div class="nav-tool-group" role="group" aria-label="地图图层">
                <button type="button" class="nav-map-tool-btn active" id="navCostmapBtn" aria-pressed="true" title="显示/隐藏 Nav2 障碍物膨胀代价层">代价层</button>
                <button type="button" class="nav-map-tool-btn active" id="navLidarBtn" aria-pressed="true" title="显示/隐藏 360° 实时激光扫描与前视相机视锥">雷达</button>
                <button type="button" class="nav-map-tool-btn" id="navMeasureBtn" aria-pressed="false" title="两点物理测距工具 (按 Esc 退出)">测距</button>
                <button type="button" class="nav-map-tool-btn" id="navMapGridBtn" aria-pressed="false" title="显示/隐藏世界坐标米制网格">网格</button>
                <button type="button" class="nav-map-tool-btn" id="navMapThemeBtn" aria-pressed="false" title="切换深色战术图 / 浅色室内图">亮底</button>
              </div>
              <span class="nav-tool-sep" role="separator" aria-orientation="vertical"></span>
              <div class="nav-tool-group" role="group" aria-label="地图与路网编辑开关">
                <button type="button" class="nav-map-tool-btn" id="navEditMapBtn" aria-pressed="false" title="打开栅格修补 / 贝塞尔路网 / 电子围栏编辑工具栏">编辑地图</button>
              </div>
            </div>
            <div id="navEditBar" class="nav-edit-bar" role="toolbar" focusgroup="toolbar wrap" aria-label="栅格、路网与电子围栏编辑工具" aria-controls="navMapCanvas" hidden>
              <div class="nav-tool-group" role="group" aria-label="栅格修补">
                <button type="button" class="nav-map-tool-btn" id="navToolWallBtn" aria-pressed="false" title="左键拖拽绘制 Nav2 禁行虚拟墙，路径规划与代价层立即绕行">虚拟墙</button>
                <button type="button" class="nav-map-tool-btn" id="navToolEraseBtn" aria-pressed="false" title="左键涂抹擦除地图中的漂浮杂点/临时障碍">擦除杂点</button>
                <button type="button" class="nav-map-tool-btn" id="navSmartDenoiseBtn" aria-pressed="false" title="连通域一键清除地图中孤立漂浮 SLAM 杂点簇">一键去杂点</button>
                <button type="button" class="nav-map-tool-btn" id="navUndoEditBtn" aria-disabled="true" title="撤销最近一道虚拟墙或擦除笔画">撤销</button>
                <button type="button" class="nav-map-tool-btn" id="navExportNav2Btn" title="导出融合去噪与虚拟墙的标准 ROS 2 / Nav2 占用栅格 PNG">导出 Nav2</button>
                <button type="button" class="nav-map-tool-btn" id="navResetEditsBtn" title="清空当前地图所有虚拟墙与擦除编辑，恢复原始建图">还原</button>
              </div>
              <span class="nav-tool-sep" role="separator" aria-orientation="vertical"></span>
              <div class="nav-tool-group" role="group" aria-label="贝塞尔路网与擦墙体检">
                <button type="button" class="nav-map-tool-btn" id="navToolRoadNodeBtn" data-tone="bezier" aria-pressed="false" title="左键点击地图放置路网节点">路网加点</button>
                <button type="button" class="nav-map-tool-btn" id="navToolBezierBtn" data-tone="bezier" aria-pressed="false" title="依次点击两点连成三次贝塞尔曲线，点击曲线后可拖拽 C1/C2 手柄弯折">贝塞尔曲线</button>
                <button type="button" class="nav-map-tool-btn" id="navAuditRoadBtn" title="基于 ESDF 障碍距离场检测全网擦墙风险 (<0.50m 标红)">全网擦墙体检</button>
                <button type="button" class="nav-map-tool-btn" id="navAutoCenterBtn" title="沿 ESDF 走廊中轴梯度一键居中吸附全部擦墙路段">走廊居中吸附</button>
                <button type="button" class="nav-map-tool-btn" id="navLoadPresetBtn" title="载入当前地图预置贝塞尔路网或 7 层地库 3D 自动提取骨架">载入3D骨架</button>
                <button type="button" class="nav-map-tool-btn" id="navSaveRoadBtn" title="持久化当前路网至后端">保存路网</button>
              </div>
              <span class="nav-tool-sep" role="separator" aria-orientation="vertical"></span>
              <div class="nav-tool-group" role="group" aria-label="语义电子围栏">
                <button type="button" class="nav-map-tool-btn" id="navToolKeepoutBtn" data-tone="keepout" aria-pressed="false" title="左键依次落点绘制多边形禁行区，双击或点击起点闭合">禁行区</button>
                <button type="button" class="nav-map-tool-btn" id="navToolSpeedBtn" data-tone="speed" aria-pressed="false" title="左键依次落点绘制多边形限速区 (0.30m/s)，双击或点击起点闭合">限速区</button>
                <button type="button" class="nav-map-tool-btn" id="navClearZonesBtn" title="清空当前地图全部电子围栏">清围栏</button>
                <button type="button" class="nav-map-tool-btn" id="navExportYamlBtn" title="导出 C++ robust_nav 线级兼容 road_network.yaml 与 zones.yaml">导出 YAML</button>
              </div>
              <span id="navEditCountTag" class="nav-edit-count">原图</span>
            </div>
            <div id="navRouteBanner" class="nav-route-pill" hidden></div>
            <div id="navCloudHud" class="nav-cloud-hud" hidden></div>
            <div id="navCloudProbeChip" class="nav-cloud-probe-chip" hidden></div>
            <div class="nav-map-overlay-chip" id="navCoordsOverlay">
              X: 0.00m | Y: 0.00m | 悬停探测壁距
            </div>
            <div id="navMapLegend" class="nav-map-legend">
              <div>青色：位姿/雷达 · 紫线：MPPI 预测 · 红/黄区：禁行/限速</div>
            </div>
          </div>
          <p id="navToolbarStatus" class="sr-only" role="status"></p>

          <!-- Manual Goal Inputs Bar -->
          <div style="margin-top:12px; display:flex; gap:8px; align-items:center; flex-wrap:wrap; background:var(--bg-subtle); padding:10px 14px; border-radius:var(--radius-sm);">
            <span style="font-size:12px; font-weight:600; color:var(--text-muted);">目标位姿:</span>
            <div style="display:flex; align-items:center; gap:4px;">
              <label style="font-size:12px; color:var(--text-muted);">X</label>
              <input type="number" id="navGoalInputX" step="0.1" value="0.0" style="width:72px; padding:4px 6px; font-size:12px; border:1px solid var(--border); border-radius:var(--radius-sm); font-family:var(--font-mono);">
            </div>
            <div style="display:flex; align-items:center; gap:4px;">
              <label style="font-size:12px; color:var(--text-muted);">Y</label>
              <input type="number" id="navGoalInputY" step="0.1" value="0.0" style="width:72px; padding:4px 6px; font-size:12px; border:1px solid var(--border); border-radius:var(--radius-sm); font-family:var(--font-mono);">
            </div>
            <div style="display:flex; align-items:center; gap:4px;">
              <label style="font-size:12px; color:var(--text-muted);">Yaw°</label>
              <input type="number" id="navGoalInputYaw" step="5" value="0" style="width:62px; padding:4px 6px; font-size:12px; border:1px solid var(--border); border-radius:var(--radius-sm); font-family:var(--font-mono);">
            </div>
            <button class="btn btn-sm" id="navSaveWaypointBtn" title="将当前坐标保存为常用导航点">存为航点</button>
            <button class="btn btn-sm btn-primary" id="navSendGoalBtn" style="margin-left:auto;">下发导航目标</button>
          </div>
        </div>

        <!-- Saved Navigation Waypoints Card -->
        <div class="card" style="margin-bottom:0;">
          <div class="card-header" style="margin-bottom:8px; padding-bottom:6px;">
            <span class="card-title" style="font-size:13px;">常用导航点位 (Saved Waypoints)</span>
            <span style="font-size:11px; color:var(--text-muted);">点击点位自动载入目标坐标并在 2D/3D 地图标记</span>
          </div>
          <div id="navWaypointsList" style="display:flex; flex-wrap:wrap; gap:8px;">
            <span style="font-size:12px; color:var(--text-muted);">加载点位...</span>
          </div>
        </div>

        <!-- Live Adjustable-Speed Bag-to-SLAM Mapping Card -->
        <div id="bagSlamWorkbenchCard" class="card" style="margin-bottom:0;">
          <div class="card-header" style="margin-bottom:8px; padding-bottom:6px; flex-wrap:wrap; gap:8px;">
            <div style="display:flex; align-items:center; gap:8px; flex-wrap:wrap;">
              <span class="card-title" style="font-size:13px;">建图工作台 · Bag 回放 / MotrixSim 1.0 仿真</span>
              <span class="badge badge-no_result" id="bagSlamStateBadge">空闲</span>
              <div style="display:inline-flex; border:1px solid var(--border); border-radius:6px; overflow:hidden;" role="group" aria-label="建图数据源">
                <button type="button" class="btn btn-sm slam-src-btn" data-src="bag" style="border:none; border-radius:0; padding:2px 8px; font-size:11px;" title="回放 ROS 2 .db3 / .pcd 数据建图">📦 Bag 回放</button>
                <button type="button" class="btn btn-sm slam-src-btn" data-src="sim" style="border:none; border-left:1px solid var(--border); border-radius:0; padding:2px 8px; font-size:11px;" title="MotrixSim 1.0 物理仿真实时建图（Mid-360 + IMU 仿真，同一套 C++ LIO）">🧪 MotrixSim 1.0 仿真</button>
              </div>
            </div>
            <div style="display:flex; gap:6px; align-items:center; flex-wrap:wrap;">
              <span style="font-size:11px; color:var(--text-muted);" id="bagSpeedLabel">回放倍速:</span>
              <button type="button" class="btn btn-sm bag-speed-btn" data-speed="0.5" style="padding:2px 7px; font-size:11px;">0.5x</button>
              <button type="button" class="btn btn-sm bag-speed-btn" data-speed="1" style="padding:2px 7px; font-size:11px; background:var(--accent-light); color:var(--accent);">1x</button>
              <button type="button" class="btn btn-sm bag-speed-btn" data-speed="2" style="padding:2px 7px; font-size:11px;">2x</button>
              <button type="button" class="btn btn-sm bag-speed-btn" data-speed="4" style="padding:2px 7px; font-size:11px;">4x</button>
              <button type="button" class="btn btn-sm bag-speed-btn" data-speed="8" style="padding:2px 7px; font-size:11px;">8x</button>
              <button type="button" class="btn btn-sm bag-speed-btn" data-speed="16" style="padding:2px 7px; font-size:11px;" title="不限速（仿真/回放按算力极限运行）">极速</button>
            </div>
          </div>

          <div style="display:flex; gap:8px; align-items:center; flex-wrap:wrap; margin-bottom:8px;">
            <select id="bagSlamSourceSelect" class="select-clean" aria-label="选择 Bag 或点云建图数据源" style="flex:1; min-width:220px; font-size:12px; padding:4px 8px; font-family:var(--font-mono);">
              <option value="">正在扫描可用 Bag / PCD 数据源...</option>
            </select>
            <select id="bagSlamProfileSelect" class="select-clean" aria-label="选择硬件外参 YAML 配置" title="外参、机体自滤框、最大量程与室内 Z 先验全部从外部 YAML 配置读取（不在 C++ 硬编码）" style="max-width:240px; font-size:11px; padding:4px 6px; font-family:var(--font-mono);">
              <option value="auto">配置: 自动匹配 YAML</option>
            </select>
            <input type="file" id="bagSlamFileInput" accept=".db3,.mcap,.pcd" style="display:none;">
            <button type="button" class="btn btn-sm" id="btnBagSlamUpload" title="上传本地 ROS 2 .db3 Bag、.mcap 或 .pcd 文件">上传 Bag/PCD</button>
            <button type="button" class="btn btn-sm" id="btnBagSlamRefresh" title="重新扫描数据源">↻</button>
            <label style="display:inline-flex; align-items:center; gap:4px; font-size:11px; color:var(--text-muted);">
              分辨率
              <input type="number" id="bagSlamResInput" value="0.05" min="0.02" max="0.25" step="0.01" style="width:58px; padding:3px 5px; font-size:11px; border:1px solid var(--border); border-radius:4px; font-family:var(--font-mono);">m
            </label>
            <label style="display:inline-flex; align-items:center; gap:4px; font-size:11px; color:var(--text-muted); cursor:pointer;" title="建图 3D 视图隐藏天花板点云，更清晰观察走廊墙体与地面">
              <input type="checkbox" id="bagSlamHideCeiling" checked>
              藏顶棚
            </label>
            <label style="display:inline-flex; align-items:center; gap:4px; font-size:11px; color:var(--text-muted); cursor:pointer;" title="3D 建图镜头自动跟随机器人位姿移动（鼠标拖拽时自动让步）">
              <input type="checkbox" id="bagSlamFollowPose" checked>
              镜头跟随
            </label>
          </div>

          <!-- MotrixSim 1.0 simulated mapping (Mode A live LIO + Mode B .db3 recording) -->
          <div id="simSlamPanel" hidden style="margin-bottom:8px; background:var(--bg-subtle); border:1px solid var(--border); border-left:3px solid #8b5cf6; border-radius:var(--radius-sm); padding:8px 10px; font-size:11px;">
            <div style="display:flex; gap:8px; flex-wrap:wrap; align-items:center; margin-bottom:6px;">
              <label style="display:inline-flex; align-items:center; gap:4px;">仿真场景
                <select id="simSlamSceneSel" class="select-clean" aria-label="选择 MotrixSim 1.0 仿真场景" style="min-width:240px; font-size:11px; padding:3px 6px;"><option value="">正在加载场景…</option></select>
              </label>
              <span style="color:var(--text-muted);">驾驶:</span>
              <div style="display:inline-flex; border:1px solid var(--border); border-radius:6px; overflow:hidden;" role="group" aria-label="仿真驾驶模式">
                <button type="button" class="btn btn-sm sim-drive-btn" data-drive="auto" style="border:none; border-radius:0; padding:2px 8px; font-size:11px;" title="前沿自主探索：自动选择未知区域边界、避障行驶，探索完成后返航触发回环">🧭 自主探索</button>
                <button type="button" class="btn btn-sm sim-drive-btn" data-drive="manual" style="border:none; border-left:1px solid var(--border); border-radius:0; padding:2px 8px; font-size:11px;" title="键盘 WASD/QE 或下方方向键手动驾驶仿真 R1 Pro（带防撞安全罩）">🎮 手动遥控</button>
              </div>
              <label style="display:inline-flex; align-items:center; gap:4px;" title="自主探索的路径规划与控制：默认使用真实 robust_nav C++ NavPipeline（全局规划 + 全向 MPC/MPPI + 安全监督），前沿探索只负责选目标点">规划控制
                <select id="simSlamPlannerSel" class="select-clean" style="font-size:11px; padding:2px 6px;">
                  <option value="robust_nav:holonomic_mpc" selected>robust_nav C++ · holonomic_mpc</option>
                  <option value="robust_nav:mppi">robust_nav C++ · MPPI</option>
                  <option value="robust_nav:mpc">robust_nav C++ · MPC</option>
                  <option value="robust_nav:pure_pursuit_ff">robust_nav C++ · Pure Pursuit FF</option>
                  <option value="builtin:">内置简化跟随器 (Python)</option>
                </select>
              </label>
              <label style="display:inline-flex; align-items:center; gap:4px;" title="导航定位来源：SLAM = LIO 实时位姿 + 轮速计推算（真实闭环）；真值 = 仿真器 GT">导航定位
                <select id="simSlamNavPoseSel" class="select-clean" style="font-size:11px; padding:2px 6px;">
                  <option value="slam" selected>SLAM 位姿 + 轮速计</option>
                  <option value="gt">仿真真值</option>
                </select>
              </label>
              <label style="display:inline-flex; align-items:center; gap:4px;">最长仿真
                <input type="number" id="simSlamMaxTime" value="900" min="30" max="3600" step="30" style="width:62px; padding:2px 4px; font-size:11px; border:1px solid var(--border); border-radius:4px; font-family:var(--font-mono);">s
              </label>
              <label style="display:inline-flex; align-items:center; gap:4px; cursor:pointer;" title="开启 MotrixSim 1.0 原生 Vulkan PBR 实时渲染画面（约占 500 MB 显存，结束即释放；取消勾选则 0 显存纯物理建图）">
                <input type="checkbox" id="simSlamRenderCb" checked> 🎥 MotrixSim PBR 实时渲染
              </label>
              <label style="display:inline-flex; align-items:center; gap:4px; cursor:pointer;" title="模式 B：把仿真 LiDAR/IMU/真值同步录制为标准 ROS 2 .db3，可在 Bag 回放中复现与调参">
                <input type="checkbox" id="simSlamRecordDb3" checked> 同步录制 ROS 2 .db3（模式 B）
              </label>
              <label style="display:inline-flex; align-items:center; gap:4px; cursor:pointer;" title="自主探索无剩余边界时自动返回起点、完成全局 PGO 并导出高精地图">
                <input type="checkbox" id="simSlamAutoFinish" checked> 探索完成自动返航结束
              </label>
            </div>
            <div style="display:flex; gap:6px; align-items:center; flex-wrap:wrap;">
              <span style="color:var(--text-muted);">仿真遥控:</span>
              <button type="button" class="btn btn-sm sim-move-btn" data-key="q" style="padding:2px 8px; font-size:11px;" title="左转 (Q)">↺ Q</button>
              <button type="button" class="btn btn-sm sim-move-btn" data-key="w" style="padding:2px 8px; font-size:11px;" title="前进 (W)">▲ W</button>
              <button type="button" class="btn btn-sm sim-move-btn" data-key="e" style="padding:2px 8px; font-size:11px;" title="右转 (E)">↻ E</button>
              <button type="button" class="btn btn-sm sim-move-btn" data-key="a" style="padding:2px 8px; font-size:11px;" title="左移 (A)">◀ A</button>
              <button type="button" class="btn btn-sm sim-move-btn" data-key="s" style="padding:2px 8px; font-size:11px;" title="后退 (S)">▼ S</button>
              <button type="button" class="btn btn-sm sim-move-btn" data-key="d" style="padding:2px 8px; font-size:11px;" title="右移 (D)">▶ D</button>
              <label style="display:inline-flex; align-items:center; gap:4px; cursor:pointer;" title="仿真运行时键盘 WASD/QE 只驱动仿真机器人，绝不下发真机底盘">
                <input type="checkbox" id="simSlamKeyboardCb" checked> 键盘驱动仿真（不下发真机）
              </label>
              <span class="badge badge-info" id="simSlamDriveBadge" style="margin-left:auto;">未运行</span>
              <button type="button" class="btn btn-sm" id="btnSimSlamAbort" style="padding:2px 8px; font-size:11px;" title="立即中止仿真（不执行最终 PGO 优化与导出）">✕ 中止</button>
            </div>
            <div id="simSlamEnvText" style="margin-top:6px; color:var(--text-muted); font-family:var(--font-mono);">正在检测 MotrixSim 1.0 仿真环境…</div>
            <div id="simSlamDb3Row" style="margin-top:6px; display:none; gap:8px; align-items:center; flex-wrap:wrap; font-family:var(--font-mono);">
              <span id="simSlamDb3Text"></span>
              <button type="button" class="btn btn-sm" id="btnSimSlamReplayDb3" style="padding:2px 8px; font-size:11px;" title="切换到 Bag 回放并选中刚录制的仿真 .db3（可调外参/倍速复现）">↻ 用此 Bag 回放复现</button>
            </div>
          </div>

          <!-- Small-Point-SLAM style Step-2 Bag Summary & Editable Sensor/Extrinsics Card -->
          <details id="bagSlamSensorDetails" style="margin-bottom:8px; background:var(--bg-subtle); border:1px solid var(--border); border-radius:var(--radius-sm); padding:6px 10px;">
            <summary id="bagSlamInspectSummary" style="cursor:pointer; font-size:11px; font-family:var(--font-mono); color:var(--text-main); user-select:none;">
              Step 2 · 传感器与外参确认（选择 Bag 后自动探查话题与外参，可展开微调）
            </summary>
            <div style="margin-top:8px; display:flex; flex-direction:column; gap:6px; font-size:11px;">
              <div style="display:flex; gap:8px; flex-wrap:wrap; align-items:center;">
                <label style="display:inline-flex; align-items:center; gap:4px;">LiDAR 话题
                  <select id="bagLidarTopicSel" class="select-clean" style="font-size:11px; padding:2px 6px; font-family:var(--font-mono);"></select>
                </label>
                <label style="display:inline-flex; align-items:center; gap:4px;">活动 IMU
                  <select id="bagImuTopicSel" class="select-clean" style="font-size:11px; padding:2px 6px; font-family:var(--font-mono);"></select>
                </label>
                <label style="display:inline-flex; align-items:center; gap:4px;">IMU 加速度缩放
                  <select id="bagImuScaleSel" class="select-clean" style="font-size:11px; padding:2px 6px; font-family:var(--font-mono);">
                    <option value="auto">自动检测 (g / m/s²)</option>
                    <option value="9.81">9.81 (g 单位 · Livox)</option>
                    <option value="1.0">1.0 (m/s² 单位)</option>
                  </select>
                </label>
                <label style="display:inline-flex; align-items:center; gap:4px;">最大量程
                  <input type="number" id="bagMaxRangeInput" value="30" min="5" max="100" step="1" style="width:52px; padding:2px 4px; font-size:11px; border:1px solid var(--border); border-radius:4px; font-family:var(--font-mono);">m
                </label>
                <label style="display:inline-flex; align-items:center; gap:4px; cursor:pointer;">
                  <input type="checkbox" id="bagFloorZPriorCb" checked>
                  室内 Z 先验防漂移
                </label>
              </div>
              <div style="display:flex; gap:6px; flex-wrap:wrap; align-items:center; font-family:var(--font-mono);">
                <span style="color:var(--text-muted);">LiDAR→Base 外参:</span>
                X<input type="number" id="bagExtX" value="0" step="0.01" style="width:58px; padding:2px 4px; font-size:11px; border:1px solid var(--border); border-radius:4px;">
                Y<input type="number" id="bagExtY" value="0" step="0.01" style="width:58px; padding:2px 4px; font-size:11px; border:1px solid var(--border); border-radius:4px;">
                Z<input type="number" id="bagExtZ" value="0" step="0.01" style="width:58px; padding:2px 4px; font-size:11px; border:1px solid var(--border); border-radius:4px;">m
                R<input type="number" id="bagExtR" value="0" step="1" style="width:48px; padding:2px 4px; font-size:11px; border:1px solid var(--border); border-radius:4px;">°
                P<input type="number" id="bagExtP" value="0" step="1" style="width:48px; padding:2px 4px; font-size:11px; border:1px solid var(--border); border-radius:4px;">°
                Y<input type="number" id="bagExtYaw" value="0" step="1" style="width:48px; padding:2px 4px; font-size:11px; border:1px solid var(--border); border-radius:4px;">°
              </div>
            </div>
          </details>

          <div style="display:flex; gap:6px; align-items:center; flex-wrap:wrap; margin-bottom:10px;">
            <button type="button" class="btn btn-sm btn-primary" id="btnBagSlamStart">▶ 开始建图</button>
            <button type="button" class="btn btn-sm" id="btnBagSlamPause">⏸ 暂停</button>
            <button type="button" class="btn btn-sm btn-danger" id="btnBagSlamStop">■ 停止</button>
            <button type="button" class="btn btn-sm" id="btnBagSlamView3D" title="将上方地图区切换到 3D 视口实时观看点云生长与 LIO 轨迹">🧊 3D 实时建图</button>
            <a class="btn btn-sm" id="btnBagSlamDownloadPcd" href="/api/navigation/bag-slam/download.pcd" download title="下载当前 PGO 优化后的高精 3D 点云 .pcd 文件" style="text-decoration:none;">⬇ 下载 PCD</a>
            <input type="text" id="bagSlamSaveName" class="form-input" placeholder="保存地图名（可选）" style="width:160px; padding:3px 8px; font-size:11px; font-family:var(--font-mono); margin-left:auto;">
            <button type="button" class="btn btn-sm btn-primary" id="btnBagSlamSave" title="将当前建图结果固化到地图库并立即在顶部自选地图切换">固化至自选地图</button>
          </div>

          <div id="bagSlamPreviewContainer" style="background:#0f172a; border:1px solid #334155; border-radius:var(--radius-sm); overflow:hidden; margin-bottom:6px; min-height:210px; display:flex; align-items:stretch; justify-content:center; position:relative; gap:2px; flex-wrap:wrap;">
            <div id="simSlamRenderBox" style="display:none; flex:1.55 1 360px; min-height:240px; position:relative; background:#020617; align-items:center; justify-content:center; overflow:hidden;">
              <img id="simSlamRenderImg" alt="MotrixSim 1.0 Vulkan PBR Live Render" style="width:100%; height:100%; max-height:360px; object-fit:contain; display:block;">
              <div style="position:absolute; top:6px; left:8px; background:rgba(2,6,23,0.78); color:#a7f3d0; font-family:var(--font-mono); font-size:10px; padding:2px 7px; border-radius:4px; border:1px solid rgba(52,211,153,0.35); pointer-events:none;" id="simSlamRenderBadge">🎥 MotrixSim 1.0 Vulkan PBR · 初始化中…</div>
              <div style="position:absolute; top:6px; right:8px; display:flex; gap:3px; flex-wrap:wrap; background:rgba(2,6,23,0.72); padding:2px 4px; border-radius:4px; border:1px solid rgba(148,163,184,0.28);">
                <button type="button" class="btn btn-sm sim-cam-btn" data-cam="follow" style="padding:1px 6px; font-size:10px;" title="追尾视角（顺着前进方向观察走廊与激光）">追尾</button>
                <button type="button" class="btn btn-sm sim-cam-btn" data-cam="front" style="padding:1px 6px; font-size:10px;" title="正面跟拍视角（观察 R1 Pro 整机与双臂）">正面</button>
                <button type="button" class="btn btn-sm sim-cam-btn" data-cam="top" style="padding:1px 6px; font-size:10px;" title="高空俯视视角">俯视</button>
                <button type="button" class="btn btn-sm sim-cam-btn" data-cam="side" style="padding:1px 6px; font-size:10px;" title="侧面视角">侧视</button>
                <button type="button" class="btn btn-sm" id="btnSimRenderToggle" style="padding:1px 6px; font-size:10px;" title="运行中随时暂停/恢复 PBR 画面抓取以提速">暂停画面</button>
                <select id="simRenderFpsSel" class="select-clean" title="MotrixSim 渲染目标帧率（越高越流畅，GPU/带宽占用越高）" style="font-size:10px; padding:0 4px; height:20px;">
                  <option value="10">10 FPS</option>
                  <option value="20">20 FPS</option>
                  <option value="30" selected>30 FPS</option>
                </select>
              </div>
            </div>
            <div id="bagSlam2DBox" style="flex:1 1 240px; display:flex; align-items:center; justify-content:center; position:relative; min-height:190px;">
              <img id="bagSlamPreviewImg" alt="Live Bag SLAM Map" style="display:none; width:100%; max-height:360px; object-fit:contain;">
              <div id="bagSlamPlaceholder" style="color:#94a3b8; font-size:12px; padding:24px; text-align:center;">
                选择 ROS 2 <code>.db3</code> Bag 或 LiDAR <code>.pcd</code> 数据源并点击「开始建图」，运行过程中可随时切换 <code>0.5x ~ 8x</code> 倍速。
              </div>
            </div>
          </div>

          <div style="height:6px; background:var(--bg-subtle); border-radius:3px; overflow:hidden; margin-bottom:6px;">
            <div id="bagSlamProgressBar" style="width:0%; height:100%; background:var(--accent); transition:width 0.15s ease;"></div>
          </div>
          <div id="bagSlamStatsText" style="font-family:var(--font-mono); font-size:11px; color:var(--text-muted);">
            就绪 · 支持 ROS 2 .db3 (LaserScan/PointCloud2 + Odometry) 与 LiDAR .pcd 渐进建图
          </div>
        </div>
      </div>

      <!-- Left Column (Direction 3): Orin Stack Control + Mode + Live rqt_reconfigure + Teleop -->
      <div class="dir3-ledger-col">
        <!-- Unitree G1 Orin NX Stack Control Card (auto-visible only for g1_robust_slam) -->
        <div id="navG1StackMount" hidden></div>

        <!-- Control Authority & Mode State Machine (Compact Single-Row Plate) -->
        <div class="card" style="margin-bottom:0; padding:10px 14px; display:flex; align-items:center; justify-content:space-between; gap:8px;">
          <div style="display:flex; align-items:center; gap:6px;">
            <span class="card-title" style="font-size:12.5px;">底盘模式</span>
            <span class="badge badge-info" id="navCurrentModeBadge">MANUAL</span>
          </div>
          <div style="display:flex; gap:6px;">
            <button class="btn btn-sm" id="navSetManualBtn" style="height:28px; padding:0 10px;">MANUAL</button>
            <button class="btn btn-sm btn-primary" id="navSetNavModeBtn" style="height:28px; padding:0 10px;">NAVIGATION</button>
          </div>
        </div>

        <!-- Unified Live Dynamic Reconfigure Panel (rqt_reconfigure style · G1 & R1 Pro) -->
        <div id="navG1ReconfigureMount" hidden></div>

        <!-- Secondary P0+P1 Closed-Loop Simulation & Roadmap Tools (Collapsed by default; params live in rqt_reconfigure above) -->
        <details class="card" style="margin-bottom:0; padding:12px 14px;" id="navRobustEngineCard">
          <summary style="cursor:pointer; display:flex; align-items:center; justify-content:space-between; list-style:none;">
            <span class="card-title" style="font-size:12.5px;">仿真预演与路网工具 (P0/P1)</span>
            <span class="badge badge-passed" id="navRecoveryBadge">L0 正常巡航</span>
          </summary>
          <div style="margin-top:10px; padding-top:10px; border-top:1px solid var(--border);">
          <div style="display:grid; grid-template-columns: 1fr 1fr; gap:8px; margin-bottom:10px; font-size:12px;">
            <label style="display:flex; flex-direction:column; gap:3px;">
              <span style="color:var(--text-muted); font-size:11px;">局部控制器</span>
              <select id="navRobustCtrlSelect" class="select-clean" style="font-size:11px; padding:4px 6px;">
                <option value="mppi" selected>全向 MPPI-3D (推荐)</option>
                <option value="mpc">轻量 MPC</option>
                <option value="pure_pursuit_ff">前馈 Stanley</option>
              </select>
            </label>
            <label style="display:flex; flex-direction:column; gap:3px;">
              <span style="color:var(--text-muted); font-size:11px;">路由模式</span>
              <select id="navRobustRouteSelect" class="select-clean" style="font-size:11px; padding:4px 6px;">
                <option value="ROADMAP_HYBRID" selected>混合路网 (Hybrid)</option>
                <option value="ROADMAP_STRICT">严格路网 (Strict)</option>
                <option value="FREE_SPACE">自由空间 (Free)</option>
              </select>
            </label>
          </div>
          <div style="display:flex; gap:12px; flex-wrap:wrap; font-size:12px; margin-bottom:10px;">
            <label style="display:inline-flex; align-items:center; gap:5px; cursor:pointer;">
              <input type="checkbox" id="navRobustCbfChk" checked style="accent-color:var(--accent);">
              <span>预测动态 CBF 避让</span>
            </label>
            <label style="display:inline-flex; align-items:center; gap:5px; cursor:pointer;">
              <input type="checkbox" id="navRobustRecChk" checked style="accent-color:var(--accent);">
              <span>L1/L2/L3 分级自恢复</span>
            </label>
          </div>
          <!-- Tech-Report v1.1 Stages 1-4 A/B Preset & Per-Stage Toggle Panel -->
          <div style="margin-bottom:10px; padding:8px 10px; border-radius:var(--radius-sm); background:var(--bg-subtle); border:1px solid var(--border); font-size:11px;">
            <div style="display:flex; justify-content:space-between; align-items:center; gap:8px; margin-bottom:6px;">
              <span style="font-weight:600; color:var(--text);">v1.1 算法迭代 A/B 预设</span>
              <span class="badge badge-passed" id="navTechPresetBadge" style="font-size:10px; padding:2px 6px;">v1.1 推荐 (S1+S3+S4A)</span>
            </div>
            <select id="navTechPresetSelect" class="select-clean" style="width:100%; font-size:11px; padding:4px 6px; margin-bottom:6px;">
              <option value="recommended_v1.1" selected>推荐 v1.1 (S1 二次ESDF + S3 ROG-Lite + S4A 轮速自适应)</option>
              <option value="baseline_v1.0">基线 v1.0 (全关 · 原始对照基线)</option>
              <option value="agile_all4_v1.1">高动态全开 v1.1 (S1 + S2 10Hz前瞻MPC + S3 + S4B 40Hz分批)</option>
              <option value="custom">自定义阶段组合</option>
            </select>
            <div style="display:grid; grid-template-columns: 1fr 1fr; gap:4px 8px;">
              <label style="display:inline-flex; align-items:center; gap:4px; cursor:pointer;" title="Stage 1: 3x3 C1 二次 B 样条 ESDF + 两阶段无切向梯度 L-BFGS">
                <input type="checkbox" id="navStage1Chk" checked style="accent-color:var(--accent);">
                <span>S1 二次ESDF+两阶段</span>
              </label>
              <label style="display:inline-flex; align-items:center; gap:4px; cursor:pointer;" title="Stage 2: 10Hz 前瞻重规划拼接 + 窄道自适应法向 SE(2) MPC">
                <input type="checkbox" id="navStage2Chk" style="accent-color:var(--accent);">
                <span>S2 10Hz前瞻+MPC</span>
              </label>
              <label style="display:inline-flex; align-items:center; gap:4px; cursor:pointer;" title="Stage 3: ROG-Lite 高程差+密度滑窗遗忘无先验前端">
                <input type="checkbox" id="navStage3Chk" checked style="accent-color:var(--accent);">
                <span>S3 ROG无先验前端</span>
              </label>
              <label style="display:inline-flex; align-items:center; gap:4px; cursor:pointer;" title="Stage 4A: Batch-LIWO 轮速残差自适应协方差膨胀">
                <input type="checkbox" id="navStage4aChk" checked style="accent-color:var(--accent);">
                <span>S4A 轮速自适应协方差</span>
              </label>
              <label style="display:inline-flex; align-items:center; gap:4px; cursor:pointer; grid-column:1 / -1;" title="Stage 4B: 帧内按时间戳 4 分批 40Hz 高频 I-ESKF 里程计输出">
                <input type="checkbox" id="navStage4bChk" style="accent-color:var(--accent);">
                <span>S4B 40Hz 帧内分批 I-ESKF (B=4)</span>
              </label>
            </div>
          </div>
          <div style="display:flex; gap:8px; flex-wrap:wrap;">
            <button type="button" class="btn btn-sm btn-primary" id="navRunRobustSimBtn" style="flex:1;" title="免 Lease 只读运行 P0+P1 闭环仿真并叠加 MPPI 预测扇形与迎面行人避让轨迹">P0+P1 闭环仿真预演</button>
            <button type="button" class="btn btn-sm" id="navApplyRobustCfgBtn" title="下发实机控制器与路由模式（需 Lease 授权）">应用实机参数</button>
            <button type="button" class="btn btn-sm" id="navSyncRobustAssetsBtn" title="将当前地图的贝塞尔路网与电子围栏 YAML 热下发至真机 robust_nav_engine（需 Lease）">下发路网/围栏</button>
            <button type="button" class="btn btn-sm" id="navClearCostmapBtn" title="清空全局代价地图残留障碍（需 Lease；支持 R1 Pro / ROS 2 / Mock）">清空代价地图</button>
            <button type="button" class="btn btn-sm" id="navClearRobustSimBtn" hidden>清除预演</button>
          </div>
          <div class="robust-kpi-grid">
            <div class="robust-kpi-cell">
              <div class="k-label">动态障碍追踪 (CV)</div>
              <div class="k-val" id="navDynTrackCount">0 目标</div>
            </div>
            <div class="robust-kpi-cell">
              <div class="k-label">当前区域有效限速</div>
              <div class="k-val" id="navEffSpeedCap">0.65 m/s</div>
            </div>
            <div class="robust-kpi-cell">
              <div class="k-label">路网节点 / 贝塞尔</div>
              <div class="k-val" id="navRoadNetSummary">0 点 / 0 曲</div>
            </div>
            <div class="robust-kpi-cell">
              <div class="k-label">擦墙体检 / 电子围栏</div>
              <div class="k-val" id="navRoadHealthStat">未体检 · 0 围栏</div>
            </div>
          </div>
          <div id="navRobustSimKpi" class="robust-kpi-grid" hidden style="margin-top:8px; padding-top:8px; border-top:1px dashed var(--border);"></div>
          </div>
        </details>

        <!-- Manual Chassis Teleop D-Pad (Collapsible Direction 3 Plate, Hold-to-Move Dead-man Switch) -->
        <details class="card" style="margin-bottom:0; padding:12px 14px;">
          <summary style="cursor:pointer; list-style:none; display:flex; align-items:center; justify-content:space-between; gap:8px;">
            <span class="card-title">底盘手动微调 (Dead-man Teleop)</span>
            <span class="badge badge-idle" id="navTeleopStatusBadge">MANUAL 模式可控</span>
          </summary>
          <div style="margin-top:12px; padding-top:10px; border-top:1px solid var(--border);">
          <div style="font-size:12px; color:var(--text-muted); margin-bottom:10px;">
            按住持续微动、松手即停（300ms 看门狗），支持键盘 <kbd>W</kbd>/<kbd>S</kbd>/<kbd>A</kbd>/<kbd>D</kbd>/<kbd>Q</kbd>/<kbd>E</kbd>/<kbd>X</kbd>、触控摇杆与手柄。
          </div>

          <div style="margin-bottom:14px; background:var(--bg-subtle); padding:10px; border-radius:var(--radius-sm); font-size:12px;">
            <div style="display:flex; justify-content:space-between; margin-bottom:4px;">
              <span>线速度设定 (Linear Vx/Vy):</span>
              <strong id="navLinearSpeedVal">0.25 m/s</strong>
            </div>
            <input type="range" id="navLinearSpeedSlider" min="0.05" max="0.8" step="0.05" value="0.25" style="width:100%; accent-color:var(--accent);">

            <div style="display:flex; justify-content:space-between; margin-top:8px; margin-bottom:4px;">
              <span>角速度设定 (Angular Omega):</span>
              <strong id="navAngularSpeedVal">0.40 rad/s</strong>
            </div>
            <input type="range" id="navAngularSpeedSlider" min="0.1" max="1.5" step="0.05" value="0.40" style="width:100%; accent-color:var(--accent);">
          </div>

          <div style="display:grid; grid-template-columns: repeat(3, 1fr); gap:8px; width:220px; margin:0 auto;">
            <button class="btn btn-sm" id="btnChassisRotateLeft" title="按住逆时针旋转 (Q)">↺ Q</button>
            <button class="btn btn-sm btn-primary" id="btnChassisForward" title="按住前进 (W)">▲ W</button>
            <button class="btn btn-sm" id="btnChassisRotateRight" title="按住顺时针旋转 (E)">↻ E</button>

            <button class="btn btn-sm btn-primary" id="btnChassisLeft" title="按住左平移 (A)">◀ A</button>
            <button class="btn btn-sm btn-danger" id="btnChassisStop" title="立即归零速度 (X)">■ 停</button>
            <button class="btn btn-sm btn-primary" id="btnChassisRight" title="按住右平移 (D)">▶ D</button>

            <div></div>
            <button class="btn btn-sm btn-primary" id="btnChassisBackward" title="按住后退 (S)">▼ S</button>
            <div></div>
          </div>

          <div class="nav-joystick-wrap">
            <div id="navJoystickPad" class="nav-joystick-pad" role="application" aria-label="全向触控虚拟摇杆（拖拽微动，松手自动归零）" title="拖拽全向控制 Vx/Vy，松手立即停机">
              <div id="navJoystickPuck" class="nav-joystick-puck"></div>
            </div>
            <div style="flex:1; font-size:11px; display:flex; flex-direction:column; gap:6px;">
              <div style="font-weight:600; color:var(--text-main);">虚拟全向摇杆 &amp; 手柄</div>
              <div id="navJoystickReadout" style="font-family:var(--font-mono); color:var(--text-muted);">Vx 0.00 · Vy 0.00 m/s</div>
              <div><span id="navGamepadBadge" class="badge badge-idle">手柄: 未接入</span></div>
            </div>
          </div>
          </div>
        </details>

        <!-- Real-time Odometry & Pose Card -->
        <div class="card" style="margin-bottom:0;">
          <div class="card-header" style="margin-bottom:8px;">
            <span class="card-title">里程计与位姿遥测</span>
          </div>
          <div style="display:grid; grid-template-columns: 1fr 1fr; gap:10px; font-size:12px; font-family:var(--font-mono);">
            <div style="background:var(--bg-subtle); padding:6px 10px; border-radius:var(--radius-sm);">
              <div style="color:var(--text-muted); font-size:11px;">Pose X / Y:</div>
              <strong id="navOdomXY">0.000m, 0.000m</strong>
            </div>
            <div style="background:var(--bg-subtle); padding:6px 10px; border-radius:var(--radius-sm);">
              <div style="color:var(--text-muted); font-size:11px;">Heading Yaw:</div>
              <strong id="navOdomYaw">0.0°</strong>
            </div>
            <div style="background:var(--bg-subtle); padding:6px 10px; border-radius:var(--radius-sm);">
              <div style="color:var(--text-muted); font-size:11px;">Velocity Vx/Vy:</div>
              <strong id="navOdomVel">0.00, 0.00 m/s</strong>
            </div>
            <div style="background:var(--bg-subtle); padding:6px 10px; border-radius:var(--radius-sm);">
              <div style="color:var(--text-muted); font-size:11px;">Angular Omega:</div>
              <strong id="navOdomOmega">0.00 rad/s</strong>
            </div>
          </div>
        </div>
      </div>
    </div>

    <!-- Native Dialog: Unified Map Asset Library, PCD/Grid Importer & Real-Robot Hot-Swap Deploy -->
    <dialog id="navMapManagerDialog" closedby="any" aria-labelledby="mapMgrDialogTitle" style="max-width:760px; width:92vw;">
      <div class="dialog-content" style="max-height:85vh; overflow-y:auto;">
        <div class="dialog-header">
          <h1 class="dialog-title" id="mapMgrDialogTitle">地图资产库、多机场景切换与实机热切部署</h1>
          <button type="button" class="drawer-close-btn" id="closeMapMgrDialogBtn" aria-label="关闭地图管理对话框">✕</button>
        </div>

        <!-- Section 1: Zero-code Map Importer -->
        <div style="background:var(--bg-subtle); border:1px solid var(--border); border-radius:var(--radius-md); padding:12px; margin-bottom:14px;">
          <div style="display:flex; justify-content:space-between; align-items:center; gap:8px; margin-bottom:8px; flex-wrap:wrap;">
            <strong style="font-size:13px;">① 导入新地图（支持 .pcd 自动切片 2D 栅格 / .zip 完整包 / .png / .pgm）</strong>
            <span class="badge badge-info">持久化至 data/maps/</span>
          </div>
          <div style="display:grid; grid-template-columns: 1fr 1fr; gap:8px; margin-bottom:8px;">
            <div>
              <label class="form-label" for="mapImportFileInput" style="font-size:11px;">选择地图文件 (.pcd / .zip / .png / .pgm)</label>
              <input type="file" id="mapImportFileInput" class="form-input" accept=".pcd,.zip,.png,.pgm" style="padding:4px 6px; font-size:11px;">
            </div>
            <div>
              <label class="form-label" for="mapImportName" style="font-size:11px;">场景名称（可选，默认取文件名）</label>
              <input type="text" id="mapImportName" class="form-input" placeholder="例如：3号仓库 2F 走廊高精图" style="padding:5px 8px; font-size:12px;">
            </div>
          </div>
          <div style="display:grid; grid-template-columns: 1fr 84px 84px 84px 84px 84px; gap:6px; align-items:end; margin-bottom:8px;">
            <div>
              <label class="form-label" for="mapImportRobotScope" style="font-size:10px;">适用机器人范围</label>
              <select id="mapImportRobotScope" class="form-select" style="padding:4px 6px; font-size:11px;">
                <option value="all">全部移动底盘机型通用</option>
                <option value="current">仅绑定当前选中机型</option>
              </select>
            </div>
            <div>
              <label class="form-label" for="mapImportRes" style="font-size:10px;">分辨率(m)</label>
              <input type="number" id="mapImportRes" class="form-input" value="0.05" min="0.02" max="0.5" step="0.01" style="padding:4px 6px; font-size:11px; font-family:var(--font-mono);">
            </div>
            <div>
              <label class="form-label" for="mapImportZMin" style="font-size:10px;">切片 Z下(m)</label>
              <input type="number" id="mapImportZMin" class="form-input" value="0.18" min="-0.5" max="1.5" step="0.05" title="相对自动检测地面的障碍切片下界" style="padding:4px 6px; font-size:11px; font-family:var(--font-mono);">
            </div>
            <div>
              <label class="form-label" for="mapImportZMax" style="font-size:10px;">切片 Z上(m)</label>
              <input type="number" id="mapImportZMax" class="form-input" value="1.90" min="0.4" max="5.0" step="0.1" title="相对自动检测地面的顶棚裁切上界" style="padding:4px 6px; font-size:11px; font-family:var(--font-mono);">
            </div>
            <div>
              <label class="form-label" for="mapImportOriginX" style="font-size:10px;">原点 X(m)</label>
              <input type="number" id="mapImportOriginX" class="form-input" value="0" step="0.5" title="仅纯 .png/.pgm 无 .yaml 时使用" style="padding:4px 6px; font-size:11px; font-family:var(--font-mono);">
            </div>
            <div>
              <label class="form-label" for="mapImportOriginY" style="font-size:10px;">原点 Y(m)</label>
              <input type="number" id="mapImportOriginY" class="form-input" value="0" step="0.5" title="仅纯 .png/.pgm 无 .yaml 时使用" style="padding:4px 6px; font-size:11px; font-family:var(--font-mono);">
            </div>
          </div>
          <div style="display:flex; justify-content:space-between; align-items:center; gap:8px; flex-wrap:wrap;">
            <span id="mapImportStatusNote" style="font-size:11px; color:var(--text-muted);">上传 .pcd 时自动去地面并切片生成配套 2D 栅格 + ESDF 避障场；切换机器人自动记忆各自默认地图。</span>
            <button type="button" class="btn btn-sm btn-primary" id="btnImportMapSubmit">导入并绑定当前机器人</button>
          </div>
        </div>

        <!-- Section 2: Map Asset Registry List -->
        <div style="margin-bottom:14px;">
          <div style="display:flex; justify-content:space-between; align-items:center; margin-bottom:8px;">
            <strong style="font-size:13px;">② 地图资产库与场景切换（航点 / 虚拟墙 / 路网 / 电子围栏按地图自动隔离）</strong>
            <span id="mapRegistryCountHint" style="font-size:11px; color:var(--text-muted);">0 张地图</span>
          </div>
          <div id="mapRegistryList" style="display:flex; flex-direction:column; gap:6px; max-height:220px; overflow-y:auto;">
            <div style="font-size:12px; color:#94a3b8;">加载中...</div>
          </div>
        </div>

        <!-- Section 3: Step 2 Real-Robot Hot-Swap Deployment -->
        <div style="background:var(--bg-subtle); border:1px solid var(--border); border-left:3px solid var(--accent); border-radius:var(--radius-md); padding:12px;">
          <div style="display:flex; justify-content:space-between; align-items:center; gap:8px; margin-bottom:6px; flex-wrap:wrap;">
            <strong style="font-size:13px;">③ 一键下发当前地图与路网至实机 (Nav2 /map_server/load_map + Robust-Nav)</strong>
            <span class="badge badge-pending" id="deployMapTargetSummary">待选择</span>
          </div>
          <div style="font-size:11px; color:var(--text-muted); margin-bottom:8px;">
            自动将当前地图的虚拟墙与擦除修补烘焙成干净 Nav2 栅格，并校验机器人静止 + Lease 授权后下发；同时支持一键下载完整离线部署 .zip 包。
          </div>
          <div style="margin-bottom:8px;">
            <label class="form-label" for="deployRemoteYamlPath" style="font-size:11px;">可选：实机端 map.yaml 绝对路径（ROS 2 /map_server/load_map 远程热切时填写，留空则使用本机烘焙路径）</label>
            <input type="text" id="deployRemoteYamlPath" class="form-input" placeholder="/home/nvidia/maps/warehouse_2f/map.yaml（留空默认本机路径）" style="padding:4px 8px; font-size:11px; font-family:var(--font-mono);">
          </div>
          <div style="display:flex; gap:12px; flex-wrap:wrap; font-size:11px; margin-bottom:10px;">
            <label style="display:inline-flex; align-items:center; gap:5px; cursor:pointer; color:#b45309; font-weight:600;">
              <input type="checkbox" id="deployConfirmStationaryChk" style="accent-color:var(--danger);">
              <span>确认机器人当前静止且现场安全 (confirm_stationary)</span>
            </label>
            <label style="display:inline-flex; align-items:center; gap:5px; cursor:pointer;">
              <input type="checkbox" id="deploySyncRoadNetChk" checked style="accent-color:var(--accent);">
              <span>同步热下发贝塞尔路网与电子围栏</span>
            </label>
            <label style="display:inline-flex; align-items:center; gap:5px; cursor:pointer;">
              <input type="checkbox" id="deployTriggerSpinChk" style="accent-color:var(--accent);">
              <span>换图后自动启动原地旋转自定位 (Spin)</span>
            </label>
          </div>
          <div style="display:flex; gap:8px; flex-wrap:wrap; margin-bottom:8px;">
            <button type="button" class="btn btn-sm btn-primary" id="btnExecuteDeployMap">确认下发地图到当前机器人</button>
            <button type="button" class="btn btn-sm" id="btnDownloadActiveMapBundle">导出当前地图完整 Nav2 包 (.zip)</button>
          </div>
          <pre id="deployMapResultPre" class="terminal-logs" style="height:88px; font-size:11px;">选择地图并勾选静止确认后，点击上方按钮执行热切下发或导出完整部署包...</pre>
        </div>
      </div>
    </dialog>
  `;

  const stageEl = container.querySelector("#navMapStage");
  const canvas = container.querySelector("#navMapCanvas");
  const ctx = canvas.getContext("2d");
  let viewW = 760;
  let viewH = 540;
  let canvasDpr = 1;
  let hasFittedInitialView = false;
  let mapLightTheme = false;
  let mapGridEnabled = false;
  let costmapEnabled = true;
  let lidarEnabled = true;
  let measureMode = false;
  let measurePoints = []; // up to 2 points [{ wx, wy }]
  let measureHover = null; // { wx, wy }
  let editPanelOpen = false;
  let editTool = null; // null | "draw_wall" | "erase_noise"
  let mapEdits = { denoiseLevel: 1, virtualWalls: [], eraseStrokes: [] };
  let editHistory = []; // stack of "wall" | "erase"
  let editRevision = 0;
  let draftWall = null; // { x1, y1, x2, y2 } in world meters while dragging
  let activeEraseStroke = null; // { id, points: [[wx, wy]], radius_m }
  let hoverWorld = null; // { wx, wy } for eraser brush preview
  let rawImgCache = { src: null, width: 0, height: 0, data: null };
  let previewRoute = null; // { ok, reason, pointsWorld, lengthM, minClearanceM, etaS }
  let lastRouteKey = null;
  let latestPathSource = "";
  let lidarCache = { key: null, rays: [] };
  let animRafId = null;
  let animPhase = 0;
  let lastAnimTs = 0;
  let styledMapCache = { key: null, dark: null, light: null, bounds: null, grid: null };
  let scale = 1.0;
  let offsetX = 100;
  let offsetY = 50;
  let isPanning = false;
  let panStartX = 0;
  let panStartY = 0;
  let stageSkipped = false;

  // Robust-Nav P0+P1 Unified State (Straight + Cubic Bezier RoadNetwork, Zones, ESDF Audit, MPPI-3D & Sim)
  let roadNetwork = { map_frame: "map", nodes: [], edges: [] };
  let roadAudit = null;
  let navZones = [];
  let selectedRoadNodeId = null;
  let selectedEdgeIdx = -1;
  let draggingControlHandle = null; // { edgeIdx, which: "cp1" | "cp2" }
  let draftZonePoly = []; // [[wx, wy], ...]
  let liveMppiRollout = [];
  let liveTrackedObstacles = [];
  let simPreview = null;
  let robustConfigSynced = false;

  const announceToolbar = (msg) => {
    const statusEl = container.querySelector("#navToolbarStatus");
    if (statusEl) statusEl.textContent = msg;
  };
  const cleanupTb1 = applyFocusgroupFallback(container.querySelector("#nav2dToolbar"));
  const cleanupTb2 = applyFocusgroupFallback(container.querySelector("#navEditBar"));

  const onStageCvChange = (ev) => {
    stageSkipped = Boolean(ev?.skipped);
    if (stageSkipped) stopAnimLoop();
    else syncAnimLoop();
  };
  if (stageEl) {
    stageEl.addEventListener("contentvisibilityautostatechange", onStageCvChange);
  }

  let cloudMode = "pick_goal"; // "orbit" | "pick_goal" | "plan_waypoints"
  let cloudShow2dFloor = true;
  let lastDetectedFloorZ = NaN;
  let cloudTravGrid = null;
  let cloudRawSource = null; // { positions, count } cached for rebuilding grid when virtual walls change
  let cloudWaypoints = []; // [{ x, y, z, label }]
  let cloudRoute = null; // result of planCloudWaypointsAStar
  let lastCloudRouteKey = null;

  function onCloudHover(hit) {
    const chip = container.querySelector("#navCloudProbeChip");
    if (!chip) return;
    if (mapView !== "cloud3d" || cloudMode === "orbit" || !hit) {
      chip.hidden = true;
      return;
    }
    chip.hidden = false;
    let tag = "未建图区";
    if (hit.state === "occupied") tag = "3D 障碍物/墙体";
    else if (hit.state === "free" && hit.clearanceM != null) {
      const s = hit.clearanceM < 0.34 ? "窄道警戒" : "可通行地面";
      tag = `壁距 ${hit.clearanceM.toFixed(2)}m · ${s}`;
    }
    chip.textContent = `3D 点云 X: ${hit.x.toFixed(2)}m | Y: ${hit.y.toFixed(2)}m | Z: ${hit.z.toFixed(2)}m | ${tag}`;
  }

  function onCloudPick(hit, mode) {
    if (!hit) return;
    if (hit.state === "occupied") {
      notify("该 3D 点云位置位于障碍物/墙体内，请点击绿色可通行地面", "error");
      return;
    }
    const rx = Math.round(hit.x * 100) / 100;
    const ry = Math.round(hit.y * 100) / 100;
    const rz = Math.round((hit.z ?? 0) * 100) / 100;
    if (mode === "pick_goal") {
      const yaw = Math.atan2(ry - latestRobotPose.y, rx - latestRobotPose.x);
      cloudWaypoints = [{ x: rx, y: ry, z: rz, label: "Goal" }];
      goalPose = { x: rx, y: ry, yaw: Math.round(yaw * 100) / 100, z: rz };
    } else if (mode === "plan_waypoints") {
      const prev = cloudWaypoints.length ? cloudWaypoints[cloudWaypoints.length - 1] : latestRobotPose;
      const yaw = Math.atan2(ry - prev.y, rx - prev.x);
      cloudWaypoints.push({ x: rx, y: ry, z: rz, label: `P${cloudWaypoints.length + 1}` });
      goalPose = { x: rx, y: ry, yaw: Math.round(yaw * 100) / 100, z: rz };
    } else {
      return;
    }
    container.querySelector("#navGoalInputX").value = goalPose.x;
    container.querySelector("#navGoalInputY").value = goalPose.y;
    container.querySelector("#navGoalInputYaw").value = Math.round((goalPose.yaw * 180) / Math.PI);
    recomputeCloudRoute(true);
    recomputePreviewRoute(true);
    updateCloudPlanUi();
    syncCloudOverlays();
    drawMap();
    if (cloudRoute?.ok) {
      notify(
        mode === "plan_waypoints"
          ? `已添加 3D 航点 P${cloudWaypoints.length} (${rx.toFixed(2)}, ${ry.toFixed(2)}) · 总路径 ${cloudRoute.lengthM.toFixed(1)} m`
          : `已在 3D 点云选定目标 (${rx.toFixed(2)}, ${ry.toFixed(2)}) · 3D 避障路径 ${cloudRoute.lengthM.toFixed(1)} m`,
        "success"
      );
    } else if (cloudRoute && !cloudRoute.ok) {
      notify("3D 点云路径规划受阻：通道被 3D 障碍物或虚拟墙阻断", "error");
    }
  }

  const cloudCanvas = container.querySelector("#navCloudCanvas");
  const cloudViewer = createMapCloudViewer({
    canvas: cloudCanvas,
    hud: container.querySelector("#navCloudHud"),
    onHover: onCloudHover,
    onPick: onCloudPick,
  });
  let mapView = "cloud3d";
  let cloudReadyForMapId = null;

  function sync2dFloorOverlay() {
    if (!cloudShow2dFloor) {
      cloudViewer.setFloorMapOverlay(null, null, { visible: false });
      return;
    }
    const src = styledMapCache.dark || mapImage;
    if (!src || !mapYaml) return;
    const fz = Number.isFinite(lastDetectedFloorZ)
      ? lastDetectedFloorZ
      : (cloudTravGrid?.defaultFloorZ ?? -0.82);
    cloudViewer.setFloorMapOverlay(src, mapYaml, { floorZ: fz, visible: true, opacity: 0.88 });
  }

  function rebuildCloudTravGrid() {
    if (!cloudRawSource) {
      cloudTravGrid = null;
      cloudViewer.setTraversabilityGrid(null);
      return;
    }
    cloudTravGrid = buildCloudTraversabilityGrid(cloudRawSource.positions, cloudRawSource.count, {
      resolution: 0.14,
      virtualWallsWorld: mapEdits.virtualWalls || [],
      aligned2dGrid: styledMapCache.grid,
      mapYaml,
    });
    cloudViewer.setTraversabilityGrid(cloudTravGrid);
    recomputeCloudRoute(true);
    syncCloudOverlays();
  }

  function recomputeCloudRoute(force = false) {
    if (!cloudTravGrid || cloudWaypoints.length === 0) {
      cloudRoute = null;
      lastCloudRouteKey = null;
      updateRouteBanner();
      updateCloudPlanUi();
      return;
    }
    const wpKey = cloudWaypoints.map(w => `${w.x.toFixed(2)},${w.y.toFixed(2)}`).join(";");
    const key = `${activeMap?.id}|rev${editRevision}|${Math.round(latestRobotPose.x * 5)},${Math.round(latestRobotPose.y * 5)}->${wpKey}`;
    if (!force && key === lastCloudRouteKey && cloudRoute) return;
    lastCloudRouteKey = key;
    cloudRoute = planCloudWaypointsAStar(
      cloudTravGrid,
      [latestRobotPose.x, latestRobotPose.y],
      cloudWaypoints,
      { robotRadiusM: 0.24, safeClearM: 0.52 }
    );
    updateRouteBanner();
    updateCloudPlanUi();
  }

  function syncCloudOverlays() {
    if (mapView !== "cloud3d" || bagSlamLive3DActive) return;
    const isActiveNav = plannedPath && plannedPath.length > 1;
    let path3d = [];
    if (isActiveNav) {
      const fz = cloudTravGrid?.defaultFloorZ ?? 0;
      path3d = plannedPath.map(([x, y]) => [x, y, fz + 0.22]);
    } else if (cloudRoute?.ok && cloudRoute.points3d.length > 1) {
      path3d = cloudRoute.points3d;
    } else if (previewRoute?.ok && previewRoute.pointsWorld.length > 1) {
      const fz = cloudTravGrid?.defaultFloorZ ?? 0;
      path3d = previewRoute.pointsWorld.map(([x, y]) => [x, y, fz + 0.22]);
    }
    cloudViewer.setOverlays({
      pose: latestRobotPose,
      goal: goalPose,
      path: path3d,
      waypoints: cloudWaypoints,
      virtualWalls: mapEdits.virtualWalls || [],
      activeNav: isActiveNav,
    });
  }

  function updateCloudPlanUi() {
    container.querySelectorAll("[data-cloud-mode]").forEach(btn => {
      const m = btn.dataset.cloudMode;
      const isOn = m === cloudMode;
      btn.setAttribute("aria-pressed", isOn ? "true" : "false");
      btn.classList.toggle("active", isOn && m !== "plan_waypoints");
      btn.classList.toggle("active-plan", isOn && m === "plan_waypoints");
    });
    const undoBtn = container.querySelector("#cloudUndoWpBtn");
    const clearBtn = container.querySelector("#cloudClearWpBtn");
    const dispatchBtn = container.querySelector("#cloudDispatchNavBtn");
    const hasWps = cloudWaypoints.length > 0;
    if (undoBtn) undoBtn.disabled = !hasWps;
    if (clearBtn) clearBtn.disabled = !hasWps;
    if (dispatchBtn) {
      const canSend = (cloudRoute?.ok && cloudRoute.points2d.length >= 2) || (previewRoute?.ok && !!goalPose);
      dispatchBtn.disabled = !canSend;
      dispatchBtn.textContent = cloudWaypoints.length > 1
        ? `按 ${cloudWaypoints.length} 航点导航`
        : "按点云路径导航";
    }
    const probeChip = container.querySelector("#navCloudProbeChip");
    if (probeChip && (mapView !== "cloud3d" || cloudMode === "orbit")) {
      probeChip.hidden = true;
    }
  }

  function setCloudMode(next) {
    cloudMode = next === "pick_goal" || next === "plan_waypoints" ? next : "orbit";
    cloudViewer.setInteractionMode(cloudMode);
    updateCloudPlanUi();
    updateMapNotes();
  }

  function buildStyledMap(img) {
    if (!img || !img.complete || !img.naturalWidth || !img.naturalHeight) return null;
    const res = Number(mapYaml.resolution) || 0.05;
    const key = `${activeMap?.id || ""}|${img.src}|${img.naturalWidth}x${img.naturalHeight}|${res}|rev${editRevision}`;
    if (styledMapCache.key === key && styledMapCache.dark && styledMapCache.light && styledMapCache.grid) {
      return styledMapCache;
    }
    const w = img.naturalWidth;
    const h = img.naturalHeight;
    let src;
    if (rawImgCache.src === img.src && rawImgCache.width === w && rawImgCache.height === h && rawImgCache.data) {
      src = rawImgCache.data;
    } else {
      const probe = document.createElement("canvas");
      probe.width = w;
      probe.height = h;
      const pctx = probe.getContext("2d", { willReadFrequently: true });
      pctx.drawImage(img, 0, 0);
      src = pctx.getImageData(0, 0, w, h).data;
      rawImgCache = { src: img.src, width: w, height: h, data: src };
    }

    // Project non-destructive world-space edits (erase strokes & virtual walls) into image pixel space
    const eraseStrokesPx = (mapEdits.eraseStrokes || []).map(st => ({
      radiusPx: Math.max(1.2, (Number(st.radius_m) || 0.35) / res),
      pointsPx: (st.points || []).map(([wx, wy]) => {
        const pt = worldToImage(wx, wy);
        return [pt.px, pt.py];
      }),
    }));
    const virtualWallsPx = (mapEdits.virtualWalls || []).map(vw => {
      const p1 = worldToImage(vw.x1, vw.y1);
      const p2 = worldToImage(vw.x2, vw.y2);
      return {
        x1: p1.px,
        y1: p1.py,
        x2: p2.px,
        y2: p2.py,
        thicknessPx: Math.max(2.0, (Number(vw.thickness_m) || 0.16) / res),
      };
    });

    // 1. Analyze ROS occupancy grid + denoising + manual eraser + virtual walls + exact 2-pass Chamfer EDT
    const grid = analyzeOccupancyGrid(src, w, h, res, {
      denoiseLevel: mapEdits.denoiseLevel,
      eraseStrokes: eraseStrokesPx,
      virtualWalls: virtualWallsPx,
    });
    const { cls, physicalCls, distM, bounds } = grid;

    // 2. Precompute 3 crisp layered offscreen textures per theme:
    //    - floor: EDT ambient-occlusion shaded architectural slab
    //    - costmap: Nav2 lethal chassis radius (<=0.34m) + smooth inflation field (0.34m..0.90m)
    //    - wall: 2.5D extruded wall relief (drop extrusion + bright top cap)
    const makeLayers = (isLight) => {
      const floorCanvas = document.createElement("canvas");
      floorCanvas.width = w;
      floorCanvas.height = h;
      const fctx = floorCanvas.getContext("2d");
      const floorImg = fctx.createImageData(w, h);
      const fdst = floorImg.data;

      const costCanvas = document.createElement("canvas");
      costCanvas.width = w;
      costCanvas.height = h;
      const cctx = costCanvas.getContext("2d");
      const costImg = cctx.createImageData(w, h);
      const cdst = costImg.data;

      const wallCanvas = document.createElement("canvas");
      wallCanvas.width = w;
      wallCanvas.height = h;
      const wctx = wallCanvas.getContext("2d");
      const wallImg = wctx.createImageData(w, h);
      const wdst = wallImg.data;

      for (let y = 0; y < h; y++) {
        const row = y * w;
        for (let x = 0; x < w; x++) {
          const idx = row + x;
          const p = idx * 4;
          const c = cls[idx];
          const d = distM[idx];

          // Layer A: Floor with subtle EDT ambient-occlusion shading (darker near walls, brighter in open atrium)
          if (c !== 0) {
            let unkN = 0;
            if (x > 0 && cls[idx - 1] === 0) unkN++;
            if (x + 1 < w && cls[idx + 1] === 0) unkN++;
            if (y > 0 && cls[idx - w] === 0) unkN++;
            if (y + 1 < h && cls[idx + w] === 0) unkN++;

            const ao = Math.min(1, d / 2.2); // 0 right against wall -> 1 in open corridor/hall
            if (isLight) {
              fdst[p] = Math.round(239 + ao * 16);
              fdst[p + 1] = Math.round(244 + ao * 11);
              fdst[p + 2] = Math.round(250 + ao * 5);
            } else {
              fdst[p] = Math.round(18 + ao * 14);
              fdst[p + 1] = Math.round(29 + ao * 19);
              fdst[p + 2] = Math.round(47 + ao * 26);
            }
            fdst[p + 3] = unkN >= 3 ? 170 : 255;

            // Layer B: Real Nav2 Obstacle Inflation Costmap on navigable free space
            if (c === 1 && d > 0 && d <= 0.90) {
              if (d <= 0.34) {
                // Lethal chassis footprint buffer (R1 Pro radius ~0.34m)
                const k = 1 - d / 0.34;
                if (isLight) {
                  cdst[p] = 225;
                  cdst[p + 1] = 29;
                  cdst[p + 2] = 72;
                  cdst[p + 3] = Math.round(32 + k * 66);
                } else {
                  cdst[p] = 244;
                  cdst[p + 1] = 63;
                  cdst[p + 2] = 94;
                  cdst[p + 3] = Math.round(48 + k * 92);
                }
              } else {
                // Smooth Nav2 clearance inflation decay (0.34m .. 0.90m)
                const t = 1 - (d - 0.34) / 0.56;
                const e = t * t;
                const onIso = Math.abs(d - 0.38) < res * 0.72;
                if (isLight) {
                  cdst[p] = onIso ? 99 : Math.round(56 + t * 43);
                  cdst[p + 1] = onIso ? 102 : Math.round(130 - t * 28);
                  cdst[p + 2] = onIso ? 241 : Math.round(246 - t * 5);
                  cdst[p + 3] = onIso ? 86 : Math.round(e * 62);
                } else {
                  cdst[p] = onIso ? 129 : Math.round(38 + t * 72);
                  cdst[p + 1] = onIso ? 140 : Math.round(166 - t * 62);
                  cdst[p + 2] = onIso ? 248 : Math.round(245);
                  cdst[p + 3] = onIso ? 102 : Math.round(e * 86);
                }
              }
            }
          }

          // Layer C: 2.5D Extruded Physical SLAM Walls (virtual walls are drawn cleanly as Keepout vector overlay)
          const pc = physicalCls[idx];
          if (pc === 2) {
            const topEdge = y > 0 && physicalCls[idx - w] !== 2;
            if (isLight) {
              wdst[p] = topEdge ? 51 : 24;
              wdst[p + 1] = topEdge ? 65 : 35;
              wdst[p + 2] = topEdge ? 85 : 52;
              wdst[p + 3] = 252;
            } else {
              wdst[p] = topEdge ? 248 : 210;
              wdst[p + 1] = topEdge ? 250 : 228;
              wdst[p + 2] = topEdge ? 252 : 248;
              wdst[p + 3] = 252;
            }
          } else {
            const wallAbove = (y > 0 && physicalCls[idx - w] === 2) || (y > 1 && x > 0 && physicalCls[idx - w - 1] === 2);
            const wallAdj =
              (x > 0 && physicalCls[idx - 1] === 2) ||
              (x + 1 < w && physicalCls[idx + 1] === 2) ||
              (y > 0 && physicalCls[idx - w] === 2) ||
              (y + 1 < h && physicalCls[idx + w] === 2);
            if (wallAbove) {
              wdst[p] = isLight ? 15 : 2;
              wdst[p + 1] = isLight ? 23 : 6;
              wdst[p + 2] = isLight ? 42 : 16;
              wdst[p + 3] = isLight ? 92 : 175;
            } else if (wallAdj) {
              wdst[p] = isLight ? 51 : 56;
              wdst[p + 1] = isLight ? 65 : 189;
              wdst[p + 2] = isLight ? 85 : 248;
              wdst[p + 3] = isLight ? 78 : 96;
            }
          }
        }
      }

      fctx.putImageData(floorImg, 0, 0);
      cctx.putImageData(costImg, 0, 0);
      wctx.putImageData(wallImg, 0, 0);
      return { floor: floorCanvas, costmap: costCanvas, wall: wallCanvas };
    };

    styledMapCache = {
      key,
      dark: makeLayers(false),
      light: makeLayers(true),
      bounds,
      grid,
    };
    lidarCache = { key: null, rays: [] };
    lastRouteKey = null;
    updateResolutionBadge();
    return styledMapCache;
  }

  function updateResolutionBadge() {
    const resBadge = container.querySelector("#navResolutionBadge");
    if (!resBadge) return;
    const res = Number(mapYaml.resolution) || 0.05;
    const b = styledMapCache.bounds;
    const spanW = ((b ? b.width : (mapImage?.naturalWidth || mapYaml.width || 0)) * res).toFixed(1);
    const spanH = ((b ? b.height : (mapImage?.naturalHeight || mapYaml.height || 0)) * res).toFixed(1);
    resBadge.textContent = `${res}m/pix · ${spanW}m × ${spanH}m · 1:1 等比`;
  }

  function syncCanvasSize(forceRefit = false) {
    if (!stageEl || !canvas) return;
    const rect = stageEl.getBoundingClientRect();
    if (rect.width < 40 || rect.height < 40) return;
    const nextW = Math.round(rect.width);
    const nextH = Math.round(rect.height);
    const nextDpr = Math.min(window.devicePixelRatio || 1, 2);
    const sizeChanged = nextW !== viewW || nextH !== viewH || nextDpr !== canvasDpr;
    if (!sizeChanged && !forceRefit) return;

    // Preserve world-center anchor when resizing an already-fitted map
    const prevCenterPx = (viewW / 2 - offsetX) / Math.max(scale, 1e-6);
    const prevCenterPy = (viewH / 2 - offsetY) / Math.max(scale, 1e-6);

    viewW = nextW;
    viewH = nextH;
    canvasDpr = nextDpr;
    canvas.width = Math.round(viewW * canvasDpr);
    canvas.height = Math.round(viewH * canvasDpr);

    if (forceRefit || !hasFittedInitialView) {
      resetView();
    } else {
      offsetX = viewW / 2 - prevCenterPx * scale;
      offsetY = viewH / 2 - prevCenterPy * scale;
      drawMap();
    }
  }

  const mapResizeObserver = typeof ResizeObserver !== "undefined"
    ? new ResizeObserver(() => {
        if (mapView === "occupancy2d") syncCanvasSize(false);
        else cloudViewer.resize();
      })
    : null;
  if (mapResizeObserver && stageEl) mapResizeObserver.observe(stageEl);

  function load2DImage(url, preserveView = false) {
    if (!url) return;
    const nextImg = new Image();
    if (!preserveView) {
      styledMapCache = { key: null, dark: null, light: null, bounds: null, grid: null };
      lidarCache = { key: null, rays: [] };
      previewRoute = null;
      lastRouteKey = null;
      hasFittedInitialView = false;
      updateRouteBanner();
      mapImage = nextImg;
    }
    nextImg.onload = () => {
      mapImage = nextImg;
      if (preserveView) {
        styledMapCache = { key: null, dark: null, light: null, bounds: null, grid: null };
        lidarCache = { key: null, rays: [] };
      }
      buildStyledMap(mapImage);
      sync2dFloorOverlay();
      recomputePreviewRoute(!preserveView);
      syncCanvasSize(!preserveView);
      drawMap();
      if (mapView === "cloud3d") ensureActiveCloud(preserveView);
    };
    nextImg.src = url;
  }

  let g1LiveCloudLoadedOnce = false;
  let lastG1LiveCloudRes = null;

  function decodeBase64ToBytes(b64) {
    const bin = atob(b64);
    const len = bin.length;
    const out = new Uint8Array(len);
    for (let i = 0; i < len; i++) out[i] = bin.charCodeAt(i);
    return out;
  }

  function estimateFloorZ(rawPos, nTotal) {
    // Robust 5 cm Z-histogram peak in [-2.2m, +0.6m] — immune to stray downward LiDAR reflections!
    const binSize = 0.05;
    const zLo = -2.2;
    const zHi = 0.6;
    const nBins = Math.ceil((zHi - zLo) / binSize);
    const hist = new Int32Array(nBins);
    const step = Math.max(1, Math.floor(nTotal / 30000));
    for (let i = 0; i < nTotal; i += step) {
      const z = rawPos[i * 3 + 2];
      if (z >= zLo && z < zHi) {
        const b = Math.floor((z - zLo) / binSize);
        if (b >= 0 && b < nBins) hist[b]++;
      }
    }
    let bestBin = -1;
    let bestCnt = 0;
    // Prefer the strongest dense horizontal plane in the lower half of the room
    for (let b = 0; b < nBins; b++) {
      const smooth = hist[b] + (b > 0 ? hist[b - 1] * 0.5 : 0) + (b + 1 < nBins ? hist[b + 1] * 0.5 : 0);
      if (smooth > bestCnt) {
        bestCnt = smooth;
        bestBin = b;
      }
    }
    return bestBin >= 0 ? zLo + (bestBin + 0.5) * binSize : -0.8;
  }

  function cleanG1LiveDynamicObstacles(rawPos, rgbBytes, nRaw, floorZ, zSlice, grid2d, yaml2d) {
    // Pass A: Build ray-carved 2D cleanFree mask (eroding isolated 1-2px pedestrian specks inside free corridors)
    let has2d = false;
    let g2w = 0, g2h = 0, g2res = 0.15, g2ox = 0, g2oy = 0;
    let cleanFree = null;
    if (grid2d && yaml2d && Array.isArray(yaml2d.origin)) {
      const pCls = grid2d.physicalCls || grid2d.cls;
      g2w = grid2d.width || 0;
      g2h = grid2d.height || 0;
      if (pCls && g2w > 2 && g2h > 2 && pCls.length === g2w * g2h) {
        has2d = true;
        g2res = Math.max(1e-4, Number(yaml2d.resolution) || grid2d.resolution || 0.15);
        g2ox = Number(yaml2d.origin[0]) || 0;
        g2oy = Number(yaml2d.origin[1]) || 0;
        cleanFree = new Uint8Array(g2w * g2h);
        for (let y = 0; y < g2h; y++) {
          const row = y * g2w;
          for (let x = 0; x < g2w; x++) {
            const idx = row + x;
            const c = pCls[idx];
            if (c === 1) {
              cleanFree[idx] = 1;
            } else if (c === 2 && x > 0 && x < g2w - 1 && y > 0 && y < g2h - 1) {
              let occNb = 0;
              let freeNb = 0;
              for (let dy = -1; dy <= 1; dy++) {
                const r2 = (y + dy) * g2w;
                for (let dx = -1; dx <= 1; dx++) {
                  const v = pCls[r2 + x + dx];
                  if (v === 2) occNb++;
                  else if (v === 1) freeNb++;
                }
              }
              if (occNb <= 2 && freeNb >= 4) cleanFree[idx] = 1;
            }
          }
        }
      }
    }

    // Pass B: 3D 25cm voxel density & 20cm XY column density on non-ground obstacle points
    const gndZ = floorZ + 0.14;
    const voxMap = new Map();
    const colMap = new Map();
    const isObs = new Uint8Array(nRaw);
    const voxKeyArr = new Float64Array(nRaw);
    const colKeyArr = new Float64Array(nRaw);
    for (let i = 0; i < nRaw; i++) {
      const pz = rawPos[i * 3 + 2];
      if (pz <= gndZ || pz > zSlice) continue;
      isObs[i] = 1;
      const px = rawPos[i * 3];
      const py = rawPos[i * 3 + 1];
      const vx = Math.floor(px * 4) + 32768;
      const vy = Math.floor(py * 4) + 32768;
      const vz = Math.floor(pz * 4) + 512;
      const vk = vx * 67108864 + vy * 1024 + vz; // exact safe integer < 2^53
      voxKeyArr[i] = vk;
      voxMap.set(vk, (voxMap.get(vk) || 0) + 1);

      const cx = Math.floor(px * 5) + 32768;
      const cy = Math.floor(py * 5) + 32768;
      const ck = cx * 65536 + cy;
      colKeyArr[i] = ck;
      colMap.set(ck, (colMap.get(ck) || 0) + 1);
    }

    const keep = new Uint8Array(nRaw);
    let kept = 0;
    let carvedByFreeSpace = 0;
    let sparseRemoved = 0;
    for (let i = 0; i < nRaw; i++) {
      if (!isObs[i]) {
        keep[i] = 1;
        kept++;
        continue;
      }
      const px = rawPos[i * 3];
      const py = rawPos[i * 3 + 1];
      if (has2d) {
        const gx = Math.floor((px - g2ox) / g2res);
        const gy = Math.floor(g2h - (py - g2oy) / g2res);
        if (gx >= 0 && gx < g2w && gy >= 0 && gy < g2h && cleanFree[gy * g2w + gx]) {
          carvedByFreeSpace++;
          continue;
        }
      }
      if ((voxMap.get(voxKeyArr[i]) || 0) <= 2 && (colMap.get(colKeyArr[i]) || 0) <= 4) {
        sparseRemoved++;
        continue;
      }
      keep[i] = 1;
      kept++;
    }

    const outPos = new Float32Array(kept * 3);
    const outRgb = rgbBytes ? new Uint8Array(kept * 3) : null;
    let k = 0;
    for (let i = 0; i < nRaw; i++) {
      if (!keep[i]) continue;
      outPos[k * 3] = rawPos[i * 3];
      outPos[k * 3 + 1] = rawPos[i * 3 + 1];
      outPos[k * 3 + 2] = rawPos[i * 3 + 2];
      if (outRgb && i * 3 + 2 < rgbBytes.length) {
        outRgb[k * 3] = rgbBytes[i * 3];
        outRgb[k * 3 + 1] = rgbBytes[i * 3 + 1];
        outRgb[k * 3 + 2] = rgbBytes[i * 3 + 2];
      }
      k++;
    }
    return {
      positions: outPos,
      rgb: outRgb,
      count: kept,
      dynamicRemoved: carvedByFreeSpace + sparseRemoved,
      carvedByFreeSpace,
      sparseRemoved,
    };
  }

  function renderG1LiveCloud(res, preserveCamera = false) {
    const hudEl = container.querySelector("#navCloudHud");
    if (!res?.ok || !res?.available || !res?.xyz_f32_b64 || !res?.count) {
      if (hudEl) hudEl.textContent = res?.error || "等待 G1 Orin 实时 3D 点云 (/pcd_map)...";
      return;
    }
    const xyzBytes = decodeBase64ToBytes(res.xyz_f32_b64);
    const rawPos0 = new Float32Array(xyzBytes.buffer, xyzBytes.byteOffset, Math.floor(xyzBytes.byteLength / 4));
    const nRaw = Math.min(Number(res.count) || 0, Math.floor(rawPos0.length / 3));
    const hasRgb = Boolean(res.has_rgb && res.rgb_u8_b64);
    const rgbBytes0 = hasRgb ? decodeBase64ToBytes(res.rgb_u8_b64) : null;

    const floorZ = estimateFloorZ(rawPos0, nRaw);
    lastDetectedFloorZ = floorZ;
    sync2dFloorOverlay();
    const zSlice = Number(cloudZMax) || 2.0;
    let rawPos = rawPos0;
    let rgbBytes = rgbBytes0;
    let nTotal = nRaw;
    let dynamicRemoved = 0;
    let carvedByFreeSpace = 0;
    if (cloudCleanDynamic && nRaw > 0) {
      const cleaned = cleanG1LiveDynamicObstacles(
        rawPos0,
        rgbBytes0,
        nRaw,
        floorZ,
        zSlice,
        styledMapCache.grid,
        mapYaml
      );
      rawPos = cleaned.positions;
      rgbBytes = cleaned.rgb || rgbBytes0;
      nTotal = cleaned.count;
      dynamicRemoved = cleaned.dynamicRemoved;
      carvedByFreeSpace = cleaned.carvedByFreeSpace;
    }

    const groundThreshZ = floorZ + 0.14;
    const ceilingThreshZ = floorZ + 1.85;

    const posOut = new Float32Array(nTotal * 3);
    const colOut = new Float32Array(nTotal * 3);
    let kept = 0;
    let groundRemoved = 0;
    let groundKept = 0;
    let obstacleKept = 0;

    for (let i = 0; i < nTotal; i++) {
      const px = rawPos[i * 3];
      const py = rawPos[i * 3 + 1];
      const pz = rawPos[i * 3 + 2];
      // Reject stray sub-floor reflections (>35 cm below detected floor) & ceiling slice
      if (pz < floorZ - 0.35 || pz > zSlice) continue;
      const isGround = pz <= groundThreshZ;
      if (cloudHideGround && isGround) {
        groundRemoved++;
        continue;
      }
      if (isGround) groundKept++;
      else if (pz <= ceilingThreshZ) obstacleKept++;

      posOut[kept * 3] = px;
      posOut[kept * 3 + 1] = py;
      posOut[kept * 3 + 2] = pz;

      if (cloudColorMode === "semantic") {
        if (isGround) {
          // Ground plane: crisp emerald green
          colOut[kept * 3] = 0.16;
          colOut[kept * 3 + 1] = 0.80;
          colOut[kept * 3 + 2] = 0.48;
        } else if (pz <= ceilingThreshZ) {
          // Walls / obstacles: vivid amber-orange to coral by height above floor
          const h = Math.max(0, Math.min(1, (pz - groundThreshZ) / 1.7));
          colOut[kept * 3] = 0.98;
          colOut[kept * 3 + 1] = 0.56 - 0.24 * h;
          colOut[kept * 3 + 2] = 0.14 + 0.16 * h;
        } else {
          // Overhead / ceiling structure: cool sky blue
          colOut[kept * 3] = 0.38;
          colOut[kept * 3 + 1] = 0.65;
          colOut[kept * 3 + 2] = 0.98;
        }
      } else if (rgbBytes && i * 3 + 2 < rgbBytes.length) {
        colOut[kept * 3] = rgbBytes[i * 3] / 255.0;
        colOut[kept * 3 + 1] = rgbBytes[i * 3 + 1] / 255.0;
        colOut[kept * 3 + 2] = rgbBytes[i * 3 + 2] / 255.0;
      } else {
        // Height palette anchored to detected floorZ -> floorZ + 2.2m (immune to stray outliers!)
        const t = Math.max(0, Math.min(1, (pz - floorZ) / 2.2));
        colOut[kept * 3] = t < 0.5 ? 0.10 + 0.28 * (t * 2) : 0.38 + 0.58 * ((t - 0.5) * 2);
        colOut[kept * 3 + 1] = t < 0.5 ? 0.56 + 0.34 * (t * 2) : 0.90 - 0.38 * ((t - 0.5) * 2);
        colOut[kept * 3 + 2] = t < 0.5 ? 0.96 - 0.38 * (t * 2) : 0.58 - 0.44 * ((t - 0.5) * 2);
      }
      kept++;
    }
    const finalPos = kept === nTotal ? posOut : posOut.subarray(0, kept * 3);
    const finalCol = kept === nTotal ? colOut : colOut.subarray(0, kept * 3);
    cloudRawSource = { positions: finalPos, count: kept };
    rebuildCloudTravGrid();
    cloudViewer.setCloud(
      {
        positions: finalPos,
        colors: finalCol,
        count: kept,
        totalCount: nRaw,
        dynamicRemoved,
        groundRemoved,
        bounds: {
          ...res.bounds,
          minZ: floorZ,
        },
        source: "live_ros2_cloud",
        live: true,
        frame: res.frame || "map",
        label: hasRgb ? "Unitree G1 实机 RGB-D 彩色 3D 点云" : "Unitree G1 实机 Mid-360 3D 点云 (/pcd_map)",
      },
      { preserveCamera: preserveCamera || g1LiveCloudLoadedOnce }
    );
    if (hudEl) {
      const srcTag = hasRgb ? "RGB-D 真彩" : (String(res.source || "").startsWith("prior_pcd:") ? "2D+3D 先验点云合成" : "2D+3D 实机点云合成");
      const dynTag = cloudCleanDynamic
        ? ` · 去动态 ${dynamicRemoved.toLocaleString()} 点${carvedByFreeSpace > 0 ? `(射线${carvedByFreeSpace.toLocaleString()})` : ""}`
        : "";
      const gndTag = cloudHideGround
        ? ` · 去地面 ${groundRemoved.toLocaleString()} 点 (地面 Z≈${floorZ.toFixed(2)}m)`
        : ` · 地面 ${groundKept.toLocaleString()} / 墙体 ${obstacleKept.toLocaleString()} (Z≈${floorZ.toFixed(2)}m)`;
      hudEl.textContent = `G1 实机 3D · ${kept.toLocaleString()} / ${nRaw.toLocaleString()} 点 (${srcTag}${dynTag}${gndTag})`;
    }
    const legendEl = container.querySelector("#navMapLegend");
    if (legendEl && mapView === "cloud3d") {
      legendEl.innerHTML =
        cloudColorMode === "semantic"
          ? '<div><span style="color:#22c55e;">■</span> 地面 · <span style="color:#f97316;">■</span> 墙体/障碍 · <span style="color:#60a5fa;">■</span> 顶棚 · <span style="color:#2dd4bf;">●</span> 位姿</div>'
          : hasRgb
          ? "<div>真彩 RGB：Mid-360+D435i · 青点：位姿 · 橙标：目标</div>"
          : "<div>青→绿→橙：实机 Mid-360 高程（相对检测地面） · 青点：位姿 · 橙标：目标</div>";
    }
    g1LiveCloudLoadedOnce = true;
    syncCloudOverlays();
    cloudReadyForMapId = activeMap.id;
  }

  async function ensureActiveCloud(preserveCamera = false, reuseCachedLive = false) {
    if (!activeMap) return;
    const pc = activeMap.pointcloud || {};
    const hudEl = container.querySelector("#navCloudHud");

    if (pc.source === "live_ros2_cloud") {
      currentParsedPcd = null;
      if (reuseCachedLive && lastG1LiveCloudRes) {
        renderG1LiveCloud(lastG1LiveCloudRes, true);
        return;
      }
      try {
        if (!g1LiveCloudLoadedOnce && hudEl) {
          hudEl.textContent = "正在拉取 Unitree G1 实机 3D Mid-360 点云 (/pcd_map)...";
        }
        const res = await api.fetchLiveNavCloud();
        lastG1LiveCloudRes = res;
        renderG1LiveCloud(res, preserveCamera);
      } catch (err) {
        if (hudEl) hudEl.textContent = `G1 实时 3D 点云拉取失败: ${err.message}`;
      }
      return;
    }

    if (pc.source === "recorded_lidar_pcd" && pc.pcd_url) {
      let parsed = parsedPcdCache.get(pc.pcd_url);
      if (!parsed) {
        if (hudEl) hudEl.textContent = "正在加载真实 R1 Pro LiDAR SLAM 点云 (.pcd)...";
        try {
          const resp = await fetch(pc.pcd_url);
          if (!resp.ok) throw new Error(`HTTP ${resp.status}`);
          const buf = await resp.arrayBuffer();
          parsed = parsePcdBuffer(buf);
          parsedPcdCache.set(pc.pcd_url, parsed);
        } catch (err) {
          if (hudEl) hudEl.textContent = `真实点云加载失败: ${err.message}`;
          return;
        }
      }
      currentParsedPcd = parsed;
      if (!styledMapCache.grid && activeMap.image_url) {
        if (mapImage && mapImage.complete && mapImage.naturalWidth) {
          buildStyledMap(mapImage);
        } else {
          await new Promise((resolve) => {
            const img = new Image();
            img.onload = () => {
              mapImage = img;
              buildStyledMap(img);
              resolve();
            };
            img.onerror = () => resolve();
            img.src = activeMap.image_url;
          });
        }
      }
      const effectivePcd = cloudCleanDynamic
        ? filterDynamicObstacles3D(parsed, {
            aligned2dGrid: styledMapCache.grid,
            mapYaml,
          })
        : parsed;
      if (Number.isFinite(effectivePcd?.zFloor)) {
        lastDetectedFloorZ = effectivePcd.zFloor;
      }
      cloudRawSource = { positions: effectivePcd.positions, count: effectivePcd.count };
      rebuildCloudTravGrid();
      const colored = buildColoredPcdCloud(effectivePcd, {
        colorMode: cloudColorMode,
        zMin: Math.min(-0.6, parsed.bounds.minZ),
        zMax: cloudZMax,
        hideGround: cloudHideGround,
        groundMargin: 0.24,
        label: pc.label || RECORDED_PCD_LABEL,
      });
      cloudViewer.setCloud(colored, { preserveCamera });
      sync2dFloorOverlay();
      syncCloudOverlays();
      cloudReadyForMapId = activeMap.id;
      return;
    }

    // Fallback for occupancy-only maps (e.g. mx_map)
    currentParsedPcd = null;
    if (!mapImage || !mapImage.complete || !mapImage.naturalWidth) return;
    if (cloudReadyForMapId === activeMap.id && preserveCamera) return;
    const probe = document.createElement("canvas");
    probe.width = mapImage.naturalWidth;
    probe.height = mapImage.naturalHeight;
    const probeCtx = probe.getContext("2d");
    probeCtx.drawImage(mapImage, 0, 0);
    const imageData = probeCtx.getImageData(0, 0, probe.width, probe.height);
    const cloud = occupancyToPointCloud({
      luma: lumaFromRgba(imageData.data),
      width: imageData.width,
      height: imageData.height,
      resolution: mapYaml.resolution,
      origin: mapYaml.origin,
    });
    cloudRawSource = { positions: cloud.positions, count: cloud.count };
    rebuildCloudTravGrid();
    cloudViewer.setCloud(cloud, { preserveCamera });
    syncCloudOverlays();
    cloudReadyForMapId = activeMap.id;
  }

  function applySelectedMap(mapEntry) {
    if (!mapEntry) return;
    activeMap = mapEntry;
    mapYaml = {
      resolution: Number(mapEntry.yaml?.resolution) || 0.15,
      origin: Array.isArray(mapEntry.yaml?.origin) ? mapEntry.yaml.origin : [-28.05, -21.75, 0],
      width: Number(mapEntry.yaml?.width) || 274,
      height: Number(mapEntry.yaml?.height) || 317,
    };
    cloudReadyForMapId = null;
    cloudWaypoints = [];
    cloudRoute = null;
    cloudTravGrid = null;
    cloudRawSource = null;
    updateResolutionBadge();
    const isRealPcd = activeMap.pointcloud?.source === "recorded_lidar_pcd" || activeMap.pointcloud?.source === "live_ros2_cloud";
    const controlsStrip = container.querySelector("#navCloudControls");
    if (controlsStrip) controlsStrip.hidden = mapView !== "cloud3d";
    const pcdStyle = container.querySelector("#cloudPcdStyleGroup");
    if (pcdStyle) pcdStyle.hidden = !isRealPcd;
    updateCloudPlanUi();
    load2DImage(mapEntry.image_url);
    loadMapEdits(mapEntry.id);
    loadRobustNavAssets(mapEntry.id);
    updateMapNotes();
    loadWaypoints();
    if (mapView === "cloud3d") ensureActiveCloud(false);
  }

  function updateRobustNavSummaryUi() {
    const stats = computeRoadNetworkStats(roadNetwork, roadAudit, navZones);
    const rnEl = container.querySelector("#navRoadNetSummary");
    if (rnEl) rnEl.textContent = `${stats.nodeCount} 点 / ${stats.edgeCount} 边 (${stats.bezierEdges} 曲)`;
    const hlEl = container.querySelector("#navRoadHealthStat");
    if (hlEl) {
      const zonePart = `${stats.keepoutCount} 禁 / ${stats.speedCount} 限`;
      if (!roadAudit) {
        hlEl.textContent = `未体检 · ${zonePart}`;
        hlEl.className = "k-val";
      } else if (stats.grazingEdges > 0) {
        hlEl.textContent = `擦墙 ${stats.grazingEdges} 段 · ${zonePart}`;
        hlEl.className = "k-val bad";
      } else {
        hlEl.textContent = `全网通过 · ${zonePart}`;
        hlEl.className = "k-val ok";
      }
    }
  }

  async function loadRobustNavAssets(mapId) {
    roadNetwork = { map_frame: "map", nodes: [], edges: [] };
    roadAudit = null;
    navZones = [];
    selectedRoadNodeId = null;
    selectedEdgeIdx = -1;
    draggingControlHandle = null;
    draftZonePoly = [];
    simPreview = null;
    const simKpi = container.querySelector("#navRobustSimKpi");
    const clrSimBtn = container.querySelector("#navClearRobustSimBtn");
    if (simKpi) simKpi.hidden = true;
    if (clrSimBtn) clrSimBtn.hidden = true;
    updateRobustNavSummaryUi();
    updateEditBarUi();
    if (!mapId) return;
    try {
      const [rnRes, zRes] = await Promise.all([
        api.getRoadNetwork(mapId).catch(() => null),
        api.getNavZones(mapId).catch(() => null),
      ]);
      if (activeMap?.id !== mapId) return;
      if (rnRes?.road_network) roadNetwork = rnRes.road_network;
      if (Array.isArray(zRes?.zones)) navZones = zRes.zones;
      updateRobustNavSummaryUi();
      updateEditBarUi();
      drawMap();
    } catch (err) {
      console.warn("Load robust nav assets failed:", err);
    }
  }

  function updateEditBarUi() {
    const editBtn = container.querySelector("#navEditMapBtn");
    const editBar = container.querySelector("#navEditBar");
    const wallBtn = container.querySelector("#navToolWallBtn");
    const eraseBtn = container.querySelector("#navToolEraseBtn");
    const denoiseBtn = container.querySelector("#navSmartDenoiseBtn");
    const undoBtn = container.querySelector("#navUndoEditBtn");
    const countTag = container.querySelector("#navEditCountTag");

    if (editBtn) {
      editBtn.setAttribute("aria-pressed", editPanelOpen ? "true" : "false");
      editBtn.classList.toggle("active-edit", editPanelOpen);
    }
    if (editBar) {
      editBar.hidden = mapView !== "occupancy2d" || !editPanelOpen;
    }
    if (wallBtn) {
      const on = editTool === "draw_wall";
      wallBtn.setAttribute("aria-pressed", on ? "true" : "false");
      wallBtn.classList.toggle("active-edit", on);
    }
    if (eraseBtn) {
      const on = editTool === "erase_noise";
      eraseBtn.setAttribute("aria-pressed", on ? "true" : "false");
      eraseBtn.classList.toggle("active-erase", on);
    }
    if (denoiseBtn) {
      const strong = mapEdits.denoiseLevel >= 2;
      denoiseBtn.setAttribute("aria-pressed", strong ? "true" : "false");
      denoiseBtn.classList.toggle("active", strong);
      denoiseBtn.textContent = strong ? "智能去噪 ✓" : "一键去杂点";
    }
    if (undoBtn) {
      const canUndo = (mapEdits.virtualWalls?.length || 0) + (mapEdits.eraseStrokes?.length || 0) > 0;
      undoBtn.setAttribute("aria-disabled", canUndo ? "false" : "true");
    }
    const toolBindings = [
      ["#navToolRoadNodeBtn", "road_node"],
      ["#navToolBezierBtn", "road_bezier"],
      ["#navToolKeepoutBtn", "zone_keepout"],
      ["#navToolSpeedBtn", "zone_speed"],
    ];
    for (const [sel, modeName] of toolBindings) {
      const el = container.querySelector(sel);
      if (el) el.setAttribute("aria-pressed", editTool === modeName ? "true" : "false");
    }
    if (countTag) {
      const wCnt = mapEdits.virtualWalls?.length || 0;
      const eCnt = mapEdits.eraseStrokes?.length || 0;
      const rnCnt = roadNetwork?.edges?.length || 0;
      const zCnt = navZones?.length || 0;
      const parts = [];
      if (wCnt) parts.push(`墙 ${wCnt}`);
      if (eCnt) parts.push(`擦 ${eCnt}`);
      if (rnCnt) parts.push(`路 ${rnCnt}`);
      if (zCnt) parts.push(`区 ${zCnt}`);
      if (mapEdits.denoiseLevel >= 2) parts.push("强去噪");
      countTag.textContent = parts.length ? parts.join(" · ") : "原图";
    }
    if (canvas) {
      if (editTool === "erase_noise") canvas.style.cursor = "none";
      else if (editTool === "draw_wall" || editTool === "road_node" || editTool === "road_bezier" || editTool === "zone_keepout" || editTool === "zone_speed") {
        canvas.style.cursor = "crosshair";
      } else if (measureMode) canvas.style.cursor = "cell";
      else canvas.style.cursor = "crosshair";
    }
  }

  function rebuildMapFromEdits({ toastStats = false } = {}) {
    editRevision++;
    updateEditBarUi();
    if (mapImage && mapImage.complete && mapImage.naturalWidth) {
      const styled = buildStyledMap(mapImage);
      recomputePreviewRoute(true);
      if (currentParsedPcd && mapView === "cloud3d" && cloudCleanDynamic) {
        ensureActiveCloud(true);
      } else {
        rebuildCloudTravGrid();
      }
      drawMap();
      if (toastStats && styled?.grid?.stats) {
        const st = styled.grid.stats;
        if (mapEdits.denoiseLevel >= 2) {
          notify(`一键智能去噪完成：已清除 ${st.removedClusters} 处孤立漂浮杂点（共 ${st.removedPixels} 像素），代价层与 A* 已重算`, "success");
        } else {
          notify("已恢复默认轻度去噪模式", "info");
        }
      }
    }
  }

  async function persistMapEdits() {
    if (!activeMap?.id) return;
    try {
      await api.saveMapEdits(activeMap.id, {
        denoise_level: mapEdits.denoiseLevel,
        virtual_walls: mapEdits.virtualWalls,
        erase_strokes: mapEdits.eraseStrokes,
      });
    } catch (err) {
      console.warn("Persist map edits failed:", err);
    }
  }

  async function loadMapEdits(mapId) {
    mapEdits = { denoiseLevel: 1, virtualWalls: [], eraseStrokes: [] };
    editHistory = [];
    draftWall = null;
    activeEraseStroke = null;
    updateEditBarUi();
    if (!mapId) return;
    try {
      const res = await api.getMapEdits(mapId);
      const ov = res?.edits;
      if (ov && ov.map_id === activeMap?.id) {
        mapEdits = {
          denoiseLevel: Number.isInteger(ov.denoise_level) ? ov.denoise_level : 1,
          virtualWalls: Array.isArray(ov.virtual_walls) ? ov.virtual_walls : [],
          eraseStrokes: Array.isArray(ov.erase_strokes) ? ov.erase_strokes : [],
        };
        editHistory = [
          ...mapEdits.eraseStrokes.map(() => "erase"),
          ...mapEdits.virtualWalls.map(() => "wall"),
        ];
        rebuildMapFromEdits();
      }
    } catch (err) {
      console.warn("Load map edits failed:", err);
    }
  }

  function exportNav2Png() {
    if (!styledMapCache.grid) {
      notify("地图尚未加载完成，无法导出", "error");
      return;
    }
    const { width, height } = styledMapCache.grid;
    const rgba = exportNav2OccupancyRgba(styledMapCache.grid);
    const outCanvas = document.createElement("canvas");
    outCanvas.width = width;
    outCanvas.height = height;
    const octx = outCanvas.getContext("2d");
    octx.putImageData(new ImageData(rgba, width, height), 0, 0);
    const link = document.createElement("a");
    link.download = `${activeMap?.id || "map"}_nav2_edited.png`;
    link.href = outCanvas.toDataURL("image/png");
    link.click();
    notify(`已导出 ROS 2 / Nav2 标准占用栅格 PNG（含 ${mapEdits.virtualWalls.length} 道虚拟墙与去噪结果）`, "success");
  }

  function updateMapNotes() {
    const threeD = mapView === "cloud3d";
    const isRealPcd = activeMap?.pointcloud?.source === "recorded_lidar_pcd" || activeMap?.pointcloud?.source === "live_ros2_cloud";
    const modeHint = cloudMode === "plan_waypoints"
      ? "当前为「点云多点规划」：左键点击点云依次落点 P1→P2→P3，拖拽仍可旋转视角，点击「按点云路径导航」直接下发。"
      : cloudMode === "pick_goal"
        ? "当前为「点云选目标」：左键点击点云地面即设导航目标并生成 3D 避障路径，拖拽仍可旋转视角。"
        : "当前为「视角观察」（只读相机，不改目标）；切换上方「点云选目标 / 点云多点规划」可直接在点云上选点规划与下发。";
    container.querySelector("#mapCloudNote").textContent = threeD
      ? (isRealPcd
          ? `${activeMap.pointcloud.label}。${modeHint}`
          : `${MOCK_CLOUD_LABEL} ${modeHint}`)
      : `2D 战术导航图 (${activeMap?.id || "map"} · ${mapYaml.resolution}m/pix · 1:1 真实物理比例) · 左键拖拽设目标并实时预览 A* 避障路径，右键/Shift 平移，滚轮缩放。`;
    container.querySelector("#navMapLegend").innerHTML = threeD
      ? (isRealPcd
          ? "<div>色谱：真实 LiDAR 高程/强度/语义 · 支持顶棚 Z 切片</div><div><span style=\"color:#2dd4bf;\">●</span> 位姿 · <span style=\"color:#38bdf8;\">━</span> 3D 避障路径 · <span style=\"color:#c084fc;\">●</span> P1..Pn 航点 · <span style=\"color:#f59e0b;\">◎</span> 目标</div>"
          : "<div>灰色：稀疏自由地面 · 绿色：占用格拉伸</div><div><span style=\"color:#2dd4bf;\">●</span> 位姿 · <span style=\"color:#38bdf8;\">━</span> 3D 避障路径 · <span style=\"color:#f59e0b;\">◎</span> 目标</div>")
      : "<div><span style=\"color:#2dd4bf;\">●</span> 位姿/激光雷达 · <span style=\"color:#f43f5e;\">■</span><span style=\"color:#818cf8;\">■</span> Nav2 膨胀代价层 · <span style=\"color:#fb7185;\">▬</span> 虚拟墙</div><div><span style=\"color:#38bdf8;\">➤</span> A* 避障路径 · <span style=\"color:#f59e0b;\">◎</span> 目标 · <span style=\"color:#c084fc;\">●</span> 航点</div>";
  }

  function setMapView(next) {
    mapInteractions.reset();
    mapView = next === "cloud3d" ? "cloud3d" : "occupancy2d";
    container.querySelectorAll("[data-map-view]").forEach(btn => {
      btn.setAttribute("aria-selected", btn.dataset.mapView === mapView ? "true" : "false");
    });
    const threeD = mapView === "cloud3d";
    const isRealPcd = activeMap?.pointcloud?.source === "recorded_lidar_pcd" || activeMap?.pointcloud?.source === "live_ros2_cloud";
    canvas.hidden = threeD;
    cloudCanvas.hidden = !threeD;
    container.querySelector("#navCloudHud").hidden = !threeD;
    container.querySelector("#navCoordsOverlay").hidden = threeD;
    const tb2d = container.querySelector("#nav2dToolbar");
    if (tb2d) tb2d.hidden = threeD;
    const editBar = container.querySelector("#navEditBar");
    if (editBar) editBar.hidden = threeD || !editPanelOpen;
    container.querySelector("#navCloudControls").hidden = !threeD;
    const pcdStyle = container.querySelector("#cloudPcdStyleGroup");
    if (pcdStyle) pcdStyle.hidden = !isRealPcd;
    if (stageEl) stageEl.classList.toggle("nav-map-light", !threeD && mapLightTheme);
    updateMapNotes();
    updateRouteBanner();
    updateCloudPlanUi();
    if (threeD) {
      stopAnimLoop();
      if (bagSlamLive3DActive) {
        pullBagSlamLive3DCloud(true);
      } else {
        ensureActiveCloud(false);
        syncCloudOverlays();
      }
      cloudViewer.resize();
      cloudViewer.setActive(true);
    } else {
      cloudViewer.setActive(false);
      syncCanvasSize(false);
      drawMap();
      syncAnimLoop();
    }
  }
  container.querySelectorAll("[data-map-view]").forEach(btn => btn.addEventListener("click", () => setMapView(btn.dataset.mapView)));

  // Map dataset switcher (persists per-robot scene binding automatically)
  const mapSelect = container.querySelector("#navMapSelect");
  const saveLiveMapBtn = container.querySelector("#navSaveLiveMapBtn");
  const isLiveMapId = (id) => id === "pc10_live_map" || id === "g1_live_map";
  mapSelect.addEventListener("change", () => {
    bagSlamLive3DActive = false;
    const found = mapCatalog.find(m => m.id === mapSelect.value);
    if (found) {
      applySelectedMap(found);
      if (saveLiveMapBtn) saveLiveMapBtn.hidden = !isLiveMapId(found.id);
      if (!isLiveMapId(found.id)) {
        api.setRobotActiveMap(found.id).catch(() => {});
      }
    }
  });

  // Live ROS 2 /map dynamic grid pull from pc10 (GET /api/navigation/map)
  container.querySelector("#navFetchLiveMapBtn")?.addEventListener("click", async () => {
    const btn = container.querySelector("#navFetchLiveMapBtn");
    try {
      if (btn) btn.disabled = true;
      const res = await api.fetchLiveNavMap();
      if (!res?.ok || !res?.map) {
        notify(res?.message || "拉取实机 /map 失败", "error");
        return;
      }
      const liveMap = res.map;
      const existingIdx = mapCatalog.findIndex((m) => m.id === liveMap.id);
      if (existingIdx >= 0) mapCatalog[existingIdx] = liveMap;
      else mapCatalog.unshift(liveMap);
      mapSelect.innerHTML = mapCatalog
        .map((m) => `<option value="${escapeHtml(m.id)}">${escapeHtml(m.name)}</option>`)
        .join("");
      mapSelect.value = liveMap.id;
      if (saveLiveMapBtn) saveLiveMapBtn.hidden = false;
      applySelectedMap(liveMap);
      notify(`已拉取实时 /map 栅格 (${liveMap.yaml?.width || "--"}×${liveMap.yaml?.height || "--"} · ${liveMap.yaml?.resolution || 0.05}m/pix)，2D+3D 合成底图已同步更新`, "success");
    } catch (err) {
      notify(`拉取实机 /map 失败: ${err.message}`, "error");
    } finally {
      if (btn) btn.disabled = false;
    }
  });

  // Persist pulled live /map permanently into MapRegistry & bind to current robot
  saveLiveMapBtn?.addEventListener("click", async () => {
    const customName = prompt("为固化保存的实机地图命名（留空使用时间戳默认名）：", "");
    if (customName === null) return;
    try {
      saveLiveMapBtn.disabled = true;
      const res = await api.saveLiveNavMap({ name: customName.trim() });
      if (!res?.ok || !res?.map) throw new Error(res?.message || "固化失败");
      saveLiveMapBtn.hidden = true;
      await refreshMapCatalog(api.currentRobotId, res.map.id);
      notify(`已将实机 /map 永久固化保存为「${res.map.name}」并绑定至当前机器人`, "success");
    } catch (err) {
      notify(`固化实机 /map 失败: ${err.message}`, "error");
    } finally {
      saveLiveMapBtn.disabled = false;
    }
  });

  // ---- Unified Map Manager Dialog (Import .pcd/.png/.pgm/.zip, Per-Robot Binding, Step 2 Deploy) ----
  const mapMgrDialog = container.querySelector("#navMapManagerDialog");
  if (mapMgrDialog) enableDialogLightDismiss(mapMgrDialog);
  container.querySelector("#closeMapMgrDialogBtn")?.addEventListener("click", () => mapMgrDialog?.close("cancel"));

  function renderMapManagerList() {
    const listEl = container.querySelector("#mapRegistryList");
    const countEl = container.querySelector("#mapRegistryCountHint");
    const targetBadge = container.querySelector("#deployMapTargetSummary");
    if (targetBadge) {
      targetBadge.textContent = `${api.currentRobotId} · ${activeMap?.id || "--"}`;
      targetBadge.className = "badge badge-info";
    }
    if (countEl) countEl.textContent = `${mapCatalog.length} 张地图`;
    if (!listEl) return;
    if (!mapCatalog.length) {
      listEl.innerHTML = `<div style="font-size:12px; color:#94a3b8;">暂无可用地图，请在上方导入 .pcd 或 .png/.pgm/.zip 文件。</div>`;
      return;
    }
    listEl.innerHTML = mapCatalog.map((m) => {
      const isCur = m.id === activeMap?.id;
      const hasPcd = m.pointcloud?.source === "recorded_lidar_pcd";
      const ym = m.yaml || {};
      const dims = ym.width && ym.height ? `${ym.width}×${ym.height}` : "--";
      const tagsTxt = Array.isArray(m.robot_tags) && m.robot_tags.length ? ` · 限定:${m.robot_tags.join(",")}` : "";
      return `
        <div style="background:var(--bg-surface); border:1px solid ${isCur ? "var(--accent)" : "var(--border)"}; border-radius:var(--radius-sm); padding:8px 10px; display:flex; justify-content:space-between; align-items:center; gap:8px; flex-wrap:wrap;">
          <div style="min-width:0; flex:1;">
            <div style="display:flex; align-items:center; gap:6px; flex-wrap:wrap;">
              <strong style="font-size:12px;">${escapeHtml(m.name || m.id)}</strong>
              ${isCur ? `<span class="badge badge-passed" style="font-size:10px;">当前使用</span>` : ""}
              <span class="badge ${m.is_custom ? "badge-info" : "badge-no_result"}" style="font-size:10px;">${m.is_custom ? "自定义" : "内置"}</span>
              <span class="badge badge-no_result" style="font-size:10px;">${hasPcd ? "2D + 3D 点云" : "2D 栅格"}</span>
            </div>
            <div style="font-size:11px; color:var(--text-muted); font-family:var(--font-mono); margin-top:2px;">
              id=${escapeHtml(m.id)} · ${dims} · ${ym.resolution || 0.05}m/pix${escapeHtml(tagsTxt)}
            </div>
          </div>
          <div style="display:flex; gap:4px; flex-shrink:0;">
            <button type="button" class="btn btn-sm btn-primary map-mgr-use" data-mid="${escapeHtml(m.id)}" ${isCur ? "disabled" : ""} style="font-size:10px; padding:2px 7px;">切换并绑定</button>
            <a class="btn btn-sm" href="${escapeHtml(api.exportNavMapBundleUrl(m.id))}" download style="font-size:10px; padding:2px 7px; text-decoration:none;">导出包</a>
            ${m.is_custom ? `
              <button type="button" class="btn btn-sm map-mgr-rename" data-mid="${escapeHtml(m.id)}" style="font-size:10px; padding:2px 6px;">改名</button>
              <button type="button" class="btn btn-sm map-mgr-del" data-mid="${escapeHtml(m.id)}" style="font-size:10px; padding:2px 6px; color:var(--danger);">删</button>
            ` : ""}
          </div>
        </div>
      `;
    }).join("");

    listEl.querySelectorAll(".map-mgr-use").forEach((btn) =>
      btn.addEventListener("click", async () => {
        const mid = btn.dataset.mid;
        const found = mapCatalog.find((x) => x.id === mid);
        if (!found) return;
        mapSelect.value = found.id;
        applySelectedMap(found);
        if (!isLiveMapId(found.id)) {
          await api.setRobotActiveMap(found.id).catch(() => {});
        }
        renderMapManagerList();
        notify(`已切换并绑定「${found.name}」至 ${api.currentRobotId}（航点/虚拟墙/路网/围栏已自动联动）`, "success");
      })
    );

    listEl.querySelectorAll(".map-mgr-rename").forEach((btn) =>
      btn.addEventListener("click", async () => {
        const mid = btn.dataset.mid;
        const cur = mapCatalog.find((x) => x.id === mid);
        const next = prompt(`重命名自定义地图 '${mid}'：`, cur?.name || mid);
        if (!next || !next.trim()) return;
        try {
          await api.updateNavMap(mid, { name: next.trim() });
          await refreshMapCatalog(api.currentRobotId, activeMap?.id);
          renderMapManagerList();
          notify(`已更新地图名称为「${next.trim()}」`, "success");
        } catch (err) {
          notify(`改名失败: ${err.message}`, "error");
        }
      })
    );

    listEl.querySelectorAll(".map-mgr-del").forEach((btn) =>
      btn.addEventListener("click", async () => {
        const mid = btn.dataset.mid;
        if (!confirm(`确认永久删除自定义地图 '${mid}'？`)) return;
        try {
          await api.deleteNavMap(mid);
          await refreshMapCatalog(api.currentRobotId);
          renderMapManagerList();
          notify(`已删除自定义地图 '${mid}'`, "info");
        } catch (err) {
          notify(`删除地图失败: ${err.message}`, "error");
        }
      })
    );
  }

  function openMapManager(focusDeploy = false) {
    if (!mapMgrDialog) return;
    renderMapManagerList();
    mapMgrDialog.showModal();
    if (focusDeploy) {
      container.querySelector("#deployConfirmStationaryChk")?.scrollIntoView({ behavior: "smooth", block: "center" });
    }
  }

  container.querySelector("#navOpenMapManagerBtn")?.addEventListener("click", () => openMapManager(false));
  container.querySelector("#navDeployMapBtn")?.addEventListener("click", () => openMapManager(true));

  container.querySelector("#btnImportMapSubmit")?.addEventListener("click", async () => {
    const fileInput = container.querySelector("#mapImportFileInput");
    const file = fileInput?.files?.[0];
    if (!file) {
      notify("请先选择一个 .pcd、.zip、.png 或 .pgm 地图文件", "info");
      return;
    }
    const btn = container.querySelector("#btnImportMapSubmit");
    const noteEl = container.querySelector("#mapImportStatusNote");
    const scope = container.querySelector("#mapImportRobotScope")?.value || "all";
    try {
      if (btn) btn.disabled = true;
      if (noteEl) noteEl.textContent = `正在上传并解析 ${file.name}（若为大体积 3D .pcd 将自动去地面切片生成 2D 栅格）...`;
      const res = await api.importNavMap(file, {
        filename: file.name,
        name: container.querySelector("#mapImportName")?.value.trim() || "",
        resolution: parseFloat(container.querySelector("#mapImportRes")?.value || "0.05") || 0.05,
        z_min: parseFloat(container.querySelector("#mapImportZMin")?.value || "0.18") || 0.18,
        z_max: parseFloat(container.querySelector("#mapImportZMax")?.value || "1.90") || 1.90,
        origin_x: parseFloat(container.querySelector("#mapImportOriginX")?.value || "0") || 0,
        origin_y: parseFloat(container.querySelector("#mapImportOriginY")?.value || "0") || 0,
        robot_id: api.currentRobotId,
        robot_tags: scope === "current" ? api.currentRobotId : "",
      });
      const newMap = res.map;
      if (fileInput) fileInput.value = "";
      const nameInput = container.querySelector("#mapImportName");
      if (nameInput) nameInput.value = "";
      await refreshMapCatalog(api.currentRobotId, newMap.id);
      renderMapManagerList();
      const sliceMsg = res.slice_info?.z_ground_m != null
        ? `（已自动识别地面 Z=${res.slice_info.z_ground_m}m 并切片生成 ${newMap.yaml?.width}×${newMap.yaml?.height} 栅格）`
        : "";
      if (noteEl) noteEl.textContent = `导入成功：${newMap.name}${sliceMsg}`;
      notify(`已导入地图「${newMap.name}」并自动绑定切换${sliceMsg}`, "success");
    } catch (err) {
      if (noteEl) noteEl.textContent = `导入失败: ${err.message}`;
      notify(`导入地图失败: ${err.message}`, "error");
    } finally {
      if (btn) btn.disabled = false;
    }
  });

  container.querySelector("#btnDownloadActiveMapBundle")?.addEventListener("click", () => {
    if (!activeMap?.id) return;
    window.open(api.exportNavMapBundleUrl(activeMap.id), "_blank");
  });

  container.querySelector("#btnExecuteDeployMap")?.addEventListener("click", async () => {
    if (!activeMap?.id) return;
    const confirmStationary = Boolean(container.querySelector("#deployConfirmStationaryChk")?.checked);
    const syncRoadNet = Boolean(container.querySelector("#deploySyncRoadNetChk")?.checked);
    const triggerSpin = Boolean(container.querySelector("#deployTriggerSpinChk")?.checked);
    const remoteYaml = container.querySelector("#deployRemoteYamlPath")?.value.trim() || "";
    const outPre = container.querySelector("#deployMapResultPre");
    if (!confirmStationary) {
      notify("热切导航地图前，请先勾选「确认机器人当前静止且现场安全」！", "error");
      return;
    }
    const btn = container.querySelector("#btnExecuteDeployMap");
    try {
      if (btn) btn.disabled = true;
      if (outPre) outPre.textContent = `正在烘焙 ${activeMap.id} 地图（融合虚拟墙与擦除）并下发至 ${api.currentRobotId}...`;
      const res = await api.deployNavMapToRobot({
        map_id: activeMap.id,
        confirm_stationary: confirmStationary,
        sync_road_network: syncRoadNet,
        trigger_relocalize_spin: triggerSpin,
        remote_map_yaml_path: remoteYaml,
      });
      if (outPre) outPre.textContent = JSON.stringify(res, null, 2);
      notify(res?.message || `已下发地图 ${activeMap.id}`, res?.ok ? "success" : "info");
    } catch (err) {
      if (outPre) outPre.textContent = `下发被拒: ${err.message}`;
      notify(`地图热切下发被拒: ${err.message}`, "error");
    } finally {
      if (btn) btn.disabled = false;
    }
  });

  // Real 3D PCD & Point-Cloud Planning Controls
  const cleanDynBtn = container.querySelector("#cloudCleanDynamicBtn");
  function updateCleanDynamicBtn() {
    if (!cleanDynBtn) return;
    cleanDynBtn.setAttribute("aria-pressed", cloudCleanDynamic ? "true" : "false");
    cleanDynBtn.textContent = cloudCleanDynamic ? "消除动态障碍 ✓" : "消除动态障碍";
    cleanDynBtn.style.background = cloudCleanDynamic ? "rgba(16, 185, 129, 0.16)" : "";
    cleanDynBtn.style.borderColor = cloudCleanDynamic ? "#10b981" : "";
    cleanDynBtn.style.color = cloudCleanDynamic ? "#047857" : "";
  }
  updateCleanDynamicBtn();
  cleanDynBtn?.addEventListener("click", () => {
    cloudCleanDynamic = !cloudCleanDynamic;
    updateCleanDynamicBtn();
    if (currentParsedPcd || activeMap?.pointcloud?.source === "live_ros2_cloud") {
      ensureActiveCloud(true, true);
      notify(cloudCleanDynamic ? "已开启 3D 动态障碍物消除（结合实机 2D 射线雕刻自由空间剔除行人/拖影）" : "已关闭 3D 动态障碍消除，显示原始建图点云", "info");
    }
  });

  const floorOverlayBtn = container.querySelector("#cloudFloorOverlayBtn");
  function updateFloorOverlayBtn() {
    if (!floorOverlayBtn) return;
    floorOverlayBtn.setAttribute("aria-pressed", cloudShow2dFloor ? "true" : "false");
    floorOverlayBtn.textContent = cloudShow2dFloor ? "2D底图叠加 ✓" : "2D底图叠加";
    floorOverlayBtn.style.background = cloudShow2dFloor ? "rgba(20, 184, 166, 0.16)" : "";
    floorOverlayBtn.style.borderColor = cloudShow2dFloor ? "#0d9488" : "";
    floorOverlayBtn.style.color = cloudShow2dFloor ? "#0f766e" : "";
  }
  updateFloorOverlayBtn();
  floorOverlayBtn?.addEventListener("click", () => {
    cloudShow2dFloor = !cloudShow2dFloor;
    updateFloorOverlayBtn();
    sync2dFloorOverlay();
  });

  const hideGndBtn = container.querySelector("#cloudHideGroundBtn");
  function updateHideGroundBtn() {
    if (!hideGndBtn) return;
    hideGndBtn.setAttribute("aria-pressed", cloudHideGround ? "true" : "false");
    hideGndBtn.textContent = cloudHideGround ? "剔除地面 ✓" : "剔除地面";
    hideGndBtn.style.background = cloudHideGround ? "rgba(14, 165, 233, 0.16)" : "";
    hideGndBtn.style.borderColor = cloudHideGround ? "#0284c7" : "";
    hideGndBtn.style.color = cloudHideGround ? "#0369a1" : "";
  }
  updateHideGroundBtn();
  hideGndBtn?.addEventListener("click", () => {
    cloudHideGround = !cloudHideGround;
    updateHideGroundBtn();
    if (currentParsedPcd || activeMap?.pointcloud?.source === "live_ros2_cloud") {
      ensureActiveCloud(true, true);
      notify(cloudHideGround ? "已开启自适应地面剔除（保留 3D 地面选点与避障规划）" : "已恢复显示地面点云（切到「地面/墙体/顶棚分层」可直观查看地面分割）", "info");
    }
  });

  container.querySelectorAll("[data-cloud-mode]").forEach(btn => {
    btn.addEventListener("click", () => setCloudMode(btn.dataset.cloudMode));
  });
  container.querySelector("#cloudUndoWpBtn")?.addEventListener("click", () => {
    if (!cloudWaypoints.length) return;
    cloudWaypoints.pop();
    if (cloudWaypoints.length) {
      const last = cloudWaypoints[cloudWaypoints.length - 1];
      goalPose = { x: last.x, y: last.y, yaw: goalPose?.yaw || 0, z: last.z };
      container.querySelector("#navGoalInputX").value = last.x;
      container.querySelector("#navGoalInputY").value = last.y;
    } else {
      goalPose = null;
      previewRoute = null;
    }
    recomputeCloudRoute(true);
    recomputePreviewRoute(true);
    updateCloudPlanUi();
    syncCloudOverlays();
    drawMap();
  });
  container.querySelector("#cloudClearWpBtn")?.addEventListener("click", () => {
    cloudWaypoints = [];
    cloudRoute = null;
    lastCloudRouteKey = null;
    updateRouteBanner();
    updateCloudPlanUi();
    syncCloudOverlays();
    drawMap();
    notify("已清空 3D 点云规划航点", "info");
  });
  container.querySelector("#cloudDispatchNavBtn")?.addEventListener("click", () => dispatchNavigationGoal());

  container.querySelector("#cloudColorModeSelect").addEventListener("change", (e) => {
    cloudColorMode = e.target.value;
    if (currentParsedPcd || activeMap?.pointcloud?.source === "live_ros2_cloud") ensureActiveCloud(true, true);
  });
  container.querySelector("#cloudZMaxSlider").addEventListener("input", (e) => {
    cloudZMax = parseFloat(e.target.value) || 2.4;
    container.querySelector("#cloudZMaxVal").textContent = `${cloudZMax.toFixed(1)}m`;
    if (currentParsedPcd || activeMap?.pointcloud?.source === "live_ros2_cloud") ensureActiveCloud(true, true);
  });
  container.querySelector("#cloudPointSizeSlider").addEventListener("input", (e) => {
    cloudViewer.setPointSize(parseFloat(e.target.value) || 0.09);
  });

  function resetView() {
    if (!canvas || !mapImage) return;
    const iw = mapImage.naturalWidth || mapYaml.width || 274;
    const ih = mapImage.naturalHeight || mapYaml.height || 317;
    const b = styledMapCache.bounds || { minX: 0, minY: 0, width: iw, height: ih };
    const padX = Math.min(44, viewW * 0.08);
    const padY = Math.min(44, viewH * 0.09);
    const usableW = Math.max(80, viewW - padX * 2);
    const usableH = Math.max(80, viewH - padY * 2);
    // Strict 1:1 isotropic scale (pixels per map pixel identical in X and Y!)
    scale = Math.min(usableW / Math.max(1, b.width), usableH / Math.max(1, b.height));
    const cxImg = b.minX + b.width * 0.5;
    const cyImg = b.minY + b.height * 0.5;
    offsetX = viewW * 0.5 - cxImg * scale;
    offsetY = viewH * 0.5 - cyImg * scale;
    hasFittedInitialView = true;
    drawMap();
  }

  function zoomAtCenter(factor) {
    const cx = viewW * 0.5;
    const cy = viewH * 0.5;
    const newScale = Math.min(Math.max(scale * factor, 0.25), 14.0);
    offsetX = cx - (cx - offsetX) * (newScale / scale);
    offsetY = cy - (cy - offsetY) * (newScale / scale);
    scale = newScale;
    drawMap();
  }

  container.querySelector("#navResetViewBtn").addEventListener("click", () => {
    if (mapView === "cloud3d") cloudViewer.resetView();
    else resetView();
  });
  container.querySelector("#navZoomInBtn")?.addEventListener("click", () => zoomAtCenter(1.25));
  container.querySelector("#navZoomOutBtn")?.addEventListener("click", () => zoomAtCenter(0.8));
  container.querySelector("#navFitMapBtn")?.addEventListener("click", () => resetView());

  const costmapBtn = container.querySelector("#navCostmapBtn");
  costmapBtn?.addEventListener("click", () => {
    costmapEnabled = !costmapEnabled;
    costmapBtn.setAttribute("aria-pressed", costmapEnabled ? "true" : "false");
    costmapBtn.classList.toggle("active", costmapEnabled);
    drawMap();
  });

  const lidarBtn = container.querySelector("#navLidarBtn");
  lidarBtn?.addEventListener("click", () => {
    lidarEnabled = !lidarEnabled;
    lidarBtn.setAttribute("aria-pressed", lidarEnabled ? "true" : "false");
    lidarBtn.classList.toggle("active", lidarEnabled);
    drawMap();
    syncAnimLoop();
  });

  const measureBtn = container.querySelector("#navMeasureBtn");
  function setMeasureMode(next) {
    measureMode = !!next;
    if (measureMode) {
      editTool = null;
      draftWall = null;
      activeEraseStroke = null;
    } else {
      measurePoints = [];
      measureHover = null;
    }
    if (measureBtn) {
      measureBtn.setAttribute("aria-pressed", measureMode ? "true" : "false");
      measureBtn.classList.toggle("active-measure", measureMode);
    }
    updateEditBarUi();
    drawMap();
  }
  measureBtn?.addEventListener("click", () => setMeasureMode(!measureMode));

  function setEditTool(nextTool) {
    editTool = editTool === nextTool ? null : nextTool;
    draftWall = null;
    activeEraseStroke = null;
    draftZonePoly = [];
    selectedRoadNodeId = null;
    draggingControlHandle = null;
    if (editTool) {
      measureMode = false;
      measurePoints = [];
      measureHover = null;
      if (measureBtn) {
        measureBtn.setAttribute("aria-pressed", "false");
        measureBtn.classList.remove("active-measure");
      }
    }
    updateEditBarUi();
    drawMap();
  }

  container.querySelector("#navEditMapBtn")?.addEventListener("click", () => {
    editPanelOpen = !editPanelOpen;
    if (editPanelOpen && !editTool) {
      setEditTool("draw_wall");
    } else if (!editPanelOpen) {
      editTool = null;
      draftWall = null;
      activeEraseStroke = null;
      draftZonePoly = [];
      selectedRoadNodeId = null;
      selectedEdgeIdx = -1;
      draggingControlHandle = null;
      updateEditBarUi();
      drawMap();
    } else {
      updateEditBarUi();
    }
  });
  container.querySelector("#navToolWallBtn")?.addEventListener("click", () => setEditTool("draw_wall"));
  container.querySelector("#navToolEraseBtn")?.addEventListener("click", () => setEditTool("erase_noise"));
  container.querySelector("#navToolRoadNodeBtn")?.addEventListener("click", () => setEditTool("road_node"));
  container.querySelector("#navToolBezierBtn")?.addEventListener("click", () => {
    setEditTool("road_bezier");
    if (editTool === "road_bezier") {
      notify("贝塞尔曲线模式：依次点击两点连成曲线；点击已有曲线可拖拽 C1/C2 橙青控制柄弯折", "info");
    }
  });
  container.querySelector("#navToolKeepoutBtn")?.addEventListener("click", () => {
    setEditTool("zone_keepout");
    if (editTool === "zone_keepout") {
      notify("禁行区绘制：依次左键点选多边形顶点，双击或点击起点闭合保存", "info");
    }
  });
  container.querySelector("#navToolSpeedBtn")?.addEventListener("click", () => {
    setEditTool("zone_speed");
    if (editTool === "zone_speed") {
      notify("限速区绘制 (0.30 m/s)：依次左键点选多边形顶点，双击或点击起点闭合保存", "info");
    }
  });

  async function saveCurrentRoadNetwork({ quiet = false } = {}) {
    if (!activeMap?.id) return;
    try {
      const res = await api.saveRoadNetwork(activeMap.id, roadNetwork);
      if (res?.road_network) roadNetwork = res.road_network;
      updateRobustNavSummaryUi();
      updateEditBarUi();
      if (!quiet) {
        const msg = `已保存路网 (${roadNetwork.nodes.length} 节点 / ${roadNetwork.edges.length} 路段)`;
        announceToolbar(msg);
        notify(msg, "success");
      }
    } catch (err) {
      notify(`保存路网失败: ${err.message}`, "error");
    }
  }

  async function saveCurrentZones({ quiet = false } = {}) {
    if (!activeMap?.id) return;
    try {
      const res = await api.saveNavZones(activeMap.id, navZones);
      if (Array.isArray(res?.zones)) navZones = res.zones;
      updateRobustNavSummaryUi();
      updateEditBarUi();
      if (!quiet) {
        const msg = `已保存电子围栏 (${navZones.length} 处)`;
        announceToolbar(msg);
        notify(msg, "success");
      }
    } catch (err) {
      notify(`保存电子围栏失败: ${err.message}`, "error");
    }
  }

  container.querySelector("#navSaveRoadBtn")?.addEventListener("click", () => saveCurrentRoadNetwork());

  container.querySelector("#navLoadPresetBtn")?.addEventListener("click", async () => {
    if (!activeMap?.id) return;
    try {
      const res = await api.loadRoadNetworkPreset(activeMap.id);
      if (res?.road_network) {
        roadNetwork = res.road_network;
        roadAudit = null;
        selectedEdgeIdx = -1;
        selectedRoadNodeId = null;
        updateRobustNavSummaryUi();
        updateEditBarUi();
        drawMap();
        const msg = `已载入 ${res.source || "预置路网"}：${roadNetwork.nodes.length} 节点 / ${roadNetwork.edges.length} 路段`;
        announceToolbar(msg);
        notify(msg, "success");
      }
    } catch (err) {
      notify(`载入预置路网失败: ${err.message}`, "error");
    }
  });

  container.querySelector("#navAuditRoadBtn")?.addEventListener("click", async () => {
    if (!activeMap?.id) return;
    if (!roadNetwork?.edges?.length) {
      notify("当前地图尚无路网路段，请先点击「载入3D骨架」或用「贝塞尔曲线」绘制", "info");
      return;
    }
    try {
      const res = await api.auditRoadNetwork(activeMap.id, {
        ...roadNetwork,
        zones: navZones,
        warn_clearance_m: 0.50,
      });
      roadAudit = res;
      updateRobustNavSummaryUi();
      drawMap();
      syncAnimLoop();
      const g = res.grazing_edges || 0;
      const msg = g > 0
        ? `擦墙体检发现 ${g} 段高风险路段 (<0.50m 已标红)，可点击「走廊居中吸附」一键修正`
        : `全网 ${res.edges?.length || 0} 条路段体检通过，最小壁距均 ≥ 0.50m`;
      announceToolbar(msg);
      notify(msg, g > 0 ? "error" : "success");
    } catch (err) {
      notify(`擦墙体检失败: ${err.message}`, "error");
    }
  });

  container.querySelector("#navAutoCenterBtn")?.addEventListener("click", async () => {
    if (!activeMap?.id) return;
    if (!roadNetwork?.edges?.length) {
      notify("当前地图尚无路网路段，请先载入或绘制路网", "info");
      return;
    }
    try {
      const res = await api.autoCenterRoadNetwork(activeMap.id, {
        ...roadNetwork,
        zones: navZones,
        target_clearance_m: 0.85,
        persist: true,
      });
      if (res?.road_network) roadNetwork = res.road_network;
      if (res?.audit) roadAudit = res.audit;
      updateRobustNavSummaryUi();
      updateEditBarUi();
      drawMap();
      const adj = res.adjusted_edges || 0;
      const rem = roadAudit?.grazing_edges || 0;
      const msg = `走廊居中吸附完成：已沿 ESDF 中轴修正 ${adj} 条曲线，剩余擦墙路段 ${rem} 条`;
      announceToolbar(msg);
      notify(msg, "success");
    } catch (err) {
      notify(`走廊居中吸附失败: ${err.message}`, "error");
    }
  });

  container.querySelector("#navClearZonesBtn")?.addEventListener("click", async () => {
    navZones = [];
    draftZonePoly = [];
    roadAudit = null;
    await saveCurrentZones({ quiet: true });
    drawMap();
    announceToolbar("已清空全部电子围栏");
    notify("已清空当前地图全部禁行区与限速区", "info");
  });

  container.querySelector("#navExportYamlBtn")?.addEventListener("click", async () => {
    if (!activeMap?.id) return;
    try {
      const res = await api.exportRobustNavYaml(activeMap.id);
      const bundle = `# === road_network.yaml (${activeMap.id}) ===\n${res.road_network_yaml || ""}\n# === zones.yaml (${activeMap.id}) ===\n${res.zones_yaml || ""}`;
      const blob = new Blob([bundle], { type: "text/yaml;charset=utf-8" });
      const url = URL.createObjectURL(blob);
      const a = document.createElement("a");
      a.href = url;
      a.download = `${activeMap.id}_robust_nav_p0_p1.yaml`;
      a.click();
      setTimeout(() => URL.revokeObjectURL(url), 1000);
      announceToolbar("已导出 C++ 兼容路网与电子围栏 YAML");
      notify(`已导出 C++ robust_nav 兼容配置 (${activeMap.id}_robust_nav_p0_p1.yaml)`, "success");
    } catch (err) {
      notify(`导出 YAML 失败: ${err.message}`, "error");
    }
  });

  const TECH_PRESET_MAP = {
    baseline_v1_0: { key: "baseline_v1.0", s1: false, s2: false, s3: false, s4a: false, s4b: false, label: "v1.0 基线对照", cls: "badge-idle" },
    recommended_v1_1: { key: "recommended_v1.1", s1: true, s2: false, s3: true, s4a: true, s4b: false, label: "v1.1 推荐 (S1+S3+S4A)", cls: "badge-passed" },
    agile_all4_v1_1: { key: "agile_all4_v1.1", s1: true, s2: true, s3: true, s4a: true, s4b: true, label: "v1.1 全开 (S1~S4)", cls: "badge-info" },
  };
  const presetFromKey = (k) => Object.values(TECH_PRESET_MAP).find((p) => p.key === k) || null;
  const detectPresetFromChecks = () => {
    const s1 = Boolean(container.querySelector("#navStage1Chk")?.checked);
    const s2 = Boolean(container.querySelector("#navStage2Chk")?.checked);
    const s3 = Boolean(container.querySelector("#navStage3Chk")?.checked);
    const s4a = Boolean(container.querySelector("#navStage4aChk")?.checked);
    const s4b = Boolean(container.querySelector("#navStage4bChk")?.checked);
    const hit = Object.values(TECH_PRESET_MAP).find((p) => p.s1 === s1 && p.s2 === s2 && p.s3 === s3 && p.s4a === s4a && p.s4b === s4b);
    return hit ? hit.key : "custom";
  };
  const updateTechPresetBadge = (presetKey, rogCells = 0, rogMs = 0) => {
    const badge = container.querySelector("#navTechPresetBadge");
    if (!badge) return;
    const hit = presetFromKey(presetKey);
    const baseText = hit ? hit.label : "自定义阶段组合";
    const rogSuffix = rogCells > 0 ? ` · ROG ${rogCells}格/${Number(rogMs || 0).toFixed(1)}ms` : "";
    badge.textContent = `${baseText}${rogSuffix}`;
    badge.className = `badge ${hit ? hit.cls : "badge-warn"}`;
  };
  const applyTechPresetToControls = (presetKey) => {
    const hit = presetFromKey(presetKey);
    if (!hit) return;
    const s1El = container.querySelector("#navStage1Chk");
    const s2El = container.querySelector("#navStage2Chk");
    const s3El = container.querySelector("#navStage3Chk");
    const s4aEl = container.querySelector("#navStage4aChk");
    const s4bEl = container.querySelector("#navStage4bChk");
    if (s1El) s1El.checked = hit.s1;
    if (s2El) s2El.checked = hit.s2;
    if (s3El) s3El.checked = hit.s3;
    if (s4aEl) s4aEl.checked = hit.s4a;
    if (s4bEl) s4bEl.checked = hit.s4b;
    updateTechPresetBadge(hit.key);
  };
  container.querySelector("#navTechPresetSelect")?.addEventListener("change", (ev) => {
    const v = ev.target?.value || "recommended_v1.1";
    if (v !== "custom") applyTechPresetToControls(v);
    else updateTechPresetBadge("custom");
  });
  ["#navStage1Chk", "#navStage2Chk", "#navStage3Chk", "#navStage4aChk", "#navStage4bChk"].forEach((sel) => {
    container.querySelector(sel)?.addEventListener("change", () => {
      const detected = detectPresetFromChecks();
      const selEl = container.querySelector("#navTechPresetSelect");
      if (selEl) selEl.value = detected;
      updateTechPresetBadge(detected);
    });
  });

  container.querySelector("#navApplyRobustCfgBtn")?.addEventListener("click", async () => {
    const controller_type = container.querySelector("#navRobustCtrlSelect")?.value || "mppi";
    const routing_mode = container.querySelector("#navRobustRouteSelect")?.value || "ROADMAP_HYBRID";
    const predictive_dynamic_cbf = Boolean(container.querySelector("#navRobustCbfChk")?.checked);
    const recovery_enabled = Boolean(container.querySelector("#navRobustRecChk")?.checked);
    const enhancement_preset = container.querySelector("#navTechPresetSelect")?.value || detectPresetFromChecks();
    const stage1_quad_esdf = Boolean(container.querySelector("#navStage1Chk")?.checked);
    const stage2_lookahead_mpc = Boolean(container.querySelector("#navStage2Chk")?.checked);
    const stage3_rog_frontend = Boolean(container.querySelector("#navStage3Chk")?.checked);
    const stage4a_adaptive_wheel = Boolean(container.querySelector("#navStage4aChk")?.checked);
    const stage4b_subscan_batch = Boolean(container.querySelector("#navStage4bChk")?.checked);
    try {
      const resp = await api.setRobustNavConfig({
        controller_type,
        routing_mode,
        predictive_dynamic_cbf,
        recovery_enabled,
        enhancement_preset,
        stage1_quad_esdf,
        stage2_lookahead_mpc,
        stage3_rog_frontend,
        stage4a_adaptive_wheel,
        stage4b_subscan_batch,
        subscan_batch_count: stage4b_subscan_batch ? 4 : 1,
      });
      const resolved = resp?.enhancement_preset || enhancement_preset;
      const selEl = container.querySelector("#navTechPresetSelect");
      if (selEl) selEl.value = resolved;
      updateTechPresetBadge(resolved);
      notify(`已下发实机导航参数: ${controller_type.toUpperCase()} · ${routing_mode} · ${resolved}`, "success");
    } catch (err) {
      notify(`下发导航参数被拒: ${err.message}`, "error");
    }
  });

  container.querySelector("#navSyncRobustAssetsBtn")?.addEventListener("click", async () => {
    if (!activeMap?.id) return;
    try {
      const res = await api.syncRobustNavAssetsToRobot(activeMap.id);
      if (res?.ok) {
        notify(`已将 ${activeMap.id} 路网与电子围栏 YAML 热下发至真机`, "success");
      } else {
        notify(res?.message || "当前连接器暂不支持在线热下发路网/围栏（Mock 模式可点「导出 YAML」）", "info");
      }
    } catch (err) {
      notify(`下发路网/围栏被拒: ${err.message}`, "error");
    }
  });

  container.querySelector("#navClearCostmapBtn")?.addEventListener("click", async () => {
    try {
      const res = await api.clearGlobalCostmap();
      if (res?.ok) {
        notify(res.message || "全局代价地图已清空", "success");
      } else {
        notify(res?.message || "当前连接器不支持清空代价地图", "info");
      }
    } catch (err) {
      notify(`清空代价地图被拒: ${err.message}`, "error");
    }
  });

  container.querySelector("#navRunRobustSimBtn")?.addEventListener("click", async () => {
    if (!activeMap?.id) return;
    const btn = container.querySelector("#navRunRobustSimBtn");
    const controller_type = container.querySelector("#navRobustCtrlSelect")?.value || "mppi";
    const routing_mode = container.querySelector("#navRobustRouteSelect")?.value || "ROADMAP_HYBRID";
    const predictive_cbf = Boolean(container.querySelector("#navRobustCbfChk")?.checked);
    try {
      if (btn) btn.disabled = true;
      // Ensure we have a curve preset if road network is empty in hybrid/strict mode
      if ((!roadNetwork?.edges?.length) && routing_mode !== "FREE_SPACE") {
        const pre = await api.loadRoadNetworkPreset(activeMap.id);
        if (pre?.road_network) roadNetwork = pre.road_network;
        updateRobustNavSummaryUi();
        updateEditBarUi();
      }
      const res = await api.runRobustNavSim({
        map_id: activeMap.id,
        start_x: latestRobotPose.x,
        start_y: latestRobotPose.y,
        goal_x: goalPose ? goalPose.x : latestRobotPose.x + 6.0,
        goal_y: goalPose ? goalPose.y : latestRobotPose.y,
        controller_type,
        routing_mode,
        predictive_cbf,
        with_oncoming_pedestrian: true,
        road_network: roadNetwork,
        zones: navZones,
      });
      simPreview = res;
      const kpiEl = container.querySelector("#navRobustSimKpi");
      const clrBtn = container.querySelector("#navClearRobustSimBtn");
      if (clrBtn) clrBtn.hidden = false;
      if (kpiEl && res.metrics) {
        const m = res.metrics;
        const slowTxt = m.max_speed_in_slow_zone_mps != null ? `${m.max_speed_in_slow_zone_mps.toFixed(2)} m/s` : "未经过限速区";
        kpiEl.hidden = false;
        kpiEl.innerHTML = `
          <div class="robust-kpi-cell"><div class="k-label">闭环仿真状态</div><div class="k-val ${res.reached ? "ok" : "warn"}">${res.reached ? "到达目标 ✓" : "运行完成"} (${m.steps} 步)</div></div>
          <div class="robust-kpi-cell"><div class="k-label">迎面行人最小避让距</div><div class="k-val ${m.min_dynamic_clearance_m >= 0.7 ? "ok" : "bad"}">${m.min_dynamic_clearance_m.toFixed(2)} m</div></div>
          <div class="robust-kpi-cell"><div class="k-label">禁行区侵入次数</div><div class="k-val ${m.keepout_intrusions === 0 ? "ok" : "bad"}">${m.keepout_intrusions} 次</div></div>
          <div class="robust-kpi-cell"><div class="k-label">限速区峰值 / 曲线 RMSE</div><div class="k-val">${slowTxt} · ${m.curve_rmse_cm.toFixed(1)}cm</div></div>
        `;
      }
      syncAnimLoop();
      drawMap();
      notify(`P0+P1 闭环预演完成：最小行人距 ${res.metrics.min_dynamic_clearance_m.toFixed(2)}m · 禁行侵入 ${res.metrics.keepout_intrusions} 次`, "success");
    } catch (err) {
      notify(`闭环仿真预演失败: ${err.message}`, "error");
    } finally {
      if (btn) btn.disabled = false;
    }
  });

  container.querySelector("#navClearRobustSimBtn")?.addEventListener("click", () => {
    simPreview = null;
    const kpiEl = container.querySelector("#navRobustSimKpi");
    const clrBtn = container.querySelector("#navClearRobustSimBtn");
    if (kpiEl) kpiEl.hidden = true;
    if (clrBtn) clrBtn.hidden = true;
    drawMap();
  });

  container.querySelector("#navSmartDenoiseBtn")?.addEventListener("click", () => {
    mapEdits.denoiseLevel = mapEdits.denoiseLevel >= 2 ? 1 : 2;
    rebuildMapFromEdits({ toastStats: true });
    persistMapEdits();
  });
  container.querySelector("#navUndoEditBtn")?.addEventListener("click", () => {
    const undoEl = container.querySelector("#navUndoEditBtn");
    if (undoEl && undoEl.getAttribute("aria-disabled") === "true") return;
    const lastKind = editHistory.pop();
    if (lastKind === "wall" && mapEdits.virtualWalls.length) {
      mapEdits.virtualWalls.pop();
      notify("已撤销最近一道虚拟墙", "info");
    } else if (lastKind === "erase" && mapEdits.eraseStrokes.length) {
      mapEdits.eraseStrokes.pop();
      notify("已撤销最近一次擦除杂点", "info");
    } else if (mapEdits.virtualWalls.length) {
      mapEdits.virtualWalls.pop();
    } else if (mapEdits.eraseStrokes.length) {
      mapEdits.eraseStrokes.pop();
    } else {
      return;
    }
    rebuildMapFromEdits();
    persistMapEdits();
  });
  container.querySelector("#navExportNav2Btn")?.addEventListener("click", () => exportNav2Png());
  container.querySelector("#navResetEditsBtn")?.addEventListener("click", async () => {
    mapEdits = { denoiseLevel: 1, virtualWalls: [], eraseStrokes: [] };
    editHistory = [];
    draftWall = null;
    activeEraseStroke = null;
    rebuildMapFromEdits();
    if (activeMap?.id) {
      try {
        await api.resetMapEdits(activeMap.id);
      } catch (err) {
        console.warn("Reset map edits failed:", err);
      }
    }
    notify("已清空全部虚拟墙与擦除记录，恢复原始建图", "info");
  });

  const gridBtn = container.querySelector("#navMapGridBtn");
  gridBtn?.addEventListener("click", () => {
    mapGridEnabled = !mapGridEnabled;
    gridBtn.setAttribute("aria-pressed", mapGridEnabled ? "true" : "false");
    gridBtn.classList.toggle("active", mapGridEnabled);
    drawMap();
  });
  const themeBtn = container.querySelector("#navMapThemeBtn");
  themeBtn?.addEventListener("click", () => {
    mapLightTheme = !mapLightTheme;
    themeBtn.textContent = mapLightTheme ? "暗底" : "亮底";
    themeBtn.setAttribute("aria-pressed", mapLightTheme ? "true" : "false");
    themeBtn.classList.toggle("active", mapLightTheme);
    if (stageEl) stageEl.classList.toggle("nav-map-light", mapView === "occupancy2d" && mapLightTheme);
    drawMap();
  });

  // Coordinate transforms (all in logical 1:1 CSS pixel space)
  function worldToImage(wx, wy) {
    const ih = mapImage && mapImage.naturalHeight ? mapImage.naturalHeight : mapYaml.height;
    const px = (wx - mapYaml.origin[0]) / mapYaml.resolution;
    const py = ih - (wy - mapYaml.origin[1]) / mapYaml.resolution;
    return { px, py };
  }

  function imageToWorld(px, py) {
    const ih = mapImage && mapImage.naturalHeight ? mapImage.naturalHeight : mapYaml.height;
    const wx = mapYaml.origin[0] + px * mapYaml.resolution;
    const wy = mapYaml.origin[1] + (ih - py) * mapYaml.resolution;
    return { wx, wy };
  }

  function canvasToImage(cx, cy) {
    return { px: (cx - offsetX) / scale, py: (cy - offsetY) / scale };
  }

  function imageToCanvas(px, py) {
    return { cx: offsetX + px * scale, cy: offsetY + py * scale };
  }

  function worldToCanvas(wx, wy) {
    const { px, py } = worldToImage(wx, wy);
    return imageToCanvas(px, py);
  }

  function pickNiceMetricStep(pxPerMeter, minPx = 56) {
    const candidates = [0.25, 0.5, 1, 2, 5, 10, 20, 50];
    for (const c of candidates) {
      if (c * pxPerMeter >= minPx) return c;
    }
    return 50;
  }

  function drawRoundedRect(c, x, y, w, h, r) {
    c.beginPath();
    if (typeof c.roundRect === "function") {
      c.roundRect(x, y, w, h, r);
    } else {
      c.rect(x, y, w, h);
    }
  }

  // Drawing & Real-Time Tactical Overlays
  let latestRobotPose = { x: 0, y: 0, yaw: 0 };
  let plannedPath = [];

  function updateRouteBanner() {
    const banner = container.querySelector("#navRouteBanner");
    if (!banner) return;
    const is3d = mapView === "cloud3d";
    const activeRoute = is3d
      ? (cloudRoute || (goalPose && previewRoute ? previewRoute : null))
      : (cloudWaypoints.length > 1 && cloudRoute ? cloudRoute : previewRoute);
    if (!goalPose || !activeRoute) {
      banner.hidden = true;
      banner.classList.remove("is-blocked");
      return;
    }
    banner.hidden = false;
    if (activeRoute.ok) {
      banner.classList.remove("is-blocked");
      const hasBackend = plannedPath && plannedPath.length > 1;
      const isCloudMulti = activeRoute.source === "pointcloud_3d_astar";
      const modeLabel = hasBackend
        ? (latestPathSource === "nav2_plan" ? "Nav2 /plan 实时路径" : isCloudMulti ? "3D 点云导航执行" : "A* 避障执行路径")
        : (isCloudMulti
            ? (cloudWaypoints.length > 1 ? `3D 点云规划 · ${cloudWaypoints.length} 航点` : "3D 点云避障规划")
            : "前端 A* 避障预览");
      const vwNote = mapEdits.virtualWalls.length > 0 ? `<span class="nrp-sep"> · </span><span>含 ${mapEdits.virtualWalls.length} 道虚拟墙</span>` : "";
      const clrVal = Number(activeRoute.minClearanceM || 0);
      const clrCls = clrVal < 0.34 ? "nrp-clr-tight" : clrVal >= 0.5 ? "nrp-clr-safe" : "";
      banner.innerHTML = `<span class="nrp-dot"></span><span>${modeLabel} </span><strong>${activeRoute.lengthM.toFixed(1)} m</strong><span class="nrp-sep"> · </span><span>预计 ${Math.max(1, Math.round(activeRoute.etaS))} s</span><span class="nrp-sep"> · </span><span>最小壁距 <strong class="${clrCls}">${clrVal.toFixed(2)} m</strong></span>${vwNote}`;
    } else {
      banner.classList.add("is-blocked");
      const legHint = activeRoute.failedLegIndex >= 0 ? `（第 ${activeRoute.failedLegIndex + 1} 段）` : "";
      const msg = activeRoute.reason === "goal_in_obstacle"
        ? `目标位于障碍物/虚拟墙内${legHint} · 请选择安全可通行区域`
        : (mapEdits.virtualWalls.length > 0
            ? `通道已被虚拟墙/障碍物阻断${legHint} · 当前目标不可达`
            : `目标暂不可达${legHint}（通道被阻断或超出已建图区域）`);
      banner.innerHTML = `<span class="nrp-dot"></span><span>${msg}</span>`;
    }
  }

  function recomputePreviewRoute(force = false) {
    if (!goalPose || !styledMapCache.grid) {
      previewRoute = null;
      lastRouteKey = null;
      updateRouteBanner();
      return;
    }
    const rImg = worldToImage(latestRobotPose.x, latestRobotPose.y);
    const gImg = worldToImage(goalPose.x, goalPose.y);
    const key = `${styledMapCache.key}|${Math.round(rImg.px / 3)},${Math.round(rImg.py / 3)}->${Math.round(gImg.px)},${Math.round(gImg.py)}`;
    if (!force && key === lastRouteKey && previewRoute) return;
    lastRouteKey = key;

    const res = planGridPathAStar(styledMapCache.grid, rImg.px, rImg.py, gImg.px, gImg.py, {
      robotRadiusM: 0.24,
      safeClearM: 0.52,
      maxExpanded: 70000,
    });
    if (res.ok) {
      const pointsWorld = res.pointsPx.map(([px, py]) => {
        const w = imageToWorld(px, py);
        return [w.wx, w.wy];
      });
      previewRoute = {
        ok: true,
        pointsWorld,
        lengthM: res.lengthM,
        minClearanceM: res.minClearanceM,
        etaS: res.lengthM / 0.55,
      };
    } else {
      previewRoute = {
        ok: false,
        reason: res.reason,
        pointsWorld: [],
        lengthM: 0,
        minClearanceM: 0,
        etaS: 0,
      };
    }
    updateRouteBanner();
    syncAnimLoop();
  }

  function getCachedLidarRays(grid) {
    if (!grid) return [];
    const rImg = worldToImage(latestRobotPose.x, latestRobotPose.y);
    const key = `${styledMapCache.key}|${Math.round(rImg.px * 2)},${Math.round(rImg.py * 2)},${Math.round(latestRobotPose.yaw * 40)}`;
    if (lidarCache.key === key) return lidarCache.rays;
    const rays = castLidarScan(grid, rImg.px, rImg.py, latestRobotPose.yaw, {
      rays: 120,
      maxRangeM: 12.0,
    });
    lidarCache = { key, rays };
    return rays;
  }

  function stopAnimLoop() {
    if (animRafId !== null) {
      cancelAnimationFrame(animRafId);
      animRafId = null;
    }
  }

  function shouldAnimate2d() {
    if (!mapSupported || mapView !== "occupancy2d" || document.hidden || stageSkipped) return false;
    if (!container.classList.contains("active")) return false;
    return (
      lidarEnabled ||
      (plannedPath && plannedPath.length > 1) ||
      !!(previewRoute && previewRoute.ok) ||
      !!goalPose ||
      !!simPreview ||
      liveMppiRollout.length > 1 ||
      (roadAudit?.grazing_edges || 0) > 0
    );
  }

  function animTick(ts) {
    if (!shouldAnimate2d()) {
      animRafId = null;
      return;
    }
    if (ts - lastAnimTs >= 42) {
      const dt = lastAnimTs ? Math.min(0.12, (ts - lastAnimTs) / 1000) : 0.042;
      lastAnimTs = ts;
      animPhase = (animPhase + dt) % 1000;
      drawMap();
    }
    animRafId = requestAnimationFrame(animTick);
  }

  function syncAnimLoop() {
    if (shouldAnimate2d()) {
      if (animRafId === null) {
        lastAnimTs = 0;
        animRafId = requestAnimationFrame(animTick);
      }
    } else {
      stopAnimLoop();
    }
  }

  function drawAnimatedRoute(points, { isActiveNav, isLight }) {
    if (!points || points.length < 2) return;
    const pts = points.map(([wx, wy]) => worldToCanvas(wx, wy));

    ctx.save();
    ctx.lineCap = "round";
    ctx.lineJoin = "round";

    // Soft outer halo glow
    ctx.strokeStyle = isActiveNav
      ? (isLight ? "rgba(13, 148, 136, 0.22)" : "rgba(45, 212, 191, 0.24)")
      : (isLight ? "rgba(2, 132, 199, 0.20)" : "rgba(56, 189, 248, 0.24)");
    ctx.lineWidth = 9;
    ctx.beginPath();
    ctx.moveTo(pts[0].cx, pts[0].cy);
    for (let i = 1; i < pts.length; i++) ctx.lineTo(pts[i].cx, pts[i].cy);
    ctx.stroke();

    // Base continuous ribbon
    ctx.strokeStyle = isActiveNav
      ? (isLight ? "rgba(13, 148, 136, 0.45)" : "rgba(45, 212, 191, 0.45)")
      : (isLight ? "rgba(2, 132, 199, 0.36)" : "rgba(56, 189, 248, 0.40)");
    ctx.lineWidth = 3.2;
    ctx.stroke();

    // Marching luminous flow dashes
    ctx.strokeStyle = isActiveNav
      ? (isLight ? "#0d9488" : "#5eead4")
      : (isLight ? "#0284c7" : "#7dd3fc");
    ctx.lineWidth = 2.4;
    ctx.setLineDash([8, 8]);
    ctx.lineDashOffset = -(animPhase * 28);
    ctx.stroke();
    ctx.setLineDash([]);

    // Directional flow chevrons every ~46px along path
    let acc = (animPhase * 28) % 46;
    ctx.strokeStyle = isLight ? "#ffffff" : "#e0f2fe";
    ctx.lineWidth = 1.7;
    for (let i = 1; i < pts.length; i++) {
      const dx = pts[i].cx - pts[i - 1].cx;
      const dy = pts[i].cy - pts[i - 1].cy;
      const seg = Math.hypot(dx, dy);
      if (seg < 1e-3) continue;
      let d = 46 - acc;
      while (d <= seg) {
        const t = d / seg;
        const x = pts[i - 1].cx + dx * t;
        const y = pts[i - 1].cy + dy * t;
        const ang = Math.atan2(dy, dx);
        ctx.save();
        ctx.translate(x, y);
        ctx.rotate(ang);
        ctx.beginPath();
        ctx.moveTo(-4, -3.6);
        ctx.lineTo(2.4, 0);
        ctx.lineTo(-4, 3.6);
        ctx.stroke();
        ctx.restore();
        d += 46;
      }
      acc = (acc + seg) % 46;
    }
    ctx.restore();
  }

  function drawMap() {
    if (!ctx) return;
    ctx.save();
    ctx.setTransform(canvasDpr, 0, 0, canvasDpr, 0, 0);
    ctx.clearRect(0, 0, viewW, viewH);

    const isLight = mapLightTheme;
    const res = Number(mapYaml.resolution) || 0.05;
    const pxPerMeter = scale / res;

    // 1. Sleek Tactical Matte Backdrop (Deep Obsidian Slate default / Cool Matte Light)
    const bgGrad = ctx.createRadialGradient(
      viewW * 0.5, viewH * 0.46, Math.min(viewW, viewH) * 0.08,
      viewW * 0.5, viewH * 0.5, Math.max(viewW, viewH) * 0.78
    );
    if (isLight) {
      bgGrad.addColorStop(0, "#eff3f8");
      bgGrad.addColorStop(1, "#dfe6ef");
    } else {
      bgGrad.addColorStop(0, "#0f1a2d");
      bgGrad.addColorStop(0.65, "#09111f");
      bgGrad.addColorStop(1, "#050912");
    }
    ctx.fillStyle = bgGrad;
    ctx.fillRect(0, 0, viewW, viewH);

    // 2. Optional True-World Metric Grid (toggleable via '网格')
    const majorStepM = pickNiceMetricStep(pxPerMeter, 72);
    const minorStepM = majorStepM / 2;
    const topLeftW = imageToWorld((0 - offsetX) / scale, (0 - offsetY) / scale);
    const botRightW = imageToWorld((viewW - offsetX) / scale, (viewH - offsetY) / scale);
    const minWx = Math.min(topLeftW.wx, botRightW.wx);
    const maxWx = Math.max(topLeftW.wx, botRightW.wx);
    const minWy = Math.min(topLeftW.wy, botRightW.wy);
    const maxWy = Math.max(topLeftW.wy, botRightW.wy);

    if (mapGridEnabled) {
      if (minorStepM * pxPerMeter >= 24) {
        ctx.strokeStyle = isLight ? "rgba(100, 116, 139, 0.10)" : "rgba(148, 163, 184, 0.055)";
        ctx.lineWidth = 1;
        ctx.beginPath();
        for (let wx = Math.floor(minWx / minorStepM) * minorStepM; wx <= maxWx; wx += minorStepM) {
          const cx = Math.round(worldToCanvas(wx, 0).cx) + 0.5;
          ctx.moveTo(cx, 0);
          ctx.lineTo(cx, viewH);
        }
        for (let wy = Math.floor(minWy / minorStepM) * minorStepM; wy <= maxWy; wy += minorStepM) {
          const cy = Math.round(worldToCanvas(0, wy).cy) + 0.5;
          ctx.moveTo(0, cy);
          ctx.lineTo(viewW, cy);
        }
        ctx.stroke();
      }
      ctx.strokeStyle = isLight ? "rgba(100, 116, 139, 0.20)" : "rgba(148, 163, 184, 0.13)";
      ctx.lineWidth = 1;
      ctx.beginPath();
      for (let wx = Math.floor(minWx / majorStepM) * majorStepM; wx <= maxWx; wx += majorStepM) {
        const cx = Math.round(worldToCanvas(wx, 0).cx) + 0.5;
        ctx.moveTo(cx, 0);
        ctx.lineTo(cx, viewH);
      }
      for (let wy = Math.floor(minWy / majorStepM) * majorStepM; wy <= maxWy; wy += majorStepM) {
        const cy = Math.round(worldToCanvas(0, wy).cy) + 0.5;
        ctx.moveTo(0, cy);
        ctx.lineTo(viewW, cy);
      }
      ctx.stroke();
    }

    // 3. Three-Layer Architectural Floor + Real Nav2 EDT Costmap + 2.5D Extruded Walls
    let activeGrid = null;
    if (mapImage && mapImage.complete && mapImage.naturalWidth !== 0) {
      const styled = buildStyledMap(mapImage);
      activeGrid = styled?.grid || null;
      const layers = styled ? (isLight ? styled.light : styled.dark) : null;
      const drawW = mapImage.naturalWidth * scale;
      const drawH = mapImage.naturalHeight * scale;
      ctx.imageSmoothingEnabled = scale < 1.85;
      if (ctx.imageSmoothingEnabled) ctx.imageSmoothingQuality = "high";

      if (layers && layers.floor && layers.wall) {
        // Layer A: Elevated ambient-occlusion floor slab with soft shadow
        ctx.save();
        ctx.shadowColor = isLight ? "rgba(15, 23, 42, 0.12)" : "rgba(0, 0, 0, 0.62)";
        ctx.shadowBlur = isLight ? 16 : 24;
        ctx.shadowOffsetX = 0;
        ctx.shadowOffsetY = isLight ? 4 : 7;
        ctx.drawImage(layers.floor, offsetX, offsetY, drawW, drawH);
        ctx.restore();

        // Layer B: Real Nav2 Obstacle Inflation & Clearance Costmap (toggleable)
        if (costmapEnabled && layers.costmap) {
          ctx.drawImage(layers.costmap, offsetX, offsetY, drawW, drawH);
        }

        // Layer C: 2.5D Extruded Architectural Walls
        ctx.drawImage(layers.wall, offsetX, offsetY, drawW, drawH);
      } else {
        ctx.drawImage(mapImage, offsetX, offsetY, drawW, drawH);
      }
    }

    // 4. Optional World-Meter Axis Ruler Ticks (only when metric grid is enabled)
    if (mapGridEnabled) {
      ctx.font = "500 10px ui-monospace, SFMono-Regular, Menlo, monospace";
      ctx.fillStyle = isLight ? "rgba(71, 85, 105, 0.72)" : "rgba(148, 163, 184, 0.58)";
      ctx.textAlign = "center";
      for (let wx = Math.floor(minWx / majorStepM) * majorStepM; wx <= maxWx; wx += majorStepM) {
        const cx = worldToCanvas(wx, 0).cx;
        if (cx > 260 && cx < viewW - 155) {
          const label = Math.abs(wx) < 1e-6 ? "0m" : `${Number(wx.toFixed(1))}m`;
          ctx.fillText(label, cx, viewH - 6);
        }
      }
      ctx.textAlign = "left";
      for (let wy = Math.floor(minWy / majorStepM) * majorStepM; wy <= maxWy; wy += majorStepM) {
        const cy = worldToCanvas(0, wy).cy;
        if (cy > 88 && cy < viewH - 44) {
          const label = Math.abs(wy) < 1e-6 ? "0m" : `${Number(wy.toFixed(1))}m`;
          ctx.fillText(label, 8, cy - 3);
        }
      }
    }

    // 5. Real-Time 360° Raycasted 2D LiDAR Scan + Forward Head Stereo Camera FOV Frustum
    const rC = worldToCanvas(latestRobotPose.x, latestRobotPose.y);
    const rAngle = -latestRobotPose.yaw;
    if (lidarEnabled && activeGrid) {
      const rays = getCachedLidarRays(activeGrid);
      if (rays.length > 4) {
        ctx.save();
        // 5a. Translucent 360° line-of-sight visibility polygon
        const maxVisR = Math.max(40, 12.0 * pxPerMeter);
        const visGrad = ctx.createRadialGradient(rC.cx, rC.cy, 4, rC.cx, rC.cy, maxVisR);
        if (isLight) {
          visGrad.addColorStop(0, "rgba(13, 148, 136, 0.14)");
          visGrad.addColorStop(0.55, "rgba(14, 165, 233, 0.06)");
          visGrad.addColorStop(1, "rgba(14, 165, 233, 0.0)");
        } else {
          visGrad.addColorStop(0, "rgba(45, 212, 191, 0.16)");
          visGrad.addColorStop(0.55, "rgba(56, 189, 248, 0.06)");
          visGrad.addColorStop(1, "rgba(56, 189, 248, 0.0)");
        }
        ctx.fillStyle = visGrad;
        ctx.beginPath();
        for (let i = 0; i < rays.length; i++) {
          const pt = imageToCanvas(rays[i].px, rays[i].py);
          if (i === 0) ctx.moveTo(pt.cx, pt.cy);
          else ctx.lineTo(pt.cx, pt.cy);
        }
        ctx.closePath();
        ctx.fill();

        // 5b. Forward Head Stereo Camera FOV Frustum (±42°, 4.4m range)
        const fovHalf = (42 * Math.PI) / 180;
        const fovMaxM = 4.4;
        const fovR = fovMaxM * pxPerMeter;
        const fovGrad = ctx.createRadialGradient(rC.cx, rC.cy, 6, rC.cx, rC.cy, Math.max(12, fovR));
        if (isLight) {
          fovGrad.addColorStop(0, "rgba(2, 132, 199, 0.22)");
          fovGrad.addColorStop(1, "rgba(2, 132, 199, 0.02)");
        } else {
          fovGrad.addColorStop(0, "rgba(56, 189, 248, 0.26)");
          fovGrad.addColorStop(1, "rgba(56, 189, 248, 0.02)");
        }
        ctx.fillStyle = fovGrad;
        ctx.beginPath();
        ctx.moveTo(rC.cx, rC.cy);
        const steps = 18;
        for (let s = 0; s <= steps; s++) {
          const rel = -fovHalf + (s / steps) * (fovHalf * 2);
          const idxRay = Math.round((((rel % (Math.PI * 2)) + Math.PI * 2) % (Math.PI * 2)) / (Math.PI * 2) * rays.length) % rays.length;
          const distM = Math.min(fovMaxM, rays[idxRay]?.distM ?? fovMaxM);
          const angCanvas = rAngle - rel;
          ctx.lineTo(rC.cx + Math.cos(angCanvas) * distM * pxPerMeter, rC.cy + Math.sin(angCanvas) * distM * pxPerMeter);
        }
        ctx.closePath();
        ctx.fill();

        // Crisp FOV boundary rays
        ctx.strokeStyle = isLight ? "rgba(2, 132, 199, 0.36)" : "rgba(125, 211, 252, 0.36)";
        ctx.lineWidth = 1;
        ctx.setLineDash([4, 4]);
        for (const side of [-fovHalf, fovHalf]) {
          const angCanvas = rAngle - side;
          ctx.beginPath();
          ctx.moveTo(rC.cx, rC.cy);
          ctx.lineTo(rC.cx + Math.cos(angCanvas) * fovR, rC.cy + Math.sin(angCanvas) * fovR);
          ctx.stroke();
        }
        ctx.setLineDash([]);

        // 5c. Subtle rotating LiDAR sweep highlight
        const sweepAngle = (animPhase * 1.45) % (Math.PI * 2);

        // 5d. Live Laser Hit Points on Real Walls
        for (let i = 0; i < rays.length; i++) {
          const ray = rays[i];
          if (!ray.hit) continue;
          const pt = imageToCanvas(ray.px, ray.py);
          let delta = Math.abs(((ray.relAngle - sweepAngle + Math.PI * 3) % (Math.PI * 2)) - Math.PI);
          const boost = Math.max(0, 1 - delta / 0.65);
          ctx.fillStyle = isLight
            ? `rgba(13, 148, 136, ${(0.55 + boost * 0.42).toFixed(2)})`
            : `rgba(45, 212, 191, ${(0.52 + boost * 0.46).toFixed(2)})`;
          ctx.beginPath();
          ctx.arc(pt.cx, pt.cy, 1.85 + boost * 1.1, 0, Math.PI * 2);
          ctx.fill();
        }
        ctx.restore();
      }
    }

    // 6. World Origin Triad (0, 0) — Subtle Red +X / Green +Y
    const origC = worldToCanvas(0, 0);
    const axisLen = 18;
    ctx.lineWidth = 1.6;
    ctx.strokeStyle = "rgba(239, 68, 68, 0.85)";
    ctx.beginPath();
    ctx.moveTo(origC.cx, origC.cy);
    ctx.lineTo(origC.cx + axisLen, origC.cy);
    ctx.stroke();
    ctx.strokeStyle = "rgba(34, 197, 94, 0.85)";
    ctx.beginPath();
    ctx.moveTo(origC.cx, origC.cy);
    ctx.lineTo(origC.cx, origC.cy - axisLen);
    ctx.stroke();
    ctx.fillStyle = isLight ? "#0f172a" : "#f8fafc";
    ctx.beginPath();
    ctx.arc(origC.cx, origC.cy, 2.2, 0, Math.PI * 2);
    ctx.fill();

    // 6b. Virtual Walls (Nav2 Keepout Hazard Laser Barriers — saved + live draft)
    const drawVirtualWall = (vw, isDraft = false) => {
      const p1 = worldToCanvas(vw.x1, vw.y1);
      const p2 = worldToCanvas(vw.x2, vw.y2);
      const lenM = Math.hypot(vw.x2 - vw.x1, vw.y2 - vw.y1);
      const pxThick = Math.max(3.4, (Number(vw.thickness_m) || 0.16) * pxPerMeter);

      ctx.save();
      ctx.lineCap = "round";
      // Crimson outer neon halo
      ctx.strokeStyle = isDraft ? "rgba(251, 191, 36, 0.36)" : "rgba(244, 63, 94, 0.36)";
      ctx.lineWidth = pxThick + 6;
      ctx.beginPath();
      ctx.moveTo(p1.cx, p1.cy);
      ctx.lineTo(p2.cx, p2.cy);
      ctx.stroke();

      // Solid Keepout barrier core
      ctx.strokeStyle = isLight ? "#e11d48" : "#fb7185";
      ctx.lineWidth = Math.max(2.8, pxThick * 0.8);
      if (isDraft) ctx.setLineDash([7, 5]);
      ctx.beginPath();
      ctx.moveTo(p1.cx, p1.cy);
      ctx.lineTo(p2.cx, p2.cy);
      ctx.stroke();

      // Amber diagonal hazard stripe overlay
      ctx.strokeStyle = "#fbbf24";
      ctx.lineWidth = Math.max(1.4, pxThick * 0.34);
      ctx.setLineDash([5, 7]);
      ctx.beginPath();
      ctx.moveTo(p1.cx, p1.cy);
      ctx.lineTo(p2.cx, p2.cy);
      ctx.stroke();
      ctx.setLineDash([]);

      // Endpoint anchor caps
      for (const pt of [p1, p2]) {
        ctx.fillStyle = "#f43f5e";
        ctx.beginPath();
        ctx.arc(pt.cx, pt.cy, 3.8, 0, Math.PI * 2);
        ctx.fill();
        ctx.strokeStyle = "#ffffff";
        ctx.lineWidth = 1.4;
        ctx.stroke();
      }

      // Compact label pill when editing or dragging
      if ((isDraft || editPanelOpen) && lenM >= 0.25) {
        const mx = (p1.cx + p2.cx) * 0.5;
        const my = (p1.cy + p2.cy) * 0.5 - 12;
        const tag = `${isDraft ? "新建虚拟墙" : "虚拟墙"} ${lenM.toFixed(2)}m`;
        ctx.font = "600 10px ui-monospace, SFMono-Regular, Menlo, monospace";
        const tw = ctx.measureText(tag).width + 12;
        drawRoundedRect(ctx, mx - tw / 2, my - 9, tw, 18, 5);
        ctx.fillStyle = isLight ? "rgba(255, 241, 242, 0.96)" : "rgba(45, 10, 22, 0.90)";
        ctx.fill();
        ctx.strokeStyle = "rgba(244, 63, 94, 0.68)";
        ctx.lineWidth = 1;
        ctx.stroke();
        ctx.fillStyle = isLight ? "#9f1239" : "#fecdd3";
        ctx.textAlign = "center";
        ctx.fillText(tag, mx, my + 3.5);
      }
      ctx.restore();
    };
    for (const vw of mapEdits.virtualWalls) drawVirtualWall(vw, false);
    if (draftWall) drawVirtualWall(draftWall, true);

    // 6c. Live Noise-Eraser Brush Trail & Physical Radius Reticle
    if (activeEraseStroke && activeEraseStroke.points.length > 0) {
      const brushPx = Math.max(6, (activeEraseStroke.radius_m || 0.35) * pxPerMeter);
      ctx.save();
      ctx.lineCap = "round";
      ctx.lineJoin = "round";
      ctx.strokeStyle = "rgba(52, 211, 153, 0.28)";
      ctx.lineWidth = brushPx * 2;
      ctx.beginPath();
      for (let i = 0; i < activeEraseStroke.points.length; i++) {
        const pt = worldToCanvas(activeEraseStroke.points[i][0], activeEraseStroke.points[i][1]);
        if (i === 0) ctx.moveTo(pt.cx, pt.cy);
        else ctx.lineTo(pt.cx, pt.cy);
      }
      ctx.stroke();
      ctx.restore();
    }
    if (editTool === "erase_noise" && hoverWorld) {
      const hC = worldToCanvas(hoverWorld.wx, hoverWorld.wy);
      const brushR = Math.max(6, 0.35 * pxPerMeter);
      ctx.save();
      ctx.fillStyle = "rgba(52, 211, 153, 0.16)";
      ctx.strokeStyle = "#34d399";
      ctx.lineWidth = 1.6;
      ctx.setLineDash([4, 3]);
      ctx.beginPath();
      ctx.arc(hC.cx, hC.cy, brushR, 0, Math.PI * 2);
      ctx.fill();
      ctx.stroke();
      ctx.setLineDash([]);
      ctx.restore();
    }

    // 6d. Robust-Nav P0 Semantic Zones (Keepout + Speed-Limit Polygons & Draft Polygon)
    const drawZonePolygon = (poly, type, label, isDraft = false) => {
      if (!poly || poly.length < 2) return;
      const isKeep = type === "keepout";
      const pts = poly.map(([wx, wy]) => worldToCanvas(wx, wy));
      ctx.save();
      ctx.beginPath();
      ctx.moveTo(pts[0].cx, pts[0].cy);
      for (let i = 1; i < pts.length; i++) ctx.lineTo(pts[i].cx, pts[i].cy);
      if (!isDraft && pts.length >= 3) {
        ctx.closePath();
        ctx.fillStyle = isKeep ? "rgba(239, 68, 68, 0.22)" : "rgba(245, 158, 11, 0.20)";
        ctx.fill();
      }
      ctx.strokeStyle = isKeep ? "#ef4444" : "#f59e0b";
      ctx.lineWidth = isDraft ? 2.2 : 1.8;
      ctx.setLineDash(isDraft ? [5, 4] : [7, 4]);
      ctx.stroke();
      ctx.setLineDash([]);
      if (isDraft) {
        for (const p of pts) {
          ctx.fillStyle = isKeep ? "#ef4444" : "#f59e0b";
          ctx.beginPath();
          ctx.arc(p.cx, p.cy, 4.2, 0, Math.PI * 2);
          ctx.fill();
        }
      } else if (label && pts.length >= 3) {
        const cx = pts.reduce((a, p) => a + p.cx, 0) / pts.length;
        const cy = pts.reduce((a, p) => a + p.cy, 0) / pts.length;
        ctx.font = "600 10px ui-sans-serif, system-ui, sans-serif";
        const tw = ctx.measureText(label).width + 12;
        drawRoundedRect(ctx, cx - tw / 2, cy - 9, tw, 18, 5);
        ctx.fillStyle = isKeep ? "rgba(69, 10, 10, 0.88)" : "rgba(69, 26, 3, 0.88)";
        ctx.fill();
        ctx.strokeStyle = isKeep ? "rgba(248, 113, 113, 0.72)" : "rgba(251, 191, 36, 0.72)";
        ctx.lineWidth = 1;
        ctx.stroke();
        ctx.fillStyle = isKeep ? "#fecaca" : "#fde68a";
        ctx.textAlign = "center";
        ctx.fillText(label, cx, cy + 3.5);
      }
      ctx.restore();
    };
    for (const z of navZones) {
      const zLbl = z.type === "keepout" ? `禁行: ${z.name || z.id}` : `限速 ${Number(z.max_speed_mps || 0.3).toFixed(2)}m/s`;
      drawZonePolygon(z.polygon, z.type, zLbl, false);
    }
    if (draftZonePoly.length > 0 && (editTool === "zone_keepout" || editTool === "zone_speed")) {
      const previewPoly = hoverWorld ? [...draftZonePoly, [hoverWorld.wx, hoverWorld.wy]] : draftZonePoly;
      drawZonePolygon(previewPoly, editTool === "zone_keepout" ? "keepout" : "speed_limit", "", true);
    }

    // 6e. Robust-Nav Straight & Cubic Bezier Road Network (+ Wall-Graze Audit & C1/C2 Control Handles)
    if (roadNetwork?.nodes?.length) {
      const nodeById = new Map(roadNetwork.nodes.map((n) => [n.id, n]));
      const auditByEdge = new Map((roadAudit?.edges || []).map((a) => [a.edge_index, a]));
      const denseSkeleton = roadNetwork.edges.length > 80;
      ctx.save();
      roadNetwork.edges.forEach((e, idx) => {
        const na = nodeById.get(e.from);
        const nb = nodeById.get(e.to);
        if (!na || !nb) return;
        const p0C = worldToCanvas(na.x, na.y);
        const p1C = worldToCanvas(nb.x, nb.y);
        const isBez = e.curve_type === "bezier" && Array.isArray(e.cp1) && Array.isArray(e.cp2);
        const aud = auditByEdge.get(idx);
        const grazing = Boolean(aud?.grazing);
        const isSel = idx === selectedEdgeIdx;

        ctx.beginPath();
        ctx.moveTo(p0C.cx, p0C.cy);
        if (isBez) {
          const c1C = worldToCanvas(e.cp1[0], e.cp1[1]);
          const c2C = worldToCanvas(e.cp2[0], e.cp2[1]);
          ctx.bezierCurveTo(c1C.cx, c1C.cy, c2C.cx, c2C.cy, p1C.cx, p1C.cy);
        } else {
          ctx.lineTo(p1C.cx, p1C.cy);
        }
        ctx.strokeStyle = grazing
          ? "#ef4444"
          : isSel
            ? "#f59e0b"
            : isBez
              ? (isLight ? "#059669" : "#34d399")
              : (isLight ? "#2563eb" : "#60a5fa");
        ctx.lineWidth = grazing ? 3.2 : isSel ? 3.4 : denseSkeleton ? 1.5 : 2.6;
        ctx.stroke();

        // Grazing worst-point warning marker
        if (grazing && Array.isArray(aud.worst_point)) {
          const wC = worldToCanvas(aud.worst_point[0], aud.worst_point[1]);
          ctx.fillStyle = "rgba(239, 68, 68, 0.28)";
          ctx.beginPath();
          ctx.arc(wC.cx, wC.cy, 7, 0, Math.PI * 2);
          ctx.fill();
          if (!denseSkeleton) {
            ctx.font = "700 9px ui-monospace, SFMono-Regular, Menlo, monospace";
            ctx.fillStyle = "#fca5a5";
            ctx.textAlign = "center";
            ctx.fillText(`${Number(aud.min_clearance_m).toFixed(2)}m!`, wC.cx, wC.cy - 9);
          }
        }

        // Draggable C1 / C2 Cubic Bezier tangent handles when selected
        if (isSel && isBez) {
          const c1C = worldToCanvas(e.cp1[0], e.cp1[1]);
          const c2C = worldToCanvas(e.cp2[0], e.cp2[1]);
          ctx.strokeStyle = "rgba(251, 191, 36, 0.72)";
          ctx.lineWidth = 1.2;
          ctx.setLineDash([4, 3]);
          ctx.beginPath();
          ctx.moveTo(p0C.cx, p0C.cy);
          ctx.lineTo(c1C.cx, c1C.cy);
          ctx.moveTo(p1C.cx, p1C.cy);
          ctx.lineTo(c2C.cx, c2C.cy);
          ctx.stroke();
          ctx.setLineDash([]);
          for (const [hC, col, tag] of [[c1C, "#f59e0b", "C1"], [c2C, "#38bdf8", "C2"]]) {
            ctx.fillStyle = col;
            ctx.beginPath();
            ctx.arc(hC.cx, hC.cy, 6.2, 0, Math.PI * 2);
            ctx.fill();
            ctx.strokeStyle = "#ffffff";
            ctx.lineWidth = 1.6;
            ctx.stroke();
            ctx.font = "700 9px ui-monospace, monospace";
            ctx.fillStyle = "#ffffff";
            ctx.textAlign = "center";
            ctx.fillText(tag, hC.cx, hC.cy - 9);
          }
        }
      });

      // Road nodes (compact dots for dense 3D skeletons, full numbered pins for editable networks)
      const nodeR = denseSkeleton ? 2.2 : 5.2;
      for (const n of roadNetwork.nodes) {
        const nC = worldToCanvas(n.x, n.y);
        const isPicked = n.id === selectedRoadNodeId;
        ctx.fillStyle = isPicked ? "#f59e0b" : "#10b981";
        ctx.beginPath();
        ctx.arc(nC.cx, nC.cy, isPicked ? 7 : nodeR, 0, Math.PI * 2);
        ctx.fill();
        if (!denseSkeleton) {
          ctx.strokeStyle = "#ffffff";
          ctx.lineWidth = 1.5;
          ctx.stroke();
          ctx.font = "700 9px ui-monospace, monospace";
          ctx.fillStyle = isLight ? "#064e3b" : "#d1fae5";
          ctx.textAlign = "center";
          ctx.fillText(`N${n.id}`, nC.cx, nC.cy - 8);
        }
      }
      ctx.restore();
    }

    // 6f. P0+P1 Read-Only Closed-Loop Simulation Trajectory Overlay
    if (simPreview?.trajectory?.length > 1) {
      const tPts = simPreview.trajectory.map(([wx, wy]) => worldToCanvas(wx, wy));
      ctx.save();
      ctx.strokeStyle = isLight ? "rgba(5, 150, 105, 0.30)" : "rgba(52, 211, 153, 0.30)";
      ctx.lineWidth = 7;
      ctx.lineCap = "round";
      ctx.lineJoin = "round";
      ctx.beginPath();
      ctx.moveTo(tPts[0].cx, tPts[0].cy);
      for (let i = 1; i < tPts.length; i++) ctx.lineTo(tPts[i].cx, tPts[i].cy);
      ctx.stroke();

      ctx.strokeStyle = isLight ? "#059669" : "#34d399";
      ctx.lineWidth = 2.6;
      ctx.beginPath();
      ctx.moveTo(tPts[0].cx, tPts[0].cy);
      for (let i = 1; i < tPts.length; i++) ctx.lineTo(tPts[i].cx, tPts[i].cy);
      ctx.stroke();
      ctx.restore();
    }

    // 6g. Live / Simulated MPPI-3D Rollout Fan (Violet) + CV-Tracked Dynamic Obstacles & Velocity Vectors
    const activeRollout = simPreview?.mppi_rollout?.length > 1 ? simPreview.mppi_rollout : liveMppiRollout;
    if (activeRollout && activeRollout.length > 1) {
      const mPts = activeRollout.map(([wx, wy]) => worldToCanvas(wx, wy));
      ctx.save();
      ctx.strokeStyle = "rgba(192, 132, 252, 0.34)";
      ctx.lineWidth = 7.5;
      ctx.lineCap = "round";
      ctx.beginPath();
      ctx.moveTo(mPts[0].cx, mPts[0].cy);
      for (let i = 1; i < mPts.length; i++) ctx.lineTo(mPts[i].cx, mPts[i].cy);
      ctx.stroke();

      ctx.strokeStyle = "#c084fc";
      ctx.lineWidth = 2.4;
      ctx.setLineDash([5, 4]);
      ctx.lineDashOffset = -(animPhase * 22);
      ctx.stroke();
      ctx.setLineDash([]);
      ctx.restore();
    }

    const activeDynObs = simPreview?.tracked_obstacles?.length ? simPreview.tracked_obstacles : liveTrackedObstacles;
    if (activeDynObs && activeDynObs.length > 0) {
      ctx.save();
      for (const ob of activeDynObs) {
        const oC = worldToCanvas(ob.x, ob.y);
        const rPx = Math.max(7, (Number(ob.radius_m) || 0.28) * pxPerMeter);
        ctx.fillStyle = "rgba(251, 146, 60, 0.28)";
        ctx.beginPath();
        ctx.arc(oC.cx, oC.cy, rPx + 4, 0, Math.PI * 2);
        ctx.fill();
        ctx.fillStyle = "#f97316";
        ctx.beginPath();
        ctx.arc(oC.cx, oC.cy, Math.max(4.5, rPx * 0.72), 0, Math.PI * 2);
        ctx.fill();
        ctx.strokeStyle = "#ffffff";
        ctx.lineWidth = 1.6;
        ctx.stroke();

        const spd = Math.hypot(ob.vx || 0, ob.vy || 0);
        if (spd > 0.08) {
          const tipC = worldToCanvas(ob.x + (ob.vx || 0) * 1.1, ob.y + (ob.vy || 0) * 1.1);
          const ang = Math.atan2(tipC.cy - oC.cy, tipC.cx - oC.cx);
          ctx.strokeStyle = "#fb923c";
          ctx.lineWidth = 2.4;
          ctx.beginPath();
          ctx.moveTo(oC.cx, oC.cy);
          ctx.lineTo(tipC.cx, tipC.cy);
          ctx.stroke();
          ctx.fillStyle = "#fb923c";
          ctx.beginPath();
          ctx.moveTo(tipC.cx, tipC.cy);
          ctx.lineTo(tipC.cx - 8 * Math.cos(ang - 0.45), tipC.cy - 8 * Math.sin(ang - 0.45));
          ctx.lineTo(tipC.cx - 8 * Math.cos(ang + 0.45), tipC.cy - 8 * Math.sin(ang + 0.45));
          ctx.closePath();
          ctx.fill();
          ctx.font = "700 9px ui-monospace, monospace";
          ctx.fillStyle = "#fed7aa";
          ctx.textAlign = "center";
          ctx.fillText(`行人 ${spd.toFixed(1)}m/s`, oC.cx, oC.cy - rPx - 6);
        }
      }
      ctx.restore();
    }

    // 7. Real Cost-Aware A* Preview Route (or 3D Point-Cloud Multi-Waypoint Route / Active Nav Path)
    const hasBackendPath = plannedPath && plannedPath.length > 1;
    if (hasBackendPath) {
      drawAnimatedRoute(plannedPath, { isActiveNav: true, isLight });
    } else if (cloudWaypoints.length > 1 && cloudRoute?.ok && cloudRoute.points2d.length > 1) {
      drawAnimatedRoute(cloudRoute.points2d, { isActiveNav: false, isLight });
    } else if (previewRoute && previewRoute.ok && previewRoute.pointsWorld.length > 1) {
      drawAnimatedRoute(previewRoute.pointsWorld, { isActiveNav: false, isLight });
    } else if (goalPose && previewRoute && !previewRoute.ok) {
      // Blocked / inside-obstacle warning chord
      const gC = worldToCanvas(goalPose.x, goalPose.y);
      ctx.save();
      ctx.strokeStyle = "rgba(244, 63, 94, 0.72)";
      ctx.lineWidth = 2;
      ctx.setLineDash([5, 5]);
      ctx.beginPath();
      ctx.moveTo(rC.cx, rC.cy);
      ctx.lineTo(gC.cx, gC.cy);
      ctx.stroke();
      ctx.restore();
    }

    // 7b. 3D Point-Cloud Planned Waypoints P1..Pn synced to 2D canvas
    if (cloudWaypoints.length > 1) {
      ctx.save();
      ctx.font = "700 10px ui-monospace, SFMono-Regular, Menlo, monospace";
      ctx.textAlign = "center";
      cloudWaypoints.forEach((wp, idx) => {
        if (idx === cloudWaypoints.length - 1) return; // final goal rendered by Goal Beacon
        const pC = worldToCanvas(wp.x, wp.y);
        ctx.fillStyle = "#7c3aed";
        ctx.beginPath();
        ctx.arc(pC.cx, pC.cy, 8.5, 0, Math.PI * 2);
        ctx.fill();
        ctx.strokeStyle = "#ffffff";
        ctx.lineWidth = 1.6;
        ctx.stroke();
        ctx.fillStyle = "#ffffff";
        ctx.fillText(wp.label || `P${idx + 1}`, pC.cx, pC.cy + 3.5);
      });
      ctx.restore();
    }

    // 8. Saved Waypoints (sleek glowing pins + glass pills)
    ctx.font = "600 11px ui-sans-serif, system-ui, -apple-system, sans-serif";
    ctx.textAlign = "left";
    for (const wp of waypoints) {
      const wC = worldToCanvas(wp.x, wp.y);
      ctx.fillStyle = "rgba(192, 132, 252, 0.22)";
      ctx.beginPath();
      ctx.arc(wC.cx, wC.cy, 9.5, 0, Math.PI * 2);
      ctx.fill();

      ctx.fillStyle = "#a855f7";
      ctx.beginPath();
      ctx.arc(wC.cx, wC.cy, 4.6, 0, Math.PI * 2);
      ctx.fill();
      ctx.strokeStyle = "#ffffff";
      ctx.lineWidth = 1.5;
      ctx.stroke();

      const tw = ctx.measureText(wp.name).width;
      const pillX = wC.cx + 13;
      const pillY = wC.cy - 10;
      const pillW = tw + 12;
      const pillH = 20;
      drawRoundedRect(ctx, pillX, pillY, pillW, pillH, 6);
      ctx.fillStyle = isLight ? "rgba(255, 255, 255, 0.92)" : "rgba(10, 17, 32, 0.86)";
      ctx.fill();
      ctx.strokeStyle = isLight ? "rgba(168, 85, 247, 0.45)" : "rgba(192, 132, 252, 0.50)";
      ctx.lineWidth = 1;
      ctx.stroke();
      ctx.fillStyle = isLight ? "#581c87" : "#f3e8ff";
      ctx.fillText(wp.name, pillX + 6, pillY + 13.5);
    }

    // 9. Goal Pose Target Beacon + Interactive Compass Heading Dial
    if (goalPose) {
      const gC = worldToCanvas(goalPose.x, goalPose.y);
      const angle = -goalPose.yaw;
      const blocked = previewRoute && !previewRoute.ok;
      const accent = blocked ? "#f43f5e" : "#f59e0b";
      const pulse = (Math.sin(animPhase * 4.2) + 1) * 0.5;

      // Pulsing acquisition halo
      ctx.fillStyle = blocked
        ? `rgba(244, 63, 94, ${(0.14 + pulse * 0.12).toFixed(2)})`
        : `rgba(245, 158, 11, ${(0.14 + pulse * 0.12).toFixed(2)})`;
      ctx.beginPath();
      ctx.arc(gC.cx, gC.cy, 15 + pulse * 4, 0, Math.PI * 2);
      ctx.fill();

      // Compass heading dial ring (expanded with degree ticks while dragging)
      const dialR = isDraggingGoal ? 26 : 13;
      ctx.save();
      ctx.strokeStyle = blocked ? "rgba(244, 63, 94, 0.78)" : "rgba(251, 191, 36, 0.78)";
      ctx.lineWidth = 1.4;
      if (isDraggingGoal) ctx.setLineDash([3, 3]);
      ctx.beginPath();
      ctx.arc(gC.cx, gC.cy, dialR, 0, Math.PI * 2);
      ctx.stroke();
      ctx.setLineDash([]);
      if (isDraggingGoal) {
        for (let k = 0; k < 8; k++) {
          const a = (k * Math.PI) / 4;
          ctx.beginPath();
          ctx.moveTo(gC.cx + Math.cos(a) * (dialR - 3), gC.cy + Math.sin(a) * (dialR - 3));
          ctx.lineTo(gC.cx + Math.cos(a) * (dialR + 3), gC.cy + Math.sin(a) * (dialR + 3));
          ctx.stroke();
        }
      }
      ctx.restore();

      const vecLen = isDraggingGoal ? 34 : 26;
      const tipX = gC.cx + Math.cos(angle) * vecLen;
      const tipY = gC.cy + Math.sin(angle) * vecLen;
      ctx.strokeStyle = accent;
      ctx.lineWidth = 2.6;
      ctx.lineCap = "round";
      ctx.beginPath();
      ctx.moveTo(gC.cx, gC.cy);
      ctx.lineTo(tipX, tipY);
      ctx.stroke();

      const headLen = 7.5;
      ctx.fillStyle = accent;
      ctx.beginPath();
      ctx.moveTo(tipX, tipY);
      ctx.lineTo(tipX - headLen * Math.cos(angle - 0.5), tipY - headLen * Math.sin(angle - 0.5));
      ctx.lineTo(tipX - headLen * Math.cos(angle + 0.5), tipY - headLen * Math.sin(angle + 0.5));
      ctx.closePath();
      ctx.fill();

      ctx.fillStyle = accent;
      ctx.beginPath();
      ctx.arc(gC.cx, gC.cy, 5.8, 0, Math.PI * 2);
      ctx.fill();
      ctx.strokeStyle = "#ffffff";
      ctx.lineWidth = 2;
      ctx.stroke();

      if (isDraggingGoal) {
        const deg = Math.round((goalPose.yaw * 180) / Math.PI);
        const label = `Yaw ${deg > 0 ? "+" : ""}${deg}°`;
        ctx.font = "600 10px ui-monospace, SFMono-Regular, Menlo, monospace";
        const lw = ctx.measureText(label).width + 12;
        drawRoundedRect(ctx, gC.cx - lw / 2, gC.cy - dialR - 24, lw, 18, 5);
        ctx.fillStyle = "rgba(9, 15, 28, 0.90)";
        ctx.fill();
        ctx.strokeStyle = "rgba(251, 191, 36, 0.65)";
        ctx.lineWidth = 1;
        ctx.stroke();
        ctx.fillStyle = "#fde68a";
        ctx.textAlign = "center";
        ctx.fillText(label, gC.cx, gC.cy - dialR - 11.5);
      }
    }

    // 10. True-Scale Robot Chassis Footprint (~0.68m diameter) + Directional Chevron
    const chassisR = Math.max(9.5, Math.min(34, 0.34 * pxPerMeter));
    const rPulse = (Math.sin(animPhase * 3.0) + 1) * 0.5;

    ctx.fillStyle = `rgba(45, 212, 191, ${(0.12 + rPulse * 0.10).toFixed(2)})`;
    ctx.beginPath();
    ctx.arc(rC.cx, rC.cy, chassisR + 4 + rPulse * 3, 0, Math.PI * 2);
    ctx.fill();

    ctx.fillStyle = isLight ? "rgba(13, 148, 136, 0.24)" : "rgba(20, 184, 166, 0.30)";
    ctx.beginPath();
    ctx.arc(rC.cx, rC.cy, chassisR, 0, Math.PI * 2);
    ctx.fill();
    ctx.strokeStyle = "#2dd4bf";
    ctx.lineWidth = 2;
    ctx.stroke();

    ctx.save();
    ctx.translate(rC.cx, rC.cy);
    ctx.rotate(rAngle);
    const arrowR = Math.max(8, chassisR * 0.86);
    ctx.fillStyle = "#14b8a6";
    ctx.strokeStyle = "#ffffff";
    ctx.lineWidth = 1.8;
    ctx.beginPath();
    ctx.moveTo(arrowR + 3, 0);
    ctx.lineTo(-arrowR * 0.65, -arrowR * 0.58);
    ctx.lineTo(-arrowR * 0.28, 0);
    ctx.lineTo(-arrowR * 0.65, arrowR * 0.58);
    ctx.closePath();
    ctx.fill();
    ctx.stroke();
    ctx.restore();

    // 11. Interactive 2-Point Metric Tape Measure Overlay
    const mA = measurePoints[0];
    const mB = measurePoints[1] || (measureMode && measurePoints.length === 1 ? measureHover : null);
    if (mA) {
      const pA = worldToCanvas(mA.wx, mA.wy);
      ctx.save();
      if (mB) {
        const pB = worldToCanvas(mB.wx, mB.wy);
        const dWx = mB.wx - mA.wx;
        const dWy = mB.wy - mA.wy;
        const distM = Math.hypot(dWx, dWy);
        const deg = Math.round((Math.atan2(dWy, dWx) * 180) / Math.PI);

        ctx.strokeStyle = isLight ? "rgba(217, 119, 6, 0.35)" : "rgba(251, 191, 36, 0.28)";
        ctx.lineWidth = 6;
        ctx.beginPath();
        ctx.moveTo(pA.cx, pA.cy);
        ctx.lineTo(pB.cx, pB.cy);
        ctx.stroke();

        ctx.strokeStyle = isLight ? "#d97706" : "#fbbf24";
        ctx.lineWidth = 2;
        ctx.setLineDash([6, 4]);
        ctx.beginPath();
        ctx.moveTo(pA.cx, pA.cy);
        ctx.lineTo(pB.cx, pB.cy);
        ctx.stroke();
        ctx.setLineDash([]);

        // Midpoint metric dimension pill
        const midX = (pA.cx + pB.cx) * 0.5;
        const midY = (pA.cy + pB.cy) * 0.5 - 14;
        const text = `${distM.toFixed(2)} m  (ΔX ${dWx >= 0 ? "+" : ""}${dWx.toFixed(1)} · ΔY ${dWy >= 0 ? "+" : ""}${dWy.toFixed(1)} · ${deg}°)`;
        ctx.font = "600 11px ui-monospace, SFMono-Regular, Menlo, monospace";
        const tw = ctx.measureText(text).width + 16;
        drawRoundedRect(ctx, midX - tw / 2, midY - 12, tw, 22, 6);
        ctx.fillStyle = isLight ? "rgba(255, 251, 235, 0.96)" : "rgba(15, 23, 42, 0.92)";
        ctx.fill();
        ctx.strokeStyle = isLight ? "rgba(217, 119, 6, 0.65)" : "rgba(251, 191, 36, 0.70)";
        ctx.lineWidth = 1.2;
        ctx.stroke();
        ctx.fillStyle = isLight ? "#92400e" : "#fde68a";
        ctx.textAlign = "center";
        ctx.fillText(text, midX, midY + 3);

        ctx.fillStyle = "#f59e0b";
        ctx.beginPath();
        ctx.arc(pB.cx, pB.cy, 4.8, 0, Math.PI * 2);
        ctx.fill();
        ctx.strokeStyle = "#ffffff";
        ctx.lineWidth = 1.6;
        ctx.stroke();
      }
      ctx.fillStyle = "#f59e0b";
      ctx.beginPath();
      ctx.arc(pA.cx, pA.cy, 4.8, 0, Math.PI * 2);
      ctx.fill();
      ctx.strokeStyle = "#ffffff";
      ctx.lineWidth = 1.6;
      ctx.stroke();
      ctx.restore();
    }

    // 12. Mini Compass Rose (N / +Y) + Dynamic CAD Metric Scale Bar (bottom-right)
    const scaleMeters = pickNiceMetricStep(pxPerMeter, 72);
    const barPx = Math.round(scaleMeters * pxPerMeter);
    const scaleBoxH = 26;
    if (barPx >= 36 && barPx <= viewW * 0.36) {
      const boxW = barPx + 22;
      const bx = viewW - boxW - 12;
      const by = viewH - scaleBoxH - 12;
      drawRoundedRect(ctx, bx, by, boxW, scaleBoxH, 7);
      ctx.fillStyle = isLight ? "rgba(255, 255, 255, 0.92)" : "rgba(9, 15, 28, 0.86)";
      ctx.fill();
      ctx.strokeStyle = isLight ? "rgba(148, 163, 184, 0.45)" : "rgba(148, 163, 184, 0.24)";
      ctx.lineWidth = 1;
      ctx.stroke();

      const x0 = bx + 11;
      const x1 = x0 + barPx;
      const yBar = by + 18;
      ctx.strokeStyle = isLight ? "#0f172a" : "#e2e8f0";
      ctx.lineWidth = 2;
      ctx.beginPath();
      ctx.moveTo(x0, yBar - 4);
      ctx.lineTo(x0, yBar);
      ctx.lineTo(x1, yBar);
      ctx.lineTo(x1, yBar - 4);
      ctx.stroke();

      ctx.font = "600 10px ui-monospace, SFMono-Regular, Menlo, monospace";
      ctx.fillStyle = isLight ? "#0f172a" : "#e2e8f0";
      ctx.textAlign = "center";
      ctx.fillText(`${scaleMeters} m`, (x0 + x1) * 0.5, by + 12);
    }

    // Mini Compass Badge right above scale bar
    const cmpX = viewW - 28;
    const cmpY = viewH - scaleBoxH - 36;
    ctx.save();
    ctx.beginPath();
    ctx.arc(cmpX, cmpY, 15, 0, Math.PI * 2);
    ctx.fillStyle = isLight ? "rgba(255, 255, 255, 0.90)" : "rgba(9, 15, 28, 0.84)";
    ctx.fill();
    ctx.strokeStyle = isLight ? "rgba(148, 163, 184, 0.45)" : "rgba(148, 163, 184, 0.24)";
    ctx.lineWidth = 1;
    ctx.stroke();
    // North (+Y) pointer
    ctx.fillStyle = "#ef4444";
    ctx.beginPath();
    ctx.moveTo(cmpX, cmpY - 10);
    ctx.lineTo(cmpX - 3.5, cmpY + 1);
    ctx.lineTo(cmpX + 3.5, cmpY + 1);
    ctx.closePath();
    ctx.fill();
    ctx.fillStyle = isLight ? "#94a3b8" : "#475569";
    ctx.beginPath();
    ctx.moveTo(cmpX, cmpY + 10);
    ctx.lineTo(cmpX - 3.5, cmpY + 1);
    ctx.lineTo(cmpX + 3.5, cmpY + 1);
    ctx.closePath();
    ctx.fill();
    ctx.font = "700 8px ui-monospace, SFMono-Regular, Menlo, monospace";
    ctx.fillStyle = isLight ? "#334155" : "#cbd5e1";
    ctx.textAlign = "center";
    ctx.fillText("+Y", cmpX, cmpY - 18);
    ctx.restore();

    ctx.restore();
  }

  function clientToCanvas(e) {
    const rect = canvas.getBoundingClientRect();
    const scaleX = rect.width > 0 ? viewW / rect.width : 1;
    const scaleY = rect.height > 0 ? viewH / rect.height : 1;
    return {
      cx: (e.clientX - rect.left) * scaleX,
      cy: (e.clientY - rect.top) * scaleY,
    };
  }

  function onMapMouseDown(e) {
    const { cx, cy } = clientToCanvas(e);
    if (e.button === 2 || e.shiftKey || e.altKey) {
      isPanning = true;
      panStartX = cx - offsetX;
      panStartY = cy - offsetY;
      return;
    }
    if (e.button === 0) {
      const { px, py } = canvasToImage(cx, cy);
      const { wx, wy } = imageToWorld(px, py);
      if (measureMode) {
        if (measurePoints.length === 0 || measurePoints.length >= 2) {
          measurePoints = [{ wx, wy }];
          measureHover = { wx, wy };
        } else {
          measurePoints = [measurePoints[0], { wx, wy }];
          measureHover = null;
        }
        drawMap();
        return;
      }
      if (editTool === "draw_wall") {
        draftWall = { x1: wx, y1: wy, x2: wx, y2: wy, thickness_m: 0.16 };
        drawMap();
        return;
      }
      if (editTool === "erase_noise") {
        activeEraseStroke = {
          id: `er-${Date.now().toString(36)}`,
          points: [[Math.round(wx * 100) / 100, Math.round(wy * 100) / 100]],
          radius_m: 0.35,
        };
        hoverWorld = { wx, wy };
        drawMap();
        return;
      }

      // Check draggable Cubic Bezier C1/C2 control handles first when an edge is selected
      if (editPanelOpen && selectedEdgeIdx >= 0 && roadNetwork.edges[selectedEdgeIdx]) {
        const selEdge = roadNetwork.edges[selectedEdgeIdx];
        if (selEdge.curve_type === "bezier" && Array.isArray(selEdge.cp1) && Array.isArray(selEdge.cp2)) {
          const c1C = worldToCanvas(selEdge.cp1[0], selEdge.cp1[1]);
          const c2C = worldToCanvas(selEdge.cp2[0], selEdge.cp2[1]);
          if (Math.hypot(cx - c1C.cx, cy - c1C.cy) <= 13) {
            draggingControlHandle = { edgeIdx: selectedEdgeIdx, which: "cp1" };
            return;
          }
          if (Math.hypot(cx - c2C.cx, cy - c2C.cy) <= 13) {
            draggingControlHandle = { edgeIdx: selectedEdgeIdx, which: "cp2" };
            return;
          }
        }
      }

      if (editTool === "road_node") {
        const nextId = roadNetwork.nodes.reduce((m, n) => Math.max(m, Number(n.id) || 0), 0) + 1;
        roadNetwork.nodes.push({
          id: nextId,
          name: `wp_${nextId}`,
          x: Math.round(wx * 1000) / 1000,
          y: Math.round(wy * 1000) / 1000,
          z: 0,
          yaw: 0,
          floor_id: Number(activeMap?.floor_id) || 1,
          node_type: "waypoint",
        });
        selectedRoadNodeId = nextId;
        roadAudit = null;
        updateRobustNavSummaryUi();
        updateEditBarUi();
        drawMap();
        saveCurrentRoadNetwork({ quiet: true });
        return;
      }

      if (editTool === "road_bezier") {
        const pickR = Math.max(0.55, 16 / Math.max(1, scale / (Number(mapYaml.resolution) || 0.05)));
        let hitNode = findNearestRoadNode(roadNetwork, wx, wy, pickR);
        if (!hitNode) {
          // If clicking on an existing edge (and not mid-chain), select it to show C1/C2 bend handles
          if (selectedRoadNodeId == null) {
            const hitEdge = findNearestRoadEdge(roadNetwork, wx, wy, pickR * 0.85);
            if (hitEdge >= 0) {
              selectedEdgeIdx = hitEdge;
              const edgeObj = roadNetwork.edges[hitEdge];
              if (edgeObj.curve_type !== "bezier") {
                const na = roadNetwork.nodes.find((n) => n.id === edgeObj.from);
                const nb = roadNetwork.nodes.find((n) => n.id === edgeObj.to);
                if (na && nb) {
                  const cps = makeSmoothControlPoints([na.x, na.y, na.z], [nb.x, nb.y, nb.z], 0.14);
                  edgeObj.curve_type = "bezier";
                  edgeObj.cp1 = cps.cp1;
                  edgeObj.cp2 = cps.cp2;
                }
              }
              drawMap();
              notify("已选中曲线段：可直接拖拽橙色 C1 / 青色 C2 控制柄调整弯折弧度", "info");
              return;
            }
          }
          // Otherwise create a fresh node right where the user clicked
          const nextId = roadNetwork.nodes.reduce((m, n) => Math.max(m, Number(n.id) || 0), 0) + 1;
          hitNode = {
            id: nextId,
            name: `wp_${nextId}`,
            x: Math.round(wx * 1000) / 1000,
            y: Math.round(wy * 1000) / 1000,
            z: 0,
            yaw: 0,
            floor_id: Number(activeMap?.floor_id) || 1,
            node_type: "transit",
          };
          roadNetwork.nodes.push(hitNode);
        }
        if (selectedRoadNodeId != null && selectedRoadNodeId !== hitNode.id) {
          const prevNode = roadNetwork.nodes.find((n) => n.id === selectedRoadNodeId);
          if (prevNode) {
            const cps = makeSmoothControlPoints([prevNode.x, prevNode.y, prevNode.z], [hitNode.x, hitNode.y, hitNode.z], 0.16);
            roadNetwork.edges.push({
              from: prevNode.id,
              to: hitNode.id,
              edge_type: "normal",
              bidirectional: true,
              corridor_width_m: 2.0,
              max_speed_mps: 0.65,
              allow_detour: true,
              curve_type: "bezier",
              cp1: cps.cp1,
              cp2: cps.cp2,
            });
            selectedEdgeIdx = roadNetwork.edges.length - 1;
            roadAudit = null;
            saveCurrentRoadNetwork({ quiet: true });
          }
        }
        selectedRoadNodeId = hitNode.id;
        updateRobustNavSummaryUi();
        updateEditBarUi();
        drawMap();
        return;
      }

      if (editTool === "zone_keepout" || editTool === "zone_speed") {
        const pt = [Math.round(wx * 1000) / 1000, Math.round(wy * 1000) / 1000];
        if (draftZonePoly.length >= 3) {
          const p0C = worldToCanvas(draftZonePoly[0][0], draftZonePoly[0][1]);
          if (Math.hypot(cx - p0C.cx, cy - p0C.cy) <= 15) {
            finalizeDraftZone();
            return;
          }
        }
        draftZonePoly.push(pt);
        hoverWorld = { wx, wy };
        drawMap();
        return;
      }
      isDraggingGoal = true;
      dragStartPos = { wx, wy };
      cloudWaypoints = [];
      cloudRoute = null;
      goalPose = { x: Math.round(wx * 100) / 100, y: Math.round(wy * 100) / 100, yaw: 0 };
      container.querySelector("#navGoalInputX").value = goalPose.x;
      container.querySelector("#navGoalInputY").value = goalPose.y;
      container.querySelector("#navGoalInputYaw").value = 0;
      recomputePreviewRoute(true);
      updateCloudPlanUi();
      drawMap();
    }
  }

  function onMapMouseMove(e) {
    if (!canvas) return;
    const { cx, cy } = clientToCanvas(e);
    if (cx >= 0 && cx <= viewW && cy >= 0 && cy <= viewH) {
      const { px, py } = canvasToImage(cx, cy);
      const { wx, wy } = imageToWorld(px, py);
      const overlay = container.querySelector("#navCoordsOverlay");
      if (overlay) {
        const info = queryCellInfo(styledMapCache.grid, px, py);
        let probeTag = "未探索区";
        if (info.state === "occupied") {
          probeTag = "墙体占用";
        } else if (info.state === "free" && info.clearanceM != null) {
          const status = info.clearanceM < 0.34 ? "碰撞风险" : info.clearanceM < 0.65 ? "窄通道" : "安全通行";
          probeTag = `壁距 ${info.clearanceM.toFixed(2)}m · ${status}`;
        }
        overlay.textContent = `X: ${wx.toFixed(2)}m | Y: ${wy.toFixed(2)}m | ${probeTag}`;
      }
      if (measureMode && measurePoints.length === 1) {
        measureHover = { wx, wy };
        drawMap();
      }
      if (draggingControlHandle) {
        const edgeObj = roadNetwork.edges[draggingControlHandle.edgeIdx];
        if (edgeObj && edgeObj[draggingControlHandle.which]) {
          edgeObj[draggingControlHandle.which][0] = Math.round(wx * 1000) / 1000;
          edgeObj[draggingControlHandle.which][1] = Math.round(wy * 1000) / 1000;
          roadAudit = null;
          drawMap();
        }
        return;
      }
      if (editTool === "zone_keepout" || editTool === "zone_speed") {
        hoverWorld = { wx, wy };
        if (draftZonePoly.length > 0) drawMap();
      }
      if (editTool === "erase_noise") {
        hoverWorld = { wx, wy };
        if (activeEraseStroke) {
          const prev = activeEraseStroke.points[activeEraseStroke.points.length - 1];
          if (!prev || Math.hypot(wx - prev[0], wy - prev[1]) >= 0.08) {
            activeEraseStroke.points.push([Math.round(wx * 100) / 100, Math.round(wy * 100) / 100]);
          }
        }
        drawMap();
      } else if (editTool !== "zone_keepout" && editTool !== "zone_speed") {
        hoverWorld = null;
      }
      if (editTool === "draw_wall" && draftWall) {
        draftWall.x2 = wx;
        draftWall.y2 = wy;
        drawMap();
      }
    }
    if (isPanning) {
      offsetX = cx - panStartX;
      offsetY = cy - panStartY;
      drawMap();
      return;
    }
    if (isDraggingGoal && dragStartPos) {
      const { px, py } = canvasToImage(cx, cy);
      const { wx, wy } = imageToWorld(px, py);
      const dx = wx - dragStartPos.wx;
      const dy = wy - dragStartPos.wy;
      if (Math.hypot(dx, dy) > 0.1) {
        const yaw = Math.atan2(dy, dx);
        goalPose.yaw = Math.round(yaw * 100) / 100;
        container.querySelector("#navGoalInputYaw").value = Math.round((yaw * 180) / Math.PI);
        drawMap();
      }
    }
  }

  function finalizeDraftZone() {
    if (draftZonePoly.length < 3) {
      draftZonePoly = [];
      drawMap();
      return;
    }
    const isKeep = editTool === "zone_keepout";
    const idx = navZones.length + 1;
    navZones.push({
      id: `${isKeep ? "keepout" : "slow"}_${Date.now().toString(36)}`,
      name: isKeep ? `禁行区 #${idx}` : `限速区 #${idx}`,
      type: isKeep ? "keepout" : "speed_limit",
      floor_id: Number(activeMap?.floor_id) || 0,
      max_speed_mps: 0.30,
      enabled: true,
      polygon: draftZonePoly.slice(),
    });
    draftZonePoly = [];
    roadAudit = null;
    updateRobustNavSummaryUi();
    updateEditBarUi();
    drawMap();
    saveCurrentZones();
  }

  canvas.addEventListener("dblclick", (e) => {
    if (editTool === "zone_keepout" || editTool === "zone_speed") {
      e.preventDefault();
      finalizeDraftZone();
    }
  });

  function onMapMouseUp() {
    if (draggingControlHandle) {
      draggingControlHandle = null;
      saveCurrentRoadNetwork({ quiet: true });
      drawMap();
      return;
    }
    if (draftWall) {
      const lenM = Math.hypot(draftWall.x2 - draftWall.x1, draftWall.y2 - draftWall.y1);
      if (lenM >= 0.25) {
        mapEdits.virtualWalls.push({
          id: `vw-${Date.now().toString(36)}`,
          x1: Math.round(draftWall.x1 * 100) / 100,
          y1: Math.round(draftWall.y1 * 100) / 100,
          x2: Math.round(draftWall.x2 * 100) / 100,
          y2: Math.round(draftWall.y2 * 100) / 100,
          thickness_m: 0.16,
          label: `虚拟墙 #${mapEdits.virtualWalls.length + 1}`,
        });
        editHistory.push("wall");
        draftWall = null;
        rebuildMapFromEdits();
        persistMapEdits();
        notify(`已添加 ${lenM.toFixed(2)}m 虚拟墙，代价层与 A* 路径已实时重规划`, "success");
      } else {
        draftWall = null;
        drawMap();
      }
    }
    if (activeEraseStroke) {
      mapEdits.eraseStrokes.push(activeEraseStroke);
      editHistory.push("erase");
      activeEraseStroke = null;
      rebuildMapFromEdits();
      persistMapEdits();
      const erased = styledMapCache.grid?.stats?.erasedPixels || 0;
      notify(erased > 0 ? `已擦除局部障碍杂点（累计清除 ${erased} 像素），代价层已刷新` : "擦除完成（该区域无障碍像素）", "info");
    }
    const wasDragging = isDraggingGoal;
    isPanning = false;
    isDraggingGoal = false;
    dragStartPos = null;
    if (wasDragging) drawMap();
  }

  function onMapWheel(e) {
    e.preventDefault();
    const { cx, cy } = clientToCanvas(e);
    const zoomFactor = e.deltaY < 0 ? 1.15 : 0.87;
    const newScale = Math.min(Math.max(scale * zoomFactor, 0.35), 10.0);
    offsetX = cx - (cx - offsetX) * (newScale / scale);
    offsetY = cy - (cy - offsetY) * (newScale / scale);
    scale = newScale;
    drawMap();
  }

  const mapInteractions = bindMapInteractions({
    canvas, cloudCanvas, windowTarget: window,
    isEnabled:() => mapSupported && mapView === "occupancy2d" && !canvas.hidden,
    onDown: onMapMouseDown, onMove: onMapMouseMove, onUp: onMapMouseUp, onWheel: onMapWheel,
  });

  // Saved Waypoints
  async function loadWaypoints() {
    const listEl = container.querySelector("#navWaypointsList");
    if (!listEl) return;
    try {
      const res = await api.listWaypoints(activeMap?.id);
      waypoints = res.waypoints || [];
      if (!waypoints.length) {
        listEl.innerHTML = `<span style="font-size:12px; color:var(--text-muted);">当前地图暂无常用航点，可在上方选点后点击「存为航点」。</span>`;
      } else {
        listEl.innerHTML = waypoints.map(wp => `
          <div class="wp-chip" data-wpid="${escapeHtml(wp.id)}">
            <button type="button" class="wp-select-btn" data-wpid="${escapeHtml(wp.id)}" title="${escapeHtml(wp.note || "")}">
              <strong>${escapeHtml(wp.name)}</strong>
              <span style="font-family:var(--font-mono); color:var(--text-muted);">(${Number(wp.x).toFixed(2)}, ${Number(wp.y).toFixed(2)})</span>
            </button>
            <button type="button" class="wp-del-btn" data-wpid="${escapeHtml(wp.id)}" aria-label="删除航点">✕</button>
          </div>
        `).join("");

        listEl.querySelectorAll(".wp-select-btn").forEach(btn => {
          btn.addEventListener("click", () => {
            const wp = waypoints.find(w => w.id === btn.dataset.wpid);
            if (!wp) return;
            const fz = cloudTravGrid?.defaultFloorZ ?? 0;
            if (mapView === "cloud3d" && cloudMode === "plan_waypoints") {
              cloudWaypoints.push({ x: wp.x, y: wp.y, z: fz, label: `P${cloudWaypoints.length + 1}` });
              recomputeCloudRoute(true);
            } else {
              cloudWaypoints = mapView === "cloud3d" ? [{ x: wp.x, y: wp.y, z: fz, label: wp.name.slice(0, 6) }] : [];
              if (mapView === "cloud3d") recomputeCloudRoute(true);
              else cloudRoute = null;
            }
            goalPose = { x: wp.x, y: wp.y, yaw: wp.yaw || 0, z: fz };
            container.querySelector("#navGoalInputX").value = wp.x;
            container.querySelector("#navGoalInputY").value = wp.y;
            container.querySelector("#navGoalInputYaw").value = Math.round(((wp.yaw || 0) * 180) / Math.PI);
            recomputePreviewRoute(true);
            updateCloudPlanUi();
            drawMap();
            syncCloudOverlays();
            notify(`已载入航点「${wp.name}」并生成避障预览路径`, "info");
          });
        });
        listEl.querySelectorAll(".wp-del-btn").forEach(btn => {
          btn.addEventListener("click", async () => {
            try {
              await api.deleteWaypoint(btn.dataset.wpid);
              notify("已删除导航航点", "info");
              loadWaypoints();
            } catch (err) {
              notify(`删除航点失败: ${err.message}`, "error");
            }
          });
        });
      }
      drawMap();
    } catch {
      waypoints = [];
    }
  }

  container.querySelector("#navSaveWaypointBtn").addEventListener("click", async () => {
    const x = parseFloat(container.querySelector("#navGoalInputX").value) || 0;
    const y = parseFloat(container.querySelector("#navGoalInputY").value) || 0;
    const yawDeg = parseFloat(container.querySelector("#navGoalInputYaw").value) || 0;
    const name = `航点_${new Date().toISOString().slice(14, 19).replace(":", "")}`;
    try {
      await api.saveWaypoint({
        robot_id: api.currentRobotId,
        map_id: activeMap?.id || "r1pro_20260918",
        name,
        x,
        y,
        yaw: (yawDeg * Math.PI) / 180,
        note: `保存自 ${activeMap?.id || "map"}`,
      });
      notify(`已保存航点「${name}」(${x.toFixed(2)}, ${y.toFixed(2)})`, "success");
      loadWaypoints();
    } catch (err) {
      notify(`保存航点失败: ${err.message}`, "error");
    }
  });

  // Live goal input sync -> instant A* route preview
  for (const sel of ["#navGoalInputX", "#navGoalInputY", "#navGoalInputYaw"]) {
    container.querySelector(sel)?.addEventListener("input", () => {
      const x = parseFloat(container.querySelector("#navGoalInputX").value);
      const y = parseFloat(container.querySelector("#navGoalInputY").value);
      const yawDeg = parseFloat(container.querySelector("#navGoalInputYaw").value) || 0;
      if (Number.isFinite(x) && Number.isFinite(y)) {
        goalPose = { x, y, yaw: (yawDeg * Math.PI) / 180 };
        recomputePreviewRoute(true);
        updateCloudPlanUi();
        drawMap();
        syncCloudOverlays();
      }
    });
  }

  // Unified Navigation Goal & Multi-Waypoint Path Dispatcher (works identically from 2D & 3D Point Cloud!)
  async function dispatchNavigationGoal() {
    const x = parseFloat(container.querySelector("#navGoalInputX").value) || 0;
    const y = parseFloat(container.querySelector("#navGoalInputY").value) || 0;
    const yawDeg = parseFloat(container.querySelector("#navGoalInputYaw").value) || 0;
    const yawRad = (yawDeg * Math.PI) / 180;
    goalPose = { x, y, yaw: yawRad };

    const useCloudRoute =
      (mapView === "cloud3d" && cloudWaypoints.length > 0 && cloudTravGrid) ||
      (cloudWaypoints.length > 1 && cloudTravGrid);
    if (useCloudRoute) recomputeCloudRoute(true);
    recomputePreviewRoute(true);

    if (useCloudRoute && cloudRoute && !cloudRoute.ok) {
      syncCloudOverlays();
      notify("3D 点云路径被障碍物/虚拟墙阻断，已拒绝下发", "error");
      return;
    }
    if (!useCloudRoute && styledMapCache.grid && previewRoute && !previewRoute.ok) {
      drawMap();
      notify("目标位于墙体/虚拟墙内或通道被虚拟墙阻断，已拒绝下发", "error");
      return;
    }

    const astarPath = (useCloudRoute && cloudRoute?.ok && cloudRoute.points2d.length >= 2)
      ? cloudRoute.points2d
      : (previewRoute?.ok && previewRoute.pointsWorld.length >= 2 ? previewRoute.pointsWorld : null);

    try {
      const res = await api.sendNavGoal(x, y, yawRad, astarPath);
      goalPose = { x, y, yaw: yawRad };
      if (res.path_points) plannedPath = res.path_points;
      if (res.path_source) latestPathSource = res.path_source;
      recomputePreviewRoute(true);
      if (useCloudRoute) recomputeCloudRoute(true);
      drawMap();
      syncCloudOverlays();
      const wpMsg = cloudWaypoints.length > 1 ? `（沿 3D 点云 ${cloudWaypoints.length} 航点路径）` : "";
      notify(`已下发导航目标${wpMsg}: (${x.toFixed(2)}m, ${y.toFixed(2)}m, ${yawDeg.toFixed(0)}°)`, "success");
    } catch (err) {
      notify(`下发导航目标失败: ${err.message}`, "error");
    }
  }

  // Goal Inputs & Actions
  container.querySelector("#navSendGoalBtn").addEventListener("click", () => dispatchNavigationGoal());

  container.querySelector("#navCancelGoalBtn").addEventListener("click", async () => {
    try {
      await api.cancelNav();
      goalPose = null;
      plannedPath = [];
      previewRoute = null;
      cloudWaypoints = [];
      cloudRoute = null;
      lastRouteKey = null;
      lastCloudRouteKey = null;
      updateRouteBanner();
      updateCloudPlanUi();
      drawMap();
      syncCloudOverlays();
      notify("已取消当前导航任务", "info");
    } catch (err) {
      notify(`取消导航失败: ${err.message}`, "error");
    }
  });

  // State Machine Mode Switches
  container.querySelector("#navSetManualBtn").addEventListener("click", async () => {
    try {
      await api.setNavMode("MANUAL");
      notify("底盘控制模式已切换至 MANUAL", "info");
    } catch (err) {
      notify(`切换至 MANUAL 失败: ${err.message}`, "error");
    }
  });

  container.querySelector("#navSetNavModeBtn").addEventListener("click", async () => {
    try {
      await api.setNavMode("NAVIGATION");
      notify("底盘控制模式已切换至 NAVIGATION", "success");
    } catch (err) {
      notify(`切换至 NAVIGATION 失败: ${err.message}`, "error");
    }
  });

  let isSpinning = false;
  container.querySelector("#navSpinToggleBtn")?.addEventListener("click", async () => {
    try {
      const next = !isSpinning;
      await api.startLocalizationSpin(next);
      isSpinning = next;
      const btn = container.querySelector("#navSpinToggleBtn");
      if (btn) btn.textContent = isSpinning ? "停止定位旋转 (运行中)" : "启动定位旋转";
      notify(isSpinning ? "已启动原地 360° 定位旋转" : "已停止定位旋转", "info");
    } catch (err) {
      notify(`旋转定位指令失败: ${err.message}`, "error");
    }
  });

  // Speed Sliders
  const linSlider = container.querySelector("#navLinearSpeedSlider");
  const angSlider = container.querySelector("#navAngularSpeedSlider");
  linSlider.addEventListener("input", () => {
    container.querySelector("#navLinearSpeedVal").textContent = `${parseFloat(linSlider.value).toFixed(2)} m/s`;
  });
  angSlider.addEventListener("input", () => {
    container.querySelector("#navAngularSpeedVal").textContent = `${parseFloat(angSlider.value).toFixed(2)} rad/s`;
  });

  // Chassis Manual Dead-man Hold & Click
  let lastTeleopWarnTs = 0;
  function triggerChassis(vx, vy, omega, durationS = 0.4) {
    api.sendChassisVelocity(vx, vy, omega, durationS).catch((err) => {
      stopHold();
      const now = Date.now();
      if (now - lastTeleopWarnTs > 1500) {
        lastTeleopWarnTs = now;
        notify(`底盘点动被拒: ${err.message}`, "error");
      }
    });
  }

  function stopHold(sendZero = false) {
    if (holdTimer) {
      clearInterval(holdTimer);
      holdTimer = null;
      if (sendZero) api.sendChassisVelocity(0, 0, 0, 0.2).catch(() => {});
    }
  }

  function bindHoldButton(selector, getVec) {
    const btn = container.querySelector(selector);
    if (!btn) return;
    btn.addEventListener("pointerdown", (e) => {
      if (e.button !== 0) return;
      stopHold();
      const send = () => {
        const [vx, vy, om] = getVec();
        triggerChassis(vx, vy, om, 0.35);
      };
      send();
      holdTimer = setInterval(send, 240);
    });
    for (const ev of ["pointerup", "pointerleave", "pointercancel"]) {
      btn.addEventListener(ev, () => stopHold(true));
    }
  }

  const getLin = () => parseFloat(linSlider.value);
  const getAng = () => parseFloat(angSlider.value);

  bindHoldButton("#btnChassisForward", () => [getLin(), 0, 0]);
  bindHoldButton("#btnChassisBackward", () => [-getLin(), 0, 0]);
  bindHoldButton("#btnChassisLeft", () => [0, getLin(), 0]);
  bindHoldButton("#btnChassisRight", () => [0, -getLin(), 0]);
  bindHoldButton("#btnChassisRotateLeft", () => [0, 0, getAng()]);
  bindHoldButton("#btnChassisRotateRight", () => [0, 0, -getAng()]);
  container.querySelector("#btnChassisStop").addEventListener("click", () => {
    stopHold();
    triggerChassis(0, 0, 0, 0.2);
  });

  // Virtual 2D Omni Touch/Mouse Joystick (300ms Dead-man Watchdog)
  const joyPad = container.querySelector("#navJoystickPad");
  const joyPuck = container.querySelector("#navJoystickPuck");
  const joyReadout = container.querySelector("#navJoystickReadout");
  let joyActive = false;
  let joyVec = [0, 0];
  let joyTimer = null;

  function setJoystickVisual(nx, ny) {
    if (joyPuck) {
      joyPuck.style.transform = `translate(${(nx * 36).toFixed(1)}px, ${(ny * 36).toFixed(1)}px)`;
    }
    const vx = -ny * getLin();
    const vy = -nx * getLin();
    joyVec = [vx, vy];
    if (joyReadout) {
      joyReadout.textContent = `Vx ${vx.toFixed(2)} · Vy ${vy.toFixed(2)} m/s`;
    }
  }

  function stopJoystick(sendZero = false) {
    if (joyTimer) {
      clearInterval(joyTimer);
      joyTimer = null;
    }
    const wasActive = joyActive;
    joyActive = false;
    setJoystickVisual(0, 0);
    if (sendZero && wasActive) {
      api.sendChassisVelocity(0, 0, 0, 0.2).catch(() => {});
    }
  }

  if (joyPad) {
    const updateJoyFromEvent = (e) => {
      const rect = joyPad.getBoundingClientRect();
      const rx = ((e.clientX - (rect.left + rect.width / 2)) / (rect.width / 2));
      const ry = ((e.clientY - (rect.top + rect.height / 2)) / (rect.height / 2));
      const mag = Math.hypot(rx, ry);
      const clamped = mag > 1 ? [rx / mag, ry / mag] : [rx, ry];
      setJoystickVisual(clamped[0], clamped[1]);
    };
    joyPad.addEventListener("pointerdown", (e) => {
      if (e.button !== 0) return;
      joyPad.setPointerCapture?.(e.pointerId);
      joyActive = true;
      updateJoyFromEvent(e);
      triggerChassis(joyVec[0], joyVec[1], 0, 0.35);
      if (joyTimer) clearInterval(joyTimer);
      joyTimer = setInterval(() => {
        if (joyActive) triggerChassis(joyVec[0], joyVec[1], 0, 0.35);
      }, 200);
    });
    joyPad.addEventListener("pointermove", (e) => {
      if (!joyActive) return;
      updateJoyFromEvent(e);
    });
    for (const ev of ["pointerup", "pointercancel", "lostpointercapture"]) {
      joyPad.addEventListener(ev, () => stopJoystick(true));
    }
  }

  // Native Gamepad API Poller (auto-paused when tab hidden or content-visibility skipped)
  let gamepadWasMoving = false;
  const gamepadPollTimer = setInterval(() => {
    if (!container.classList.contains("active") || document.hidden || stageSkipped || !mapSupported) return;
    if (typeof navigator === "undefined" || typeof navigator.getGamepads !== "function") return;
    const pads = Array.from(navigator.getGamepads() || []).filter(Boolean);
    const badge = container.querySelector("#navGamepadBadge");
    if (!pads.length) {
      if (badge) {
        badge.textContent = "手柄: 未接入";
        badge.className = "badge badge-idle";
      }
      if (gamepadWasMoving) {
        gamepadWasMoving = false;
        api.sendChassisVelocity(0, 0, 0, 0.2).catch(() => {});
      }
      return;
    }
    const pad = pads[0];
    if (badge) {
      badge.textContent = `手柄已连 (${(pad.id || "Gamepad").slice(0, 12)})`;
      badge.className = "badge badge-passed";
    }
    const dz = (v) => (Math.abs(v || 0) < 0.16 ? 0 : v);
    const vx = -dz(pad.axes?.[1]) * getLin();
    const vy = -dz(pad.axes?.[0]) * getLin();
    const om = -dz(pad.axes?.[2]) * getAng();
    if (Math.abs(vx) > 0.01 || Math.abs(vy) > 0.01 || Math.abs(om) > 0.01) {
      gamepadWasMoving = true;
      triggerChassis(vx, vy, om, 0.35);
    } else if (gamepadWasMoving) {
      gamepadWasMoving = false;
      api.sendChassisVelocity(0, 0, 0, 0.2).catch(() => {});
    }
  }, 180);

  const onWindowBlur = () => {
    stopHold(true);
    stopJoystick(true);
  };
  window.addEventListener("blur", onWindowBlur);

  const onKeyDown = (e) => {
    if (container.classList.contains("active") && !["INPUT", "TEXTAREA", "SELECT"].includes(e.target.tagName) && simKeyRouter(e, true)) return;
    if (!container.classList.contains("active") || !mapSupported) return;
    if (e.key === "Escape") {
      if (measureMode) {
        setMeasureMode(false);
        return;
      }
      if (editTool) {
        setEditTool(null);
        return;
      }
      if (mapView === "cloud3d" && cloudMode !== "orbit") {
        setCloudMode("orbit");
        return;
      }
    }
    if (["INPUT", "TEXTAREA", "SELECT"].includes(e.target.tagName)) return;
    const key = e.key.toLowerCase();
    if (key === "w") triggerChassis(getLin(), 0, 0);
    else if (key === "s") triggerChassis(-getLin(), 0, 0);
    else if (key === "a") triggerChassis(0, getLin(), 0);
    else if (key === "d") triggerChassis(0, -getLin(), 0);
    else if (key === "q") triggerChassis(0, 0, getAng());
    else if (key === "e") triggerChassis(0, 0, -getAng());
    else if (key === "x") triggerChassis(0, 0, 0, 0.2);
  };
  window.addEventListener("keydown", onKeyDown);
  const onKeyUpSim = (e) => {
    simKeyRouter(e, false);
  };
  window.addEventListener("keyup", onKeyUpSim);

  async function refreshMapCatalog(robotId, preferredMapId = null) {
    mapCatalogLoadedFor = robotId;
    try {
      const meta = await api.getNavMap();
      if (!meta.supported || !meta.maps?.length) return;
      mapCatalog = meta.maps;
      mapSelect.innerHTML = mapCatalog.map(m => `<option value="${escapeHtml(m.id)}">${escapeHtml(m.name)}</option>`).join("");
      const def =
        (preferredMapId && mapCatalog.find(m => m.id === preferredMapId)) ||
        mapCatalog.find(m => m.id === meta.default_map_id) ||
        mapCatalog[0];
      mapSelect.value = def.id;
      if (saveLiveMapBtn) saveLiveMapBtn.hidden = !isLiveMapId(def.id);
      applySelectedMap(def);
    } catch (err) {
      console.warn("Load nav map metadata failed:", err);
    }
  }

  // ---- Adjustable-Speed Bag-to-SLAM Mapping Panel ----
  const bagSourceSel = container.querySelector("#bagSlamSourceSelect");
  const bagProfileSel = container.querySelector("#bagSlamProfileSelect");
  const bagHideCeilingCb = container.querySelector("#bagSlamHideCeiling");
  const bagFollowPoseCb = container.querySelector("#bagSlamFollowPose");
  const bagInspectSummary = container.querySelector("#bagSlamInspectSummary");
  const bagLidarTopicSel = container.querySelector("#bagLidarTopicSel");
  const bagImuTopicSel = container.querySelector("#bagImuTopicSel");
  const bagImuScaleSel = container.querySelector("#bagImuScaleSel");
  const bagMaxRangeInput = container.querySelector("#bagMaxRangeInput");
  const bagFloorZPriorCb = container.querySelector("#bagFloorZPriorCb");
  const bagFileInput = container.querySelector("#bagSlamFileInput");
  const bagStateBadge = container.querySelector("#bagSlamStateBadge");
  const bagPreviewImg = container.querySelector("#bagSlamPreviewImg");
  const bagPlaceholder = container.querySelector("#bagSlamPlaceholder");
  const bagProgressBar = container.querySelector("#bagSlamProgressBar");
  const bagStatsText = container.querySelector("#bagSlamStatsText");
  const bagSpeedBtns = container.querySelectorAll(".bag-speed-btn");
  let bagSelectedSpeed = 2.0;
  let bagSlamPollTimer = null;
  let bagSourcesLoaded = false;
  let bagSlamCameraSeeded = false;
  let bagSlamLastCloudPoll = 0;
  let bagLiveRev = -1;
  let bagLiveCursor = 0;

  // ---- MotrixSim 1.0 simulated mapping (Mode A: live LIO, Mode B: .db3 recording) ----
  const simPanel = container.querySelector("#simSlamPanel");
  const simSceneSel = container.querySelector("#simSlamSceneSel");
  const simEnvText = container.querySelector("#simSlamEnvText");
  const simDriveBadge = container.querySelector("#simSlamDriveBadge");
  const simKeyboardCb = container.querySelector("#simSlamKeyboardCb");
  const simDb3Row = container.querySelector("#simSlamDb3Row");
  const simDb3Text = container.querySelector("#simSlamDb3Text");
  const simReplayBtn = container.querySelector("#btnSimSlamReplayDb3");
  const simRenderCb = container.querySelector("#simSlamRenderCb");
  const simRenderBox = container.querySelector("#simSlamRenderBox");
  const simRenderImg = container.querySelector("#simSlamRenderImg");
  const simRenderBadge = container.querySelector("#simSlamRenderBadge");
  const simRenderToggleBtn = container.querySelector("#btnSimRenderToggle");
  const simCamBtns = container.querySelectorAll(".sim-cam-btn");
  const slamSrcBtns = container.querySelectorAll(".slam-src-btn");
  const simDriveBtns = container.querySelectorAll(".sim-drive-btn");
  const bagOnlyEls = ["#bagSlamSourceSelect", "#bagSlamProfileSelect", "#btnBagSlamUpload", "#btnBagSlamRefresh", "#bagSlamSensorDetails"]
    .map((sel) => container.querySelector(sel))
    .filter(Boolean);
  const SIM_PHASE_LABELS = {
    loading: "加载场景…",
    static_init: "静止初始化 IMU",
    exploring: "🧭 自主探索中",
    returning_home: "🏠 返航闭环",
    done: "✅ 探索完成",
    manual: "🎮 手动遥控",
    finished: "仿真已结束",
  };
  const SIM_LIN = 0.5;
  const SIM_ANG = 0.7;
  let slamSrcMode = "bag";
  let simDriveMode = "auto";
  let simSceneInfo = null;
  let simEngineActive = false;
  let simRunState = "idle";
  let simDb3Path = "";
  let simRenderCam = "follow";
  let simRenderStreamLive = false;
  let simRenderSnapshotShown = false;
  let simRenderEnabledNow = true;
  let simRenderTimer = null;
  let simRenderInFlight = false;
  let simRenderEtag = "";
  let simRenderObjUrl = "";
  let simRenderWs = null;
  let simRenderWsFailed = false;
  const simRenderShownTimes = [];
  let simRenderClientFps = 0;
  const simRenderFpsSel = container.querySelector("#simRenderFpsSel");

  function showSimRenderBlob(blob) {
    if (!simRenderImg || !blob || blob.size < 64) return;
    const nextUrl = URL.createObjectURL(blob);
    const prevUrl = simRenderObjUrl;
    simRenderObjUrl = nextUrl;
    simRenderImg.src = nextUrl;
    if (prevUrl) setTimeout(() => URL.revokeObjectURL(prevUrl), 300);
    const now = performance.now();
    simRenderShownTimes.push(now);
    while (simRenderShownTimes.length && now - simRenderShownTimes[0] > 2000) simRenderShownTimes.shift();
    if (simRenderShownTimes.length >= 2) {
      simRenderClientFps = (simRenderShownTimes.length - 1) / ((now - simRenderShownTimes[0]) / 1000);
    }
  }

  function openSimRenderWs() {
    if (simRenderWs || simRenderWsFailed || typeof WebSocket === "undefined") return false;
    try {
      const proto = location.protocol === "https:" ? "wss" : "ws";
      const ws = new WebSocket(`${proto}://${location.host}/ws/sim-slam/render`);
      ws.binaryType = "blob";
      let gotFrame = false;
      ws.onmessage = (ev) => {
        gotFrame = true;
        if (simRenderStreamLive) showSimRenderBlob(ev.data);
      };
      ws.onerror = () => {
        if (!gotFrame) simRenderWsFailed = true;
      };
      ws.onclose = () => {
        if (simRenderWs === ws) simRenderWs = null;
        // Fall back to the ETag pump if the socket dropped while the run is still live
        if (simRenderStreamLive && !simRenderTimer) {
          simRenderTimer = setInterval(() => pullSimRenderFrame(false), 60);
        }
      };
      simRenderWs = ws;
      return true;
    } catch (_) {
      simRenderWsFailed = true;
      return false;
    }
  }

  function closeSimRenderWs() {
    const ws = simRenderWs;
    simRenderWs = null;
    if (ws) {
      try {
        ws.onclose = null;
        ws.close();
      } catch (_) {}
    }
  }
  const simHeld = new Set();
  let simTeleopTimer = null;

  function highlightSimCam(cam) {
    simRenderCam = ["follow", "front", "top", "side"].includes(cam) ? cam : "follow";
    simCamBtns.forEach((b) => {
      const on = b.dataset.cam === simRenderCam;
      b.style.background = on ? "var(--accent)" : "";
      b.style.color = on ? "#fff" : "";
    });
  }

  async function pullSimRenderFrame(force = false) {
    if (!simRenderImg || simRenderInFlight) return;
    if (!force && !simRenderStreamLive) return;
    simRenderInFlight = true;
    try {
      const headers = !force && simRenderEtag ? { "If-None-Match": simRenderEtag } : {};
      const res = await fetch(`/api/navigation/sim-slam/render.jpg?_t=${Date.now()}`, {
        headers,
        cache: "no-store",
      });
      if (res.status === 304 || !res.ok) return;
      const nextEtag = res.headers.get("ETag") || "";
      const blob = await res.blob();
      if (!blob || blob.size < 64) return;
      simRenderEtag = nextEtag;
      showSimRenderBlob(blob);
    } catch (_) {
    } finally {
      simRenderInFlight = false;
    }
  }

  function stopSimRenderStream(keepSnapshot = false) {
    const wasLive = simRenderStreamLive;
    simRenderStreamLive = false;
    closeSimRenderWs();
    simRenderShownTimes.length = 0;
    simRenderClientFps = 0;
    if (simRenderTimer) {
      clearInterval(simRenderTimer);
      simRenderTimer = null;
    }
    if (!simRenderImg) return;
    if (keepSnapshot) {
      if (simRenderBox) simRenderBox.style.display = "flex";
      if (wasLive || !simRenderSnapshotShown) {
        simRenderSnapshotShown = true;
        pullSimRenderFrame(true);
      }
    } else {
      simRenderSnapshotShown = false;
      simRenderEtag = "";
      simRenderImg.src = "";
      if (simRenderObjUrl) {
        URL.revokeObjectURL(simRenderObjUrl);
        simRenderObjUrl = "";
      }
      if (simRenderBox) simRenderBox.style.display = "none";
    }
  }

  function startSimRenderStream() {
    if (!simRenderBox || !simRenderImg) return;
    simRenderBox.style.display = "flex";
    simRenderSnapshotShown = false;
    if (!simRenderStreamLive) {
      simRenderStreamLive = true;
      simRenderEtag = "";
      pullSimRenderFrame(true);
      if (simRenderTimer) {
        clearInterval(simRenderTimer);
        simRenderTimer = null;
      }
      // Prefer server-push WebSocket (frame lands -> pushed instantly); fall back to a 60 ms ETag pump
      if (!openSimRenderWs()) {
        simRenderTimer = setInterval(() => pullSimRenderFrame(false), 60);
      }
    }
  }

  simRenderFpsSel?.addEventListener("change", async () => {
    const fps = Number(simRenderFpsSel.value) || 20;
    if (!simIsRunning()) return;
    try {
      await api.setSimSlamRender({ fps });
      notify(`MotrixSim 渲染目标帧率已设为 ${fps} FPS`, "info");
    } catch (err) {
      notify(`设置帧率失败: ${err.message}`, "error");
    }
  });

  const fmtCm = (m) => (m !== null && m !== undefined && m !== "" && Number.isFinite(Number(m)) && Number(m) >= 0 ? `${(Number(m) * 100).toFixed(1)}cm` : "--");
  const hasMetric = (m) => m !== null && m !== undefined && m !== "" && Number.isFinite(Number(m)) && Number(m) >= 0;
  const baseName = (p) => String(p || "").split("/").pop();

  function setSlamSrcMode(mode) {
    slamSrcMode = mode === "sim" ? "sim" : "bag";
    slamSrcBtns.forEach((b) => {
      const on = b.dataset.src === slamSrcMode;
      b.style.background = on ? "var(--accent-light)" : "";
      b.style.color = on ? "var(--accent)" : "";
      b.setAttribute("aria-pressed", on ? "true" : "false");
    });
    if (simPanel) simPanel.hidden = slamSrcMode !== "sim";
    bagOnlyEls.forEach((el) => {
      el.style.display = slamSrcMode === "sim" ? "none" : "";
    });
    const speedLbl = container.querySelector("#bagSpeedLabel");
    if (speedLbl) speedLbl.textContent = slamSrcMode === "sim" ? "仿真倍速:" : "回放倍速:";
    const stopBtn = container.querySelector("#btnBagSlamStop");
    if (stopBtn) stopBtn.textContent = slamSrcMode === "sim" ? "■ 结束并优化" : "■ 停止";
    if (bagPlaceholder && bagPlaceholder.style.display !== "none") {
      bagPlaceholder.innerHTML = slamSrcMode === "sim"
        ? "选择 MotrixSim 1.0 仿真场景与驾驶方式后点击「开始建图」：左侧实时显示 <strong>MotrixSim 1.0 Vulkan PBR 仿真画面</strong>（R1 Pro + 激光扫描 + 规划路径），右侧显示 2D 建图，上方 3D 视口实时生长点云与真值 ATE。"
        : "选择 ROS 2 <code>.db3</code> Bag 或 LiDAR <code>.pcd</code> 数据源并点击「开始建图」，运行过程中可随时切换 <code>0.5x ~ 8x</code> 倍速。";
    }
    if (slamSrcMode !== "sim") stopSimRenderStream(false);
    if (slamSrcMode === "sim" && !simSceneInfo) refreshSimScenes();
  }

  function highlightSimDrive(mode) {
    simDriveMode = mode === "manual" ? "manual" : "auto";
    simDriveBtns.forEach((b) => {
      const on = b.dataset.drive === simDriveMode;
      b.style.background = on ? "var(--accent-light)" : "";
      b.style.color = on ? "var(--accent)" : "";
      b.setAttribute("aria-pressed", on ? "true" : "false");
    });
  }

  async function refreshSimScenes(force = false) {
    if (!simSceneSel) return;
    try {
      const info = await api.listSimSlamScenes(force);
      simSceneInfo = info;
      const scenes = Array.isArray(info?.scenes) ? info.scenes : [];
      simSceneSel.innerHTML = scenes.length
        ? scenes
            .map((s) => `<option value="${escapeHtml(s.id)}" ${s.available ? "" : "disabled"} ${s.default ? "selected" : ""}>${escapeHtml(s.label)}${s.available ? "" : "（资源缺失）"}</option>`)
            .join("")
        : `<option value="">无可用仿真场景</option>`;
      if (simEnvText) {
        simEnvText.textContent = info?.available
          ? `MotrixSim 1.0 就绪 · 后端拉起 scripts/motrixsim_slam_sim_worker.py (.venv_1_0) · 默认开启 Vulkan PBR 实时画面（约 500 MB 显存，结束即释放；取消勾选即 0 显存）· 配置 ${baseName(info.profile) || "--"}`
          : `MotrixSim 1.0 仿真建图不可用：${info?.reason || "环境未就绪"}`;
      }
    } catch (err) {
      if (simEnvText) simEnvText.textContent = `MotrixSim 场景检测失败: ${err.message}`;
    }
  }

  function simIsRunning() {
    return simEngineActive && ["loading", "running", "paused"].includes(simRunState);
  }

  function simTeleopVector() {
    let vx = 0;
    let vy = 0;
    let wz = 0;
    if (simHeld.has("w")) vx += SIM_LIN;
    if (simHeld.has("s")) vx -= SIM_LIN;
    if (simHeld.has("a")) vy += SIM_LIN * 0.8;
    if (simHeld.has("d")) vy -= SIM_LIN * 0.8;
    if (simHeld.has("q")) wz += SIM_ANG;
    if (simHeld.has("e")) wz -= SIM_ANG;
    return [vx, vy, wz];
  }

  async function sendSimTeleop() {
    if (!simIsRunning()) return;
    const [vx, vy, wz] = simTeleopVector();
    try {
      const r = await api.simSlamTeleop(vx, vy, wz);
      if (r?.takeover) {
        highlightSimDrive("manual");
        notify("已人工接管仿真机器人（自主探索暂停，可随时切回「自主探索」继续）", "info");
      }
    } catch (_) {}
  }

  function simKeyChange(key, down) {
    if (down) {
      if (simHeld.has(key)) return;
      simHeld.add(key);
    } else if (!simHeld.delete(key)) {
      return;
    }
    sendSimTeleop();
    if (simHeld.size > 0 && !simTeleopTimer) simTeleopTimer = setInterval(sendSimTeleop, 150);
    if (simHeld.size === 0 && simTeleopTimer) {
      clearInterval(simTeleopTimer);
      simTeleopTimer = null;
    }
  }

  function simReleaseAll() {
    if (simHeld.size === 0 && !simTeleopTimer) return;
    simHeld.clear();
    if (simTeleopTimer) {
      clearInterval(simTeleopTimer);
      simTeleopTimer = null;
    }
    sendSimTeleop();
  }

  simKeyRouter = (e, down) => {
    if (e === null) {
      simReleaseAll();
      return true;
    }
    if (!simIsRunning() || !simKeyboardCb?.checked) return false;
    const k = String(e.key || "").toLowerCase();
    if (!["w", "a", "s", "d", "q", "e"].includes(k)) return false;
    e.preventDefault();
    if (!(down && e.repeat)) simKeyChange(k, down);
    return true;
  };

  container.querySelectorAll(".sim-move-btn").forEach((btn) => {
    const k = btn.dataset.key;
    btn.addEventListener("pointerdown", (ev) => {
      ev.preventDefault();
      if (!simIsRunning()) {
        notify("请先启动 MotrixSim 仿真建图", "info");
        return;
      }
      simKeyChange(k, true);
    });
    ["pointerup", "pointerleave", "pointercancel"].forEach((evt) => btn.addEventListener(evt, () => simKeyChange(k, false)));
  });

  slamSrcBtns.forEach((b) => b.addEventListener("click", () => setSlamSrcMode(b.dataset.src)));
  simDriveBtns.forEach((b) =>
    b.addEventListener("click", async () => {
      highlightSimDrive(b.dataset.drive);
      if (simIsRunning()) {
        try {
          await api.setSimSlamDriveMode(simDriveMode);
          notify(simDriveMode === "auto" ? "已切回自主探索：继续前往未知区域边界" : "已切换为手动遥控：按住 WASD/QE 或方向按钮驾驶", "info");
        } catch (err) {
          notify(`切换驾驶模式失败: ${err.message}`, "error");
        }
      }
    })
  );
  container.querySelector("#btnSimSlamAbort")?.addEventListener("click", async () => {
    try {
      simReleaseAll();
      renderBagSlamStatus(await api.stopBagSlam({ hard: true }));
      stopBagSlamPoll();
      notify("已中止 MotrixSim 仿真（未执行最终优化）", "info");
    } catch (err) {
      notify(`中止失败: ${err.message}`, "error");
    }
  });
  simReplayBtn?.addEventListener("click", async () => {
    if (!simDb3Path) return;
    setSlamSrcMode("bag");
    await refreshBagSources(simDb3Path);
    notify(`已选中仿真录制 Bag ${baseName(simDb3Path)}，可调整外参/倍速后「开始建图」复现`, "success");
  });

  simCamBtns.forEach((b) =>
    b.addEventListener("click", async () => {
      const cam = b.dataset.cam || "follow";
      highlightSimCam(cam);
      if (simIsRunning()) {
        try {
          await api.setSimSlamRender({ camera: cam });
        } catch (err) {
          notify(`切换仿真视角失败: ${err.message}`, "error");
        }
      }
    })
  );

  simRenderToggleBtn?.addEventListener("click", async () => {
    if (!simIsRunning()) return;
    const nextEn = !simRenderEnabledNow;
    try {
      await api.setSimSlamRender({ enabled: nextEn });
      simRenderEnabledNow = nextEn;
      simRenderToggleBtn.textContent = nextEn ? "暂停画面" : "恢复画面";
      notify(nextEn ? "已恢复 MotrixSim PBR 实时渲染" : "已暂停 PBR 渲染帧抓取（物理与 LIO 建图提速中）", "info");
    } catch (err) {
      notify(`切换渲染失败: ${err.message}`, "error");
    }
  });

  function renderSimStatus(st) {
    const sim = st.sim || {};
    const ate = st.gt_ate || null;
    simEngineActive = true;
    simRunState = st.state || "idle";
    if (!simIsRunning()) simReleaseAll();
    if (sim.drive_mode && sim.drive_mode !== simDriveMode && simIsRunning()) highlightSimDrive(sim.drive_mode);
    if (simDriveBadge) {
      const phase = st.state === "finalizing" ? "优化导出中…" : (SIM_PHASE_LABELS[sim.phase] || sim.phase || "--");
      simDriveBadge.textContent = st.state === "paused" ? "⏸ 已暂停" : phase;
    }
    const rnd = sim.render || null;
    if (rnd && (rnd.requested || rnd.ok || Number(rnd.frames || 0) > 0)) {
      const camNow = sim.render_cam || rnd.camera || simRenderCam;
      highlightSimCam(camNow);
      if (simRenderFpsSel && sim.render_fps && document.activeElement !== simRenderFpsSel) {
        const fv = String(Math.round(Number(sim.render_fps)));
        if ([...simRenderFpsSel.options].some((o) => o.value === fv)) simRenderFpsSel.value = fv;
      }
      simRenderEnabledNow = sim.render_enabled !== undefined ? Boolean(sim.render_enabled) : Boolean(rnd.enabled);
      if (simRenderToggleBtn) simRenderToggleBtn.textContent = simRenderEnabledNow ? "暂停画面" : "恢复画面";
      const camNames = { follow: "追尾", front: "正面", top: "俯视", side: "侧视" };
      if (simRenderBadge) {
        if (rnd.error) {
          simRenderBadge.textContent = `🎥 MotrixSim PBR 异常: ${rnd.error}`;
        } else if (Number(rnd.frames || 0) > 0) {
          const via = simRenderWs ? "WS 推流" : "轮询";
          const shown = simRenderClientFps > 0 ? ` · 显示 ${simRenderClientFps.toFixed(1)} FPS (${via})` : "";
          simRenderBadge.textContent =
            `🎥 MotrixSim 1.0 Vulkan PBR · ${camNames[camNow] || camNow} · ${simRenderEnabledNow ? `渲染 ${Number(rnd.fps || 0).toFixed(1)} FPS${shown}` : "画面已暂停"} · #${rnd.frames}`;
        } else {
          simRenderBadge.textContent = `🎥 MotrixSim 1.0 Vulkan PBR · 启动渲染引擎中…`;
        }
      }
      if (simIsRunning()) {
        if (Number(rnd.frames || 0) > 0) {
          startSimRenderStream();
        } else if (simRenderBox) {
          simRenderBox.style.display = "flex";
        }
      } else if (st.state === "completed" || st.state === "finalizing") {
        stopSimRenderStream(Number(rnd.frames || 0) > 0);
      } else {
        stopSimRenderStream(false);
      }
    } else if (!simIsRunning() || (rnd && rnd.requested === false)) {
      stopSimRenderStream(false);
    }
    const db3 = sim.db3 || null;
    if (simDb3Row) {
      if (db3 && db3.path) {
        simDb3Path = db3.path;
        simDb3Row.style.display = "flex";
        const ready = Boolean(db3.ready) && !simIsRunning() && st.state !== "finalizing";
        if (simDb3Text) {
          simDb3Text.textContent =
            `${ready ? "✅ 已录制 ROS 2 Bag" : "● 正在录制 ROS 2 Bag"} ${baseName(db3.path)} · ${db3.size_mb ?? 0} MB` +
            `${db3.messages ? ` · ${Number(db3.messages).toLocaleString()} 条消息` : ""}${db3.duration_s ? ` · ${db3.duration_s}s` : ""}`;
        }
        if (simReplayBtn) simReplayBtn.disabled = !ready;
      } else {
        simDb3Row.style.display = "none";
      }
    }
    if (bagStatsText && st.state !== "error") {
      const finalRmse = ate && hasMetric(ate.final_rmse_m) ? ` | PGO 后 RMSE=${fmtCm(ate.final_rmse_m)} (最大 ${fmtCm(ate.final_max_m)})` : "";
      const ateTxt = ate ? ` | ATE 实时 RMSE=${fmtCm(ate.rmse_m)} (当前 ${fmtCm(ate.cur_m)} · 最大 ${fmtCm(ate.max_m)})${finalRmse}` : "";
      const nv = sim.nav || null;
      let navTxt = "";
      if (nv && nv.planner) {
        const poseLbl = nv.pose_source === "gt" ? "真值" : "SLAM";
        navTxt = nv.planner === "robust_nav"
          ? ` | 导航=robust_nav C++ · ${nv.controller || "--"} · 定位 ${poseLbl}${hasMetric(nv.pose_err_mean_m) ? ` (误差均 ${fmtCm(nv.pose_err_mean_m)}/最大 ${fmtCm(nv.pose_err_max_m)})` : ""} · 规划 ${nv.plans ?? 0} 次 (失败 ${nv.plan_fail ?? 0}) · 到达 ${nv.goal_reached ?? 0} · 求解 ${nv.solve_ms ?? "--"}ms · 急停 ${nv.estops ?? 0}`
          : ` | 导航=内置简化跟随器${nv.error ? ` (${nv.error})` : ""}`;
      }
      bagStatsText.textContent =
        `引擎=MotrixSim 1.0 → C++ Robust-SLAM LIO [${st.config_profile || "sim"}] | 场景=${sim.scene || "--"} | ` +
        `仿真=${Number(sim.sim_time_s || 0).toFixed(1)}s (${Number(sim.rt_factor || 0).toFixed(2)}x 实时 · 设定 ${st.speed >= 16 ? "极速" : `${st.speed}x`}) | ` +
        `关键帧=${st.keyframes || 0} | 回环=${st.loops || 0} | ${Number(st.median_ms || 0).toFixed(1)}ms/帧 | ` +
        `里程 SLAM ${Number(st.path_m || 0).toFixed(1)}m / 真值 ${Number(sim.gt_path_m || 0).toFixed(1)}m${ateTxt} | ` +
        `已探索 ${Number(sim.explored_m2 || 0).toFixed(0)}m² · 边界 ${sim.frontiers ?? 0} | 接触 ${sim.contacts ?? 0} | 3D点=${st.points_accumulated}${navTxt}`;
    }
  }

  function decodeB64ToUint8(b64) {
    if (!b64) return new Uint8Array(0);
    const bin = atob(b64);
    const out = new Uint8Array(bin.length);
    for (let i = 0; i < bin.length; i++) out[i] = bin.charCodeAt(i);
    return out;
  }

  async function inspectSelectedBag() {
    const srcPath = bagSourceSel?.value || "";
    if (!srcPath) return;
    const profilePath = bagProfileSel?.value || "auto";
    if (bagInspectSummary) bagInspectSummary.textContent = "Step 2 · 正在探查 Bag 传感器与外参…";
    try {
      const info = await api.inspectBagSlamSource(srcPath, profilePath);
      const sm = info.summary || {};
      const mp = info.matched_profile || {};
      const sensors = Array.isArray(info.sensors) ? info.sensors : [];
      if (bagInspectSummary) {
        bagInspectSummary.textContent =
          `Step 2 · ${sm.format || "Bag"} · ${sm.size_mb ?? 0} MB · ${(sm.message_count || 0).toLocaleString()} 消息 · ` +
          `${sm.duration_s ?? 0}s · 匹配配置: ${mp.name || "generic"}（点击展开微调外参）`;
      }
      const lidars = sensors.filter((s) => s.kind === "lidar");
      const imus = sensors.filter((s) => s.kind === "imu");
      if (bagLidarTopicSel) {
        bagLidarTopicSel.innerHTML = lidars.length
          ? lidars.map((s) => `<option value="${escapeHtml(s.topic)}" ${s.active ? "selected" : ""}>${escapeHtml(s.topic)} (${s.count} · ${escapeHtml(s.frame_id || "—")})</option>`).join("")
          : `<option value="">自动</option>`;
      }
      if (bagImuTopicSel) {
        bagImuTopicSel.innerHTML = imus.length
          ? imus.map((s) => `<option value="${escapeHtml(s.topic)}" ${s.active ? "selected" : ""}>${escapeHtml(s.topic)} (${s.count} · ${escapeHtml(s.frame_id || "—")})</option>`).join("")
          : `<option value="">无 IMU</option>`;
      }
      const ext = mp.lidar_extrinsics || {};
      const setVal = (id, v) => { const el = container.querySelector(id); if (el && v !== undefined) el.value = String(v); };
      setVal("#bagExtX", ext.x ?? 0);
      setVal("#bagExtY", ext.y ?? 0);
      setVal("#bagExtZ", ext.z ?? 0);
      setVal("#bagExtR", ext.roll_deg ?? 0);
      setVal("#bagExtP", ext.pitch_deg ?? 0);
      setVal("#bagExtYaw", ext.yaw_deg ?? 0);
      if (bagMaxRangeInput && mp.max_range) bagMaxRangeInput.value = String(mp.max_range);
      if (bagFloorZPriorCb && mp.enable_floor_z_prior !== undefined) bagFloorZPriorCb.checked = Boolean(mp.enable_floor_z_prior);
      if (bagImuScaleSel) bagImuScaleSel.value = mp.imu_acc_scale || "auto";
    } catch (err) {
      if (bagInspectSummary) bagInspectSummary.textContent = `Step 2 · 探查失败: ${err.message}`;
    }
  }

  pullBagSlamLive3DCloud = async (force = false) => {
    if (!bagSlamLive3DActive || mapView !== "cloud3d") return;
    const now = performance.now();
    if (!force && now - bagSlamLastCloudPoll < 340) return;
    bagSlamLastCloudPoll = now;
    try {
      const reqSince = force ? 0 : bagLiveCursor;
      const reqRev = force ? -1 : bagLiveRev;
      const data = await api.getBagSlamCloud({ maxPoints: 450000, since: reqSince, rev: reqRev });
      if (!data) return;

      const mode = data.mode === "append" ? "append" : "replace";
      if (mode === "replace") {
        bagLiveCursor = 0;
      }
      bagLiveRev = Number(data.revision ?? 0);

      if (data.count > 0 && data.xyz_b64) {
        const xyzBytes = decodeB64ToUint8(data.xyz_b64);
        const lblBytes = decodeB64ToUint8(data.labels_b64);
        const positionsRaw = new Float32Array(xyzBytes.buffer, xyzBytes.byteOffset, data.count * 3);
        const hideCeiling = Boolean(bagHideCeilingCb?.checked);
        const positions = new Float32Array(data.count * 3);
        const colors = new Float32Array(data.count * 3);
        const minZ = Number.isFinite(data.bounds?.minZ) ? data.bounds.minZ : -0.3;
        const maxZ = Math.max(minZ + 1.2, Number.isFinite(data.bounds?.maxZ) ? Math.min(data.bounds.maxZ, 2.8) : 2.4);
        const zSpan = maxZ - minZ;

        let outCount = 0;
        for (let i = 0; i < data.count; i++) {
          const lbl = lblBytes[i] ?? 1;
          if (hideCeiling && lbl === 2) continue;
          const x = positionsRaw[i * 3];
          const y = positionsRaw[i * 3 + 1];
          const z = positionsRaw[i * 3 + 2];
          const o3 = outCount * 3;
          positions[o3] = x;
          positions[o3 + 1] = y;
          positions[o3 + 2] = z;
          if (lbl === 0) {
            // Ground: clean low-contrast cool slate so walls pop with razor clarity
            colors[o3] = 0.22;
            colors[o3 + 1] = 0.42;
            colors[o3 + 2] = 0.54;
          } else if (lbl === 2) {
            // Ceiling: dim indigo
            colors[o3] = 0.34;
            colors[o3 + 1] = 0.36;
            colors[o3 + 2] = 0.62;
          } else {
            // Walls / structure: crisp elevation palette (aqua -> emerald -> warm gold)
            const t = Math.max(0, Math.min(1, (z - minZ) / zSpan));
            colors[o3] = 0.16 + 0.82 * t;
            colors[o3 + 1] = 0.82 + 0.14 * Math.sin(t * Math.PI);
            colors[o3 + 2] = 0.96 - 0.70 * t;
          }
          outCount++;
        }

        bagLiveCursor = Number(data.total_count ?? (bagLiveCursor + data.count));
        const engineLbl = data.engine === "motrixsim_lio" ? "MotrixSim 1.0 仿真 LIO" : data.engine === "robust_slam_lio" ? "Best-Range LIO" : "SLAM";
        const ateHud = data.gt_ate && hasMetric(data.gt_ate.rmse_m) ? ` · ATE ${fmtCm(data.gt_ate.rmse_m)}` : "";
        const hudText =
          `3D 实时建图 (${engineLbl}) · ` +
          `${(data.total_count || outCount).toLocaleString()} 体素点 · KFs ${data.keyframes || 0} · 回环 ${data.loops || 0}${ateHud}`;

        cloudViewer.updateLiveCloud(positions, colors, {
          mode,
          count: outCount,
          totalCount: data.total_accumulated || data.total_count || outCount,
          bounds: data.bounds,
          hudText,
          preserveCamera: bagSlamCameraSeeded,
          pointSizeOverride: 0.055,
        });
        bagSlamCameraSeeded = true;
      }

      const traj = Array.isArray(data.trajectory) ? data.trajectory : [];
      const simGoal = Array.isArray(data.sim_goal) && data.sim_goal.length >= 2 && ["running", "paused"].includes(data.state)
        ? { x: Number(data.sim_goal[0]), y: Number(data.sim_goal[1]), yaw: 0 }
        : null;
      cloudViewer.setOverlays({
        pose: data.current_pose || null,
        goal: simGoal,
        path: traj,
        waypoints: [],
        virtualWalls: [],
        activeNav: true,
        slamTrajectory: true,
        gtPath: Array.isArray(data.gt_trajectory) ? data.gt_trajectory : null,
      });
      if (bagFollowPoseCb?.checked && data.current_pose && data.state === "running") {
        cloudViewer.followPose(data.current_pose);
      }
    } catch (_) {}
  };

  function stopBagSlamPoll() {
    if (bagSlamPollTimer) {
      clearInterval(bagSlamPollTimer);
      bagSlamPollTimer = null;
    }
  }

  function highlightBagSpeed(spd) {
    bagSelectedSpeed = Number(spd) || 1.0;
    bagSpeedBtns.forEach((b) => {
      const active = Math.abs(Number(b.dataset.speed) - bagSelectedSpeed) < 0.05;
      b.style.background = active ? "var(--accent-light)" : "";
      b.style.color = active ? "var(--accent)" : "";
    });
  }

  async function refreshBagSources(selectPath = null) {
    if (!bagSourceSel) return;
    try {
      const res = await api.listBagSlamSources();
      const list = Array.isArray(res?.sources) ? res.sources : [];
      const profiles = Array.isArray(res?.profiles) ? res.profiles : [];
      if (bagProfileSel) {
        const prev = bagProfileSel.value || "auto";
        bagProfileSel.innerHTML = [
          `<option value="auto">配置: 自动匹配 YAML (按话题)</option>`,
          ...profiles.map((p) => `<option value="${escapeHtml(p.path)}">${escapeHtml(p.name)}</option>`),
          `<option value="generic">配置: 通用默认 (无外参)</option>`,
        ].join("");
        if ([...bagProfileSel.options].some((o) => o.value === prev)) bagProfileSel.value = prev;
      }
      bagSourcesLoaded = true;
      if (!list.length) {
        bagSourceSel.innerHTML = `<option value="">暂无可用 Bag/PCD，点击右侧「上传 Bag/PCD」</option>`;
        return;
      }
      bagSourceSel.innerHTML = list
        .map((s) => `<option value="${escapeHtml(s.path)}">[${escapeHtml(s.format.toUpperCase())}] ${escapeHtml(s.name)} (${s.size_mb} MB · ${escapeHtml(s.category)})</option>`)
        .join("");
      if (selectPath) bagSourceSel.value = selectPath;
      inspectSelectedBag();
    } catch (err) {
      bagSourceSel.innerHTML = `<option value="">扫描失败: ${escapeHtml(err.message)}</option>`;
    }
  }

  function renderBagSlamStatus(st) {
    if (!st) return;
    const s = st.state || "idle";
    if (bagStateBadge) {
      const mapLbl = { idle: "空闲", loading: "解码中…", running: `建图中 ${st.speed >= 16 ? "极速" : `${st.speed}x`}`, paused: "已暂停", finalizing: "PGO 优化导出中…", completed: "建图完成", error: "失败" };
      const mapCls = { idle: "badge-no_result", loading: "badge-pending", running: "badge-running", paused: "badge-pending", finalizing: "badge-pending", completed: "badge-passed", error: "badge-failed" };
      bagStateBadge.textContent = mapLbl[s] || s;
      bagStateBadge.className = `badge ${mapCls[s] || "badge-info"}`;
    }
    if (bagProgressBar) bagProgressBar.style.width = `${Math.min(100, Math.max(0, Number(st.progress_pct || 0)))}%`;
    if (st.has_preview && bagPreviewImg) {
      bagPreviewImg.src = `/api/navigation/bag-slam/map.png?_t=${Date.now()}`;
      bagPreviewImg.style.display = "block";
      if (bagPlaceholder) bagPlaceholder.style.display = "none";
    }
    if (bagStatsText) {
      if (s === "error") {
        bagStatsText.textContent = `建图报错: ${st.last_error || "未知错误"}`;
      } else if (st.engine === "motrixsim_lio") {
        // rendered by renderSimStatus below
      } else if (st.engine === "robust_slam_lio") {
        bagStatsText.textContent =
          `引擎=Robust-SLAM C++ LIO [${st.config_profile || "auto"} · ${st.imu_unit || "auto"}] | 源=${st.source_name || "--"} | ` +
          `进度=${st.frames_done}/${st.frames_total} (${st.progress_pct}%) | 倍速=${st.speed}x | ` +
          `关键帧=${st.keyframes || 0} | 回环=${st.loops || 0} | 耗时=${Number(st.median_ms || 0).toFixed(1)}ms/帧 | ` +
          `里程=${Number(st.path_m || 0).toFixed(1)}m | 3D点=${st.points_accumulated}`;
      } else {
        bagStatsText.textContent =
          `源=${st.source_name || "--"} (${st.source_format || "--"}) | 进度=${st.frames_done}/${st.frames_total} (${st.progress_pct}%) | ` +
          `模拟时长=${st.sim_time_s}s/${st.sim_duration_s}s | 倍速=${st.speed}x | 累积3D点=${st.points_accumulated} | 栅格=${st.grid_width}x${st.grid_height} (${st.resolution}m)`;
      }
    }
    const pauseBtn = container.querySelector("#btnBagSlamPause");
    if (pauseBtn) pauseBtn.textContent = s === "paused" ? "▶ 继续" : "⏸ 暂停";
    if (st.engine === "motrixsim_lio") {
      renderSimStatus(st);
    } else {
      simEngineActive = false;
      simReleaseAll();
      stopSimRenderStream(false);
      if (simDriveBadge) simDriveBadge.textContent = "未运行";
    }
    if (st.has_live_cloud && bagSlamLive3DActive) {
      pullBagSlamLive3DCloud(s === "completed");
    }
    if (s === "completed" || s === "error" || s === "idle") {
      stopBagSlamPoll();
    }
  }

  function startBagSlamPoll() {
    stopBagSlamPoll();
    bagSlamPollTimer = setInterval(async () => {
      try {
        renderBagSlamStatus(await api.getBagSlamStatus());
      } catch (_) {}
    }, 260);
  }

  bagSpeedBtns.forEach((btn) => {
    btn.addEventListener("click", async () => {
      const spd = Number(btn.dataset.speed) || 1.0;
      highlightBagSpeed(spd);
      try {
        const st = await api.setBagSlamSpeed(spd);
        renderBagSlamStatus(st);
        notify(`${slamSrcMode === "sim" ? "仿真" : "Bag 回放"}建图倍速已切换为 ${spd >= 16 ? "极速" : `${spd}x`}`, "info");
      } catch (err) {
        notify(`切换倍速失败: ${err.message}`, "error");
      }
    });
  });

  container.querySelector("#btnBagSlamRefresh")?.addEventListener("click", () => refreshBagSources());
  container.querySelector("#btnBagSlamUpload")?.addEventListener("click", () => bagFileInput?.click());
  bagFileInput?.addEventListener("change", async () => {
    const file = bagFileInput.files?.[0];
    if (!file) return;
    try {
      notify(`正在上传 ${file.name} (${(file.size / 1048576).toFixed(1)} MB)...`, "info");
      const up = await api.uploadBagSlamFile(file);
      await refreshBagSources(up.path);
      notify(`已上传建图源 ${up.name}，点击「开始建图」即可回放`, "success");
    } catch (err) {
      notify(`上传 Bag 失败: ${err.message}`, "error");
    } finally {
      bagFileInput.value = "";
    }
  });

  bagSourceSel?.addEventListener("change", () => inspectSelectedBag());
  bagProfileSel?.addEventListener("change", () => inspectSelectedBag());

  container.querySelector("#btnBagSlamStart")?.addEventListener("click", async () => {
    const res = parseFloat(container.querySelector("#bagSlamResInput")?.value || "0.05") || 0.05;
    const num = (id, def = 0) => {
      const v = parseFloat(container.querySelector(id)?.value);
      return Number.isFinite(v) ? v : def;
    };
    const resetLiveView = () => {
      previewRoute = null;
      goalPose = null;
      bagLiveRev = -1;
      bagLiveCursor = 0;
      bagSlamLive3DActive = true;
      bagSlamCameraSeeded = false;
      cloudViewer.clearLiveCloud();
      setMapView("cloud3d");
    };
    if (slamSrcMode === "sim") {
      const scene = simSceneSel?.value || "";
      if (!scene) {
        notify("请先选择一个可用的 MotrixSim 1.0 仿真场景。", "error");
        return;
      }
      try {
        const wantRender = Boolean(simRenderCb?.checked);
        const st = await api.startSimSlam({
          scene,
          drive_mode: simDriveMode,
          speed: bagSelectedSpeed,
          resolution: res,
          max_time_s: num("#simSlamMaxTime", 900),
          record_db3: Boolean(container.querySelector("#simSlamRecordDb3")?.checked),
          auto_finish: Boolean(container.querySelector("#simSlamAutoFinish")?.checked),
          render: wantRender,
          render_camera: simRenderCam,
          render_fps: Number(simRenderFpsSel?.value) || 30,
          planner: (container.querySelector("#simSlamPlannerSel")?.value || "robust_nav:holonomic_mpc").split(":")[0],
          nav_controller: (container.querySelector("#simSlamPlannerSel")?.value || "robust_nav:holonomic_mpc").split(":")[1] || "holonomic_mpc",
          nav_pose: container.querySelector("#simSlamNavPoseSel")?.value || "slam",
        });
        resetLiveView();
        simDb3Path = "";
        stopSimRenderStream(false);
        if (wantRender && simRenderBox) simRenderBox.style.display = "flex";
        renderBagSlamStatus(st);
        startBagSlamPoll();
        notify(
          `已启动 MotrixSim 1.0 仿真建图（${scene} · ${simDriveMode === "auto" ? "自主探索" : "手动遥控"} · ${wantRender ? "Vulkan PBR 实时渲染" : "0 显存纯物理"}）`,
          "success"
        );
      } catch (err) {
        notify(`启动仿真建图失败: ${err.message}`, "error");
      }
      return;
    }
    const srcPath = bagSourceSel?.value || "";
    if (!srcPath) {
      notify("请先选择一个 Bag/PCD 数据源或点击上传。", "error");
      return;
    }
    const profilePath = bagProfileSel?.value || "auto";
    const lidarExt = {
      x: num("#bagExtX", 0),
      y: num("#bagExtY", 0),
      z: num("#bagExtZ", 0),
      roll_deg: num("#bagExtR", 0),
      pitch_deg: num("#bagExtP", 0),
      yaw_deg: num("#bagExtYaw", 0),
    };
    const sensorOverrides = {
      lidar_topic: bagLidarTopicSel?.value || "",
      imu_topic: bagImuTopicSel?.value || "",
      lidar_extrinsics: lidarExt,
      imu_extrinsics: lidarExt,
      imu_acc_scale: bagImuScaleSel?.value || "auto",
      max_range: num("#bagMaxRangeInput", 30),
      enable_floor_z_prior: Boolean(bagFloorZPriorCb?.checked),
    };
    try {
      const st = await api.startBagSlam({
        source_path: srcPath,
        speed: bagSelectedSpeed,
        resolution: res,
        profile_path: profilePath,
        sensor_overrides: sensorOverrides,
      });
      // Clear any stale static A* preview route & reset incremental cursor
      resetLiveView();
      renderBagSlamStatus(st);
      startBagSlamPoll();
      const engTag = st.engine === "robust_slam_lio" ? `Robust-SLAM C++ LIO (${st.config_profile || "auto"})` : "渐进 SLAM";
      notify(`已启动 ${engTag}（${bagSelectedSpeed}x 倍速，${res}m）— Best-Range 3D 点云实时增量建图中`, "success");
    } catch (err) {
      notify(`启动建图失败: ${err.message}`, "error");
    }
  });

  bagHideCeilingCb?.addEventListener("change", () => {
    if (bagSlamLive3DActive) pullBagSlamLive3DCloud(true);
  });

  container.querySelector("#btnBagSlamView3D")?.addEventListener("click", () => {
    bagSlamLive3DActive = true;
    setMapView("cloud3d");
    pullBagSlamLive3DCloud(true);
    notify("已切换至 3D 实时建图视口（可拖拽旋转观察点云生长与 LIO 轨迹）", "info");
  });

  container.querySelector("#btnBagSlamPause")?.addEventListener("click", async () => {
    try {
      const cur = await api.getBagSlamStatus();
      const next = cur.state === "paused" ? await api.resumeBagSlam() : await api.pauseBagSlam();
      renderBagSlamStatus(next);
      if (next.state === "running") startBagSlamPoll();
    } catch (err) {
      notify(`操作失败: ${err.message}`, "error");
    }
  });

  container.querySelector("#btnBagSlamStop")?.addEventListener("click", async () => {
    try {
      simReleaseAll();
      const st = await api.stopBagSlam();
      renderBagSlamStatus(st);
      if (st.engine === "motrixsim_lio") {
        notify("已请求结束仿真建图：正在执行全局 PGO 优化并导出高精 3D 地图…", "info");
      } else {
        stopBagSlamPoll();
        notify("已停止 Bag 建图回放", "info");
      }
    } catch (err) {
      notify(`停止失败: ${err.message}`, "error");
    }
  });

  container.querySelector("#btnBagSlamSave")?.addEventListener("click", async () => {
    const customName = container.querySelector("#bagSlamSaveName")?.value.trim() || "";
    try {
      const res = await api.saveBagSlamMap({ name: customName });
      const mid = res?.map?.id;
      bagSlamLive3DActive = false;
      notify(`已固化 3D+2D 建图结果到地图库 (${mid || "custom"})`, "success");
      await refreshMapCatalog(api.currentRobotId, mid || null);
    } catch (err) {
      notify(`固化地图失败: ${err.message}`, "error");
    }
  });

  highlightBagSpeed(bagSelectedSpeed);
  highlightSimDrive("auto");
  highlightSimCam("follow");
  setSlamSrcMode(new URLSearchParams(location.search).get("slam") === "sim" ? "sim" : "bag");
  refreshBagSources();
  // Resume an in-flight run after a page reload (e.g. a long MotrixSim exploration)
  api.getBagSlamStatus().then((st) => {
    if (!st) return;
    if (st.engine === "motrixsim_lio") setSlamSrcMode("sim");
    if (["loading", "running", "paused", "finalizing"].includes(st.state)) {
      bagSlamLive3DActive = true;
      renderBagSlamStatus(st);
      startBagSlamPoll();
    } else if (st.state === "completed") {
      renderBagSlamStatus(st);
    }
  }).catch(() => {});
  const onBlurSim = () => simKeyRouter(null, false);
  window.addEventListener("blur", onBlurSim);

  const g1StackPanel = createG1StackPanel(container.querySelector("#navG1StackMount"), {
    embedded: true,
    onPullLiveMap: () => container.querySelector("#navFetchLiveMapBtn")?.click(),
  });
  const g1ReconfigurePanel = createG1ReconfigurePanel(container.querySelector("#navG1ReconfigureMount"));
  let g1LiveMapTimer = null;
  let g1LiveMapInFlight = false;
  let g1ModeActive = false;
  let g1LiveMapTick = 0;

  function ensureG1LiveMapAutoRefresh(active) {
    g1ModeActive = active;
    if (active && !g1LiveMapTimer) {
      g1LiveMapTimer = setInterval(async () => {
        if (!g1ModeActive || g1LiveMapInFlight) return;
        if (activeMap?.id && activeMap.id !== "g1_live_map") return;
        if (!container.closest(".tab-panel.active")) return;
        g1LiveMapInFlight = true;
        g1LiveMapTick++;
        try {
          if (mapView === "cloud3d") {
            // Keep 2D ray-carved /map grid fresh every ~4.5s in background so 3D dynamic carving tracks walked corridors!
            if (!activeMap || activeMap.id !== "g1_live_map" || !styledMapCache.grid || g1LiveMapTick % 3 === 0) {
              const res = await api.fetchLiveNavMap();
              if (res?.ok && res?.map?.image_url) {
                activeMap = res.map;
                mapYaml = {
                  resolution: Number(res.map.yaml?.resolution) || 0.15,
                  origin: Array.isArray(res.map.yaml?.origin) ? res.map.yaml.origin : [-15.0, -15.0, 0],
                  width: Number(res.map.yaml?.width) || 200,
                  height: Number(res.map.yaml?.height) || 200,
                };
                if (mapSelect.value !== "g1_live_map") {
                  mapSelect.innerHTML = `<option value="g1_live_map">${escapeHtml(res.map.name)}</option>`;
                  mapSelect.value = "g1_live_map";
                }
                const bgImg = new Image();
                bgImg.onload = () => {
                  mapImage = bgImg;
                  styledMapCache = { key: null, dark: null, light: null, bounds: null, grid: null };
                  buildStyledMap(bgImg);
                  updateResolutionBadge();
                  sync2dFloorOverlay();
                  if (lastG1LiveCloudRes && mapView === "cloud3d") {
                    renderG1LiveCloud(lastG1LiveCloudRes, true);
                  }
                };
                bgImg.src = res.map.image_url;
              }
            }
            await ensureActiveCloud(g1LiveCloudLoadedOnce);
          } else {
            const res = await api.fetchLiveNavMap();
            if (res?.ok && res?.map?.image_url) {
              const liveMap = res.map;
              const firstLoad = activeMap?.id !== "g1_live_map";
              activeMap = liveMap;
              mapYaml = {
                resolution: Number(liveMap.yaml?.resolution) || 0.15,
                origin: Array.isArray(liveMap.yaml?.origin) ? liveMap.yaml.origin : [-15.0, -15.0, 0],
                width: Number(liveMap.yaml?.width) || 200,
                height: Number(liveMap.yaml?.height) || 200,
              };
              const existingIdx = mapCatalog.findIndex((m) => m.id === "g1_live_map");
              if (existingIdx >= 0) mapCatalog[existingIdx] = liveMap;
              else mapCatalog.unshift(liveMap);
              if (firstLoad || mapSelect.value !== "g1_live_map") {
                mapSelect.innerHTML = mapCatalog
                  .map((m) => `<option value="${escapeHtml(m.id)}">${escapeHtml(m.name)}</option>`)
                  .join("");
                mapSelect.value = "g1_live_map";
                if (saveLiveMapBtn) saveLiveMapBtn.hidden = false;
              }
              updateResolutionBadge();
              const noteEl = container.querySelector("#mapCloudNote");
              if (noteEl) {
                noteEl.textContent = `实机直连 Unitree G1 (10.30.40.178) · ROS 2 /map 每 1.5s 自动刷新 (${mapYaml.width}×${mapYaml.height} · ${mapYaml.resolution}m/pix，真实雷达建图，非本地仿真)`;
              }
              load2DImage(liveMap.image_url, !firstLoad);
            }
          }
        } catch (_err) {
          // container might be stopped; ignore quietly
        } finally {
          g1LiveMapInFlight = false;
        }
      }, 1500);
    } else if (!active && g1LiveMapTimer) {
      clearInterval(g1LiveMapTimer);
      g1LiveMapTimer = null;
    }
  }

  // Activate default 2D+3D fused point cloud navigation view once all sub-controllers are initialized
  setCloudMode("pick_goal");
  setMapView("cloud3d");

  return {
    update(state) {
      if (!state) return;
      g1StackPanel.update(state);
      g1ReconfigurePanel.update(state);
      const desc = state.descriptor || {};
      const isG1 = desc.connector_type === "g1_robust_slam";
      const bagCard = container.querySelector("#bagSlamWorkbenchCard");
      if (bagCard) bagCard.hidden = isG1;
      const robustCard = container.querySelector("#navRobustEngineCard");
      if (robustCard) robustCard.hidden = isG1;
      ensureG1LiveMapAutoRefresh(isG1);
      const obs = state.observation || {};
      const auth = state.authority || {};
      const nav = obs.navigation || {};
      const navCap = !!(desc.capabilities && desc.capabilities.navigation);
      mapSupported = navCap;
      if (!navCap) {
        stopHold();
        mapInteractions.reset();
        cloudViewer.setActive(false);
      }

      const notSupportedEl = container.querySelector("#navNotSupportedCard");
      const mainWrapper = container.querySelector("#navMainWrapper");
      if (!navCap) {
        if (notSupportedEl) notSupportedEl.style.display = "block";
        if (mainWrapper) mainWrapper.style.opacity = "0.4";
        return;
      } else {
        if (notSupportedEl) notSupportedEl.style.display = "none";
        if (mainWrapper) mainWrapper.style.opacity = "1.0";
      }

      if (mapCatalogLoadedFor !== desc.id) {
        refreshMapCatalog(desc.id);
      }

      currentNavMode = nav.mode || "MANUAL";
      const modeBadge = container.querySelector("#navCurrentModeBadge");
      if (modeBadge) {
        modeBadge.textContent = currentNavMode;
        modeBadge.className = `badge ${currentNavMode === "NAVIGATION" ? "badge-running" : currentNavMode === "FAULT" ? "badge-failed" : "badge-no_result"}`;
      }

      isSpinning = !!nav.localization_spin_active;
      const spinBtn = container.querySelector("#navSpinToggleBtn");
      if (spinBtn) {
        spinBtn.textContent = isSpinning ? "停止定位旋转 (运行中)" : "启动定位旋转";
        spinBtn.className = isSpinning ? "btn btn-sm btn-danger" : "btn btn-sm";
      }

      const teleopBadge = container.querySelector("#navTeleopStatusBadge");
      if (teleopBadge) {
        if (!auth.lease_active) {
          teleopBadge.textContent = "未获取 Lease (只读)";
          teleopBadge.className = "badge badge-no_result";
        } else if (currentNavMode === "MANUAL") {
          teleopBadge.textContent = "MANUAL 允许按住微动";
          teleopBadge.className = "badge badge-passed";
        } else {
          teleopBadge.textContent = `${currentNavMode} 模式中`;
          teleopBadge.className = "badge badge-pending";
        }
      }

      if (nav.pose_map) {
        latestRobotPose = {
          x: Number(nav.pose_map.x) || 0,
          y: Number(nav.pose_map.y) || 0,
          yaw: Number(nav.pose_map.yaw) || 0,
        };
        const odomXY = container.querySelector("#navOdomXY");
        const odomYaw = container.querySelector("#navOdomYaw");
        if (odomXY) odomXY.textContent = `${latestRobotPose.x.toFixed(3)}m, ${latestRobotPose.y.toFixed(3)}m`;
        if (odomYaw) odomYaw.textContent = `${((latestRobotPose.yaw * 180) / Math.PI).toFixed(1)}°`;
      }

      if (nav.chassis_vel) {
        const velEl = container.querySelector("#navOdomVel");
        const omegaEl = container.querySelector("#navOdomOmega");
        if (velEl) velEl.textContent = `${Number(nav.chassis_vel.vx || 0).toFixed(2)}, ${Number(nav.chassis_vel.vy || 0).toFixed(2)} m/s`;
        if (omegaEl) omegaEl.textContent = `${Number(nav.chassis_vel.omega || 0).toFixed(2)} rad/s`;
      }

      if (Array.isArray(nav.path_points)) {
        plannedPath = nav.path_points;
      }
      latestPathSource = nav.path_source || "";
      if (Array.isArray(nav.mppi_rollout)) {
        liveMppiRollout = nav.mppi_rollout;
      }
      if (Array.isArray(nav.tracked_obstacles)) {
        liveTrackedObstacles = nav.tracked_obstacles;
      }

      // Bind live P0+P1 Recovery, Dynamic Tracking & Zone Speed telemetry
      const recBadge = container.querySelector("#navRecoveryBadge");
      if (recBadge) {
        const rb = formatRecoveryBadge(nav.recovery_level, nav.recovery_state);
        recBadge.textContent = rb.text;
        recBadge.className = `badge ${rb.cls}`;
      }
      const dynEl = container.querySelector("#navDynTrackCount");
      if (dynEl) {
        const dynCnt = simPreview?.tracked_obstacles?.length || liveTrackedObstacles.length || 0;
        dynEl.textContent = `${dynCnt} 目标`;
      }
      const spdCapEl = container.querySelector("#navEffSpeedCap");
      if (spdCapEl) {
        const effCap = Number(nav.effective_speed_limit_mps || nav.active_speed_limit_mps) || 0.65;
        spdCapEl.textContent = `${effCap.toFixed(2)} m/s${nav.in_speed_zone ? " (限速区)" : ""}`;
        spdCapEl.className = nav.in_speed_zone ? "k-val warn" : "k-val";
      }
      if (!robustConfigSynced && nav.controller_type) {
        const ctrlSel = container.querySelector("#navRobustCtrlSelect");
        const routeSel = container.querySelector("#navRobustRouteSelect");
        const cbfChk = container.querySelector("#navRobustCbfChk");
        const recChk = container.querySelector("#navRobustRecChk");
        const presetSel = container.querySelector("#navTechPresetSelect");
        const s1El = container.querySelector("#navStage1Chk");
        const s2El = container.querySelector("#navStage2Chk");
        const s3El = container.querySelector("#navStage3Chk");
        const s4aEl = container.querySelector("#navStage4aChk");
        const s4bEl = container.querySelector("#navStage4bChk");
        if (ctrlSel) ctrlSel.value = nav.controller_type;
        if (routeSel && nav.routing_mode) routeSel.value = nav.routing_mode;
        if (cbfChk && typeof nav.predictive_dynamic_cbf === "boolean") cbfChk.checked = nav.predictive_dynamic_cbf;
        if (recChk && typeof nav.recovery_enabled === "boolean") recChk.checked = nav.recovery_enabled;
        if (s1El && typeof nav.stage1_quad_esdf === "boolean") s1El.checked = nav.stage1_quad_esdf;
        if (s2El && typeof nav.stage2_lookahead_mpc === "boolean") s2El.checked = nav.stage2_lookahead_mpc;
        if (s3El && typeof nav.stage3_rog_frontend === "boolean") s3El.checked = nav.stage3_rog_frontend;
        if (s4aEl && typeof nav.stage4a_adaptive_wheel === "boolean") s4aEl.checked = nav.stage4a_adaptive_wheel;
        if (s4bEl && typeof nav.stage4b_subscan_batch === "boolean") s4bEl.checked = nav.stage4b_subscan_batch;
        if (presetSel && nav.enhancement_preset) presetSel.value = nav.enhancement_preset;
        robustConfigSynced = true;
      }
      if (nav.enhancement_preset) {
        updateTechPresetBadge(nav.enhancement_preset, nav.rog_obstacle_cells || 0, nav.rog_update_ms || 0);
      }

      if (nav.goal_map && !isDraggingGoal) {
        goalPose = {
          x: Number(nav.goal_map.x) || 0,
          y: Number(nav.goal_map.y) || 0,
          yaw: Number(nav.goal_map.yaw) || 0,
        };
      }

      if (goalPose) recomputePreviewRoute(false);
      if (cloudWaypoints.length > 0 && cloudTravGrid) recomputeCloudRoute(false);
      if (mapView === "occupancy2d") {
        syncCanvasSize(false);
        syncAnimLoop();
      }
      drawMap();
      syncCloudOverlays();
    },
    destroy() {
      stopBagSlamPoll();
      ensureG1LiveMapAutoRefresh(false);
      stopHold();
      stopJoystick(false);
      clearInterval(gamepadPollTimer);
      stopAnimLoop();
      cleanupTb1();
      cleanupTb2();
      if (stageEl) stageEl.removeEventListener("contentvisibilityautostatechange", onStageCvChange);
      if (mapResizeObserver) mapResizeObserver.disconnect();
      window.removeEventListener("keydown", onKeyDown);
      window.removeEventListener("keyup", onKeyUpSim);
      window.removeEventListener("blur", onBlurSim);
      simReleaseAll();
      stopSimRenderStream(false);
      window.removeEventListener("blur", onWindowBlur);
      mapInteractions.destroy();
      cloudViewer.destroy();
    },
  };
}
