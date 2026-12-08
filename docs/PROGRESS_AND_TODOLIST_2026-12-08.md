# Motrix Loop 机器人控制页：进展对照报告与可执行 TodoList

> **对照快照：2026-12-01 基线（`7873ac9`） → 2026-12-08 现状（`c370abd`）**
> - **当前工作台仓**：`motrix_robot_web@feat/robust-nav-p0-p1-unified`（`c370abd`，已同步至 `https://github.com/Sspacegray/loop_control_web` 的 `main` 与开发分支）
> - **线上实测部署**：`omah:8096`（`motrix-robot-web.service`，对接真机 `10.30.20.48` 只读镜像）+ `omah:8098`（MotrixSim 720p Vulkan PBR 镜像）+ 本地 `127.0.0.1:18096`
> - **目标合入权威基线**：`loop@main`（Vue 3 / Quasar + NestJS / PG）、`motrix-edge@master`（FastAPI `/v1/*`）、`ADR-0010`（唯一 Web 产品 Loop + 无头现场组件 Edge）

---

## 一、核心量化变化（2026-12-01 → 2026-12-08）

| 指标 | 2026-12-01 基线 (`7873ac9`) | 2026-12-08 现状 (`c370abd`) | 增量变化 |
| :--- | :--- | :--- | :--- |
| **后端 API / WS 路由数** | 108 路由 | **121 路由** | **+13 路由**（Bag-SLAM 建图/云流、相机手眼标定、Edge WebRTC/推理扩展等） |
| **自动化回归测试** | 188 项（122 Py + 66 JS） | **197 项（128 Py + 69 JS）全绿** | **+9 项**（含 `test_piper_motrix_edge.py` / `test_bag_slam.py` / `test_workspace_cloud.mjs`） |
| **代码增量** | 基线 | **8 个核心 Commit，21 个文件** | **+6,594 / -216 行** |
| **Piper 真实 Edge 联调** | 仅模拟/契约设计 | **已对 `10.30.20.48` 真机实测跑通** | 真机 14D 关节（22 Hz）、三路实机相机、免 Lease 只读同步、1.97 mm 手眼标定 |
| **3D 仿真与渲染能力** | 仅浏览器 Three.js URDF | **Three.js 60fps 平滑 + MotrixSim 720p PBR + 桌面物体 3D 成像** | 补齐真实光照 PBR 镜像与类 GraspNet 桌面点云+物体框 |
| **Bag 回放建图能力** | 仅静态加载已有 `.pcd`/`.png` | **原生 C++17 Robust-SLAM 15D ESKF LIO + 实时 3D 生长** | 实测 1.68 GB 真实 LiDAR+IMU Bag（6.2 ms/帧，0.5x–8x 动态变速） |

---

## 二、具体做了什么（2026-12-01 之后已落地并实证的 7 大交付）

### 1. `motrix-edge /v1` 全协议对齐 + WebRTC 多相机 + 动态策略推理面板（`264ae1b`）
- **改动文件**：[edge.py](file:///Users/wubinxin/work/DEPLOY/motrix_robot_web/backend/motrix_robot_web/connectors/edge.py)、[perception.js](file:///Users/wubinxin/work/DEPLOY/motrix_robot_web/frontend/js/tabs/perception.js)、[policy.js](file:///Users/wubinxin/work/DEPLOY/motrix_robot_web/frontend/js/tabs/policy.js)、[test_piper_motrix_edge.py](file:///Users/wubinxin/work/DEPLOY/motrix_robot_web/tests/test_piper_motrix_edge.py)
- **实装能力**：
  - 完整对齐 `motrix-edge` 真实 FastAPI+EdgeNode 协议（`X-Edge-Id`、`action_dims: {joint:12, gripper:2}`、14D 双臂与 7D 单臂自动映射、`/v1/infers/config` prompt 兼容）。
  - 新增 Edge WebRTC 多路视频播放器与动态 `openpi` / `lerobot-act` 推理服务连接、RTC、Rollout 与 Prompt 配置面板。

### 2. 免 Lease 只读镜像同步：不抢同事控制权即可看真机画面与动作（`7bd6809`）
- **改动文件**：[edge.py](file:///Users/wubinxin/work/DEPLOY/motrix_robot_web/backend/motrix_robot_web/connectors/edge.py)、[app.py](file:///Users/wubinxin/work/DEPLOY/motrix_robot_web/backend/motrix_robot_web/app.py)
- **实装能力**：
  - 针对同事正在使用 `10.30.20.48:8000`（`purpose="capture"`）的场景，严守安全红线：**绝不申请/伪造 Lease、绝不发写命令**。
  - 自动伴随连接只读 `robot-pipeline`（`:8090/observe`），实时同步 `cam_head` / `cam_left_wrist` / `cam_right_wrist` 真机 JPEG 画面（~50 KB/帧）与 14D 双臂关节态。

### 3. 3D 运动镜像流畅化 + 顶栏频率/延迟指示稳态化（`5be416f`、`24e2436`）
- **改动文件**：[edge.py](file:///Users/wubinxin/work/DEPLOY/motrix_robot_web/backend/motrix_robot_web/connectors/edge.py)、[robot-model-viewer.js](file:///Users/wubinxin/work/DEPLOY/motrix_robot_web/frontend/js/robot-model-viewer.js)、[app.js](file:///Users/wubinxin/work/DEPLOY/motrix_robot_web/frontend/js/app.js)、[style.css](file:///Users/wubinxin/work/DEPLOY/motrix_robot_web/frontend/css/style.css)
- **实装能力**：
  - 接入轻量 20 Hz `GET :8090/v1/motion/state`（仅 2.2 KB JSON，含真实关节速度与力矩），SSE 提升至 25 Hz（`0.04s`），Three.js 端采用 60 fps 临界阻尼 `rAF` 插值，彻底消除 3D 机械臂跳帧卡顿（实测 `22.1 Hz` 稳定同步）。
  - 顶栏 `#headerConnAge` 改为 1 Hz 滑动平均 + `tabular-nums` 等宽显示（如 `34ms · 22Hz`），不再高频闪烁跳动。

### 4. 方案 B：MotrixSim 720p Vulkan PBR 实时只读镜像引擎（`0e746ed`、`b6beee4`）
- **改动文件**：[motrixsim_mirror_viewer.py](file:///Users/wubinxin/work/DEPLOY/motrix_robot_web/scripts/motrixsim_mirror_viewer.py)、[joints.js](file:///Users/wubinxin/work/DEPLOY/motrix_robot_web/frontend/js/tabs/joints.js)
- **实装能力**：
  - 独立部署于 `omah:8098`（单向只读订阅 `ws://127.0.0.1:8096/ws/motrix`，零驱动加载、零反向控制），组装 `tableroom_mx.xml` + `piper_mx.xml` + `piper_left_mx.xml`，开启 ACES + SSGI + KTX2 Studio IBL + 2048px 阴影，输出 `1280×720 JPEG Q92` 高清 PBR 视频流。
  - 在「关节 / 3D」页内嵌实时画面，支持 **6 套 PBR 场景**（浅橡木、白实验室、深胡桃木、亚麻垫、格子垫、暗色 URDF）与 **6 个机位视角**（等轴、正面、侧面、俯视、`cam_head`、`cam_right_wrist`）一键切换。

### 5. 类 GraspNet 机械臂前方 3D 桌面物体成像（`86b8853`）
- **改动文件**：[workspace-cloud.js](file:///Users/wubinxin/work/DEPLOY/motrix_robot_web/frontend/js/workspace-cloud.js)、[robot-model-viewer.js](file:///Users/wubinxin/work/DEPLOY/motrix_robot_web/frontend/js/robot-model-viewer.js)、[joints.js](file:///Users/wubinxin/work/DEPLOY/motrix_robot_web/frontend/js/tabs/joints.js)、[edge.py](file:///Users/wubinxin/work/DEPLOY/motrix_robot_web/backend/motrix_robot_web/connectors/edge.py)、[test_workspace_cloud.mjs](file:///Users/wubinxin/work/DEPLOY/motrix_robot_web/tests/test_workspace_cloud.mjs)
- **实装能力**：
  - 新增 `GET /api/robots/{robot_id}/workspace/camera-calibration`，直接解析真机 `10.30.20.48:8090/v1/cameras` 的实时手眼标定外参（实测 `RMS = 1.97 mm`，自动完成 `left_base → URDF base_link` 变换）。
  - 浏览器端零额外 GPU 显存开销（不抢占 `omah` 上 `pi05` 仅剩 1.1 GB 的显存），在 Three.js 机械臂正前方实时重建 **18,677 个彩色 3D 点云 + 3D 物体立体包围盒 + `cam_head` 视锥线框**；实测真机画面精准检出桌面 2 个真实物体且自动剔除背景墙与臂体边缘。

### 6. 方案 2：原生 C++17 Robust-SLAM 15D ESKF LIO Bag 建图与实时 3D 生长（`b6beee4`、`c370abd`）
- **改动文件**：[robust_lio_bag_runner.cpp](file:///Users/wubinxin/work/DEPLOY/motrix_robot_web/scripts/robust_lio_bag_runner.cpp)、[bag_slam.py](file:///Users/wubinxin/work/DEPLOY/motrix_robot_web/backend/motrix_robot_web/bag_slam.py)、[navigation.js](file:///Users/wubinxin/work/DEPLOY/motrix_robot_web/frontend/js/tabs/navigation.js)、[test_bag_slam.py](file:///Users/wubinxin/work/DEPLOY/motrix_robot_web/tests/test_bag_slam.py)
- **实装能力**：
  - 链接 `omah` 现有 `librobust_slam_core.a` + `librobust_nav_core.a` 编译出免 ROS 2 运行时的独立 C++17 LIO 建图器（789 KB），**彻底解决真实纯 LiDAR+IMU 袋子（无 `/odom`）无法建图的问题**。
  - 自动识别任意 `.db3` 中的 `PointCloud2` 与同 `frame_id` 的 `Imu`（自动判定 `g` vs `m/s^2`），支持运行中实时切换 `0.5x ~ 8x` 倍速、暂停/恢复/停止、回环重投影与最终 SE(3) PGO 高精 `.pcd` 一键入库。
  - 新增 `GET /api/navigation/bag-slam/cloud`（Base64 Float32 压缩流），在「地图导航 → 3D 真实点云地图」中**实时一帧帧长出语义着色的 3D 点云与 3D 发光轨迹**。
  - 实测 1.68 GB 真实 `20260914_r1pro_full.db3`：单帧 LIO 中位耗时 **6.2 ms**，动态 `4x→8x` 即时生效，3D 点云与 2D 预览同步输出。

### 7. MotrixSim 1.0 物理仿真实时建图（模式 A 实时 LIO + 模式 B 录制 ROS 2 `.db3`）
- **改动文件**：[motrixsim_slam_sim_worker.py](file:///Users/wubinxin/work/DEPLOY/motrix_robot_web/scripts/motrixsim_slam_sim_worker.py)（新）、[ros2_db3_writer.py](file:///Users/wubinxin/work/DEPLOY/motrix_robot_web/backend/motrix_robot_web/ros2_db3_writer.py)（新）、[motrixsim_r1pro_mid360.yaml](file:///Users/wubinxin/work/DEPLOY/motrix_robot_web/config/slam_profiles/motrixsim_r1pro_mid360.yaml)（新）、[robust_lio_bag_runner.cpp](file:///Users/wubinxin/work/DEPLOY/motrix_robot_web/scripts/robust_lio_bag_runner.cpp)、[bag_slam.py](file:///Users/wubinxin/work/DEPLOY/motrix_robot_web/backend/motrix_robot_web/bag_slam.py)、[app.py](file:///Users/wubinxin/work/DEPLOY/motrix_robot_web/backend/motrix_robot_web/app.py)、[navigation.js](file:///Users/wubinxin/work/DEPLOY/motrix_robot_web/frontend/js/tabs/navigation.js)、[map-cloud-viewer.js](file:///Users/wubinxin/work/DEPLOY/motrix_robot_web/frontend/js/map-cloud-viewer.js)、[test_sim_slam.py](file:///Users/wubinxin/work/DEPLOY/motrix_robot_web/tests/test_sim_slam.py)（新，6 项）
- **架构**：MotrixSim 1.0 无头物理仿真（0 显存）→ `RSS1` stdin 流（IMU 200 Hz + Mid-360 10 Hz + 轮速计 50 Hz + 真值）→ **与真机 Bag 同一个** `robust_lio_bag_runner -`；外参/轮速融合/量程全部由外部 YAML 控制。可同步写出标准 rosbag2 `.db3`（含 `/sim/wheel_odom` 与 `/sim/ground_truth`）。
- **驾驶**：前沿自主探索（场景地理围栏 + 目标承诺滞回 + 信息增益看门狗 + 探索完成自动返航闭环）/ 键盘 WASD·QE 手动遥控（防撞安全罩 + 0.6 s 死人开关 + 随时人工接管，按键绝不下发真机）。
- **实测（`omah`，办公室 `fast_slam_20260914` 场景，极速，Web 全链路）**：自主探索 **319.9 s 仿真用时约 2.6 min 墙钟（≈ 1.9x 实时）**、覆盖 **1285 m²** 后自动返航，**342 关键帧 / 7 次回环 / 0 碰撞**，实时 ATE RMSE **4.2 cm**、PGO 后关键帧 RMSE **5.9 cm**（最大 15.3 cm），高精地图 247,903 点已一键入库；录制 `.db3` 463 MB / 86,376 条消息，经 Web Bag 回放（自动匹配仿真 YAML + 轮速话题）复现：3200/3200 帧、343 关键帧、7 次回环，与实时建图一致。

---

## 三、对照 2026-12-01 汇报：缺口变化总览

| 原汇报关注项 | 2026-12-01 状态 | 2026-12-08 最新状态 | 剩余差距说明 |
| :--- | :--- | :--- | :--- |
| **Piper 真实 `motrix-edge` 协议联调** | ⬜ 未实机闭环 | ✅ **已实机只读闭环**（22 Hz 遥测 + 3 相机 + 标定） | 写控联调待同事释放 Lease 后验证；需升级至 ADR-0010 控制令牌 |
| **3D 数字孪生流畅度与视觉保真度** | 🟡 卡顿 + 仅普通 URDF | ✅ **已显著超越预期**（60fps 插值 + 720p PBR + 桌面物体 3D 成像） | 若开启 D405 真实深度，可进一步把物体高度从 RGB 浮雕升级为毫米级深度 |
| **Bag 回放建图与 3D 实时展示** | ⬜ 仅静态地图查看 | ✅ **已完成方案 2**（C++ Robust-SLAM LIO + 实时 3D 点云生长） | `.mcap` 与 ROS 1 `.bag` 解析待补充 |
| **`motrix-edge` 免凭证急停 `/v1/safety:stop`** | 🔴 高危缺口 | ⬜ **仍未改动 `motrix-edge` 主仓** | 需按 GitLab MR 规范在 `motrix-edge` 仓实施（Slice 2） |
| **`motrix-edge` 补齐 R1 Pro 等四机型 Adapter** | 🔴 高优缺口 | ⬜ **仍在原型 `motrix_robot_web` 侧** | 需将已验证的 `r1pro.py` 协议层沉淀进 `motrix-edge`（Slice 2） |
| **Control Token 替代 Lease（ADR-0010）** | 🔴 架构断层 | ⬜ **文档与代码断层仍在** | 需 `loop`（Slice 3）+ `motrix-edge`（Slice 5）联合冻结契约切换 |
| **Loop 原生一级页面（Vue 3/Quasar + NestJS/PG）** | ⬜ 0 代码 | ⬜ **尚未启动 `loop` 主仓迁移** | 当前原型已成高保真参考基线，可直接按 Slice 0→6 迁入 |

---

## 四、还需要做什么 —— 对照 TodoList（可直接跟踪执行）

> 图例：`[x]` 已完成并验证 · `[ ]` 待执行

### A. 已完成基线里程碑（`motrix_robot_web` 原型与现场能力）
- [x] **R1 Pro `pc10` 全功能替代**：67/67 路由对齐、12 套 `code_workflows`、2D/3D Robust-Nav 导航、YOLO/FoundationPose/ArUco 视觉感知闭环（`7873ac9` 之前已就绪）
- [x] **Piper `motrix-edge /v1` 全协议对齐**：14D/7D 映射、WebRTC 多相机播放器、动态 OpenPI/ACT 策略面板（`264ae1b`）
- [x] **免 Lease 只读现场镜像**：对接 `10.30.20.48:8090/observe` & `/v1/motion/state`，不抢同事 Lease 即可实时看 3 路相机与 22 Hz 动作（`7bd6809`、`5be416f`）
- [x] **顶栏频率/延迟稳态化**：1 Hz 滑动平均 + `tabular-nums`（`24e2436`）
- [x] **MotrixSim 720p Vulkan PBR 只读镜像服务（`omah:8098`）**：6 PBR 场景 + 6 视角实时切换（`0e746ed`、`b6beee4`）
- [x] **类 GraspNet 机械臂前方 3D 物体成像**：实时手眼标定（RMS 1.97 mm）+ Three.js 彩色点云/物体 3D 包围盒/相机视锥（`86b8853`）
- [x] **原生 C++17 Robust-SLAM 15D ESKF LIO Bag 建图**：自动识别 `.db3` LiDAR+IMU、动态 `0.5x~8x` 变速、Web 端实时 3D 点云+轨迹生长、PGO 高精 `.pcd` 一键入库（`c370abd`）
- [x] **MotrixSim 1.0 仿真实时建图（模式 A+B）**：5 场景、自主探索/手动遥控、真值 ATE、同步录制 ROS 2 `.db3` 并可回放复现
- [x] **全量回归与同步部署**：134 Python + 69 Node 测试全绿；已部署 `omah:8096`/`:8098`、本地 `18096` 并推送 `Sspacegray/loop_control_web`

---

### B. 近期现场体验与工程收尾（P0/P1 · `motrix_robot_web`，预计 1–3 天）
- [ ] **[P0] 修复夹爪软限位橙框误报 & 只读滑块跟随**：在 [joints.js](file:///Users/wubinxin/work/DEPLOY/motrix_robot_web/frontend/js/tabs/joints.js#L1548-L1555) 排除 `is_gripper` 的软限位橙色警告框；在只读镜像或「实时反馈姿态」模式下让滑块自动跟随真机编码器数值，消除“看起来卡限位/数值不同步”的误解
- [ ] **[P0] 动态 Bridge 注册持久化**：让 `omah:8096` 的 `motrix-robot-web.service` 重启后自动恢复已注册的 `piper-edge-live`（`readonly_only=true`），不再需要每次重启后手动 POST 重新注册
- [ ] **[P1] `robot-pipeline` 真实深度接入（条件就绪即切）**：当 `10.30.20.48:8090` 开启 D405 真实深度流（或 GPU 空闲接入 Depth-Anything-V2）时，将逐像素深度接入 [workspace-cloud.js](file:///Users/wubinxin/work/DEPLOY/motrix_robot_web/frontend/js/workspace-cloud.js) 的 `depthM` 接口，把桌面物体成像从 RGB 估算浮雕升级为真实毫米级 3D 点云
- [ ] **[P1] Bag 回放扩展支持 `.mcap` 与 ROS 1 `.bag`**：为 `robust_lio_bag_runner` / `bag_slam.py` 增加 `.mcap`（如 `unitree_g1_nav` 录制的袋子）和 ROS 1 `.bag` 读取支持
- [ ] **[P2] MotrixSim PBR 场景叠加真实物体**：将手眼标定检出的桌面 3D 物体框/简化几何体同步注入 `omah:8098` PBR 镜像画面中，让仿真器画质与实景物体同框
- [ ] **[P2] `systemd` 优雅退出超时优化**：为 `motrix-robot-web.service` 配置更合理的 `TimeoutStopSec` 或 SSE/WS shutdown 信号处理，避免重启时因长连接卡满 90 秒

---

### C. 跨仓合入 `motrix-edge`（P0/P1 · 严守 ADR-0010 边界）
- [ ] **[P0 · Slice 2a] `motrix-edge` 补齐免凭证急停 `POST /v1/safety:stop`**：仅校验 `Origin` + 幂等键，彻底消除当前急停依赖 Lease 的安全隐患
- [ ] **[P0 · Slice 2b] 沉淀 `R1ProAdapter` 到 `motrix-edge`**：将 [r1pro.py](file:///Users/wubinxin/work/DEPLOY/motrix_robot_web/backend/motrix_robot_web/connectors/r1pro.py) 已实测验证的 `pc10` 67 路由映射、`deg/rad` 与 `open_0_100` 单位换算封装为 `src/motrix_edge/adapter/r1pro_adapter.py`
- [ ] **[P1 · Slice 5a] Edge 控制权升级（Lease → ADR-0010 Control Token）**：`LeaseManager` 升级为 `ControlTokenVerifier` + 本地 SQLite 持久化 `connection_epoch` 防旧连接写穿 + `ControlSessionRecord` 结束后异步幂等上报 Loop
- [ ] **[P1 · Slice 5b] 补齐其余 P1 目标机型 Adapter**：在 `motrix-edge` 依次落地 `R1LiteAdapter`、`RealManDualAdapter`、`RealManAlohaAdapter`
- [ ] **[P1 · Slice 5c] 补齐白名单 Topic 监控 & 原语接口**：暴露只读白名单话题频率快照与版本化运动原语（`move_arm` / `ee_step` / `ee_axial`）
- [ ] **[P2 · Slice 5d] 高阶能力 Capability 化**：将导航（`nav/*`）、视觉感知（`vision/*`）与白名单工作流模板执行（`workflow/*`）按版本化 Capability 沉淀入 Edge

---

### D. 中心 `loop` 主仓原生合入（P0/P1 · Vue 3 / Quasar + NestJS / PG）
- [ ] **[P0 · Slice 0] Loop 立项 Issue 与架构/迁移计划文档**：细化 `docs/zh/development/edge/robot-control-page.md`，新增 `wiki/plan/robot-control-workbench-migration.md`，明确 Phase 1 边界、Phase 2 退出条件与 3 个拍板决策（两阶段路线、Lease→Token 窗口、R1 Pro 导航/感知节奏）
- [ ] **[P0 · Slice 1] Phase 1 受保护独立纳管**：参照 Piper `#228/#229` 先例，接入 Loop 登录态校验、默认只读保护、限制本机 `127.0.0.1` 联调，完成现场正式替换旧 `r1pro_web_control`
- [ ] **[P0 · Slice 3] Loop 中心数据契约底座（NestJS + TypeORM + PG）**：新增 `Site` / `Robot` / `RobotCapability` 目录表、短期 `ControlToken` 签发 API、`ControlSessionRecord` 幂等回写 API，同步更新中文 DB 文档
- [ ] **[P1 · Slice 4] Loop 原生一级页面 `robot-control-page`（Vue 3 / Quasar）**：
  - [ ] 直接复用现有零 DOM 耦合的纯计算与 Three.js 模块（`robot-model-viewer.js` / `workspace-cloud.js` / `pose-preview.js` / `policy-layout.js` / `map-planner-2d.js` / `cloud-planner-3d.js` / `robust-nav-studio.js`）
  - [ ] 实现核心 8 区：状态总览与断网降级横幅、本机 WebRTC 多相机、3D URDF + 桌面物体成像、关节/原语操控、绑定 Loop 任务的采集控制与 `Local Spool` 上传进度、绑定 Loop `InferenceService` 的 Rollout 与单盲评分卡、顶部常驻免令牌急停、离线回看深链跳转至 Loop 离线 Viewer
  - [ ] 首发打通 **Piper + R1 Pro** 两条实机完整闭环
- [ ] **[P1 · Slice 6] 资产清理、全量 E2E 与旧壳退役**：
  - [ ] 剥离个人 GitHub remote、本地 JSON 假库（`data/jobs.json` / `data/loop_records.json`）与超大 `.pcd`/`.db3` 样本（迁对象存储/LFS）
  - [ ] 跑通 `loop` CI 全门禁（`eslint:check`、`prettier:check` 锁定 3.7.4、`check:docs`、`test:unit`、`test:db`、`review:e2e:ui`、`review:e2e:cli`）与 `motrix-edge` CI（`ruff`、`pytest`、人工触发 `review:ai`）
  - [ ] 下线 Phase 1 过渡 FastAPI 壳与旧 `r1pro_web_control`，完成五型号功能矩阵验收
