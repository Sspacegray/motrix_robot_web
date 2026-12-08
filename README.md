# Motphys Robot Web (`loop_control_web`) — 机器人高层控制、3D 数字孪生与感知建图统一平台

> **当前基线（2026-12-08）**：`131` 条后端 API / WebSocket 路由 · `7` 大工作台 · `204` 项自动化回归测试全绿（`135 Python + 69 Node`）。  
> 已完成 **R1 Pro `pc10`（67/67 路由）全功能替代**、**Piper 真机 `motrix-edge` 只读镜像联调（22 Hz 遥测 + 3 路真机相机 + 1.97 mm 手眼标定 3D 物体成像）**、**MotrixSim 720p Vulkan PBR 只读镜像**、**原生 C++17 Robust-SLAM 15D ESKF LIO 实时 3D 增量 Bag 建图**，以及 **MotrixSim 1.0 物理仿真实时建图（自主探索 / 手动遥控 + 真值 ATE + 同步录制 ROS 2 `.db3`）**。  
> 详细进展对照与跨仓合入 `loop` / `motrix-edge` TodoList 见 [docs/PROGRESS_AND_TODOLIST_2026-12-08.md](docs/PROGRESS_AND_TODOLIST_2026-12-08.md)，历史基线与架构设计见 [docs/ARCHITECTURE.md](docs/ARCHITECTURE.md) 与 [docs/LOO-1.md](docs/LOO-1.md)。

整合 **`r1pro_web`**（视觉感知 / 原子动作 / 工作流 / 导航 / 6D 末端）、**`dex_web`**（3D URDF / Motrix 只读仿真镜像 / 逐电机联锁诊断 / 安全心跳）、**`piper_lelab`**（动态切模 / 6 步安全向导 / 离线回放评测 / 打标）以及 **Robust-SLAM 3D LIO** 能力，严格遵守高层/底层安全隔离红线，采用 **Motphys Loop** 设计体系。

---

## 核心能力一览

### 1. 真机 `motrix-edge /v1` 联调 & 免 Lease 只读镜像
- **完整协议对齐**：兼容 `motrix-edge /v1`（`X-Edge-Id`、14D 双臂 / 7D 单臂布局、WebRTC 多路视频播放器、动态 `openpi` / `lerobot-act` 推理服务与 RTC/Prompt 配置）及 `r1pro_edge_bridge`。
- **免 Lease 只读现场同步**：支持在不抢占同事控制租约（`readonly_only: true`）的前提下，通过伴随 `robot-pipeline`（`:8090/v1/motion/state` & `/observe`）实现 **20–25 Hz 实时关节/速度/力矩同步**、**三路真机相机画面转发** 与 **60 fps 临界阻尼 3D URDF 平滑跟踪**。

### 2. MotrixSim 720p Vulkan PBR 只读数字孪生镜像（`:8098`）
- 独立进程 [scripts/motrixsim_mirror_viewer.py](scripts/motrixsim_mirror_viewer.py) 单向只读订阅 `/ws/motrix`，零 CAN/ROS 写驱动、零反向控机。
- 基于校准 `tableroom_mx.xml` + `piper_mx.xml` + `piper_left_mx.xml` 开启 ACES + SSGI + Studio IBL + 阴影，输出 `1280×720` PBR 视频流；支持 **6 套 PBR 场景**与 **6 个视角**无缝切换，采用 **按需渲染（Demand-Driven）**——无人观看自动休眠（0 FPS，杜绝后台显存/内存泄漏）。

### 3. 类 GraspNet 手眼标定 3D 桌面物体成像
- 后端 `GET /api/robots/{robot_id}/workspace/camera-calibration` 自动读取真机 `/v1/cameras` 外参（实测 `RMS = 1.97 mm`）并转换至 URDF `base_link` 坐标系。
- 前端 [frontend/js/workspace-cloud.js](frontend/js/workspace-cloud.js) 在浏览器端零额外服务器 GPU 显存开销实时重建机械臂前方 **彩色 3D 点云 + 前景物体 3D 包围盒 + 头部相机视锥**（已预留 `depthM` 接口，真机开启深度流即可无缝切换毫米级深度）。

### 4. 原生 C++17 Robust-SLAM 15D ESKF LIO 实时 3D 增量建图（仿 Small Point SLAM 3 步工作流）
- **完全外部 YAML 参数驱动（零 C++ 硬编码）**：[scripts/robust_lio_bag_runner.cpp](scripts/robust_lio_bag_runner.cpp) 链接 `librobust_slam_core.a` + `librobust_nav_core.a` 编译为免 ROS 2 运行时的独立 C++17 建图器，支持 `--config <profile.yaml>`（自动扫描 `r1pro_mid360.yaml`、`g1_airy.yaml`、`dog_mid360_3d.yaml` 等硬件配置）及全量 CLI 传感器覆盖参数。
- **3 步引导工作流**：
  1. **Step 1 选择/上传 Bag 或 `.pcd`**：自动调用 `POST /api/navigation/bag-slam/inspect` 探查格式、时长、消息数与传感器话题。
  2. **Step 2 传感器与外参确认**：可视化确认/微调 LiDAR & 活动 IMU 话题、6-DoF 外参（`X/Y/Z` m + `R/P/Y` °）、IMU 加速度缩放（自动 / `9.81` / `1.0`）、最大量程与室内 Z 先验。
  3. **Step 3 Best-Range 实时 3D 增量生长与导出**：近距加权体素融合（`6 cm` 精细体素）+ `SLM2` 增量差量协议（`since/rev`）+ Three.js 预分配 **30 万点零闪烁 GPU 缓冲**，支持 **`0.5x ~ 8x` 动态变速**、**镜头跟随**、**藏顶棚**、回环 PGO 自动纠偏、**`⬇ 下载 PCD`** 与一键 **固化至自选地图**。

### 5. MotrixSim 1.0 物理仿真实时建图（模式 A 实时 LIO + 模式 B 录制 ROS 2 `.db3`）
- **入口**：「地图导航 → 建图工作台」顶部切换 **`🧪 MotrixSim 1.0 仿真`**，选择场景、驾驶方式与倍速后点「开始建图」。与 Bag 回放共用同一套 3D 实时视口、PGO、`⬇ 下载 PCD` 与「固化至自选地图」流程。
- **同一套 SLAM 内核 + 实时 Vulkan PBR 渲染**：[scripts/motrixsim_slam_sim_worker.py](scripts/motrixsim_slam_sim_worker.py) 由后端从 `.venv_1_0` 拉起 MotrixSim 1.0 运行 Galaxea R1 Pro + 仿真 Livox Mid-360（`msd.LidarSensor` 24 线 10 Hz）+ 200 Hz IMU（`msd.FrameSensor`），默认开启 **MotrixSim 1.0 Vulkan PBR 实时画面流**（`960×540`，流水线异步抓帧 + 后台 JPEG 编码，默认目标 30 FPS、实测约 25 FPS（可选 10/20/30），经 `/ws/sim-slam/render` WebSocket 新帧即推，断线自动回退 `ETag/304` 轮询；画面叠加激光点云与绿色规划路径/青色真值轨迹 Gizmos，支持**追尾/正面/俯视/侧视** 4 视角实时切换与运行中暂停画面；仅约占 500 MB 显存，结束自动释放，取消勾选即 0 显存纯物理建图），并通过 `RSS1` 二进制流经 stdin 管道送入 `robust_lio_bag_runner -`（**与真机 Bag 完全相同的 C++17 LIO / 回环 / PGO / Best-Range 体素图**）。机器人外参、量程、自滤框全部来自外部配置 [config/slam_profiles/motrixsim_r1pro_mid360.yaml](config/slam_profiles/motrixsim_r1pro_mid360.yaml)，C++ 内零硬编码。
- **5 个场景**：真实办公室数字孪生 `fast_slam_20260914`（默认）/ `r1pro_20260918`、NVIDIA Isaac 仓储工厂、地下车库 2F、车库 1F 大场景（来自 `motrixsim_slam_nav_lab`，可用 `MOTRIXSIM_LAB_ROOT` / `MOTRIXSIM_PYTHON` 覆盖）。
- **两种驾驶方式**：
  - **🧭 自主探索（真 SLAM + 真导航闭环）**：前沿（Frontier）探索只负责**选目标点**（在线占据栅格、场景围栏、目标滞回、信息增益看门狗）；**路径规划与控制默认交给真实 `robust_nav` C++ `NavPipeline`**（经 `motrixsim_slam_nav_lab` 的 `librobust_slam_nav_sim.so`：全局规划 + `holonomic_mpc` / `mppi` / `mpc` / `pure_pursuit_ff` 控制器 + 安全监督/急停/重规划 + ROG-Lite 局部障碍），导航定位默认使用 **LIO 实时位姿 + 轮速计推算**（可切仿真真值做对照），探索地图与导航障碍点云也按估计位姿投影；探索完成后由 robust_nav 自动返航触发回环。可切回「内置简化跟随器」做 A/B。实测（办公室，holonomic_mpc + SLAM 定位）：241 s 探索 1292 m² 并返航，0 接触 / 0 急停，导航定位误差均值 3.8 cm、最大 15 cm，PGO 后 RMSE 6.9 cm。注意：该 `.so` 桥接中的 R1 Pro 导航参数（半径 0.42 m、速度上限等）目前写在实验室 C++ 桥接内，待改为外部 YAML。
  - **🎮 手动遥控**：键盘 `WASD/QE` 或面板方向键（按住行驶、松手 0.6 s 死人开关自动停车），带**防撞安全罩**；运行中按键**只驱动仿真、绝不下发真机底盘**，自主探索中按键即**人工接管**，可随时切回自主探索。
- **真值精度评估**：驾驶仅使用仿真真值，地图与轨迹由 LIO **独立估计**；C++ 端实时计算 **ATE（均值 / RMSE / 最大 / 当前）** 与 **PGO 后关键帧 RMSE**，3D 视口叠加**真值虚线轨迹**与自主探索当前目标点。
- **模式 B 同步录制**：勾选「同步录制 ROS 2 `.db3`」后，同一份传感器流写入标准 rosbag2 SQLite（`/sim/lidar_points` PointCloud2、`/sim/imu` Imu、`/sim/ground_truth` Odometry，纯 Python 零 ROS 依赖 [ros2_db3_writer.py](backend/motrix_robot_web/ros2_db3_writer.py)），保存至 `data/bags/`；完成后点「↻ 用此 Bag 回放复现」即可切到 Bag 回放调外参/倍速（自动匹配仿真 YAML 配置），回放结果与实时建图逐帧一致。
- **新增接口**：`GET /api/navigation/sim-slam/scenes`、`POST /api/navigation/sim-slam/start`、`POST /api/navigation/sim-slam/drive-mode`、`POST /api/navigation/sim-slam/teleop`、`POST /api/navigation/sim-slam/render`、`GET /api/navigation/sim-slam/render.jpg`（支持 `ETag`/`If-None-Match` 304）、`GET /api/navigation/sim-slam/render.mjpg`（备用 MJPEG）、`WS /ws/sim-slam/render`（二进制帧推送）；`POST /api/navigation/bag-slam/stop` 在仿真模式下默认「结束并优化」，`{"hard": true}` 为立即中止。

### 6. R1 Pro 全功能工作台 & 通用机器人导入
- 完整 7 大模块：3D URDF 全息幽灵与 6D FK/IK 轨迹预演、多步工作流闭环到位与单步断点调试、2D/3D Robust-Nav 导航与贝塞尔路网编辑、4 路视觉与 `YOLO → Latch → FoundationPose` / `ArUco` 门禁、VLA/OpenPI 切模与离线曲线、逐电机诊断，以及标准 `.zip` URDF 资产包向导与 ROS 2 WebSocket 桥接。

---

## 效果预览 (Screenshots)

### 1. 3D URDF 全息幽灵、6D IK 与多步分色工作流轨迹预演
![3D 多步分色工作流轨迹预演与 6D IK](docs/images/preview-3d-workflow-ik.png)

### 2. 工作流闭环到位判定与单步断点调试（Pause / Step / Resume）
![工作流闭环到位与单步断点调试抽屉](docs/images/preview-step-breakpoint-drawer.png)

### 3. 真实 2D/3D LiDAR SLAM 地图导航、Bag 实时 3D 建图与底盘微调
![3D LiDAR SLAM 点云导航地图](docs/images/preview-3d-slam-navigation.png)

### 4. 策略切模、Action Layout 契约预检与 HiDPI 离线回放曲线
![策略切模与离线对比回放曲线](docs/images/preview-policy-eval.png)

### 5. 数据驱动「+ 导入机器人」标准资产包向导与 ROS 2 WebSocket 接入
![导入机器人标准向导与 ROS 2 桥接配置](docs/images/preview-robot-import-ros2.png)

---

## 快速启动与部署

### 1. 本地开发启动（零硬件开箱体验）
```bash
cd motrix_robot_web
uv sync --extra dev
./scripts/start.sh
# 默认打开 http://127.0.0.1:8096
```

自定义端口或加载配置：
```bash
.venv/bin/python -m uvicorn motrix_robot_web.app:app --app-dir backend --host 127.0.0.1 --port 18096
# 或
uv run python -m motrix_robot_web --host 0.0.0.0 --port 8096 --config config/robots.example.yaml
```

### 2. 服务器部署（`omah` `systemd` 服务 + 真机只读镜像）
```bash
# 1) 启动 / 重启主服务 (:8096)
systemctl --user status motrix-robot-web.service
systemctl --user restart motrix-robot-web.service

# 2) 注册 Piper 真机严格只读镜像（绝不申请 Lease、绝不发写命令）
curl -sS -X POST http://127.0.0.1:8096/api/robots/bridges/register \
  -H "Content-Type: application/json" \
  -d '{
    "id": "piper-edge-live",
    "name": "Piper Edge (10.30.20.48 只读镜像)",
    "connector": "edge",
    "robot_type": "piper_dual",
    "base_url": "http://10.30.20.48:8000",
    "edge_mode": "motrix_edge",
    "readonly_only": true,
    "poll_hz": 5.0
  }'

# 3) 启动 MotrixSim 720p Vulkan PBR 按需渲染镜像 (:8098)
cd /home/omah/Work/motrix_robot_web
nohup /home/omah/Work/set_the_plates_sim/.venv/bin/python scripts/motrixsim_mirror_viewer.py \
  --ws-url "ws://127.0.0.1:8096/ws/motrix?robot_id=piper-edge-live" \
  --scene light_oak --stream-host 0.0.0.0 --stream-port 8098 \
  --width 1280 --height 720 --fps 15 --jpeg-quality 92 \
  > /tmp/motrixsim_mirror_8098.log 2>&1 < /dev/null &
```

### 3. 编译与独立运行 C++17 Robust-SLAM 3D LIO Bag 建图器
```bash
# 在安装了 robust_slam 与 libsqlite3-dev 的主机上编译（零 ROS 2 运行时依赖）
mkdir -p bin
g++ -O3 -std=c++17 \
  -I/home/omah/Work/robust_slam/slam_suite/core/include \
  -I/home/omah/Work/robust_slam/nav_suite/core/include \
  scripts/robust_lio_bag_runner.cpp \
  /home/omah/Work/robust_slam/build_standalone/librobust_slam_core.a \
  /home/omah/Work/robust_slam/build_standalone/librobust_nav_core.a \
  -lsqlite3 -lpthread \
  -o bin/robust_lio_bag_runner

# 命令行直接传外部硬件 YAML 配置建图（导出 PGO 高精 hd_map.pcd）
./bin/robust_lio_bag_runner \
  data/bags/20260914_r1pro_full.db3 \
  /tmp/r1pro_lio_out \
  --config /home/omah/Work/robust_slam/bringup/config/r1pro_mid360.yaml \
  --speed 4 --voxel 0.05 --loop 1
```
编译产物位于 `bin/robust_lio_bag_runner`（或通过环境变量 `ROBUST_LIO_RUNNER_BIN`、`ROBUST_SLAM_CONFIG_DIR` 指定路径），Web 后端会自动发现并在回放 LiDAR+IMU `.db3` 时自动启用。

### 4. 命令行运行 MotrixSim 1.0 仿真建图（模式 A + B）
```bash
# 需要 MotrixSim 1.0 Python 环境（默认 /home/omah/Work/motrixsim_slam_nav_lab/.venv_1_0）
RUN=/tmp/sim_slam_run && mkdir -p $RUN
/home/omah/Work/motrixsim_slam_nav_lab/.venv_1_0/bin/python scripts/motrixsim_slam_sim_worker.py \
    --scene office_0914 --drive auto --speed 16 --max-time 900 \
    --out-dir $RUN --control-file $RUN/control.json --record-db3 $RUN/sim.db3 2> $RUN/worker.log \
  | ./bin/robust_lio_bag_runner - $RUN \
    --config config/slam_profiles/motrixsim_r1pro_mid360.yaml --voxel 0.05 --loop 1 --duration 900
# 结果: $RUN/hd_map.pcd（PGO 高精地图）、$RUN/live_status.json（含 gt_ate_* 真值精度）、$RUN/sim.db3（可离线复现）
# 列出场景: python scripts/motrixsim_slam_sim_worker.py --list-scenes
```

---

## 运行测试

```bash
cd motrix_robot_web
.venv/bin/pytest -q          # 135 项后端 / 契约 / Bag-SLAM / MotrixSim 仿真建图 / Edge 回归测试
node --test tests/*.mjs      # 69 项前端运动学 / 点云 / 导航 / 3D 物体成像测试
```

---

## 安全默认行为

- **启动即硬只读**：未获取控制租约（Lease）或通道标记 `readonly_only=True` 时，所有运动/写控接口一律拒绝（`403`）。
- **只读镜像物理隔离**：`/ws/motrix` 与 `:8098` MotrixSim 镜像仅单向广播遥测状态，零底层硬件驱动加载，拦截任何反向写包。
- **双层权限分离**：高层任务权限（Viewer / Operator）与底层控制租约（Lease）在顶栏和诊断页分别展示。
- **3s 操作心跳 + 5min 闲置超时**：持租约期间页面每 1s 上报心跳；断联超 3s 自动解除控制并触发安全保持。
- **免租约全局急停**：顶栏红色 `E-Stop` 按钮与快捷键 `Shift+Space` 在任何状态下均可触发，走旁路立即中断执行并锁存（明确区分软件 `safe_stop` 与现场硬件断电急停）。

---

## 文档索引

- [docs/PROGRESS_AND_TODOLIST_2026-12-08.md](docs/PROGRESS_AND_TODOLIST_2026-12-08.md)：2026-12-01 → 2026-12-08 最新进展对照报告与跨仓合入 TodoList
- [docs/ARCHITECTURE.md](docs/ARCHITECTURE.md)：高层控制与底层执行分离架构设计文档
- [docs/LOO-1.md](docs/LOO-1.md)：LOO-1 初始基线交付记录
- [docs/W1-MOCK-TEST.md](docs/W1-MOCK-TEST.md)：Dexforce W1 Mock 联调说明
