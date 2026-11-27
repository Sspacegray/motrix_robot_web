"""Authentic Galaxea R1 Pro Python `code_workflows` catalog (synced from warehouse-robot ee2674ad).

Used by:
  - `MockRobotConnector` (`r1pro-mock`) so operators can test/verify the full 12-workflow UI
    locally on Mac/laptop without direct LAN reachability to `pc10:8080`.
  - Fallback documentation & parameter defaults when `r1pro_web_server` (`pc10:8080`) is offline.
"""

from __future__ import annotations

from typing import Any

R1PRO_CODE_WORKFLOWS_CATALOG: list[dict[str, Any]] = [
    {
        "id": "aruco_id1_chassis_fine_adjust",
        "name": "ArUco id1 底盘离散微调",
        "description": "用 ArUco id=1 在 base_link 下的 x/y/yaw 反馈，按离散底盘速度动作逐轮微调。",
        "resources": ["camera:head_left", "chassis"],
        "produces": ["workflow_pose", "workflow_adjust_result"],
        "default_params": {"marker_id": 1, "dry_run": True, "max_rounds": 8},
        "ui_visible_params": ["marker_id", "dry_run", "max_rounds"],
    },
    {
        "id": "demo02_preload_head_bottle_yolo",
        "name": "demo02 预加载头部 bottle YOLO",
        "description": "demo02 首步专用：自动请求启动头部深度，后台加载头部 bottle YOLO，并提前启动 ArUco 积累 TF；不执行真实运动。",
        "resources": ["camera:head_left"],
        "produces": [],
        "default_params": {"prompt": "bottle", "confidence_threshold": 0.4},
        "ui_visible_params": ["prompt", "confidence_threshold"],
    },
    {
        "id": "dual_box_grasp_from_base_pose",
        "name": "双臂按 base_link 箱子 6D 位姿夹取",
        "description": "输入箱子在 base_link 下的 6D 位姿，双臂到预夹取点、垂直下探、闭合夹爪并抬升箱子。",
        "resources": ["arm:left", "arm:right", "gripper:left", "gripper:right"],
        "produces": ["workflow_xyz", "workflow_pose"],
        "default_params": {"dry_run": True, "motion_confirmed": False, "lift_z_m": 0.14},
        "ui_visible_params": ["dry_run", "motion_confirmed", "lift_z_m"],
    },
    {
        "id": "dual_box_pick_and_place",
        "name": "双臂固定箱体抓取并放置",
        "description": "按 base_link 下的固定料盆位姿和固定放置位姿，完成双臂抓取、抬升、搬运、释放和退出；真实运动前执行全 waypoint IK 预检查。",
        "resources": ["arm:left", "arm:right", "gripper:left", "gripper:right", "chassis"],
        "produces": ["workflow_xyz", "workflow_pose"],
        "default_params": {"dry_run": True, "motion_confirmed": False},
        "ui_visible_params": ["dry_run", "motion_confirmed"],
    },
    {
        "id": "dual_hook_pick_and_place",
        "name": "双臂钩子固定料盆抓取并放置",
        "description": "按标定的左右钩子 TCP、挂入点和脱钩轨迹搬运料盆；真实运行时保持双钩承重，调用导航原子动作；默认仅 dry-run。",
        "resources": ["arm:left", "arm:right", "torso", "chassis"],
        "produces": ["workflow_xyz", "workflow_pose"],
        "default_params": {
            "hook_calibration_report_path": "",
            "dry_run": True,
            "motion_confirmed": False,
        },
        "ui_visible_params": ["hook_calibration_report_path", "dry_run", "motion_confirmed"],
    },
    {
        "id": "head_depth_sorting",
        "name": "头部深度识别分拣（右臂入盆、双臂搬盆、回原点）",
        "description": "使用头部 Fast-FoundationStereo 深度和 YOLO 逐个选择最高置信度工件，右臂抓取入盆；达上限后触发双臂搬盆、Nav2 回原点并复位。",
        "resources": ["camera:head_left", "arm:right", "gripper:right", "arm:left", "gripper:left", "chassis"],
        "produces": ["workflow_xyz", "workflow_pose"],
        "default_params": {
            "prompt": "bottle",
            "confidence_threshold": 0.45,
            "max_objects_per_batch": 3,
            "tray_tool_mode": "gripper",
            "dry_run": True,
            "motion_confirmed": False,
        },
        "ui_visible_params": [
            "prompt",
            "confidence_threshold",
            "max_objects_per_batch",
            "tray_tool_mode",
            "dry_run",
            "motion_confirmed",
        ],
    },
    {
        "id": "head_left_bottle_chassis_fine_adjust",
        "name": "头部 bottle 基准底盘微调",
        "description": "用头部深度桌边恢复正对桌子朝向，持续识别 bottle 将补偿后的 base_link x/y 恢复到标定基准位置。",
        "resources": ["camera:head_left", "chassis"],
        "produces": ["workflow_xyz", "workflow_pose", "workflow_adjust_result"],
        "default_params": {"prompt": "bottle", "dry_run": True},
        "ui_visible_params": ["prompt", "dry_run"],
    },
    {
        "id": "head_left_bottle_grasp",
        "name": "头部相机（左）识别 bottle 并夹取",
        "description": "用头部左相机 RGB-D 识别 bottle，在 base_link 下计算目标，右臂水平预夹取、分段推进并闭合右夹爪。",
        "resources": ["camera:head_left", "arm:right", "gripper:right"],
        "produces": ["workflow_xyz", "workflow_pose"],
        "default_params": {"prompt": "bottle", "confidence_threshold": 0.45, "dry_run": True},
        "ui_visible_params": ["prompt", "confidence_threshold", "dry_run"],
    },
    {
        "id": "head_left_bottle_pregrasp",
        "name": "Head Left YOLO 瓶子预夹取",
        "description": "用头部左相机识别 bottle，右臂先到预夹取位姿，再沿夹取方向直线推进到目标点（不闭合夹爪）。",
        "resources": ["camera:head_left", "arm:right"],
        "produces": ["workflow_xyz", "workflow_pose"],
        "default_params": {"prompt": "bottle", "pregrasp_offset_m": 0.12, "dry_run": True},
        "ui_visible_params": ["prompt", "pregrasp_offset_m", "dry_run"],
    },
    {
        "id": "liquid_crystal_pour",
        "name": "倒液晶（代码工作流）",
        "description": "按保存的「倒液晶」14 步动作顺序执行，相邻动作完成后默认等待 1s；动作参数沿用原子动作库当前值。",
        "resources": ["arm:right", "gripper:right"],
        "produces": [],
        "default_params": {"step_wait_s": 1.0, "dry_run": True},
        "ui_visible_params": ["step_wait_s", "dry_run"],
    },
    {
        "id": "right_green_x_on_red_block",
        "name": "右臂将绿色 X 方块放到红方块上",
        "description": "右腕相机识别绿色 X 方块并夹取，再识别红方块，将绿色方块精准放置到红方块上方。",
        "resources": ["arm:right", "gripper:right", "camera:wrist_right"],
        "produces": ["workflow_xyz", "workflow_pose"],
        "default_params": {"dry_run": True, "motion_confirmed": False},
        "ui_visible_params": ["dry_run", "motion_confirmed"],
    },
    {
        "id": "right_wrist_bottle_grasp",
        "name": "右腕识别 bottle 并夹取",
        "description": "用右腕相机识别 bottle，按水平夹取姿态到预夹取位姿，直线推进到夹取位姿后闭合右夹爪。",
        "resources": ["camera:wrist_right", "arm:right", "gripper:right"],
        "produces": ["workflow_xyz", "workflow_pose"],
        "default_params": {"prompt": "bottle", "confidence_threshold": 0.45, "dry_run": True},
        "ui_visible_params": ["prompt", "confidence_threshold", "dry_run"],
    },
]
