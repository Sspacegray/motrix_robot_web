from __future__ import annotations

from abc import ABC, abstractmethod
from typing import Any

from ..schemas import ObservationSnapshot, RobotDescriptor


TECH_REPORT_PRESET_FLAGS: dict[str, tuple[bool, bool, bool, bool, bool]] = {
    "baseline_v1.0": (False, False, False, False, False),
    "recommended_v1.1": (True, False, True, True, False),
    "agile_all4_v1.1": (True, True, True, True, True),
}


def apply_tech_report_preset_to_nav(
    nav: Any,
    *,
    enhancement_preset: str | None = None,
    stage1_quad_esdf: bool | None = None,
    stage2_lookahead_mpc: bool | None = None,
    stage3_rog_frontend: bool | None = None,
    stage4a_adaptive_wheel: bool | None = None,
    stage4b_subscan_batch: bool | None = None,
    subscan_batch_count: int | None = None,
) -> str:
    """Apply preset defaults + optional per-stage overrides onto NavigationState and return canonical preset name."""
    if enhancement_preset in TECH_REPORT_PRESET_FLAGS:
        s1, s2, s3, s4a, s4b = TECH_REPORT_PRESET_FLAGS[enhancement_preset]
        nav.stage1_quad_esdf = s1
        nav.stage2_lookahead_mpc = s2
        nav.stage3_rog_frontend = s3
        nav.stage4a_adaptive_wheel = s4a
        nav.stage4b_subscan_batch = s4b
    if stage1_quad_esdf is not None:
        nav.stage1_quad_esdf = bool(stage1_quad_esdf)
    if stage2_lookahead_mpc is not None:
        nav.stage2_lookahead_mpc = bool(stage2_lookahead_mpc)
    if stage3_rog_frontend is not None:
        nav.stage3_rog_frontend = bool(stage3_rog_frontend)
    if stage4a_adaptive_wheel is not None:
        nav.stage4a_adaptive_wheel = bool(stage4a_adaptive_wheel)
    if stage4b_subscan_batch is not None:
        nav.stage4b_subscan_batch = bool(stage4b_subscan_batch)
    if subscan_batch_count is not None:
        nav.subscan_batch_count = max(1, min(10, int(subscan_batch_count)))

    cur = (
        bool(nav.stage1_quad_esdf),
        bool(nav.stage2_lookahead_mpc),
        bool(nav.stage3_rog_frontend),
        bool(nav.stage4a_adaptive_wheel),
        bool(nav.stage4b_subscan_batch),
    )
    resolved = "custom"
    for name, flags in TECH_REPORT_PRESET_FLAGS.items():
        if cur == flags:
            resolved = name
            break
    nav.enhancement_preset = resolved
    return resolved


class RobotConnector(ABC):
    """Unified high-level connector interface aligned to Edge Observation/Action Layout.

    All hardware writes are delegated through the underlying Edge/Bridge system;
    this high-level platform never owns hardware CAN/ROS drivers directly.
    """

    descriptor: RobotDescriptor

    @abstractmethod
    def step(self, dt: float) -> None:
        """Advance internal mock simulation or refresh cached telemetry."""

    @abstractmethod
    def get_observation(self) -> ObservationSnapshot:
        """Return latest canonical observation snapshot."""

    @abstractmethod
    def get_camera_svg(self, stream_key: str) -> str:
        """Return an annotated camera frame (SVG in mock mode or proxy placeholder)."""

    @abstractmethod
    def send_joint_targets(self, targets: dict[str, float], duration_s: float = 1.2) -> dict[str, Any]:
        """Forward validated joint targets."""

    @abstractmethod
    def send_ee_step(self, arm: str, dx: float, dy: float, dz: float, droll_deg: float, dpitch_deg: float, dyaw_deg: float) -> dict[str, Any]:
        """Forward 6D end-effector step."""

    @abstractmethod
    def send_chassis_velocity(self, vx: float, vy: float, omega: float, duration_s: float = 0.4) -> dict[str, Any]:
        """Forward chassis velocity command (for mobile-base robots)."""

    @abstractmethod
    def set_navigation_mode(self, mode: str) -> dict[str, Any]:
        """Switch MANUAL / NAVIGATION / FAULT authority."""

    @abstractmethod
    def send_navigation_goal(
        self, x: float, y: float, yaw: float, path_points: list[list[float]] | None = None
    ) -> dict[str, Any]:
        """Send 2D navigation goal in map frame."""

    @abstractmethod
    def cancel_navigation(self) -> dict[str, Any]:
        """Cancel active navigation goal."""

    @abstractmethod
    def start_localization_spin(self, active: bool) -> dict[str, Any]:
        """Start or cancel in-place localization spin."""

    @abstractmethod
    def control_perception(self, action: str, payload: dict[str, Any]) -> dict[str, Any]:
        """Execute high-level perception command (head_depth, yolo, latch, foundation_pose, aruco, pick_3d)."""

    @abstractmethod
    def control_policy(self, action: str, payload: dict[str, Any]) -> dict[str, Any]:
        """Execute policy intent command (switch_checkpoint, wizard_step, start_infer, stop_infer, offline_eval, tag_episode)."""

    @abstractmethod
    def safe_stop(self, reason: str) -> None:
        """Immediate software safe-stop (hold position / zero chassis vel / stop policy)."""

    def set_robust_nav_config(
        self,
        controller_type: str | None = None,
        routing_mode: str | None = None,
        predictive_dynamic_cbf: bool | None = None,
        recovery_enabled: bool | None = None,
        enhancement_preset: str | None = None,
        stage1_quad_esdf: bool | None = None,
        stage2_lookahead_mpc: bool | None = None,
        stage3_rog_frontend: bool | None = None,
        stage4a_adaptive_wheel: bool | None = None,
        stage4b_subscan_batch: bool | None = None,
        subscan_batch_count: int | None = None,
    ) -> dict[str, Any]:
        return {"ok": False, "message": "Robust-Nav config not supported by this connector."}

    def push_robust_nav_assets(
        self,
        road_network_yaml: str | None = None,
        zones_yaml: str | None = None,
    ) -> dict[str, Any]:
        return {"ok": False, "message": "Live road-network/zones push is not supported by this connector."}

    def clear_global_costmap(self) -> dict[str, Any]:
        return {"ok": False, "message": "Global costmap clear is not supported by this connector."}

    def fetch_live_navigation_map(self) -> dict[str, Any]:
        """Pull live ROS 2 /map occupancy grid & costmap metadata from upstream robot server (read-only)."""
        return {"ok": False, "supported": False, "message": "当前连接器不支持拉取实时 /map 栅格。"}

    def get_live_navigation_map_png(self) -> bytes | None:
        """Return latest cached PNG bytes of live upstream /map grid."""
        return None

    def get_live_navigation_map_meta(self) -> dict[str, Any]:
        """Return latest cached YAML metadata of live upstream /map grid."""
        return {}

    def deploy_navigation_map(
        self,
        map_id: str,
        map_yaml_path: str,
        remote_map_yaml_path: str = "",
        road_network_yaml: str = "",
        zones_yaml: str = "",
        sync_road_network: bool = True,
        trigger_relocalize_spin: bool = False,
    ) -> dict[str, Any]:
        """Hot-deploy a 2D/3D map + optional road network/zones to the robot's Nav2 / Robust-Nav stack."""
        return {
            "ok": False,
            "supported": False,
            "map_id": map_id,
            "message": "当前连接器不支持在线热切导航地图（可点击「导出 Nav2 包」离线部署）。",
        }

    def list_recognition_assets(self) -> dict[str, Any]:
        """Return available FoundationPose 3D mesh assets (`GET /api/assets/list`)."""
        return {"ok": True, "supported": False, "assets": []}

    def match_recognition_assets(self, prompt: str, limit: int = 8) -> dict[str, Any]:
        """Match a prompt against FoundationPose 3D mesh assets (`POST /api/assets/match`)."""
        return {"ok": False, "matched": False, "asset": None, "candidates": [], "message": "当前连接器不支持资产匹配。"}

    def send_ee_axial_step(
        self,
        arm: str,
        delta_angle_deg: float,
        max_axis_speed_deg_s: float = 10.0,
        axis_offset_lateral_m: float = 0.0,
        axis_offset_vertical_m: float = 0.0,
        timeout_s: float = 0.6,
    ) -> dict[str, Any]:
        """Rotate end-effector around its distal L axis (`/api/control/ee_axial_step`)."""
        return {"ok": False, "message": "当前连接器不支持末端绕 L 轴微调。"}

    def stop_ee_axial(self, arm: str = "right") -> dict[str, Any]:
        """Lease-free stop for axial EE rotation (`/api/control/ee_axial_stop`)."""
        return {"ok": True, "stopped": True, "arm": arm}

    def get_control_profiles(self) -> dict[str, Any]:
        """Return available control profiles (`real` / `sim`) and active selection."""
        return {"ok": True, "supported": False, "active_control_profile": "", "control_profiles": {}}

    def select_control_profile(self, profile: str) -> dict[str, Any]:
        """Switch upstream control profile (`/api/control_profile/select`)."""
        return {"ok": False, "message": "当前连接器不支持在线切换 control_profile。"}

    def fetch_camera_jpeg(self, stream_key: str) -> bytes | None:
        """Return live JPEG bytes from an upstream camera stream if supported, else None to fall back to SVG."""
        return None

    def list_code_workflows(self) -> dict[str, Any]:
        """Return available Python code workflows & runtime state (e.g. R1 Pro site scripts)."""
        return {"supported": False, "workflows": [], "runtime": {"running": False}}

    def control_code_workflow(self, action: str, payload: dict[str, Any]) -> dict[str, Any]:
        """Execute/stop/reload a site code_workflow (run | stop | reload)."""
        return {"ok": False, "message": f"code_workflow '{action}' not supported by this connector."}

    def fetch_head_pointcloud(self) -> dict[str, Any]:
        """Fetch live head 3D point cloud snapshot (`GET /api/pointcloud/head`, read-only)."""
        return {"ok": False, "supported": False, "pointcloud": None, "message": "当前连接器不支持头部实时点云预览。"}

    def list_pc10_native_library(self) -> dict[str, Any]:
        """List upstream pc10 native actions.json / sequences.json & runtime state (read-only)."""
        return {
            "ok": True,
            "supported": False,
            "actions": [],
            "sequences": [],
            "action_runtime": {"running": False},
            "sequence_runtime": {"running": False},
        }

    def control_pc10_native_action(self, action: str, payload: dict[str, Any]) -> dict[str, Any]:
        """Passthrough to pc10 `/api/actions/{reload|generate_templates|save|rename|delete|execute}`."""
        return {"ok": False, "message": f"当前连接器不支持原生动作接口: {action}"}

    def control_pc10_native_sequence(self, action: str, payload: dict[str, Any]) -> dict[str, Any]:
        """Passthrough to pc10 `/api/sequences/{reload|validate|save|rename|delete|run|continue|stop}`."""
        return {"ok": False, "message": f"当前连接器不支持原生序列接口: {action}"}

    def start_background(self) -> None:
        """Start optional async polling / websocket background loop."""

    async def stop_background(self) -> None:
        """Stop optional async polling / websocket background loop."""

    def inject_fault(self, fault_type: str) -> dict[str, Any]:
        return {"ok": False, "message": "Fault injection is only supported in Mock mode."}
