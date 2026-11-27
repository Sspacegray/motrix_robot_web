from __future__ import annotations

from abc import ABC, abstractmethod
from typing import Any

from ..schemas import ObservationSnapshot, RobotDescriptor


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

    def fetch_camera_jpeg(self, stream_key: str) -> bytes | None:
        """Return live JPEG bytes from an upstream camera stream if supported, else None to fall back to SVG."""
        return None

    def list_code_workflows(self) -> dict[str, Any]:
        """Return available Python code workflows & runtime state (e.g. R1 Pro site scripts)."""
        return {"supported": False, "workflows": [], "runtime": {"running": False}}

    def control_code_workflow(self, action: str, payload: dict[str, Any]) -> dict[str, Any]:
        """Execute/stop/reload a site code_workflow (run | stop | reload)."""
        return {"ok": False, "message": f"code_workflow '{action}' not supported by this connector."}

    def start_background(self) -> None:
        """Start optional async polling / websocket background loop."""

    async def stop_background(self) -> None:
        """Stop optional async polling / websocket background loop."""

    def inject_fault(self, fault_type: str) -> dict[str, Any]:
        return {"ok": False, "message": "Fault injection is only supported in Mock mode."}
