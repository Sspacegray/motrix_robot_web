"""Drop-in ROS 2 Humble launch file wiring Robust-Nav P0+P1 into Galaxea R1 Pro `galaxea_overlay`.

Usage on R1 Pro host / workstation (ROS_DOMAIN_ID=102):
  source /opt/ros/humble/setup.bash
  source ~/galaxea/galaxea_overlay/install/setup.bash
  source ~/robust_slam/install/setup.bash
  ros2 launch r1pro_robust_nav_bridge.launch.py \\
    road_network_yaml:=/path/to/road_network.yaml \\
    zones_yaml:=/path/to/zones.yaml

Connects seamlessly to existing `galaxea_overlay` topics:
  - SUB /hdas/lidar_chassis_left (sensor_msgs/PointCloud2)
  - SUB /map (nav_msgs/OccupancyGrid) & TF map -> odom -> body
  - PUB /cmd_vel (geometry_msgs/Twist) -> existing cmd_vel_to_twist_stamped -> /motion_target/target_speed_chassis
  - PUB /robust_nav/status (std_msgs/String JSON) & SRV /robust_nav/control (NavControl)
  - Optional rosbridge_websocket (:9090) for Motphys Robot Web `Ros2BridgeConnector`
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description() -> LaunchDescription:
    road_network_arg = DeclareLaunchArgument("road_network_yaml", default_value="")
    zones_arg = DeclareLaunchArgument("zones_yaml", default_value="")
    tmap_arg = DeclareLaunchArgument("initial_tmap_path", default_value="")
    start_rosbridge_arg = DeclareLaunchArgument("start_rosbridge", default_value="true")
    rosbridge_port_arg = DeclareLaunchArgument("rosbridge_port", default_value="9090")
    nav_output_arg = DeclareLaunchArgument(
        "default_nav_output_enabled",
        default_value="false",
        description="Safe default: start armed-disabled until Web operator switches to NAVIGATION mode.",
    )
    preset_arg = DeclareLaunchArgument(
        "enhancement_preset",
        default_value="recommended_v1.1",
        description="Tech-report v1.1 preset: baseline_v1.0 | recommended_v1.1 (S1+S3) | agile_all4_v1.1 (S1+S2+S3).",
    )
    raw_cloud_arg = DeclareLaunchArgument(
        "raw_lidar_cloud_topic",
        default_value="/hdas/lidar_chassis_left",
        description="Raw 3D LiDAR PointCloud2 topic fed to Stage-3 ROG-Lite sliding elevation frontend.",
    )

    robust_nav_node = Node(
        package="robust_nav_ros2",
        executable="nav_engine_node",
        name="robust_nav_engine",
        output="screen",
        parameters=[
            {
                "base_frame": "body",
                "map_frame": "map",
                "map_topic": "/map",
                "obstacle_cloud_topic": "/hdas/lidar_chassis_left",
                "raw_lidar_cloud_topic": LaunchConfiguration("raw_lidar_cloud_topic"),
                "cmd_vel_topic": "/cmd_vel",
                "goal_topic": "/goal_pose",
                "controller_type": "mppi",
                "routing_mode": "ROADMAP_HYBRID",
                "enhancement_preset": LaunchConfiguration("enhancement_preset"),
                "road_network_yaml": LaunchConfiguration("road_network_yaml"),
                "zones_yaml": LaunchConfiguration("zones_yaml"),
                "initial_tmap_path": LaunchConfiguration("initial_tmap_path"),
                "default_nav_output_enabled": LaunchConfiguration("default_nav_output_enabled"),
            }
        ],
    )

    cmd_vel_bridge = Node(
        package="r1_pro_navigation2",
        executable="cmd_vel_to_twist_stamped.py",
        name="cmd_vel_to_twist_stamped",
        output="screen",
        parameters=[
            {
                "input_cmd_vel_topic": "/cmd_vel",
                "output_cmd_vel_topic": "/motion_target/target_speed_chassis",
                "frame_id": "body",
            }
        ],
    )

    rosbridge_node = Node(
        package="rosbridge_server",
        executable="rosbridge_websocket",
        name="rosbridge_websocket",
        condition=IfCondition(LaunchConfiguration("start_rosbridge")),
        parameters=[{"port": LaunchConfiguration("rosbridge_port")}],
        output="screen",
    )

    return LaunchDescription(
        [
            road_network_arg,
            zones_arg,
            tmap_arg,
            start_rosbridge_arg,
            rosbridge_port_arg,
            nav_output_arg,
            preset_arg,
            raw_cloud_arg,
            robust_nav_node,
            cmd_vel_bridge,
            rosbridge_node,
        ]
    )
