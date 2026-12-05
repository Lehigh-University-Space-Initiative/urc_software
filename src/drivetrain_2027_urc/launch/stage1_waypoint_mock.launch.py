"""Connect the waypoint follower to Stage 1 using only mock inputs and outputs."""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    """Start the disabled arbiter and a system-time waypoint follower."""
    return LaunchDescription([
        DeclareLaunchArgument("target_lat", description="Waypoint latitude in degrees"),
        DeclareLaunchArgument("target_lon", description="Waypoint longitude in degrees"),
        DeclareLaunchArgument(
            "arrival_radius_m", default_value="3.0", description="Arrival distance in meters"),
        Node(package="drivetrain_2027_urc", executable="dcs_stage1.py",
             parameters=[{"require_waypoint_gps": True}], output="screen"),
        Node(
            package="navigation_urc",
            executable="WaypointFollower_node",
            name="WaypointFollower",
            namespace="/dcs_stage1",
            parameters=[{
                "target_lat": ParameterValue(LaunchConfiguration("target_lat"), value_type=float),
                "target_lon": ParameterValue(LaunchConfiguration("target_lon"), value_type=float),
                "arrival_radius_m": ParameterValue(
                    LaunchConfiguration("arrival_radius_m"), value_type=float),
                "publish_waypoint_command": True,
                "use_sim_time": False,
            }],
            output="screen",
        ),
    ])
