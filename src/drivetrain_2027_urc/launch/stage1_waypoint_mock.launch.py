"""Connect the waypoint follower to Stage 1 using only mock inputs and outputs."""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    """Start the disabled arbiter and waypoint follower with optional synthetic joystick input."""
    with_joystick = LaunchConfiguration("with_joystick")
    return LaunchDescription([
        DeclareLaunchArgument("target_lat", description="Waypoint latitude in degrees"),
        DeclareLaunchArgument("target_lon", description="Waypoint longitude in degrees"),
        DeclareLaunchArgument(
            "arrival_radius_m", default_value="3.0", description="Arrival distance in meters"),
        DeclareLaunchArgument(
            "with_joystick", default_value="false",
            description="Connect JoyMapper to the mock arbiter using synthetic Joy topics"),
        Node(package="drivetrain_2027_urc", executable="dcs_stage1.py",
             parameters=[{
                 "require_waypoint_gps": True,
                 "allow_manual_pre_enable_discard": ParameterValue(with_joystick, value_type=bool),
             }], output="screen"),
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
        Node(
            package="base_station_urc",
            executable="JoyMapper_node",
            namespace="/dcs_stage1",
            parameters=[{"publish_stage1_manual": True, "use_sim_time": False}],
            condition=IfCondition(with_joystick),
            output="screen",
        ),
    ])
