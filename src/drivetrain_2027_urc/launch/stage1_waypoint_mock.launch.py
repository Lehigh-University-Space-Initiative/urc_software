"""Connect the waypoint follower to Stage 1 using only mock inputs and outputs."""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    """Start the disabled arbiter and a system-time waypoint follower."""
    stage1 = PathJoinSubstitution([
        FindPackageShare("drivetrain_2027_urc"), "launch", "stage1_mock.launch.py",
    ])
    return LaunchDescription([
        DeclareLaunchArgument("target_lat", description="Waypoint latitude in degrees"),
        DeclareLaunchArgument("target_lon", description="Waypoint longitude in degrees"),
        DeclareLaunchArgument(
            "arrival_radius_m", default_value="3.0", description="Arrival distance in meters"),
        IncludeLaunchDescription(PythonLaunchDescriptionSource(stage1)),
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
                "publish_stamped_cmd_vel": True,
                "use_sim_time": False,
            }],
            remappings=[("cmd_vel_stamped", "/dcs_stage1/autonomy_cmd_vel")],
            output="screen",
        ),
    ])
