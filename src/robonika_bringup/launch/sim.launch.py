from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    use_rviz_arg = DeclareLaunchArgument(
        "use_rviz",
        default_value="true",
        description="Start RViz2 alongside Gazebo if true",
    )
    headless_arg = DeclareLaunchArgument(
        "headless",
        default_value="false",
        description="Run Gazebo server headless if true",
    )
    enable_localization_arg = DeclareLaunchArgument(
        "enable_localization",
        default_value="true",
        description="Enable 2D LiDAR SLAM localization (map -> odom TF & /map)",
    )
    enable_avoidance_arg = DeclareLaunchArgument(
        "enable_avoidance",
        default_value="true",
        description="Enable LiDAR obstacle avoidance and altitude hold",
    )

    direct_motors_arg = DeclareLaunchArgument(
        "direct_motors",
        default_value="false",
        description="Command each motor on /motor_0../motor_4 instead of using /cmd_vel",
    )

    gazebo_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            PathJoinSubstitution(
                [FindPackageShare("robonika_gazebo"), "launch", "gazebo.launch.py"]
            )
        ),
        launch_arguments={
            "headless": LaunchConfiguration("headless"),
            "direct_motors": LaunchConfiguration("direct_motors"),
        }.items(),
    )

    rviz_config_path = PathJoinSubstitution(
        [FindPackageShare("robonika_description"), "rviz", "sim.rviz"]
    )

    rviz2 = Node(
        package="rviz2",
        executable="rviz2",
        arguments=["-d", rviz_config_path],
        parameters=[{"use_sim_time": True}],
        output="screen",
        condition=IfCondition(LaunchConfiguration("use_rviz")),
    )

    lidar_localization = Node(
        package="robonika_bringup",
        executable="lidar_localization.py",
        name="lidar_localization",
        output="screen",
        parameters=[{"use_sim_time": True}],
        condition=IfCondition(LaunchConfiguration("enable_localization")),
    )

    lidar_avoidance = Node(
        package="robonika_bringup",
        executable="lidar_obstacle_avoidance.py",
        name="lidar_obstacle_avoidance",
        output="screen",
        parameters=[
            {
                "use_sim_time": True,
                "enabled": LaunchConfiguration("enable_avoidance"),
            }
        ],
        condition=IfCondition(LaunchConfiguration("enable_avoidance")),
    )

    return LaunchDescription(
        [
            use_rviz_arg,
            headless_arg,
            enable_localization_arg,
            enable_avoidance_arg,
            direct_motors_arg,
            gazebo_launch,
            lidar_localization,
            lidar_avoidance,
            rviz2,
        ]
    )
