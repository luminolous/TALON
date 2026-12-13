from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    GroupAction,
    IncludeLaunchDescription,
    OpaqueFunction,
    Shutdown,
)
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def check_sources(context):
    lidar = IfCondition(LaunchConfiguration("enable_avoidance")).evaluate(context)
    gps = IfCondition(LaunchConfiguration("enable_gps_nav")).evaluate(context)
    direct = IfCondition(LaunchConfiguration("direct_motors")).evaluate(context)
    fused = IfCondition(LaunchConfiguration("use_fused_odom")).evaluate(context)
    if gps and not lidar:
        raise RuntimeError("GPS navigation requires the LiDAR safety filter; keep enable_avoidance:=true")
    if fused and not direct:
        raise RuntimeError("use_fused_odom requires direct_motors:=true")
    return []


def generate_launch_description():
    direct_motors_arg = DeclareLaunchArgument(
        "direct_motors",
        default_value="true",
        description="Use the Robonika PID controller and five motor topics",
    )
    fused_arg = DeclareLaunchArgument(
        "use_fused_odom",
        default_value="true",
        description="Use GPS+IMU fused position and attitude for PID feedback",
    )
    world_arg = DeclareLaunchArgument(
        "world",
        default_value=PathJoinSubstitution(
            [FindPackageShare("robonika_gazebo"), "worlds", "gray_house.sdf"]
        ),
        description="Gazebo world file (defaults to the Unity Gray House export)",
    )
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
    enable_gps_imu_arg = DeclareLaunchArgument(
        "enable_gps_imu",
        default_value="true",
        description="Enable custom GPS+IMU local ENU fusion node",
    )
    enable_gps_nav_arg = DeclareLaunchArgument(
        "enable_gps_nav",
        default_value="true",
        description="Enable GPS waypoint navigation through the LiDAR safety filter",
    )
    enable_ir_arg = DeclareLaunchArgument(
        "enable_ir",
        default_value="true",
        description="Enable infrared (thermal) target detector node",
    )

    gazebo = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            PathJoinSubstitution(
                [FindPackageShare("robonika_gazebo"), "launch", "gazebo.launch.py"]
            )
        ),
        launch_arguments={
            "headless": LaunchConfiguration("headless"),
            "world": LaunchConfiguration("world"),
            "direct_motors": LaunchConfiguration("direct_motors"),
        }.items(),
    )

    gazebo_launch = GroupAction(
        actions=[OpaqueFunction(function=check_sources), gazebo],
        scoped=False,
    )

    controller = Node(
        package="robonika_control",
        executable="flight_controller",
        name="flight_controller",
        output="screen",
        parameters=[
            PathJoinSubstitution([FindPackageShare("robonika_control"), "config", "controller.yaml"]),
            {
                "use_sim_time": True,
                "lidar_navigation": LaunchConfiguration("enable_avoidance"),
                "gps_navigation": LaunchConfiguration("enable_gps_nav"),
                "use_fused_odom": LaunchConfiguration("use_fused_odom"),
                "world_file": LaunchConfiguration("world"),
            },
        ],
        condition=IfCondition(LaunchConfiguration("direct_motors")),
        on_exit=Shutdown(reason="Flight controller exited"),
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
                "external_navigation": LaunchConfiguration("enable_gps_nav"),
            }
        ],
        condition=IfCondition(LaunchConfiguration("enable_avoidance")),
    )

    gps_imu_fusion = Node(
        package="robonika_bringup",
        executable="gps_imu_fusion.py",
        name="gps_imu_fusion",
        output="screen",
        parameters=[{"use_sim_time": True}],
        condition=IfCondition(LaunchConfiguration("enable_gps_imu")),
    )

    gps_waypoint_nav = Node(
        package="robonika_bringup",
        executable="gps_waypoint_nav.py",
        name="gps_waypoint_nav",
        output="screen",
        parameters=[
            {
                "use_sim_time": True,
                "enabled": LaunchConfiguration("enable_gps_nav"),
            }
        ],
        condition=IfCondition(LaunchConfiguration("enable_gps_nav")),
    )

    ir_target_detector = Node(
        package="robonika_bringup",
        executable="ir_target_detector.py",
        name="ir_target_detector",
        output="screen",
        parameters=[{"use_sim_time": True}],
        condition=IfCondition(LaunchConfiguration("enable_ir")),
    )

    ammo_dropper = Node(
        package="robonika_bringup",
        executable="ammo_dropper.py",
        name="ammo_dropper",
        output="screen",
        parameters=[{"use_sim_time": True}],
    )

    return LaunchDescription(
        [
            use_rviz_arg,
            headless_arg,
            direct_motors_arg,
            fused_arg,
            world_arg,
            enable_localization_arg,
            enable_avoidance_arg,
            enable_gps_imu_arg,
            enable_gps_nav_arg,
            enable_ir_arg,
            gazebo_launch,
            controller,
            lidar_localization,
            lidar_avoidance,
            gps_imu_fusion,
            gps_waypoint_nav,
            ir_target_detector,
            ammo_dropper,
            rviz2,
        ]
    )
