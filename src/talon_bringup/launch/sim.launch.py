from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    GroupAction,
    IncludeLaunchDescription,
    OpaqueFunction,
    Shutdown,
    SetLaunchConfiguration,
)
from launch.conditions import IfCondition, UnlessCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution, PythonExpression
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare
import os
import tempfile
import xml.etree.ElementTree as ET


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


def prepare_world(context):
    """Create a temporary world with the requested tank position."""
    source = LaunchConfiguration("world").perform(context)
    target_x = float(LaunchConfiguration("target_x").perform(context))
    target_y = float(LaunchConfiguration("target_y").perform(context))

    root = ET.parse(source).getroot()
    world = root.find("world")
    if world is None:
        return []
    actions = []
    world_name = world.get("name")
    if world_name:
        actions.append(SetLaunchConfiguration("world_name", world_name))
    changed = False
    for include in world.findall("include"):
        name = include.findtext("name", default="")
        if name == "leopard2":
            pose = include.find("pose")
            if pose is not None:
                pose.text = f"{target_x} {target_y} 0.05 0 0 0"
                changed = True
    if changed:
        fd, generated = tempfile.mkstemp(prefix="talon_gray_house_", suffix=".sdf")
        os.close(fd)
        ET.ElementTree(root).write(generated, encoding="utf-8", xml_declaration=True)
        actions.append(SetLaunchConfiguration("world", generated))
    return actions


def generate_launch_description():
    direct_motors_arg = DeclareLaunchArgument(
        "direct_motors",
        default_value="true",
        description="Use the TALON PID controller and five motor topics",
    )
    fused_arg = DeclareLaunchArgument(
        "use_fused_odom",
        default_value="true",
        description="Use GPS+IMU fused position and attitude for PID feedback",
    )
    world_arg = DeclareLaunchArgument(
        "world",
        default_value=PathJoinSubstitution(
            [FindPackageShare("talon_gazebo"), "worlds", "gray_house.sdf"]
        ),
        description="Gazebo world file (defaults to the Unity Gray House export)",
    )
    world_name_arg = DeclareLaunchArgument(
        "world_name",
        default_value="gray_house",
        description="Gazebo world name (auto-detected from the loaded world SDF)",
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
        default_value="false",
        description="Enable heavier 2D LiDAR SLAM localization (map -> odom TF & /map)",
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
    follow_drone_arg = DeclareLaunchArgument(
        "follow_drone",
        default_value="true",
        description="Follow the VTOL in the Gazebo camera",
    )
    spawn_x_arg = DeclareLaunchArgument("spawn_x", default_value="-50.0", description="Drone spawn x (m)")
    spawn_y_arg = DeclareLaunchArgument("spawn_y", default_value="-50.0", description="Drone spawn y (m)")
    spawn_z_arg = DeclareLaunchArgument("spawn_z", default_value="0.35", description="Drone spawn z (m)")
    target_x_arg = DeclareLaunchArgument("target_x", default_value="115.74", description="Leopard2 world x (m)")
    target_y_arg = DeclareLaunchArgument("target_y", default_value="45.89", description="Leopard2 world y (m)")
    target_offset_x_arg = DeclareLaunchArgument("target_offset_x", default_value="0.0", description="GPS approach point x offset from tank (m)")
    target_offset_y_arg = DeclareLaunchArgument("target_offset_y", default_value="0.0", description="GPS approach point y offset from tank (m)")
    obstacle_waypoint_arg = DeclareLaunchArgument(
        "demo_obstacle_waypoint", default_value="true",
        description="Fly to the obstacle-course waypoint before the tank",
    )
    obstacle_waypoint_x_arg = DeclareLaunchArgument(
        "obstacle_waypoint_x", default_value="88.0",
        description="Intermediate waypoint near the city obstacle (m)",
    )
    obstacle_waypoint_y_arg = DeclareLaunchArgument(
        "obstacle_waypoint_y", default_value="37.0",
        description="Intermediate waypoint near the city obstacle (m)",
    )
    cruise_speed_arg = DeclareLaunchArgument(
        "cruise_speed", default_value="3.2",
        description="GPS navigation cruise speed (m/s)",
    )
    takeoff_altitude_arg = DeclareLaunchArgument("takeoff_altitude", default_value="24.0", description="Climb height above home GPS (m)")
    waypoint_altitude_arg = DeclareLaunchArgument("waypoint_altitude", default_value="124.0", description="Search/transit waypoint WGS84 altitude (m)")
    drop_altitude_arg = DeclareLaunchArgument("drop_altitude", default_value="114.0", description="Target engagement/drop WGS84 altitude (m)")
    search_mode_arg = DeclareLaunchArgument("search_mode", default_value="true", description="Use autonomous AOI lawnmower search grid instead of direct tank waypoint")
    enable_rtl_arg = DeclareLaunchArgument("enable_rtl", default_value="true", description="Return to launch and auto-land after mission completion")
    enable_tank_patrol_arg = DeclareLaunchArgument("enable_tank_patrol", default_value="true", description="Enable autonomous slow patrol motion for Leopard2 targets")

    gazebo = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            PathJoinSubstitution(
                [FindPackageShare("talon_gazebo"), "launch", "gazebo.launch.py"]
            )
        ),
        launch_arguments={
            "headless": LaunchConfiguration("headless"),
            "world": LaunchConfiguration("world"),
            "direct_motors": LaunchConfiguration("direct_motors"),
            "spawn_x": LaunchConfiguration("spawn_x"),
            "spawn_y": LaunchConfiguration("spawn_y"),
            "spawn_z": LaunchConfiguration("spawn_z"),
            "follow_drone": LaunchConfiguration("follow_drone"),
        }.items(),
    )

    gazebo_launch = GroupAction(
        actions=[OpaqueFunction(function=check_sources), gazebo],
        scoped=False,
    )

    controller = Node(
        package="talon_control",
        executable="flight_controller",
        name="flight_controller",
        output="screen",
        parameters=[
            PathJoinSubstitution([FindPackageShare("talon_control"), "config", "controller.yaml"]),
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
        [FindPackageShare("talon_description"), "rviz", "sim.rviz"]
    )

    rviz2 = Node(
        package="rviz2",
        executable="rviz2",
        arguments=["-d", rviz_config_path],
        parameters=[{"use_sim_time": True}],
        output="screen",
        condition=IfCondition(LaunchConfiguration("use_rviz")),
    )

    # Gazebo odometry uses world coordinates in its `odom` frame, while the
    # GPS path uses a local ENU `map` frame whose origin is the spawn/home.
    # This fixed transform keeps the moving base_link and GPS path in one RViz view.
    map_to_odom = Node(
        package="tf2_ros",
        executable="static_transform_publisher",
        name="map_to_odom",
        arguments=[
            "--x", PythonExpression(["-1.0 * ", LaunchConfiguration("spawn_x")]),
            "--y", PythonExpression(["-1.0 * ", LaunchConfiguration("spawn_y")]),
            "--z", PythonExpression(["-1.0 * ", LaunchConfiguration("spawn_z")]),
            "--yaw", "0", "--pitch", "0", "--roll", "0",
            "--frame-id", "map", "--child-frame-id", "odom",
        ],
        condition=UnlessCondition(LaunchConfiguration("enable_localization")),
        output="screen",
    )

    lidar_localization = Node(
        package="talon_bringup",
        executable="lidar_localization.py",
        name="lidar_localization",
        output="screen",
        parameters=[{"use_sim_time": True}],
        condition=IfCondition(LaunchConfiguration("enable_localization")),
    )

    lidar_avoidance = Node(
        package="talon_bringup",
        executable="lidar_obstacle_avoidance.py",
        name="lidar_obstacle_avoidance",
        output="screen",
        parameters=[
            {
                "use_sim_time": True,
                "enabled": LaunchConfiguration("enable_avoidance"),
                "external_navigation": LaunchConfiguration("enable_gps_nav"),
                "cruise_speed": ParameterValue(LaunchConfiguration("cruise_speed"), value_type=float),
            }
        ],
        condition=IfCondition(LaunchConfiguration("enable_avoidance")),
    )

    gps_imu_fusion = Node(
        package="talon_bringup",
        executable="gps_imu_fusion.py",
        name="gps_imu_fusion",
        output="screen",
        parameters=[{"use_sim_time": True}],
        condition=IfCondition(LaunchConfiguration("enable_gps_imu")),
    )

    gps_waypoint_nav = Node(
        package="talon_bringup",
        executable="gps_waypoint_nav.py",
        name="gps_waypoint_nav",
        output="screen",
        parameters=[
            {
                "use_sim_time": True,
                "enabled": LaunchConfiguration("enable_gps_nav"),
                "target_world_x": ParameterValue(LaunchConfiguration("target_x"), value_type=float),
                "target_world_y": ParameterValue(LaunchConfiguration("target_y"), value_type=float),
                "waypoint_offset_x": ParameterValue(LaunchConfiguration("target_offset_x"), value_type=float),
                "waypoint_offset_y": ParameterValue(LaunchConfiguration("target_offset_y"), value_type=float),
                "demo_obstacle_waypoint": LaunchConfiguration("demo_obstacle_waypoint"),
                "obstacle_waypoint_x": ParameterValue(LaunchConfiguration("obstacle_waypoint_x"), value_type=float),
                "obstacle_waypoint_y": ParameterValue(LaunchConfiguration("obstacle_waypoint_y"), value_type=float),
                "cruise_speed": ParameterValue(LaunchConfiguration("cruise_speed"), value_type=float),
                "takeoff_altitude": ParameterValue(LaunchConfiguration("takeoff_altitude"), value_type=float),
                "waypoint_altitude": ParameterValue(LaunchConfiguration("waypoint_altitude"), value_type=float),
                "drop_altitude": ParameterValue(LaunchConfiguration("drop_altitude"), value_type=float),
                "search_mode": LaunchConfiguration("search_mode"),
                "enable_rtl": LaunchConfiguration("enable_rtl"),
            }
        ],
        condition=IfCondition(LaunchConfiguration("enable_gps_nav")),
    )

    ir_target_detector = Node(
        package="talon_bringup",
        executable="ir_target_detector.py",
        name="ir_target_detector",
        output="screen",
        parameters=[{"use_sim_time": True}],
        condition=IfCondition(LaunchConfiguration("enable_ir")),
    )

    ammo_dropper = Node(
        package="talon_bringup",
        executable="ammo_dropper.py",
        name="ammo_dropper",
        output="screen",
        parameters=[
            {
                "use_sim_time": True,
                "world_name": LaunchConfiguration("world_name"),
            }
        ],
    )

    tank_patrol = Node(
        package="talon_gazebo",
        executable="tank_patrol.py",
        name="tank_patrol",
        output="screen",
        parameters=[{"use_sim_time": True}],
        condition=IfCondition(LaunchConfiguration("enable_tank_patrol")),
    )

    return LaunchDescription(
        [
            use_rviz_arg,
            headless_arg,
            direct_motors_arg,
            fused_arg,
            world_arg,
            world_name_arg,
            enable_localization_arg,
            enable_avoidance_arg,
            enable_gps_imu_arg,
            enable_gps_nav_arg,
            enable_ir_arg,
            follow_drone_arg,
            obstacle_waypoint_arg,
            obstacle_waypoint_x_arg,
            obstacle_waypoint_y_arg,
            cruise_speed_arg,
            spawn_x_arg,
            spawn_y_arg,
            spawn_z_arg,
            target_x_arg,
            target_y_arg,
            target_offset_x_arg,
            target_offset_y_arg,
            takeoff_altitude_arg,
            waypoint_altitude_arg,
            drop_altitude_arg,
            search_mode_arg,
            enable_rtl_arg,
            enable_tank_patrol_arg,
            OpaqueFunction(function=prepare_world),
            gazebo_launch,
            controller,
            lidar_localization,
            lidar_avoidance,
            gps_imu_fusion,
            gps_waypoint_nav,
            ir_target_detector,
            ammo_dropper,
            tank_patrol,
            rviz2,
            map_to_odom,
        ]
    )
