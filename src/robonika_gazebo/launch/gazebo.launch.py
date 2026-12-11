from launch import LaunchDescription
from launch.actions import (
    AppendEnvironmentVariable,
    DeclareLaunchArgument,
    IncludeLaunchDescription,
)
from launch.conditions import IfCondition, UnlessCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import Command, LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    world_arg = DeclareLaunchArgument(
        "world",
        default_value=PathJoinSubstitution(
            [FindPackageShare("robonika_gazebo"), "worlds", "surveillance.sdf"]
        ),
        description="Full path to Gazebo SDF world file",
    )
    headless_arg = DeclareLaunchArgument(
        "headless",
        default_value="false",
        description="Run Gazebo Sim server only (headless) if true",
    )

    model_path = PathJoinSubstitution(
        [FindPackageShare("robonika_description"), "models"]
    )
    vtol_path = PathJoinSubstitution(
        [FindPackageShare("robonika_description"), "models", "standard_vtol", "model.sdf"]
    )
    urdf_path = PathJoinSubstitution(
        [FindPackageShare("robonika_description"), "urdf", "robot.urdf.xacro"]
    )
    bridge_config = PathJoinSubstitution(
        [FindPackageShare("robonika_gazebo"), "config", "ros_gz_bridge.yaml"]
    )

    robot_description = ParameterValue(Command(["xacro ", urdf_path]), value_type=str)

    robot_state_publisher = Node(
        package="robot_state_publisher",
        executable="robot_state_publisher",
        output="screen",
        parameters=[
            {
                "robot_description": robot_description,
                "use_sim_time": True,
            }
        ],
    )

    gazebo_gui = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            PathJoinSubstitution(
                [FindPackageShare("ros_gz_sim"), "launch", "gz_sim.launch.py"]
            )
        ),
        launch_arguments={
            "gz_args": ["-r ", LaunchConfiguration("world")],
            "on_exit_shutdown": "true",
        }.items(),
        condition=UnlessCondition(LaunchConfiguration("headless")),
    )

    gazebo_headless = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            PathJoinSubstitution(
                [FindPackageShare("ros_gz_sim"), "launch", "gz_sim.launch.py"]
            )
        ),
        launch_arguments={
            "gz_args": ["-s -r ", LaunchConfiguration("world")],
            "on_exit_shutdown": "true",
        }.items(),
        condition=IfCondition(LaunchConfiguration("headless")),
    )

    spawn_entity = Node(
        package="ros_gz_sim",
        executable="create",
        arguments=[
            "-file",
            vtol_path,
            "-name",
            "standard_vtol",
            "-z",
            "0.35",
        ],
        output="screen",
    )

    ros_gz_bridge = Node(
        package="ros_gz_bridge",
        executable="parameter_bridge",
        parameters=[{"config_file": bridge_config}],
        output="screen",
    )

    return LaunchDescription(
        [
            world_arg,
            headless_arg,
            AppendEnvironmentVariable("GZ_SIM_RESOURCE_PATH", model_path),
            robot_state_publisher,
            gazebo_gui,
            gazebo_headless,
            spawn_entity,
            ros_gz_bridge,
        ]
    )
