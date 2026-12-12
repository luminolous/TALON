from launch import LaunchDescription
from launch.actions import AppendEnvironmentVariable, DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import Command, IfElseSubstitution, LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackagePrefix, FindPackageShare


def generate_launch_description():
    world_arg = DeclareLaunchArgument(
        "world",
        default_value=PathJoinSubstitution(
            [FindPackageShare("robonika_gazebo"), "worlds", "empty.sdf"]
        ),
        description="Full path to Gazebo SDF world file",
    )
    spawn_robot_arg = DeclareLaunchArgument(
        "spawn_robot",
        default_value="true",
        description="Spawn the default Robonika model; disable to inspect the world only",
    )
    spawn_robot = LaunchConfiguration("spawn_robot")
    headless_arg = DeclareLaunchArgument(
        "headless",
        default_value="false",
        description="Run the Gazebo server without its GUI",
    )
    server_mode = IfElseSubstitution(LaunchConfiguration("headless"), if_value="-s ")

    urdf_path = PathJoinSubstitution(
        [FindPackageShare("robonika_description"), "urdf", "robot.urdf.xacro"]
    )
    bridge_config = PathJoinSubstitution(
        [FindPackageShare("robonika_gazebo"), "config", "ros_gz_bridge.yaml"]
    )
    tank_keyboard_plugin_path = AppendEnvironmentVariable(
        name="GZ_GUI_PLUGIN_PATH",
        value=PathJoinSubstitution([FindPackagePrefix("robonika_gazebo"), "lib"]),
    )

    robot_description = ParameterValue(Command(["xacro ", urdf_path]), value_type=str)

    robot_state_publisher = Node(
        package="robot_state_publisher",
        executable="robot_state_publisher",
        output="screen",
        condition=IfCondition(spawn_robot),
        parameters=[
            {
                "robot_description": robot_description,
                "use_sim_time": True,
            }
        ],
    )

    gazebo = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            PathJoinSubstitution(
                [FindPackageShare("ros_gz_sim"), "launch", "gz_sim.launch.py"]
            )
        ),
        launch_arguments={
            "gz_args": ["-r ", server_mode, '"', LaunchConfiguration("world"), '"'],
            "on_exit_shutdown": "true",
        }.items(),
    )

    spawn_entity = Node(
        package="ros_gz_sim",
        executable="create",
        arguments=[
            "-topic",
            "/robot_description",
            "-name",
            "robonika",
            "-z",
            "0.05",
        ],
        output="screen",
        condition=IfCondition(spawn_robot),
    )

    tank_command_guard = Node(
        package="robonika_gazebo",
        executable="tank_command_guard.py",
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
            spawn_robot_arg,
            headless_arg,
            tank_keyboard_plugin_path,
            robot_state_publisher,
            gazebo,
            spawn_entity,
            ros_gz_bridge,
            tank_command_guard,
        ]
    )
