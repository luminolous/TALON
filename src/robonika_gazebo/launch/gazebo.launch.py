import xml.etree.ElementTree as ET

from launch import LaunchDescription
from launch.actions import (
    AppendEnvironmentVariable,
    DeclareLaunchArgument,
    IncludeLaunchDescription,
    OpaqueFunction,
    Shutdown,
)
from launch.conditions import IfCondition, UnlessCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import Command, LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackagePrefix, FindPackageShare


def spawn_vtol(context, vtol_path, config_dir):
    """Adapt feat/direct-motors without changing the installed model on disk."""
    if not IfCondition(LaunchConfiguration("spawn_robot")).evaluate(context):
        return []
    model_path = vtol_path.perform(context)
    model_arg = ["-file", model_path]
    nodes = []
    if IfCondition(LaunchConfiguration("direct_motors")).evaluate(context):
        # An Actuators component from the built-in controller overrides transport.
        sdf = ET.parse(model_path).getroot()
        model = sdf.find("model")
        for plugin in model.findall("plugin"):
            if plugin.get("name") in {
                "gz::sim::systems::MulticopterMotorModel",
                "gz::sim::systems::MulticopterVelocityControl",
            }:
                model.remove(plugin)
        motors = PathJoinSubstitution([config_dir, "direct_motors.sdf"])
        model.extend(ET.parse(motors.perform(context)).getroot())
        model_arg = ["-string", ET.tostring(sdf, encoding="unicode")]
        nodes.append(Node(
            package="ros_gz_bridge",
            executable="parameter_bridge",
            name="direct_motors_bridge",
            on_exit=Shutdown(reason="Direct motor bridge exited"),
            parameters=[{"config_file": PathJoinSubstitution(
                [config_dir, "direct_motors_bridge.yaml"]
            )}],
            output="screen",
        ))
    nodes.append(Node(
        package="ros_gz_sim",
        executable="create",
        # The origin of the exported Gray House city intersects a building
        # collision box. Start on the clear pad west/south of the city.
        arguments=[*model_arg, "-name", "standard_vtol", "-x", "-50", "-y", "-50", "-z", "0.35"],
        output="screen",
    ))
    return nodes


def generate_launch_description():
    world_arg = DeclareLaunchArgument(
        "world",
        default_value=PathJoinSubstitution(
            [FindPackageShare("robonika_gazebo"), "worlds", "gray_house.sdf"]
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
    direct_motors_arg = DeclareLaunchArgument(
        "direct_motors",
        default_value="false",
        description="Replace Gazebo velocity control with the five individual motor topics",
    )

    model_path = PathJoinSubstitution(
        [FindPackageShare("robonika_description"), "models"]
    )
    gazebo_model_path = PathJoinSubstitution(
        [FindPackageShare("robonika_gazebo"), "models"]
    )
    vtol_path = PathJoinSubstitution(
        [FindPackageShare("robonika_description"), "models", "standard_vtol", "model.sdf"]
    )
    urdf_path = PathJoinSubstitution(
        [FindPackageShare("robonika_description"), "urdf", "robot.urdf.xacro"]
    )
    config_dir = PathJoinSubstitution([FindPackageShare("robonika_gazebo"), "config"])
    bridge_config = PathJoinSubstitution([config_dir, "ros_gz_bridge.yaml"])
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

    gazebo_gui = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            PathJoinSubstitution(
                [FindPackageShare("ros_gz_sim"), "launch", "gz_sim.launch.py"]
            )
        ),
        launch_arguments={
            "gz_args": ["-r ", '"', LaunchConfiguration("world"), '"'],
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
            "gz_args": ["-s -r ", '"', LaunchConfiguration("world"), '"'],
            "on_exit_shutdown": "true",
        }.items(),
        condition=IfCondition(LaunchConfiguration("headless")),
    )

    spawn_entity = OpaqueFunction(function=spawn_vtol, args=[vtol_path, config_dir])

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
            direct_motors_arg,
            tank_keyboard_plugin_path,
            AppendEnvironmentVariable("GZ_SIM_RESOURCE_PATH", model_path),
            AppendEnvironmentVariable("GZ_SIM_RESOURCE_PATH", gazebo_model_path),
            robot_state_publisher,
            gazebo_gui,
            gazebo_headless,
            spawn_entity,
            ros_gz_bridge,
            tank_command_guard,
        ]
    )
