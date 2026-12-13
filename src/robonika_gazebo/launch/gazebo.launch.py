import xml.etree.ElementTree as ET
import os
from pathlib import Path
import re
import tempfile

from launch import LaunchDescription
from launch.actions import (
    AppendEnvironmentVariable,
    DeclareLaunchArgument,
    ExecuteProcess,
    IncludeLaunchDescription,
    OpaqueFunction,
    RegisterEventHandler,
    SetLaunchConfiguration,
    Shutdown,
    TimerAction,
)
from launch.conditions import IfCondition, UnlessCondition
from launch.event_handlers import OnProcessExit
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
    spawn_x = context.launch_configurations.get("spawn_x", "-50.0")
    spawn_y = context.launch_configurations.get("spawn_y", "-50.0")
    spawn_z = context.launch_configurations.get("spawn_z", "0.35")
    nodes.append(Node(
        package="ros_gz_sim",
        executable="create",
        # The origin of the exported Gray House city intersects a building
        # collision box. Start on the clear pad west/south of the city.
        arguments=[
            *model_arg,
            "-name", "standard_vtol",
            "-x", spawn_x,
            "-y", spawn_y,
            "-z", spawn_z,
        ],
        output="screen",
    ))
    create_model = nodes[-1]
    headless = context.launch_configurations.get("headless", "false").lower() == "true"
    follow_drone = context.launch_configurations.get("follow_drone", "true").lower() == "true"
    if not headless and follow_drone and hasattr(create_model, "execute"):
        camera_offset = ExecuteProcess(
            cmd=[
                "gz", "service", "-s", "/gui/follow/offset",
                "--reqtype", "gz.msgs.Vector3d",
                "--reptype", "gz.msgs.Boolean",
                # Wait for Gazebo GUI to finish loading the heavy city scene
                # and register its service before giving up.
                "--timeout", "30000",
                "--req", "x: -13 y: -15 z: 12",
            ],
            output="screen",
        )
        nodes.append(
            RegisterEventHandler(
                OnProcessExit(
                    target_action=create_model,
                    on_exit=[
                        TimerAction(
                            period=5.0,
                            actions=[camera_offset],
                        )
                    ],
                )
            )
        )
        nodes.append(
            RegisterEventHandler(
                OnProcessExit(
                    target_action=camera_offset,
                    on_exit=[
                        TimerAction(
                            # GUI advertises /gui/follow after the 3D scene
                            # finishes loading; the offset service is ready earlier.
                            period=15.0,
                            actions=[
                                ExecuteProcess(
                                    cmd=[
                                        "gz", "service", "-s", "/gui/follow",
                                        "--reqtype", "gz.msgs.StringMsg",
                                        "--reptype", "gz.msgs.Boolean",
                                        "--timeout", "30000",
                                        "--req", 'data: "standard_vtol"',
                                    ],
                                    output="screen",
                                )
                            ],
                        )
                    ],
                )
            )
        )
    return nodes


def prepare_startup_gui(context):
    """Keep the user's Gazebo panels but aim the startup view at this spawn."""
    if IfCondition(LaunchConfiguration("headless")).evaluate(context):
        return []

    spawn_x = float(context.launch_configurations.get("spawn_x", "-50.0"))
    spawn_y = float(context.launch_configurations.get("spawn_y", "-50.0"))
    spawn_z = float(context.launch_configurations.get("spawn_z", "0.35"))

    # Look toward a point 8 m above the pad so the drone remains in frame
    # during takeoff. This also works when the spawn arguments are changed.
    camera = (
        f"{spawn_x - 13.0:.3f} {spawn_y - 15.0:.3f} {spawn_z + 20.0:.3f} "
        "0 0.54 0.86"
    )
    saved_config = Path.home() / ".gz" / "sim" / "8" / "gui.config"
    if saved_config.is_file():
        contents = saved_config.read_text(encoding="utf-8")
        contents, replacements = re.subn(
            r"<camera_pose>.*?</camera_pose>",
            f"<camera_pose>{camera}</camera_pose>",
            contents,
            count=1,
            flags=re.DOTALL,
        )
        if replacements == 0:
            # Let the camera pose configured in the world SDF take effect.
            contents = contents.replace(
                "</plugin>", f"<camera_pose>{camera}</camera_pose></plugin>", 1
            )
    else:
        contents = (
            '<plugin filename="MinimalScene" name="3D View">'
            "<engine>ogre2</engine><scene>scene</scene>"
            f"<camera_pose>{camera}</camera_pose></plugin>"
        )
    if 'filename="CameraTracking"' not in contents:
        contents += (
            '\n<plugin filename="CameraTracking" name="Camera Tracking">'
            '<gz-gui><property type="string" key="state">floating</property>'
            '</gz-gui></plugin>\n'
        )
    # An explicit --gui-config overrides the world's <gui> section, so keep
    # the tank arming/keyboard panel in the generated user-preserving config.
    if 'filename="TankKeyboard"' not in contents:
        contents += (
            '\n<plugin filename="TankKeyboard" name="Tank Keyboard">'
            '<gz-gui><title>Tank Control</title>'
            '<property type="bool" key="showTitleBar">true</property>'
            '<property type="string" key="state">floating</property>'
            '<property type="double" key="width">280</property>'
            '<property type="double" key="height">195</property>'
            '<property type="double" key="z">2</property>'
            '<anchors target="3D View"><line own="right" target="right"/>'
            '<line own="top" target="top"/></anchors>'
            '</gz-gui></plugin>\n'
        )

    fd, generated = tempfile.mkstemp(prefix="robonika_gui_", suffix=".config")
    os.close(fd)
    Path(generated).write_text(contents, encoding="utf-8")
    return [SetLaunchConfiguration("startup_gui_config", generated)]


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
    startup_gui_config_arg = DeclareLaunchArgument(
        "startup_gui_config", default_value="", description="Generated Gazebo startup view config"
    )
    follow_drone_arg = DeclareLaunchArgument(
        "follow_drone",
        default_value="true",
        description="Have the Gazebo camera follow the VTOL after spawn",
    )
    spawn_x_arg = DeclareLaunchArgument("spawn_x", default_value="-50.0", description="Drone spawn x in world meters")
    spawn_y_arg = DeclareLaunchArgument("spawn_y", default_value="-50.0", description="Drone spawn y in world meters")
    spawn_z_arg = DeclareLaunchArgument("spawn_z", default_value="0.35", description="Drone spawn z in world meters; keep above terrain")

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
            "gz_args": [
                "-r ", '"', LaunchConfiguration("world"), '"',
                " --gui-config ", LaunchConfiguration("startup_gui_config"),
            ],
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
            startup_gui_config_arg,
            follow_drone_arg,
            spawn_x_arg,
            spawn_y_arg,
            spawn_z_arg,
            tank_keyboard_plugin_path,
            AppendEnvironmentVariable("GZ_SIM_RESOURCE_PATH", model_path),
            AppendEnvironmentVariable("GZ_SIM_RESOURCE_PATH", gazebo_model_path),
            OpaqueFunction(function=prepare_startup_gui),
            robot_state_publisher,
            gazebo_gui,
            gazebo_headless,
            spawn_entity,
            ros_gz_bridge,
            tank_command_guard,
        ]
    )
