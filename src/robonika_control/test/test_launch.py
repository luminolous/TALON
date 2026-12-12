"""Check the actual Jazzy launch graph when ROS is installed."""

import importlib.util
from pathlib import Path
import xml.etree.ElementTree as ET

import pytest

launch = pytest.importorskip("launch")
pytest.importorskip("launch_ros")


SRC = Path(__file__).resolve().parents[2]


def load_launch(package, name):
    path = SRC / package / "launch" / f"{name}.launch.py"
    spec = importlib.util.spec_from_file_location(name, path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


@pytest.mark.parametrize("lidar,gps,direct,fused,valid", [
    ("true", "true", "true", "false", False),
    ("true", "false", "true", "false", True),
    ("false", "true", "true", "true", True),
    ("false", "false", "false", "true", False),
    ("false", "false", "false", "false", True),
])
def test_navigation_exclusion(lidar, gps, direct, fused, valid):
    module = load_launch("robonika_bringup", "sim")
    context = launch.LaunchContext()
    context.launch_configurations.update(enable_avoidance=lidar, enable_gps_nav=gps,
                                         direct_motors=direct, use_fused_odom=fused)
    if valid:
        assert module.check_sources(context) == []
    else:
        with pytest.raises(RuntimeError):
            module.check_sources(context)


@pytest.mark.parametrize("spawn,direct", [
    ("false", "true"), ("false", "false"), ("true", "true"), ("true", "false")
])
def test_spawn_has_exactly_one_control_path(spawn, direct, monkeypatch):
    module = load_launch("robonika_gazebo", "gazebo")
    context = launch.LaunchContext()
    context.launch_configurations.update(spawn_robot=spawn, direct_motors=direct)
    model_file = SRC / "robonika_description/models/standard_vtol/model.sdf"
    model_path = launch.substitutions.TextSubstitution(text=str(model_file))
    config = str(SRC / "robonika_gazebo/config")
    monkeypatch.setattr(module, "Node", lambda **kwargs: kwargs)
    nodes = module.spawn_vtol(context, model_path, config)
    if spawn == "false":
        assert not nodes
        return
    assert sum(n["executable"] == "create" for n in nodes) == 1
    args = nodes[-1]["arguments"]
    if direct == "true":
        assert len(nodes) == 2 and nodes[0]["name"] == "direct_motors_bridge"
        assert args[0] == "-string"
        sdf = ET.fromstring(args[1])
    else:
        assert len(nodes) == 1 and args[:2] == ["-file", str(model_file)]
        sdf = ET.parse(model_file).getroot()
    plugins = [p.get("name").split("::")[-1] for p in sdf.findall("model/plugin")]
    assert plugins.count("MulticopterVelocityControl") == int(direct == "false")
    assert plugins.count("MulticopterMotorModel") == (5 if direct == "true" else 4)
    assert plugins.count("OdometryPublisher") == 1
