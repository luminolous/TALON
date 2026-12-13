from setuptools import setup

package = "robonika_control"

setup(
    name=package,
    version="0.2.0",
    packages=[package],
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package]),
        ("share/" + package, ["package.xml"]),
        ("share/" + package + "/config", ["config/controller.yaml"]),
        ("share/" + package + "/tools", [
            "tools/flight_test.py", "tools/check_cycles.py", "tools/check_navigation.py",
            "tools/compare.py", "tools/stress_test.py", "tools/stress_report.py",
        ]),
    ],
    install_requires=["setuptools"],
    extras_require={"test": ["pytest", "PyYAML"]},
    zip_safe=False,
    maintainer="arkananta",
    maintainer_email="user@example.com",
    description="Cascaded flight controller for Robonika Gazebo",
    license="MIT",
    entry_points={"console_scripts": [
        "flight_controller = robonika_control.flight_controller:main",
    ]},
)
