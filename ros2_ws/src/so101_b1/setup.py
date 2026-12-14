from glob import glob
from setuptools import setup

package_name = "so101_b1"
setup(
    name=package_name,
    version="0.1.0",
    packages=[package_name],
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml"]),
        ("share/" + package_name + "/config", glob("config/*.yaml")),
        ("share/" + package_name + "/launch", glob("launch/*.launch.py")),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    license="Apache-2.0",
    entry_points={
        "console_scripts": [
            "waypoint_pnp = so101_b1.waypoint_pnp:main",
            "cmd_mux = so101_b1.cmd_mux:main",
            "leader_teleop = so101_b1.leader_teleop:main",
            "trial_runner = so101_b1.trial_runner:main",
        ],
    },
)
