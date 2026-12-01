from glob import glob

from setuptools import find_packages, setup

# Must match package.xml, resource/ and the python package folder.
package_name = "uav_ugv_tracker"

setup(
    name=package_name,
    version="0.1.0",
    packages=find_packages(exclude=["test"]),
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml", "README.md"]),
        ("share/" + package_name + "/launch", glob("launch/*.launch.py")),
        ("share/" + package_name + "/config", glob("config/*.yaml")),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="Abdelmounaim Bensabeur",
    maintainer_email="abdulmonaimb@gmail.com",
    description="UAV tracker for the UAV-UGV tracking challenge.",
    license="Proprietary",
    tests_require=["pytest"],
    entry_points={
        "console_scripts": [
            "tracker_node = uav_ugv_tracker.ros2_adapter.tracker_node:main",
            "ugv_sim = uav_ugv_tracker.sim.ugv_sim_node:main",
            "evaluate_log = uav_ugv_tracker.evaluation:main",
        ],
    },
)
