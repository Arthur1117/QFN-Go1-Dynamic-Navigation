import os
from glob import glob

from setuptools import find_packages, setup


package_name = "qfn_dynamic_obstacles"


setup(
    name=package_name,
    version="0.7.0",

    packages=find_packages(
        exclude=["test"]
    ),

    data_files=[
        (
            "share/ament_index/resource_index/packages",
            ["resource/" + package_name],
        ),
        (
            "share/" + package_name,
            ["package.xml"],
        ),
        (
            os.path.join(
                "share",
                package_name,
                "launch",
            ),
            glob("launch/*.launch.py"),
        ),
        (
            os.path.join(
                "share",
                package_name,
                "config",
            ),
            glob("config/*.yaml"),
        ),
        (
            os.path.join(
                "share",
                package_name,
                "models",
                "crossing_box",
            ),
            glob("models/crossing_box/*"),
        ),
    ],

    install_requires=["setuptools"],
    zip_safe=True,

    maintainer="xu",
    maintainer_email="xu@example.com",

    description=(
        "Dynamic obstacle prediction and "
        "predictive supervision for QuadFusion-Nav."
    ),

    license="Apache-2.0",

    entry_points={
        "console_scripts": [
            (
                "crossing_controller = "
                "qfn_dynamic_obstacles."
                "crossing_controller:main"
            ),
            (
                "trajectory_predictor_v0 = "
                "qfn_dynamic_obstacles."
                "trajectory_predictor_v0:main"
            ),
            (
                "trajectory_predictor_v1 = "
                "qfn_dynamic_obstacles."
                "trajectory_predictor_v1:main"
            ),
            (
                "predictive_supervisor_v0 = "
                "qfn_dynamic_obstacles."
                "predictive_supervisor_v0:main"
            ),
            (
                "predictive_supervisor_v1 = "
                "qfn_dynamic_obstacles."
                "predictive_supervisor_v1:main"
            ),
            (
                "predictive_supervisor_v2 = "
                "qfn_dynamic_obstacles."
                "predictive_supervisor_v2:main"
            ),
            (
                "predictive_supervisor_v2_1 = "
                "qfn_dynamic_obstacles."
                "predictive_supervisor_v2_1:main"
            ),
            (
                "predictive_supervisor_v3 = "
                "qfn_dynamic_obstacles."
                "predictive_supervisor_v3:main"
            ),
        ],
    },
)
