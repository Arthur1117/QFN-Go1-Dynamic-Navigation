import os
from glob import glob

from setuptools import find_packages, setup


package_name = "qfn_dynamic_obstacles"


setup(
    name=package_name,
    version="0.9.0",
    packages=find_packages(exclude=["test"]),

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
        "path-relative predictive supervision "
        "for QuadFusion-Nav."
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
                "trajectory_predictor_v2_lidar = "
                "qfn_dynamic_obstacles."
                "trajectory_predictor_v2_lidar:main"
            ),
            (
                "trajectory_predictor_v2_1_lidar = "
                "qfn_dynamic_obstacles."
                "trajectory_predictor_v2_1_lidar:main"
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
                "predictive_supervisor_v2_2 = "
                "qfn_dynamic_obstacles."
                "predictive_supervisor_v2_2:main"
            ),
            (
                "predictive_supervisor_v3 = "
                "qfn_dynamic_obstacles."
                "predictive_supervisor_v3:main"
            ),
            (
                "path_conflict_detector_v0 = "
                "qfn_dynamic_obstacles."
                "path_conflict_detector_v0:main"
            ),
            (
                "trajectory_predictor_v2_2_lidar = "
                "qfn_dynamic_obstacles."
                "trajectory_predictor_v2_2_lidar:main"
            ),
            (
                "path_conflict_detector_v1_latched = "
                "qfn_dynamic_obstacles."
                "path_conflict_detector_v1_latched:main"
            ),
            (
                "predictive_supervisor_v2_3_failsafe = "
                "qfn_dynamic_obstacles."
                "predictive_supervisor_v2_3_failsafe:main"
            ),
            (
                "prediction_evaluator_v0 = "
                "qfn_dynamic_obstacles."
                "prediction_evaluator_v0:main"
            ),
            (
                "trajectory_predictor_v3_multimodel = "
                "qfn_dynamic_obstacles."
                "trajectory_predictor_v3_multimodel:main"
            ),
            (
                "trajectory_predictor_v4_handoff = "
                "qfn_dynamic_obstacles."
                "trajectory_predictor_v4_handoff:main"
            ),
            (
                "multi_hypothesis_risk_v3_1 = "
                "qfn_dynamic_obstacles."
                "multi_hypothesis_risk_v3_1:main"
            ),
            (
                "risk_coverage_evaluator_v0 = "
                "qfn_dynamic_obstacles."
                "risk_coverage_evaluator_v0:main"
            ),
            (
                "shadow_risk_gate_v0 = "
                "qfn_dynamic_obstacles."
                "shadow_risk_gate_v0:main"
            ),
            (
                "reversible_risk_governor_v0 = "
                "qfn_dynamic_obstacles."
                "reversible_risk_governor_v0:main"
            ),
            (
                "windowed_risk_gate_v1 = "
                "qfn_dynamic_obstacles."
                "windowed_risk_gate_v1:main"
            ),
            (
                "reversible_risk_governor_v1 = "
                "qfn_dynamic_obstacles."
                "reversible_risk_governor_v1:main"
            ),
            (
                "safe_window_gate_v2 = "
                "qfn_dynamic_obstacles."
                "safe_window_gate_v2:main"
            ),
            (
                "sprint_governor_v2 = "
                "qfn_dynamic_obstacles."
                "sprint_governor_v2:main"
            ),
            (
                "return_aware_predictor_v4 = "
                "qfn_dynamic_obstacles."
                "return_aware_predictor_v4:main"
            ),
            (
                "temporal_occupancy_observer_v1 = "
                "qfn_dynamic_obstacles."
                "temporal_occupancy_observer_v1:main"
            ),
            (
                "temporal_occupancy_observer_v2 = "
                "qfn_dynamic_obstacles."
                "temporal_occupancy_observer_v2:main"
            ),
            (
                "temporal_reservation_controller_v1 = "
                "qfn_dynamic_obstacles."
                "temporal_reservation_controller_v1:main"
            ),
            (
                "predictive_scan_projector_v1 = "
                "qfn_dynamic_obstacles."
                "predictive_scan_projector_v1:main"
            ),
            (
                "predictive_crossing_markers_v1 = "
                "qfn_dynamic_obstacles."
                "predictive_crossing_markers_v1:main"
            ),
        ],
    },
)
