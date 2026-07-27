from datetime import datetime
from pathlib import Path

from launch import LaunchDescription
from launch_ros.actions import Node


def evaluator(
    name,
    topic,
    csv_path,
):
    return Node(
        package="qfn_dynamic_obstacles",
        executable="prediction_evaluator_v0",
        name=f"qfn_eval_{name.lower()}",
        output="screen",
        parameters=[{
            "use_sim_time": True,
            "predictor_name": name,
            "prediction_topic": topic,
            "truth_topic":
                "/qfn_crossing_obstacle/odom",
            "prediction_dt": 0.20,
            "horizons": [
                1.0, 2.0, 3.0, 5.0, 6.0
            ],
            "sample_interval": 0.50,
            "report_period": 10.0,
            "csv_path": str(csv_path),
        }],
    )


def generate_launch_description():
    out_dir = Path.home() / "qfn_benchmark_results"
    out_dir.mkdir(parents=True, exist_ok=True)
    stamp = datetime.now().strftime("%Y%m%d_%H%M%S")

    predictor = Node(
        package="qfn_dynamic_obstacles",
        executable=(
            "trajectory_predictor_v3_multimodel"
        ),
        name=(
            "qfn_trajectory_predictor_v3_multimodel"
        ),
        output="screen",
        parameters=[{
            "use_sim_time": True,
            "input_topic": "/tracked_obstacles",
            "prediction_dt": 0.20,
            "prediction_horizon": 14.0,
            "v3_visual_horizon": 6.0,
            "history_seconds": 1.50,
            "weight_smoothing": 0.30,
            "minimum_weight": 0.03,
            "maximum_acceleration": 1.20,
            "minimum_stop_time": 0.30,
            "maximum_stop_time": 1.50,
            "default_stop_time": 0.80,
            "reverse_pause_time": 0.35,
            "base_uncertainty": 0.18,
            "uncertainty_growth": 0.10,
            "risk_marker_stride": 3,
        }],
    )

    topics = {
        "CV_V22":
            "/qfn/predicted_obstacle_path_control",
        "V3_CV": "/qfn/prediction_v3/cv",
        "V3_CA": "/qfn/prediction_v3/ca",
        "V3_STOP": "/qfn/prediction_v3/stop",
        "V3_REV": "/qfn/prediction_v3/rev",
        "V3_MIX":
            "/qfn/prediction_v3/mixture",
    }

    actions = [predictor]

    for name, topic in topics.items():
        actions.append(
            evaluator(
                name,
                topic,
                out_dir
                / f"{name.lower()}_{stamp}.csv",
            )
        )

    return LaunchDescription(actions)
