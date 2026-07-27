from datetime import datetime
from pathlib import Path

from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    out_dir = Path.home() / "qfn_benchmark_results"
    out_dir.mkdir(parents=True, exist_ok=True)
    stamp = datetime.now().strftime("%Y%m%d_%H%M%S")

    predictor = Node(
        package="qfn_dynamic_obstacles",
        executable="trajectory_predictor_v3_multimodel",
        name="qfn_trajectory_predictor_v3_multimodel",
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

    risk = Node(
        package="qfn_dynamic_obstacles",
        executable="multi_hypothesis_risk_v3_1",
        name="qfn_multi_hypothesis_risk_v3_1",
        output="screen",
        parameters=[{
            "use_sim_time": True,
            "prediction_dt": 0.20,
            "visual_horizon": 6.0,
            "active_weight_threshold": 0.04,
            "base_radius": 0.38,
            "radius_growth": 0.12,
            "marker_stride": 2,
            "status_period": 1.0,
        }],
    )

    evaluator = Node(
        package="qfn_dynamic_obstacles",
        executable="risk_coverage_evaluator_v0",
        name="qfn_risk_coverage_evaluator_v0",
        output="screen",
        parameters=[{
            "use_sim_time": True,
            "truth_topic": "/qfn_crossing_obstacle/odom",
            "trigger_topic": "/qfn/prediction_v3/mixture",
            "prediction_dt": 0.20,
            "horizons": [1.0, 2.0, 3.0, 5.0, 6.0],
            "sample_interval": 0.50,
            "active_weight_threshold": 0.04,
            "base_radius": 0.38,
            "radius_growth": 0.12,
            "report_period": 10.0,
            "csv_path": str(out_dir / f"risk_v3_coverage_{stamp}.csv"),
        }],
    )

    return LaunchDescription([predictor, risk, evaluator])
