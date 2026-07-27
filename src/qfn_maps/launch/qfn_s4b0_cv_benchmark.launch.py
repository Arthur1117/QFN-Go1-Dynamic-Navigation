from datetime import datetime
from pathlib import Path

from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    out_dir = Path.home() / "qfn_benchmark_results"
    out_dir.mkdir(parents=True, exist_ok=True)
    stamp = datetime.now().strftime("%Y%m%d_%H%M%S")

    evaluator = Node(
        package="qfn_dynamic_obstacles",
        executable="prediction_evaluator_v0",
        name="qfn_prediction_evaluator_cv_v22",
        output="screen",
        parameters=[{
            "use_sim_time": True,
            "predictor_name": "CV_V22",
            "prediction_topic":
                "/qfn/predicted_obstacle_path_control",
            "truth_topic":
                "/qfn_crossing_obstacle/odom",
            "prediction_dt": 0.20,
            "horizons": [1.0, 2.0, 3.0, 5.0, 6.0],
            "sample_interval": 0.50,
            "report_period": 5.0,
            "csv_path": str(
                out_dir / f"cv_v22_{stamp}.csv"
            ),
        }],
    )

    return LaunchDescription([evaluator])
