#!/usr/bin/env python3
import csv
import math
from collections import deque
from dataclasses import dataclass
from pathlib import Path
from statistics import mean
from typing import Deque, Dict, List, Optional, Tuple

import rclpy
from nav_msgs.msg import Odometry, Path as NavPath
from rclpy.node import Node


@dataclass
class Truth:
    t: float
    x: float
    y: float


@dataclass
class Prediction:
    t: float
    points: List[Tuple[float, float]]


class PredictionEvaluatorV0(Node):
    def __init__(self):
        super().__init__("qfn_prediction_evaluator_v0")

        defaults = {
            "predictor_name": "CV_V22",
            "prediction_topic":
                "/qfn/predicted_obstacle_path_control",
            "truth_topic":
                "/qfn_crossing_obstacle/odom",
            "prediction_dt": 0.20,
            "horizons": [1.0, 2.0, 3.0, 5.0, 6.0],
            "sample_interval": 0.50,
            "report_period": 5.0,
            "csv_path": "",
        }
        for name, value in defaults.items():
            self.declare_parameter(name, value)

        self.name_tag = str(
            self.get_parameter("predictor_name").value
        )
        self.prediction_topic = str(
            self.get_parameter("prediction_topic").value
        )
        self.truth_topic = str(
            self.get_parameter("truth_topic").value
        )
        self.dt = float(
            self.get_parameter("prediction_dt").value
        )
        self.horizons = [
            float(v)
            for v in self.get_parameter("horizons").value
        ]
        self.sample_interval = float(
            self.get_parameter("sample_interval").value
        )
        self.report_period = float(
            self.get_parameter("report_period").value
        )

        csv_path = str(
            self.get_parameter("csv_path").value
        )
        if not csv_path:
            out_dir = Path.home() / "qfn_benchmark_results"
            out_dir.mkdir(parents=True, exist_ok=True)
            csv_path = str(
                out_dir / f"{self.name_tag}_metrics.csv"
            )

        self.csv_path = Path(csv_path)
        self.csv_path.parent.mkdir(
            parents=True, exist_ok=True
        )
        new_file = not self.csv_path.exists()
        self.csv_file = self.csv_path.open(
            "a", encoding="utf-8", newline=""
        )
        self.writer = csv.writer(self.csv_file)
        if new_file:
            self.writer.writerow([
                "predictor", "prediction_time",
                "horizon_s", "ade_m", "fde_m",
            ])
            self.csv_file.flush()

        self.truth: Deque[Truth] = deque()
        self.pending: Deque[Prediction] = deque()
        self.last_prediction_t = -math.inf
        self.metrics: Dict[
            float, Dict[str, List[float]]
        ] = {
            h: {"ade": [], "fde": []}
            for h in self.horizons
        }

        self.create_subscription(
            NavPath,
            self.prediction_topic,
            self.prediction_cb,
            20,
        )
        self.create_subscription(
            Odometry,
            self.truth_topic,
            self.truth_cb,
            50,
        )
        self.create_timer(
            self.report_period,
            self.report,
        )

        self.get_logger().info(
            "QFN Prediction Evaluator V0 started: "
            f"name={self.name_tag}; "
            f"path={self.prediction_topic}; "
            f"truth={self.truth_topic}; "
            f"csv={self.csv_path}"
        )

    @staticmethod
    def stamp_s(stamp) -> float:
        return (
            float(stamp.sec)
            + float(stamp.nanosec) / 1e9
        )

    def now_s(self) -> float:
        return self.get_clock().now().nanoseconds / 1e9

    def prediction_cb(self, msg: NavPath):
        if len(msg.poses) < 2:
            return

        t = self.stamp_s(msg.header.stamp)
        if t <= 0.0:
            t = self.now_s()

        if t - self.last_prediction_t < self.sample_interval:
            return
        self.last_prediction_t = t

        points = [
            (
                float(p.pose.position.x),
                float(p.pose.position.y),
            )
            for p in msg.poses
        ]
        self.pending.append(Prediction(t, points))

        while len(self.pending) > 120:
            self.pending.popleft()

    def truth_cb(self, msg: Odometry):
        t = self.stamp_s(msg.header.stamp)
        if t <= 0.0:
            t = self.now_s()

        self.truth.append(
            Truth(
                t,
                float(msg.pose.pose.position.x),
                float(msg.pose.pose.position.y),
            )
        )

        while self.truth and t - self.truth[0].t > 30.0:
            self.truth.popleft()

        self.evaluate_ready(t)

    def interpolate_truth(
        self, target_t: float
    ) -> Optional[Tuple[float, float]]:
        if len(self.truth) < 2:
            return None

        prev = self.truth[0]
        for cur in list(self.truth)[1:]:
            if cur.t < target_t:
                prev = cur
                continue
            if prev.t > target_t:
                return None

            span = cur.t - prev.t
            if span <= 1e-9:
                return cur.x, cur.y

            r = (target_t - prev.t) / span
            r = max(0.0, min(1.0, r))
            return (
                prev.x + r * (cur.x - prev.x),
                prev.y + r * (cur.y - prev.y),
            )
        return None

    def point_error(
        self, pred: Prediction, relative_t: float
    ) -> Optional[float]:
        index = int(round(relative_t / self.dt))
        if index < 0 or index >= len(pred.points):
            return None

        truth = self.interpolate_truth(
            pred.t + relative_t
        )
        if truth is None:
            return None

        px, py = pred.points[index]
        tx, ty = truth
        return math.hypot(px - tx, py - ty)

    def evaluate(self, pred: Prediction):
        for h in self.horizons:
            fde = self.point_error(pred, h)
            if fde is None:
                continue

            errors = []
            steps = max(1, int(h / self.dt))
            for step in range(1, steps + 1):
                err = self.point_error(
                    pred, step * self.dt
                )
                if err is not None:
                    errors.append(err)

            if not errors:
                continue

            ade = mean(errors)
            self.metrics[h]["ade"].append(ade)
            self.metrics[h]["fde"].append(fde)

            self.writer.writerow([
                self.name_tag,
                f"{pred.t:.6f}",
                f"{h:.2f}",
                f"{ade:.6f}",
                f"{fde:.6f}",
            ])

        self.csv_file.flush()

    def evaluate_ready(self, truth_t: float):
        max_h = max(self.horizons)
        while self.pending:
            pred = self.pending[0]
            if truth_t < pred.t + max_h:
                break
            self.pending.popleft()
            self.evaluate(pred)

    def report(self):
        parts = []
        for h in self.horizons:
            ades = self.metrics[h]["ade"]
            fdes = self.metrics[h]["fde"]
            if not ades:
                continue
            parts.append(
                f"H{h:g}s n={len(ades)} "
                f"ADE={mean(ades):.3f} "
                f"FDE={mean(fdes):.3f}"
            )

        if parts:
            self.get_logger().info(
                "PREDICTION_METRICS "
                f"{self.name_tag} | "
                + " | ".join(parts)
            )
        else:
            self.get_logger().info(
                "PREDICTION_METRICS "
                f"{self.name_tag}: waiting for future truth"
            )

    def destroy_node(self):
        try:
            self.csv_file.flush()
            self.csv_file.close()
        except Exception:
            pass
        return super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = PredictionEvaluatorV0()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        try:
            node.destroy_node()
        except Exception:
            pass
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
