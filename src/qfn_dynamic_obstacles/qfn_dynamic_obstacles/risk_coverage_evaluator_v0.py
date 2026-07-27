#!/usr/bin/env python3

import csv
import math
from collections import deque
from dataclasses import dataclass
from pathlib import Path as FilePath
from statistics import mean
from typing import Deque, Dict, List, Optional, Tuple

import rclpy
from nav_msgs.msg import Odometry, Path
from rclpy.node import Node
from std_msgs.msg import String


@dataclass
class Truth:
    t: float
    x: float
    y: float


@dataclass
class Snapshot:
    t: float
    paths: Dict[str, List[Tuple[float, float]]]
    weights: Dict[str, float]


class RiskCoverageEvaluatorV0(Node):
    MODELS = ("CV", "CA", "STOP", "REV")

    def __init__(self):
        super().__init__("qfn_risk_coverage_evaluator_v0")

        defaults = {
            "truth_topic": "/qfn_crossing_obstacle/odom",
            "trigger_topic": "/qfn/prediction_v3/mixture",
            "prediction_dt": 0.20,
            "horizons": [1.0, 2.0, 3.0, 5.0, 6.0],
            "sample_interval": 0.50,
            "active_weight_threshold": 0.04,
            "base_radius": 0.38,
            "radius_growth": 0.12,
            "report_period": 10.0,
            "csv_path": "",
        }
        for name, value in defaults.items():
            self.declare_parameter(name, value)

        self.truth_topic = str(self.get_parameter("truth_topic").value)
        self.trigger_topic = str(self.get_parameter("trigger_topic").value)
        self.dt = float(self.get_parameter("prediction_dt").value)
        self.horizons = [float(v) for v in self.get_parameter("horizons").value]
        self.sample_interval = float(self.get_parameter("sample_interval").value)
        self.active_threshold = float(self.get_parameter("active_weight_threshold").value)
        self.base_radius = float(self.get_parameter("base_radius").value)
        self.radius_growth = float(self.get_parameter("radius_growth").value)
        self.report_period = float(self.get_parameter("report_period").value)

        csv_path = str(self.get_parameter("csv_path").value)
        if not csv_path:
            out_dir = FilePath.home() / "qfn_benchmark_results"
            out_dir.mkdir(parents=True, exist_ok=True)
            csv_path = str(out_dir / "risk_v3_coverage.csv")

        self.csv_path = FilePath(csv_path)
        self.csv_path.parent.mkdir(parents=True, exist_ok=True)
        new_file = not self.csv_path.exists()
        self.csv_file = self.csv_path.open("a", encoding="utf-8", newline="")
        self.writer = csv.writer(self.csv_file)
        if new_file:
            self.writer.writerow([
                "prediction_time", "horizon_s", "covered",
                "minimum_distance_m", "weighted_coverage",
                "active_models", "maximum_radius_m",
            ])
            self.csv_file.flush()

        self.latest_paths: Dict[str, Path] = {}
        self.latest_weights = {model: 0.25 for model in self.MODELS}
        self.truth: Deque[Truth] = deque()
        self.pending: Deque[Snapshot] = deque()
        self.last_snapshot_t = -math.inf
        self.metrics = {
            horizon: {
                "covered": [], "distance": [], "weighted": [],
                "active": [], "radius": [],
            }
            for horizon in self.horizons
        }

        for model in self.MODELS:
            self.create_subscription(
                Path,
                f"/qfn/prediction_v3/{model.lower()}",
                lambda msg, m=model: self.path_cb(m, msg),
                20,
            )
        self.create_subscription(String, "/qfn/prediction_v3/weights", self.weights_cb, 20)
        self.create_subscription(Path, self.trigger_topic, self.trigger_cb, 20)
        self.create_subscription(Odometry, self.truth_topic, self.truth_cb, 50)
        self.create_timer(self.report_period, self.report)

        self.get_logger().info(
            "QFN Risk Coverage Evaluator V0 started: "
            f"csv={self.csv_path}"
        )

    @staticmethod
    def stamp_s(stamp) -> float:
        return float(stamp.sec) + float(stamp.nanosec) / 1.0e9

    def now_s(self) -> float:
        return self.get_clock().now().nanoseconds / 1.0e9

    def path_cb(self, model: str, msg: Path):
        self.latest_paths[model] = msg

    def weights_cb(self, msg: String):
        parsed = {}
        for field in msg.data.split(";"):
            if "=" not in field:
                continue
            name, value = field.split("=", 1)
            name = name.strip().upper()
            if name not in self.MODELS:
                continue
            try:
                parsed[name] = float(value)
            except ValueError:
                continue

        if not parsed:
            return

        total = sum(max(0.0, parsed.get(model, 0.0)) for model in self.MODELS)
        if total <= 1.0e-9:
            return

        self.latest_weights = {
            model: max(0.0, parsed.get(model, 0.0)) / total
            for model in self.MODELS
        }

    def trigger_cb(self, msg: Path):
        t = self.stamp_s(msg.header.stamp)
        if t <= 0.0:
            t = self.now_s()
        if t - self.last_snapshot_t < self.sample_interval:
            return
        if not all(
            model in self.latest_paths and len(self.latest_paths[model].poses) >= 2
            for model in self.MODELS
        ):
            return

        self.last_snapshot_t = t
        paths = {
            model: [
                (float(p.pose.position.x), float(p.pose.position.y))
                for p in self.latest_paths[model].poses
            ]
            for model in self.MODELS
        }
        self.pending.append(Snapshot(t=t, paths=paths, weights=dict(self.latest_weights)))
        while len(self.pending) > 120:
            self.pending.popleft()

    def truth_cb(self, msg: Odometry):
        t = self.stamp_s(msg.header.stamp)
        if t <= 0.0:
            t = self.now_s()
        self.truth.append(Truth(
            t=t,
            x=float(msg.pose.pose.position.x),
            y=float(msg.pose.pose.position.y),
        ))
        while self.truth and t - self.truth[0].t > 30.0:
            self.truth.popleft()
        self.evaluate_ready(t)

    def interpolate_truth(self, target_t: float) -> Optional[Tuple[float, float]]:
        if len(self.truth) < 2:
            return None
        previous = self.truth[0]
        for current in list(self.truth)[1:]:
            if current.t < target_t:
                previous = current
                continue
            if previous.t > target_t:
                return None
            span = current.t - previous.t
            if span <= 1.0e-9:
                return current.x, current.y
            ratio = max(0.0, min(1.0, (target_t - previous.t) / span))
            return (
                previous.x + ratio * (current.x - previous.x),
                previous.y + ratio * (current.y - previous.y),
            )
        return None

    def active_models(self, weights: Dict[str, float]) -> List[str]:
        dominant = max(weights, key=weights.get)
        active = [
            model for model in self.MODELS
            if weights.get(model, 0.0) >= self.active_threshold
        ]
        if dominant not in active:
            active.append(dominant)
        return active

    def radius(self, model: str, horizon: float) -> float:
        additions = {"CV": 0.00, "CA": 0.08, "STOP": 0.06, "REV": 0.10}
        return self.base_radius + self.radius_growth * horizon + additions[model]

    def evaluate_snapshot(self, snapshot: Snapshot):
        active = self.active_models(snapshot.weights)
        for horizon in self.horizons:
            truth = self.interpolate_truth(snapshot.t + horizon)
            if truth is None:
                continue
            index = int(round(horizon / self.dt))
            candidates = []
            for model in active:
                points = snapshot.paths[model]
                if index >= len(points):
                    continue
                px, py = points[index]
                distance = math.hypot(px - truth[0], py - truth[1])
                radius = self.radius(model, horizon)
                candidates.append((model, distance, radius, snapshot.weights[model]))
            if not candidates:
                continue

            minimum_distance = min(item[1] for item in candidates)
            covered_models = [item for item in candidates if item[1] <= item[2]]
            covered = bool(covered_models)
            weighted_coverage = sum(item[3] for item in covered_models)
            maximum_radius = max(item[2] for item in candidates)

            metric = self.metrics[horizon]
            metric["covered"].append(1.0 if covered else 0.0)
            metric["distance"].append(minimum_distance)
            metric["weighted"].append(weighted_coverage)
            metric["active"].append(float(len(candidates)))
            metric["radius"].append(maximum_radius)

            self.writer.writerow([
                f"{snapshot.t:.6f}", f"{horizon:.2f}", int(covered),
                f"{minimum_distance:.6f}", f"{weighted_coverage:.6f}",
                len(candidates), f"{maximum_radius:.6f}",
            ])
        self.csv_file.flush()

    def evaluate_ready(self, truth_t: float):
        maximum_horizon = max(self.horizons)
        while self.pending:
            snapshot = self.pending[0]
            if truth_t < snapshot.t + maximum_horizon:
                break
            self.pending.popleft()
            self.evaluate_snapshot(snapshot)

    def report(self):
        parts = []
        for horizon in self.horizons:
            metric = self.metrics[horizon]
            if not metric["covered"]:
                continue
            parts.append(
                f"H{horizon:g}s n={len(metric['covered'])} "
                f"COV={100.0 * mean(metric['covered']):.1f}% "
                f"Dmin={mean(metric['distance']):.3f} "
                f"Wcov={mean(metric['weighted']):.3f} "
                f"M={mean(metric['active']):.2f} "
                f"Rmax={mean(metric['radius']):.2f}"
            )
        if parts:
            self.get_logger().info("RISK_COVERAGE | " + " | ".join(parts))
        else:
            self.get_logger().info("RISK_COVERAGE: waiting for complete future truth")

    def destroy_node(self):
        try:
            self.csv_file.flush()
            self.csv_file.close()
        except Exception:
            pass
        return super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = RiskCoverageEvaluatorV0()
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
