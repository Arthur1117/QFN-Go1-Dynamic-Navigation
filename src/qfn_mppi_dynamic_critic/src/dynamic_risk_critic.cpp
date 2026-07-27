#include <algorithm>
#include <array>
#include <cmath>
#include <functional>
#include <limits>
#include <memory>
#include <mutex>
#include <sstream>
#include <string>
#include <utility>

#include "nav2_mppi_controller/critic_function.hpp"
#include "nav_msgs/msg/path.hpp"
#include "pluginlib/class_list_macros.hpp"
#include "rclcpp/rclcpp.hpp"
#include "std_msgs/msg/string.hpp"

namespace mppi::critics
{

class DynamicRiskCritic : public CriticFunction
{
public:
  void initialize() override
  {
    auto node = parent_.lock();
    auto get_param = parameters_handler_->getParamGetter(name_);

    get_param(power_, "cost_power", 1);
    get_param(weight_, "cost_weight", 12.0f);
    get_param(expected_mix_, "expected_mix", 0.45f);
    get_param(worst_mix_, "worst_mix", 0.55f);
    get_param(prediction_dt_, "prediction_dt", 0.20f);
    get_param(base_radius_, "base_radius", 0.70f);
    get_param(radius_growth_, "radius_growth", 0.06f);
    get_param(influence_margin_, "influence_margin", 0.95f);
    get_param(collision_penalty_, "collision_penalty", 8.0f);
    get_param(hard_collision_cost_, "hard_collision_cost", 10000.0f);
    get_param(speed_risk_weight_, "speed_risk_weight", 25.0f);
    get_param(model_weight_threshold_, "model_weight_threshold", 0.04f);
    get_param(
      hard_collision_weight_threshold_,
      "hard_collision_weight_threshold", 0.08f);
    get_param(stale_timeout_, "stale_timeout", 0.80f);
    get_param(time_step_stride_, "time_step_stride", 1);
    get_param(status_period_, "status_period", 1.0f);

    get_param(
      conflict_match_distance_,
      "conflict_match_distance", 1.00f);
    get_param(
      commitment_arm_distance_,
      "commitment_arm_distance", 3.00f);
    get_param(
      commitment_before_margin_,
      "commitment_before_margin", 0.20f);
    get_param(
      commitment_start_progress_,
      "commitment_start_progress", 0.10f);
    get_param(
      commitment_release_progress_,
      "commitment_release_progress", 1.20f);
    get_param(
      commitment_rearm_distance_,
      "commitment_rearm_distance", 3.50f);
    get_param(
      commitment_target_advance_,
      "commitment_target_advance", 0.35f);
    get_param(
      commitment_backtrack_weight_,
      "commitment_backtrack_weight", 8000.0f);
    get_param(
      commitment_reverse_weight_,
      "commitment_reverse_weight", 3000.0f);
    get_param(
      commitment_stall_weight_,
      "commitment_stall_weight", 100.0f);
    get_param(
      commitment_progress_tolerance_,
      "commitment_progress_tolerance", 0.15f);
    get_param(
      commitment_directional_backtrack_weight_,
      "commitment_directional_backtrack_weight", 12000.0f);
    get_param(
      commitment_peak_barrier_weight_,
      "commitment_peak_barrier_weight", 16000.0f);

    get_param(cv_topic_, "cv_topic", std::string("/qfn/prediction_v3/cv"));
    get_param(ca_topic_, "ca_topic", std::string("/qfn/prediction_v3/ca"));
    get_param(stop_topic_, "stop_topic", std::string("/qfn/prediction_v3/stop"));
    get_param(rev_topic_, "rev_topic", std::string("/qfn/prediction_v3/rev"));
    get_param(
      weights_topic_, "weights_topic",
      std::string("/qfn/prediction_v3/weights"));

    subscriptions_[0] = node->create_subscription<nav_msgs::msg::Path>(
      cv_topic_, rclcpp::QoS(10),
      [this](nav_msgs::msg::Path::SharedPtr msg) {
        pathCallback(0, std::move(msg));
      });
    subscriptions_[1] = node->create_subscription<nav_msgs::msg::Path>(
      ca_topic_, rclcpp::QoS(10),
      [this](nav_msgs::msg::Path::SharedPtr msg) {
        pathCallback(1, std::move(msg));
      });
    subscriptions_[2] = node->create_subscription<nav_msgs::msg::Path>(
      stop_topic_, rclcpp::QoS(10),
      [this](nav_msgs::msg::Path::SharedPtr msg) {
        pathCallback(2, std::move(msg));
      });
    subscriptions_[3] = node->create_subscription<nav_msgs::msg::Path>(
      rev_topic_, rclcpp::QoS(10),
      [this](nav_msgs::msg::Path::SharedPtr msg) {
        pathCallback(3, std::move(msg));
      });

    weights_subscription_ = node->create_subscription<std_msgs::msg::String>(
      weights_topic_, rclcpp::QoS(10),
      std::bind(
        &DynamicRiskCritic::weightsCallback,
        this, std::placeholders::_1));

    status_publisher_ = node->create_publisher<std_msgs::msg::String>(
      "/qfn/dynamic_risk_critic/status",
      rclcpp::QoS(10));

    RCLCPP_INFO(
      logger_,
      "DynamicRiskCritic S5N2 initialized: time-indexed risk + "
      "progress-aware crossing commitment");
  }

  void score(CriticData & data) override
  {
    if (!enabled_) {
      return;
    }

    const auto node = parent_.lock();
    if (!node) {
      return;
    }

    std::array<ModelSnapshot, 4> snapshots;
    std::array<float, 4> weights;

    {
      std::lock_guard<std::mutex> lock(mutex_);
      snapshots = models_;
      weights = model_weights_;
    }

    const double now = node->now().seconds();
    float available_weight = 0.0f;
    size_t available_models = 0;

    for (size_t model = 0; model < snapshots.size(); ++model) {
      const bool fresh =
        snapshots[model].path &&
        !snapshots[model].path->poses.empty() &&
        (now - snapshots[model].received_seconds) <= stale_timeout_;

      if (!fresh || weights[model] < model_weight_threshold_) {
        snapshots[model].path.reset();
        weights[model] = 0.0f;
        continue;
      }

      available_weight += weights[model];
      ++available_models;
    }

    if (available_models == 0 || available_weight <= 1.0e-6f) {
      publishStatus(node, "NO_PREDICTION", 0, 0.0f, 0.0f);
      return;
    }

    for (auto & model_weight : weights) {
      model_weight /= available_weight;
    }

    updateCommitment(data, snapshots, weights);

    const auto shape = data.trajectories.x.shape();
    if (shape.size() != 2 || shape[0] == 0 || shape[1] == 0) {
      return;
    }

    const size_t batch_size = shape[0];
    const size_t time_steps = shape[1];
    const size_t stride = static_cast<size_t>(
      std::max(1, time_step_stride_));

    float maximum_local_cost = 0.0f;
    float global_minimum_distance =
      std::numeric_limits<float>::infinity();

    for (size_t batch = 0; batch < batch_size; ++batch) {
      float trajectory_cost = 0.0f;
      float reverse_cost = 0.0f;
      float directional_backtrack_cost = 0.0f;
      float previous_candidate_progress = last_commitment_progress_;
      float minimum_candidate_progress = last_commitment_progress_;
      bool hard_collision = false;  // S5N3_MONOTONIC_PROGRESS
      size_t evaluated_steps = 0;

      for (size_t step = 0; step < time_steps; step += stride) {
        const float future_time =
          static_cast<float>(step + 1) * data.model_dt;
        const size_t prediction_index =
          static_cast<size_t>(std::lround(
            future_time /
            std::max(1.0e-3f, prediction_dt_)));

        const float robot_x = data.trajectories.x(batch, step);
        const float robot_y = data.trajectories.y(batch, step);

        float expected_risk = 0.0f;
        float worst_risk = 0.0f;
        float evaluated_weight = 0.0f;

        for (size_t model = 0; model < snapshots.size(); ++model) {
          const auto & path = snapshots[model].path;

          if (!path || prediction_index >= path->poses.size()) {
            continue;
          }

          const auto & obstacle =
            path->poses[prediction_index].pose.position;
          const float dx =
            robot_x - static_cast<float>(obstacle.x);
          const float dy =
            robot_y - static_cast<float>(obstacle.y);
          const float distance = std::sqrt(dx * dx + dy * dy);

          global_minimum_distance =
            std::min(global_minimum_distance, distance);

          const float model_extra =
            model == 1 ? 0.05f :
            model == 2 ? 0.04f :
            model == 3 ? 0.10f : 0.0f;

          const float collision_radius =
            base_radius_ +
            radius_growth_ * future_time +
            model_extra;
          const float influence_radius =
            collision_radius + influence_margin_;

          float risk = 0.0f;

          if (distance <= collision_radius) {
            const float penetration =
              (collision_radius - distance) /
              std::max(0.05f, collision_radius);

            risk = collision_penalty_ * (1.0f + penetration);

            if (
              weights[model] >=
              hard_collision_weight_threshold_)
            {
              hard_collision = true;
            }
          } else if (distance < influence_radius) {
            const float normalized =
              (influence_radius - distance) /
              std::max(
                0.05f,
                influence_radius - collision_radius);

            risk = normalized * normalized;
          }

          expected_risk += weights[model] * risk;
          worst_risk = std::max(worst_risk, risk);
          evaluated_weight += weights[model];
        }

        if (evaluated_weight > 1.0e-6f) {
          expected_risk /= evaluated_weight;

          const float combined_risk =
            expected_mix_ * expected_risk +
            worst_mix_ * worst_risk;

          const float forward_speed = std::max(
            0.0f,
            static_cast<float>(data.state.vx(batch, step)));

          trajectory_cost += combined_risk;
          trajectory_cost +=
            speed_risk_weight_ *
            combined_risk *
            forward_speed *
            forward_speed *
            data.model_dt;

          ++evaluated_steps;
        }

        if (commitment_active_) {
          const float candidate_progress =
            signedProgress(robot_x, robot_y);
          const float negative_progress_step = std::max(
            0.0f,
            previous_candidate_progress - candidate_progress);

          directional_backtrack_cost +=
            negative_progress_step *
            negative_progress_step;

          previous_candidate_progress = candidate_progress;
          minimum_candidate_progress = std::min(
            minimum_candidate_progress,
            candidate_progress);

          const float reverse_speed = std::max(
            0.0f,
            -static_cast<float>(
              data.state.vx(batch, step)));

          reverse_cost +=
            reverse_speed *
            reverse_speed *
            data.model_dt;
        }
      }

      if (evaluated_steps == 0) {
        continue;
      }

      float local_cost = std::pow(
        weight_ * trajectory_cost,
        power_);

      if (hard_collision) {
        local_cost += hard_collision_cost_;
      }

      if (commitment_active_) {
        const size_t final_step = time_steps - 1;
        const float final_x =
          data.trajectories.x(batch, final_step);
        const float final_y =
          data.trajectories.y(batch, final_step);

        const float final_progress =
          signedProgress(final_x, final_y);
        const float advance =
          final_progress - last_commitment_progress_;
        const float backtrack =
          std::max(0.0f, -advance);

        const float remaining =
          std::max(
            0.0f,
            commitment_release_progress_ -
            last_commitment_progress_);
        const float desired_advance =
          std::min(
            commitment_target_advance_,
            remaining);
        const float stalled =
          std::max(
            0.0f,
            desired_advance - advance);

        local_cost +=
          commitment_backtrack_weight_ *
          backtrack * backtrack;

        local_cost +=
          commitment_reverse_weight_ *
          reverse_cost;

        const float peak_barrier = std::max(
          0.0f,
          commitment_peak_progress_ -
          commitment_progress_tolerance_ -
          minimum_candidate_progress);

        local_cost +=
          commitment_stall_weight_ *
          stalled * stalled;

        local_cost +=
          commitment_directional_backtrack_weight_ *
          directional_backtrack_cost;

        local_cost +=
          commitment_peak_barrier_weight_ *
          peak_barrier * peak_barrier;
      }

      data.costs(batch) += local_cost;
      maximum_local_cost =
        std::max(maximum_local_cost, local_cost);
    }

    if (!std::isfinite(global_minimum_distance)) {
      global_minimum_distance = 0.0f;
    }

    publishStatus(
      node,
      commitment_active_ ? "COMMITTED" :
      candidate_armed_ ? "APPROACHING" :
      "ACTIVE",
      available_models,
      maximum_local_cost,
      global_minimum_distance);
  }

private:
  struct ModelSnapshot
  {
    nav_msgs::msg::Path::SharedPtr path;
    double received_seconds{0.0};
  };

  static constexpr std::array<const char *, 4>
  MODEL_NAMES{"CV", "CA", "STOP", "REV"};

  float signedProgress(float x, float y) const
  {
    return
      (x - commitment_center_x_) * commitment_dir_x_ +
      (y - commitment_center_y_) * commitment_dir_y_;
  }

  void updateCommitment(
    CriticData & data,
    const std::array<ModelSnapshot, 4> & snapshots,
    const std::array<float, 4> & weights)
  {
    const float current_x =
      static_cast<float>(data.state.pose.pose.position.x);
    const float current_y =
      static_cast<float>(data.state.pose.pose.position.y);

    if (commitment_active_) {
      const float current_progress =
        signedProgress(current_x, current_y);

      commitment_peak_progress_ = std::max(
        commitment_peak_progress_,
        current_progress);

      last_commitment_progress_ =
        current_progress;

      if (
        last_commitment_progress_ >=
        commitment_release_progress_)
      {
        commitment_active_ = false;
        candidate_armed_ = false;
        crossing_completed_ = true;

        RCLCPP_INFO(
          logger_,
          "S5N2 crossing commitment RELEASED at progress %.2f",
          last_commitment_progress_);
      }

      return;
    }

    if (crossing_completed_) {
      const float dx =
        current_x - commitment_center_x_;
      const float dy =
        current_y - commitment_center_y_;
      const float distance = std::sqrt(dx * dx + dy * dy);

      if (distance > commitment_rearm_distance_) {
        crossing_completed_ = false;
      } else {
        return;
      }
    }

    if (candidate_armed_) {
      last_commitment_progress_ =
        signedProgress(current_x, current_y);

      if (
        last_commitment_progress_ >=
        commitment_start_progress_)
      {
        commitment_active_ = true;
        commitment_peak_progress_ = std::max(
          commitment_peak_progress_,
          last_commitment_progress_);

        RCLCPP_INFO(
          logger_,
          "S5N2 crossing commitment ACTIVATED at progress %.2f",
          last_commitment_progress_);
      }

      return;
    }

    const size_t path_size = data.path.x.size();
    if (path_size < 3) {
      return;
    }

    float best_distance =
      std::numeric_limits<float>::infinity();
    size_t best_path_index = 0;

    for (size_t path_index = 0;
      path_index < path_size;
      path_index += 2)
    {
      const float path_x = data.path.x(path_index);
      const float path_y = data.path.y(path_index);

      for (size_t model = 0; model < snapshots.size(); ++model) {
        const auto & prediction = snapshots[model].path;

        if (!prediction || weights[model] <= 0.0f) {
          continue;
        }

        for (size_t prediction_index = 0;
          prediction_index < prediction->poses.size();
          prediction_index += 2)
        {
          const auto & point =
            prediction->poses[prediction_index].pose.position;
          const float dx =
            path_x - static_cast<float>(point.x);
          const float dy =
            path_y - static_cast<float>(point.y);
          const float distance =
            std::sqrt(dx * dx + dy * dy);

          if (distance < best_distance) {
            best_distance = distance;
            best_path_index = path_index;
          }
        }
      }
    }

    if (best_distance > conflict_match_distance_) {
      return;
    }

    const size_t left =
      best_path_index > 3 ?
      best_path_index - 3 : 0;
    const size_t right =
      std::min(
        path_size - 1,
        best_path_index + 3);

    const float dir_x =
      data.path.x(right) - data.path.x(left);
    const float dir_y =
      data.path.y(right) - data.path.y(left);
    const float norm =
      std::sqrt(dir_x * dir_x + dir_y * dir_y);

    if (norm <= 1.0e-4f) {
      return;
    }

    const float center_x = data.path.x(best_path_index);
    const float center_y = data.path.y(best_path_index);
    const float dx = current_x - center_x;
    const float dy = current_y - center_y;
    const float center_distance =
      std::sqrt(dx * dx + dy * dy);

    const float unit_x = dir_x / norm;
    const float unit_y = dir_y / norm;
    const float progress =
      dx * unit_x + dy * unit_y;

    if (
      center_distance <= commitment_arm_distance_ &&
      progress <= -commitment_before_margin_)
    {
      commitment_center_x_ = center_x;
      commitment_center_y_ = center_y;
      commitment_dir_x_ = unit_x;
      commitment_dir_y_ = unit_y;
      last_commitment_progress_ = progress;
      commitment_peak_progress_ = progress;
      candidate_armed_ = true;

      RCLCPP_INFO(
        logger_,
        "S5N2 crossing commitment ARMED: "
        "center=(%.2f, %.2f), progress=%.2f",
        commitment_center_x_,
        commitment_center_y_,
        last_commitment_progress_);
    }
  }

  void pathCallback(
    size_t model,
    nav_msgs::msg::Path::SharedPtr msg)
  {
    const auto node = parent_.lock();

    if (!node || model >= models_.size()) {
      return;
    }

    std::lock_guard<std::mutex> lock(mutex_);
    models_[model].path = std::move(msg);
    models_[model].received_seconds =
      node->now().seconds();
  }

  static bool parseField(
    const std::string & text,
    const std::string & key,
    float & output)
  {
    const std::string token = key + "=";
    const auto position = text.find(token);

    if (position == std::string::npos) {
      return false;
    }

    const auto begin = position + token.size();
    const auto end = text.find(';', begin);

    try {
      output = std::stof(
        text.substr(begin, end - begin));
      return std::isfinite(output);
    } catch (...) {
      return false;
    }
  }

  void weightsCallback(
    const std_msgs::msg::String::SharedPtr msg)
  {
    std::array<float, 4> parsed =
      model_weights_;

    for (size_t model = 0;
      model < parsed.size(); ++model)
    {
      float value = parsed[model];

      if (parseField(
          msg->data,
          MODEL_NAMES[model],
          value))
      {
        parsed[model] =
          std::max(0.0f, value);
      }
    }

    float total = 0.0f;
    for (const auto value : parsed) {
      total += value;
    }

    if (total <= 1.0e-6f) {
      return;
    }

    for (auto & value : parsed) {
      value /= total;
    }

    std::lock_guard<std::mutex> lock(mutex_);
    model_weights_ = parsed;
  }

  void publishStatus(
    const rclcpp_lifecycle::LifecycleNode::SharedPtr & node,
    const std::string & state,
    size_t available_models,
    float maximum_cost,
    float minimum_distance)
  {
    const double now = node->now().seconds();

    if ((now - last_status_seconds_) < status_period_) {
      return;
    }

    last_status_seconds_ = now;

    std_msgs::msg::String message;
    std::ostringstream stream;

    stream
      << "state=" << state
      << ";models=" << available_models
      << ";max_dynamic_cost=" << maximum_cost
      << ";minimum_distance=" << minimum_distance
      << ";commitment="
      << (commitment_active_ ? 1 : 0)
      << ";commit_progress="
      << last_commitment_progress_
      << ";commit_peak="
      << commitment_peak_progress_
      << ";control=NATIVE_MPPI_MONOTONIC_COMMITMENT";

    message.data = stream.str();
    status_publisher_->publish(message);
  }

  std::mutex mutex_;
  std::array<ModelSnapshot, 4> models_;
  std::array<float, 4> model_weights_{
    0.25f, 0.25f, 0.25f, 0.25f};

  std::array<
    rclcpp::Subscription<nav_msgs::msg::Path>::SharedPtr,
    4> subscriptions_;

  rclcpp::Subscription<
    std_msgs::msg::String>::SharedPtr
  weights_subscription_;

  rclcpp::Publisher<
    std_msgs::msg::String>::SharedPtr
  status_publisher_;

  int power_{1};
  float weight_{12.0f};
  float expected_mix_{0.45f};
  float worst_mix_{0.55f};
  float prediction_dt_{0.20f};
  float base_radius_{0.70f};
  float radius_growth_{0.06f};
  float influence_margin_{0.95f};
  float collision_penalty_{8.0f};
  float hard_collision_cost_{10000.0f};
  float speed_risk_weight_{25.0f};
  float model_weight_threshold_{0.04f};
  float hard_collision_weight_threshold_{0.08f};
  float stale_timeout_{0.80f};
  int time_step_stride_{1};
  float status_period_{1.0f};
  double last_status_seconds_{-1.0e9};

  float conflict_match_distance_{1.00f};
  float commitment_arm_distance_{3.00f};
  float commitment_before_margin_{0.20f};
  float commitment_start_progress_{0.10f};
  float commitment_release_progress_{1.20f};
  float commitment_rearm_distance_{3.50f};
  float commitment_target_advance_{0.35f};
  float commitment_backtrack_weight_{8000.0f};
  float commitment_reverse_weight_{3000.0f};
  float commitment_stall_weight_{100.0f};
  float commitment_progress_tolerance_{0.15f};
  float commitment_directional_backtrack_weight_{12000.0f};
  float commitment_peak_barrier_weight_{16000.0f};

  bool candidate_armed_{false};
  bool commitment_active_{false};
  bool crossing_completed_{false};

  float commitment_center_x_{0.0f};
  float commitment_center_y_{0.0f};
  float commitment_dir_x_{1.0f};
  float commitment_dir_y_{0.0f};
  float last_commitment_progress_{0.0f};
  float commitment_peak_progress_{0.0f};

  std::string cv_topic_;
  std::string ca_topic_;
  std::string stop_topic_;
  std::string rev_topic_;
  std::string weights_topic_;
};

}  // namespace mppi::critics

PLUGINLIB_EXPORT_CLASS(
  mppi::critics::DynamicRiskCritic,
  mppi::critics::CriticFunction)
