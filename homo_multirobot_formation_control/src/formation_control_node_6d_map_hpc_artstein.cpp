#include "homo_multirobot_formation_control/formation_control_node_6d_map_hpc_artstein.hpp"

#include <algorithm>
#include <cmath>
#include <stdexcept>

#include <tf2/LinearMath/Matrix3x3.h>
#include <tf2/LinearMath/Quaternion.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>
#include <tf2_ros/transform_listener.h>

using namespace formation_control;

namespace {

double tf2_yaw(const tf2::Quaternion& q)
{
  double r, p, y;
  tf2::Matrix3x3(q).getRPY(r, p, y);
  return y;
}

double msg_yaw(const geometry_msgs::msg::Quaternion& q)
{
  return std::atan2(2.0 * (q.w * q.z + q.x * q.y),
                    1.0 - 2.0 * (q.y * q.y + q.z * q.z));
}

}  // namespace

FormationController6DMapHpcArtstein::FormationController6DMapHpcArtstein()
: rclcpp::Node("formation_control_node_6d_map_hpc_artstein")
{
  leader_ns_ = declare_parameter("leader_ns", "/robot1");
  follower_ns_ = declare_parameter("follower_ns", "/robot2");
  state_source_ = declare_parameter("state_source", "ekf_tf");
  odom_topic_ = declare_parameter("odom_topic", "odom");
  mocap_state_timeout_ = declare_parameter("mocap_state_timeout", 0.10);
  wait_for_experiment_start_ =
      declare_parameter("wait_for_experiment_start", false);
  trial_id_ = declare_parameter("trial_id", "trial_01");
  const std::string experiment_start_topic = declare_parameter(
      "experiment_start_topic", "/experiment/start");
  const std::string experiment_stop_topic = declare_parameter(
      "experiment_stop_topic", "/experiment/stop");
  const std::string experiment_abort_topic = declare_parameter(
      "experiment_abort_topic", "/experiment/abort");
  const std::string experiment_ready_topic = declare_parameter(
      "experiment_ready_topic", "/experiment/follower_ready");
  ready_rate_ = declare_parameter("ready_rate", 2.0);
  experiment_gate_ = ExperimentSyncGate(wait_for_experiment_start_, trial_id_);
  if (state_source_ != "ekf_tf" && state_source_ != "mocap" &&
      state_source_ != "sim_odom") {
    throw std::invalid_argument(
        "6D Map HPC: state_source must be ekf_tf, mocap, or sim_odom");
  }
  if (mocap_state_timeout_ <= 0.0) {
    throw std::invalid_argument("6D Map HPC: mocap_state_timeout must be positive");
  }
  if (ready_rate_ <= 0.0) {
    throw std::invalid_argument("6D Map HPC: ready_rate must be positive");
  }

  int m_p = declare_parameter("m_p", 4);
  double radius = declare_parameter("radius", 2.0);
  double tol = declare_parameter("tol", 0.1);
  double mass = declare_parameter("mass", 2.0);
  double inertia = declare_parameter("I", 1.0);
  bool use_hpc = declare_parameter("use_hpc", true);
  control_rate_ = declare_parameter("control_rate", 20.0);
  double hpc_c_min = declare_parameter("hpc_c_min", 0.5);
  double initial_min_lambda = declare_parameter("initial_min_lambda", 1.0);
  double switch_min_lambda = declare_parameter("switch_min_lambda", 4.0);
  bool use_hpc_nu_override = declare_parameter("use_hpc_nu_override", false);
  double hpc_nu_override = declare_parameter("hpc_nu_override", -0.30);

  tau_v_ = declare_parameter("tau", 0.43);
  tau_w_ = declare_parameter("tau_yaw", tau_v_);
  Td_ = declare_parameter("Td", 0.22);
  enable_artstein_compensation_ =
      declare_parameter("enable_artstein_compensation", true);
  enable_forward_prediction_ =
      declare_parameter("enable_forward_prediction", true);
  // 只控制 Leader 参考位姿的外推；false 时直接用当前实测 Leader 位姿作为
  // Follower 参考，Follower 自身的 Artstein 补偿与前向预测保持不变。
  leader_prediction_enabled_ =
      declare_parameter("enable_leader_prediction", true);
  // Leader 常速度外推时长：auto / forward / td / td_forward。
  // auto 保持既有叠加行为；其余三种为显式选择。
  leader_prediction_horizon_mode_ =
      declare_parameter("leader_prediction_horizon_mode", "auto");
  const double configured_forward_prediction_horizon =
      declare_parameter("forward_prediction_horizon", 0.0);
  forward_prediction_horizon_ = configured_forward_prediction_horizon > 0.0
      ? configured_forward_prediction_horizon
      : std::max(tau_v_, tau_w_);

  double wheel_radius = declare_parameter("wheel_radius", 0.03);
  double base_radius = declare_parameter("base_radius", 0.11);
  double wheel_max_omega = declare_parameter("wheel_max_omega", 20.0);
  double max_linear_accel = declare_parameter("max_linear_accel", 2.0);
  double max_angular_accel = declare_parameter("max_angular_accel", 4.0);
  max_linear_vel_ = declare_parameter("max_linear_vel", 1.0);
  max_angular_vel_ = declare_parameter("max_angular_vel", 0.5);
  min_cmd_vel_ = declare_parameter("min_cmd_vel", 0.0);
  enable_leader_cmd_feedforward_ =
      declare_parameter("enable_leader_cmd_feedforward", false);
  leader_cmd_timeout_ = declare_parameter("leader_cmd_timeout", 0.15);
  leader_cmd_delta_lpf_tau_ =
      declare_parameter("leader_cmd_delta_lpf_tau", 0.10);

  if (control_rate_ <= 0.0) {
    throw std::invalid_argument("6D Artstein Disc: control_rate must be positive");
  }
  if (tau_v_ <= 0.0 || tau_w_ <= 0.0) {
    throw std::invalid_argument("6D Artstein Disc: tau and tau_yaw must be positive");
  }
  if (Td_ < 0.0) {
    throw std::invalid_argument("6D Artstein Disc: Td must be non-negative");
  }
  if (leader_prediction_horizon_mode_ != "auto" &&
      leader_prediction_horizon_mode_ != "forward" &&
      leader_prediction_horizon_mode_ != "td" &&
      leader_prediction_horizon_mode_ != "td_forward") {
    throw std::invalid_argument(
        "6D Artstein Disc: leader_prediction_horizon_mode must be "
        "auto, forward, td, or td_forward");
  }
  if (hpc_c_min <= 0.0 || hpc_c_min > 1.0) {
    throw std::invalid_argument("6D Artstein Disc: hpc_c_min must be in (0, 1]");
  }

  RCLCPP_INFO(get_logger(),
      "Prediction: leader_prediction=%d artstein=%d forward=%d "
      "forward_horizon=%.3fs Td=%.3fs leader_horizon_mode=%s "
      "leader_horizon=%.3fs",
      leader_prediction_enabled_ ? 1 : 0,
      enable_artstein_compensation_ ? 1 : 0,
      enable_forward_prediction_ ? 1 : 0,
      forward_prediction_horizon_, Td_,
      leader_prediction_horizon_mode_.c_str(),
      leader_extrapolation_horizon());

  double dt = 1.0 / control_rate_;
  build_predictors(tau_v_, tau_w_, Td_, dt);

  ctrl_ = std::make_unique<MapHpcController6DArtstein>(
      m_p, radius, tol, mass, inertia, hpc_c_min, use_hpc, dt,
      initial_min_lambda, switch_min_lambda,
      use_hpc_nu_override, hpc_nu_override);

  if (enable_leader_cmd_feedforward_) {
    leader_cmd_feedforward_ =
        std::make_unique<LeaderCommandDeltaFeedforward>(
            true, leader_cmd_delta_lpf_tau_, max_linear_accel / control_rate_);
  }

  constraint_ = KinematicConstraint(wheel_radius, base_radius, wheel_max_omega,
                                    max_linear_accel, max_angular_accel);

  tf_buffer_ = std::make_unique<tf2_ros::Buffer>(get_clock());
  tf_listener_ = std::make_unique<tf2_ros::TransformListener>(*tf_buffer_);

  auto qos = rclcpp::SensorDataQoS();
  if (state_source_ == "ekf_tf") {
  leader_sub_ = create_subscription<nav_msgs::msg::Odometry>(
    leader_ns_ + "/odometry/filtered", qos,
    [this](nav_msgs::msg::Odometry::SharedPtr m) {
      leader_odom_ = m;
      leader_ok_ = true;
      leader_odom_stamp_ = m->header.stamp;
    });
  follower_sub_ = create_subscription<nav_msgs::msg::Odometry>(
    follower_ns_ + "/odometry/filtered", qos,
    [this](nav_msgs::msg::Odometry::SharedPtr m) {
      follower_odom_ = m;
      follower_ok_ = true;
      follower_odom_stamp_ = m->header.stamp;
    });
  } else if (state_source_ == "sim_odom") {
    leader_sub_ = create_subscription<nav_msgs::msg::Odometry>(
      leader_ns_ + "/" + odom_topic_, qos,
      [this](nav_msgs::msg::Odometry::SharedPtr m) {
        leader_odom_ = m;
        leader_ok_ = true;
        leader_odom_stamp_ = m->header.stamp;
      });
    follower_sub_ = create_subscription<nav_msgs::msg::Odometry>(
      follower_ns_ + "/" + odom_topic_, qos,
      [this](nav_msgs::msg::Odometry::SharedPtr m) {
        follower_odom_ = m;
        follower_ok_ = true;
        follower_odom_stamp_ = m->header.stamp;
      });
  } else {
    leader_mocap_pose_sub_ = create_subscription<geometry_msgs::msg::PoseStamped>(leader_ns_ + "/mocap/pose", qos, [this](geometry_msgs::msg::PoseStamped::SharedPtr m) { leader_mocap_pose_ = m; leader_mocap_received_ = now(); leader_ok_ = true; });
    follower_mocap_pose_sub_ = create_subscription<geometry_msgs::msg::PoseStamped>(follower_ns_ + "/mocap/pose", qos, [this](geometry_msgs::msg::PoseStamped::SharedPtr m) { follower_mocap_pose_ = m; follower_mocap_received_ = now(); follower_ok_ = true; });
    leader_mocap_twist_sub_ = create_subscription<geometry_msgs::msg::TwistStamped>(leader_ns_ + "/mocap/twist", qos, [this](geometry_msgs::msg::TwistStamped::SharedPtr m) { leader_mocap_twist_ = m; leader_mocap_twist_received_ = now(); });
    follower_mocap_twist_sub_ = create_subscription<geometry_msgs::msg::TwistStamped>(follower_ns_ + "/mocap/twist", qos, [this](geometry_msgs::msg::TwistStamped::SharedPtr m) { follower_mocap_twist_ = m; follower_mocap_twist_received_ = now(); });
  }

  if (enable_leader_cmd_feedforward_) {
    leader_cmd_sub_ = create_subscription<geometry_msgs::msg::Twist>(
        leader_ns_ + "/cmd_vel", 10,
        [this](geometry_msgs::msg::Twist::SharedPtr m) {
          leader_cmd_ = m;
          leader_cmd_received_ = get_clock()->now();
          ++leader_cmd_sequence_;
        });
  }

  cmd_pub_ = create_publisher<geometry_msgs::msg::Twist>("cmd_vel", 10);

  if (wait_for_experiment_start_) {
    const auto event_qos = rclcpp::QoS(1).reliable();
    follower_ready_pub_ = create_publisher<std_msgs::msg::String>(
        experiment_ready_topic, event_qos);
    experiment_start_sub_ = create_subscription<std_msgs::msg::String>(
        experiment_start_topic, event_qos,
        [this](std_msgs::msg::String::SharedPtr message) {
          if (experiment_gate_.handle_start(message->data)) {
            reset_for_experiment_start();
            RCLCPP_INFO(get_logger(), "Experiment %s started.", trial_id_.c_str());
          }
        });
    experiment_stop_sub_ = create_subscription<std_msgs::msg::String>(
        experiment_stop_topic, event_qos,
        [this](std_msgs::msg::String::SharedPtr message) {
          if (experiment_gate_.handle_stop(message->data)) {
            reset_for_experiment_start();
            cmd_pub_->publish(geometry_msgs::msg::Twist{});
          }
        });
    experiment_abort_sub_ = create_subscription<std_msgs::msg::String>(
        experiment_abort_topic, event_qos,
        [this](std_msgs::msg::String::SharedPtr message) {
          if (experiment_gate_.handle_abort(message->data)) {
            reset_for_experiment_start();
            cmd_pub_->publish(geometry_msgs::msg::Twist{});
          }
        });
  }

  last_diag_time_ = get_clock()->now();
  last_ready_time_ = last_diag_time_;
  int ms = static_cast<int>(1000.0 / control_rate_);
  timer_ = create_wall_timer(std::chrono::milliseconds(ms),
                             [this]() { timer_cb(); });

  RCLCPP_INFO(get_logger(),
    "6D Artstein Disc node started (Td=%.3fs tau=%.3fs tau_yaw=%.3fs).",
    Td_, tau_v_, tau_w_);
  RCLCPP_INFO(get_logger(), "  Leader: %s, Follower: %s",
              leader_ns_.c_str(), follower_ns_.c_str());
}

void FormationController6DMapHpcArtstein::build_predictors(double tau_v,
                                                         double tau_w,
                                                         double Td,
                                                         double dt)
{
  Eigen::MatrixXd A4(4, 4), B4(4, 2);
  A4 << 0, 0, 1, 0,
        0, 0, 0, 1,
        0, 0, -1.0 / tau_v, 0,
        0, 0, 0, -1.0 / tau_v;
  B4 << 0, 0,
        0, 0,
        1.0 / tau_v, 0,
        0, 1.0 / tau_v;
  trans_predictor_.build(A4, B4, tau_v, Td, dt);

  Eigen::MatrixXd A2(2, 2), B2(2, 1);
  A2 << 0, 1,
        0, -1.0 / tau_w;
  B2 << 0,
        1.0 / tau_w;
  yaw_predictor_.build(A2, B2, tau_w, Td, dt);
}

bool FormationController6DMapHpcArtstein::odom_to_state(
    const std::string& ns,
    const nav_msgs::msg::Odometry::SharedPtr& odom,
    State6D& state)
{
  if (!odom) {
    return false;
  }

  std::string odom_frame = ns;
  if (!odom_frame.empty() && odom_frame[0] == '/') {
    odom_frame = odom_frame.substr(1);
  }
  odom_frame += "_odom";

  try {
    auto t = tf_buffer_->lookupTransform("map", odom_frame, tf2::TimePoint());
    double tf_x = t.transform.translation.x;
    double tf_y = t.transform.translation.y;
    double tf_yaw = tf2_yaw(tf2::Quaternion(
        t.transform.rotation.x, t.transform.rotation.y,
        t.transform.rotation.z, t.transform.rotation.w));

    double ekf_px = odom->pose.pose.position.x;
    double ekf_py = odom->pose.pose.position.y;
    double ekf_yaw = msg_yaw(odom->pose.pose.orientation);
    double yaw = wrap_angle(tf_yaw + ekf_yaw);

    state.x(0) = tf_x + ekf_px * std::cos(tf_yaw) - ekf_py * std::sin(tf_yaw);
    state.x(1) = tf_y + ekf_px * std::sin(tf_yaw) + ekf_py * std::cos(tf_yaw);
    state.x(2) = yaw;
    state.x(3) = odom->twist.twist.linear.x;
    state.x(4) = odom->twist.twist.linear.y;
    state.x(5) = odom->twist.twist.angular.z;
    state.v_map = body_to_map(yaw, state.x.segment<2>(3));
    return true;
  } catch (const tf2::TransformException&) {
    return false;
  }
}

bool FormationController6DMapHpcArtstein::sim_odom_to_state(
    const nav_msgs::msg::Odometry::SharedPtr& odom,
    State6D& state)
{
  if (!odom) {
    return false;
  }
  // Gazebo 原生 odom：pose 已是 world/map 坐标，不查 TF；twist 按 body 系处理。
  state.x(0) = odom->pose.pose.position.x;
  state.x(1) = odom->pose.pose.position.y;
  state.x(2) = msg_yaw(odom->pose.pose.orientation);
  state.x(3) = odom->twist.twist.linear.x;  // body 系
  state.x(4) = odom->twist.twist.linear.y;  // body 系
  state.x(5) = odom->twist.twist.angular.z;
  state.v_map = body_to_map(state.x(2), state.x.segment<2>(3));
  return true;
}

Eigen::VectorXd FormationController6DMapHpcArtstein::predict_leader_state(
    const Eigen::VectorXd& x, double horizon) const
{
  Eigen::VectorXd pred = x;
  double vx = x(3);
  double vy = x(4);
  double omega = x(5);

  Eigen::Vector2d dp_body;
  if (std::abs(omega) < 1e-8) {
    dp_body << vx * horizon, vy * horizon;
  } else {
    double wt = omega * horizon;
    dp_body << vx * std::sin(wt) / omega
             + vy * (std::cos(wt) - 1.0) / omega,
               vx * (1.0 - std::cos(wt)) / omega
             + vy * std::sin(wt) / omega;
  }

  pred.segment<2>(0) += body_to_map(x(2), dp_body);
  pred(2) = wrap_angle(x(2) + omega * horizon);
  return pred;
}

Eigen::VectorXd FormationController6DMapHpcArtstein::predict_follower_state(
    const State6D& measured)
{
  Eigen::VectorXd x4(4);
  x4 << measured.x(0), measured.x(1), measured.v_map(0), measured.v_map(1);
  Eigen::VectorXd z4 = x4;
  if (enable_artstein_compensation_) {
    z4 += trans_predictor_.integral(follower_vcmd_map_hist_);
  }
  Eigen::VectorXd pred4 = trans_predictor_.predict(
      z4, last_vcmd_map_, enable_artstein_compensation_,
      enable_forward_prediction_, forward_prediction_horizon_);

  Eigen::VectorXd x2(2);
  x2 << measured.x(2), measured.x(5);
  Eigen::VectorXd z2 = x2;
  if (enable_artstein_compensation_) {
    z2 += yaw_predictor_.integral(follower_wcmd_hist_);
  }
  Eigen::VectorXd wcmd(1);
  wcmd << last_wcmd_;
  Eigen::VectorXd pred2 = yaw_predictor_.predict(
      z2, wcmd, enable_artstein_compensation_,
      enable_forward_prediction_, forward_prediction_horizon_);

  double theta_pred = wrap_angle(pred2(0));
  Eigen::Vector2d v_body_pred = map_to_body(theta_pred, pred4.tail<2>());

  Eigen::VectorXd out(6);
  out << pred4(0), pred4(1), theta_pred,
         v_body_pred(0), v_body_pred(1), pred2(1);
  return out;
}

double FormationController6DMapHpcArtstein::leader_extrapolation_horizon() const
{
  if (!leader_prediction_enabled_) {
    return 0.0;
  }
  if (leader_prediction_horizon_mode_ == "forward") {
    return forward_prediction_horizon_;
  }
  if (leader_prediction_horizon_mode_ == "td") {
    return Td_;
  }
  if (leader_prediction_horizon_mode_ == "td_forward") {
    return Td_ + forward_prediction_horizon_;
  }
  // auto：保持既有行为（Artstein 补偿与前向预测各自贡献）。
  return (enable_artstein_compensation_ ? Td_ : 0.0) +
         (enable_forward_prediction_ ? forward_prediction_horizon_ : 0.0);
}

void FormationController6DMapHpcArtstein::reset_for_experiment_start()
{
  controller_initialized_ = false;
  follower_vcmd_map_hist_.clear();
  follower_wcmd_hist_.clear();
  last_vcmd_map_.setZero();
  last_wcmd_ = 0.0;
  processed_leader_cmd_sequence_ = leader_cmd_sequence_;
  if (leader_cmd_feedforward_) {
    leader_cmd_feedforward_->reset();
  }
}

void FormationController6DMapHpcArtstein::publish_ready_if_fresh(
    const rclcpp::Time& current_time)
{
  if (!follower_ready_pub_) {
    return;
  }
  const double period = 1.0 / ready_rate_;
  if ((current_time - last_ready_time_).seconds() < period) {
    return;
  }
  std_msgs::msg::String message;
  message.data = trial_id_;
  follower_ready_pub_->publish(message);
  last_ready_time_ = current_time;
}

void FormationController6DMapHpcArtstein::timer_cb()
{
  if (!leader_ok_ || !follower_ok_) {
    return;
  }

  const auto current_time = now();
  State6D leader, follower;
  if (state_source_ == "ekf_tf") {
    if (!odom_to_state(leader_ns_, leader_odom_, leader) ||
        !odom_to_state(follower_ns_, follower_odom_, follower)) return;
  } else if (state_source_ == "sim_odom") {
    if (!sim_odom_to_state(leader_odom_, leader) ||
        !sim_odom_to_state(follower_odom_, follower)) return;
  } else {
    if (!leader_mocap_pose_ || !leader_mocap_twist_ || !follower_mocap_pose_ || !follower_mocap_twist_ ||
        (current_time - leader_mocap_received_).seconds() > mocap_state_timeout_ ||
        (current_time - follower_mocap_received_).seconds() > mocap_state_timeout_ ||
        (current_time - leader_mocap_twist_received_).seconds() > mocap_state_timeout_ ||
        (current_time - follower_mocap_twist_received_).seconds() > mocap_state_timeout_) {
      reset_for_experiment_start();
      if (experiment_gate_.running()) {
        cmd_pub_->publish(geometry_msgs::msg::Twist{});
      }
      return;
    }
    auto fill = [this](const auto& pose, const auto& twist, State6D& state) {
      const double yaw = msg_yaw(pose->pose.orientation);
      const Eigen::Vector2d v_map(twist->twist.linear.x, twist->twist.linear.y);
      const Eigen::Vector2d v_body = map_to_body(yaw, v_map);
      state.x << pose->pose.position.x, pose->pose.position.y, yaw, v_body(0), v_body(1), twist->twist.angular.z;
      state.v_map = v_map;
    };
    fill(leader_mocap_pose_, leader_mocap_twist_, leader);
    fill(follower_mocap_pose_, follower_mocap_twist_, follower);
  }
  if (!experiment_gate_.running()) {
    publish_ready_if_fresh(current_time);
    return;
  }
  const bool target_switched = ctrl_->select_target(leader.x, follower.x);
  const double prediction_horizon = leader_extrapolation_horizon();

  if (enable_leader_cmd_feedforward_ && leader_cmd_ &&
      leader_cmd_sequence_ != processed_leader_cmd_sequence_) {
    leader_cmd_feedforward_->ingest(
        body_to_map(leader.x(2), Eigen::Vector2d(
            leader_cmd_->linear.x, leader_cmd_->linear.y)),
        leader_cmd_received_.seconds());
    processed_leader_cmd_sequence_ = leader_cmd_sequence_;
  }

  int trans_buf_size = trans_predictor_.buffer_size();
  int yaw_buf_size = yaw_predictor_.buffer_size();

  if (!controller_initialized_) {
    last_vcmd_map_ = follower.v_map;
    last_wcmd_ = follower.x(5);
    follower_vcmd_map_hist_.clear();
    follower_wcmd_hist_.clear();
    for (int i = 0; i < trans_buf_size; ++i) {
      Eigen::VectorXd v(2);
      v << last_vcmd_map_(0), last_vcmd_map_(1);
      follower_vcmd_map_hist_.push_back(v);
    }
    for (int i = 0; i < yaw_buf_size; ++i) {
      Eigen::VectorXd w(1);
      w << last_wcmd_;
      follower_wcmd_hist_.push_back(w);
    }

    Eigen::VectorXd x1_h = predict_leader_state(leader.x, prediction_horizon);
    Eigen::VectorXd x2_h = predict_follower_state(follower);

    try {
      ctrl_->initialize(x1_h, x2_h);
      controller_initialized_ = true;
      RCLCPP_INFO(get_logger(),
          "HPC nu_mode=%s nu_used=%.6f feasible=[%.6f, %.6f]",
          ctrl_->uses_nu_override() ? "override" : "auto",
          ctrl_->nu(), ctrl_->nu_min(), ctrl_->nu_max());
    } catch (const std::exception& e) {
      RCLCPP_ERROR(get_logger(), "6D Map HPC initialization failed: %s", e.what());
      return;
    }
  } else if (target_switched) {
    Eigen::VectorXd x1_h = predict_leader_state(leader.x, prediction_horizon);
    Eigen::VectorXd x2_h = predict_follower_state(follower);
    ctrl_->initialize(x1_h, x2_h, true);
    RCLCPP_INFO(get_logger(), "6D Map HPC switched polygon target to %d.", ctrl_->target_index());
    RCLCPP_INFO(get_logger(),
        "HPC nu_mode=%s nu_used=%.6f feasible=[%.6f, %.6f]",
        ctrl_->uses_nu_override() ? "override" : "auto",
        ctrl_->nu(), ctrl_->nu_min(), ctrl_->nu_max());
  }

  Eigen::VectorXd x1_h = predict_leader_state(leader.x, prediction_horizon);
  Eigen::VectorXd x2_h = predict_follower_state(follower);

  Eigen::Vector3d map_out = ctrl_->command(x1_h, x2_h);
  if (enable_leader_cmd_feedforward_) {
    map_out.head<2>() += leader_cmd_feedforward_->consume(
        get_clock()->now().seconds(), leader_cmd_timeout_);
  }
  Eigen::Vector2d body_out = map_to_body(follower.x(2), map_out.head<2>());
  const double raw_linear_mag = body_out.norm();

  geometry_msgs::msg::Twist cmd;
  cmd.linear.x = std::clamp(body_out(0), -max_linear_vel_, max_linear_vel_);
  cmd.linear.y = std::clamp(body_out(1), -max_linear_vel_, max_linear_vel_);
  cmd.angular.z = std::clamp(map_out(2), -max_angular_vel_, max_angular_vel_);
  const double clamped_linear_mag = std::hypot(cmd.linear.x, cmd.linear.y);
  const double omega_raw = map_out(2);
  const double omega_clamped = cmd.angular.z;
  const double prev_wcmd = last_wcmd_;

  if (min_cmd_vel_ > 0.0) {
    double raw_mag = body_out.norm();
    double cmd_mag = std::hypot(cmd.linear.x, cmd.linear.y);
    if (raw_mag > 1e-3 && cmd_mag > 0.0 && cmd_mag < min_cmd_vel_) {
      double scale = min_cmd_vel_ / cmd_mag;
      cmd.linear.x *= scale;
      cmd.linear.y *= scale;
    }
  }

  double dt = 1.0 / control_rate_;
  double wheel_scale = constraint_.apply(cmd.linear.x, cmd.linear.y,
                                         cmd.angular.z, dt);
  const double final_linear_mag = std::hypot(cmd.linear.x, cmd.linear.y);
  const double omega_final = cmd.angular.z;
  const double domega_cmd = (omega_final - prev_wcmd) / dt;

  RCLCPP_INFO_THROTTLE(get_logger(), *get_clock(), 1000,
    "6D_ART pred_shift=(%.3f, %.3f, %.3f) cmd=(%+.3f,%+.3f,%+.3f) "
    "|v_raw|=%.3f |v_clamped|=%.3f |v_final|=%.3f "
    "scale=%.2f",
    x2_h(0) - follower.x(0),
    x2_h(1) - follower.x(1),
    wrap_angle(x2_h(2) - follower.x(2)),
    cmd.linear.x, cmd.linear.y, cmd.angular.z,
    raw_linear_mag, clamped_linear_mag, final_linear_mag,
    wheel_scale);

  RCLCPP_INFO_THROTTLE(get_logger(), *get_clock(), 1000,
    "YAW_DIAG yaw_l=%.3f yaw_f=%.3f yaw_lp=%.3f yaw_fp=%.3f "
    "omega_l=%.3f omega_f=%.3f omega_lp=%.3f omega_fp=%.3f "
    "omega_raw=%+.3f omega_clamped=%+.3f omega_final=%+.3f "
    "domega_cmd=%+.3f scale=%.2f",
    leader.x(2), follower.x(2), x1_h(2), x2_h(2),
    leader.x(5), follower.x(5), x1_h(5), x2_h(5),
    omega_raw, omega_clamped, omega_final, domega_cmd, wheel_scale);

  ++diag_tick_;
  auto now = get_clock()->now();
  if (state_source_ == "mocap") {
    sum_leader_age_ += (now - leader_mocap_received_).seconds();
    sum_ekf_age_ += (now - follower_mocap_received_).seconds();
  } else {
    sum_leader_age_ += (now - leader_odom_stamp_).seconds();
    sum_ekf_age_ += (now - follower_odom_stamp_).seconds();
  }
  double diag_elapsed = (now - last_diag_time_).seconds();
  if (diag_elapsed >= 5.0) {
    double real_freq = diag_tick_ / diag_elapsed;
    double avg_leader_age_ms = sum_leader_age_ / diag_tick_ * 1000.0;
    double avg_ekf_age_ms = sum_ekf_age_ / diag_tick_ * 1000.0;
    RCLCPP_INFO(get_logger(),
      "DIAG: freq=%.1fHz avg_leader_age=%.0fms avg_ekf_age=%.0fms "
      "vcmd_map=(%+.3f,%+.3f) wcmd=%+.3f",
      real_freq, avg_leader_age_ms, avg_ekf_age_ms,
      last_vcmd_map_(0), last_vcmd_map_(1), last_wcmd_);
    diag_tick_ = 0;
    sum_leader_age_ = 0.0;
    sum_ekf_age_ = 0.0;
    last_diag_time_ = now;
  }

  if (wheel_scale < 0.99) {
    RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000,
      "轮速约束触发: scale=%.2f cmd=(%.2f, %.2f, %.2f)",
      wheel_scale, cmd.linear.x, cmd.linear.y, cmd.angular.z);
  }

  cmd_pub_->publish(cmd);

  last_vcmd_map_ = body_to_map(
      follower.x(2), Eigen::Vector2d(cmd.linear.x, cmd.linear.y));
  last_wcmd_ = cmd.angular.z;

  Eigen::VectorXd vcmd_map_vec(2);
  vcmd_map_vec << last_vcmd_map_(0), last_vcmd_map_(1);
  follower_vcmd_map_hist_.push_front(vcmd_map_vec);
  while (static_cast<int>(follower_vcmd_map_hist_.size()) > trans_buf_size) {
    follower_vcmd_map_hist_.pop_back();
  }

  Eigen::VectorXd w(1);
  w << last_wcmd_;
  follower_wcmd_hist_.push_front(w);
  while (static_cast<int>(follower_wcmd_hist_.size()) > yaw_buf_size) {
    follower_wcmd_hist_.pop_back();
  }
}

double FormationController6DMapHpcArtstein::wrap_angle(double a)
{
  return std::atan2(std::sin(a), std::cos(a));
}

Eigen::Vector2d FormationController6DMapHpcArtstein::body_to_map(
    double yaw, const Eigen::Vector2d& v_body)
{
  double c = std::cos(yaw);
  double s = std::sin(yaw);
  return Eigen::Vector2d(c * v_body(0) - s * v_body(1),
                         s * v_body(0) + c * v_body(1));
}

Eigen::Vector2d FormationController6DMapHpcArtstein::map_to_body(
    double yaw, const Eigen::Vector2d& v_map)
{
  double c = std::cos(yaw);
  double s = std::sin(yaw);
  return Eigen::Vector2d(c * v_map(0) + s * v_map(1),
                        -s * v_map(0) + c * v_map(1));
}
