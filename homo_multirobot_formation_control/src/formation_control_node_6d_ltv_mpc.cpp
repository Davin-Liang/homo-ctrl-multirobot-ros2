#include "homo_multirobot_formation_control/formation_control_node_6d_ltv_mpc.hpp"

#include <algorithm>
#include <cmath>
#include <stdexcept>

#include <tf2/LinearMath/Matrix3x3.h>
#include <tf2/LinearMath/Quaternion.h>

using namespace formation_control;

double FormationController6DLtvMpc::msg_yaw(const geometry_msgs::msg::Quaternion& q) {
  return std::atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z));
}

double FormationController6DLtvMpc::tf2_yaw(double x, double y, double z, double w) {
  double roll, pitch, yaw;
  tf2::Matrix3x3(tf2::Quaternion(x, y, z, w)).getRPY(roll, pitch, yaw);
  return yaw;
}

FormationController6DLtvMpc::FormationController6DLtvMpc()
    : Node("formation_control_node_6d_ltv_mpc") {
  leader_ns_ = declare_parameter("leader_ns", "/robot1");
  follower_ns_ = declare_parameter("follower_ns", "/robot2");
  state_source_ = declare_parameter("state_source", "ekf_tf");
  odom_topic_ = declare_parameter("odom_topic", "odom");
  mocap_state_timeout_ = declare_parameter("mocap_state_timeout", 0.10);
  wait_for_experiment_start_ = declare_parameter("wait_for_experiment_start", false);
  trial_id_ = declare_parameter("trial_id", "trial_01");
  ready_rate_ = declare_parameter("ready_rate", 2.0);
  const std::string experiment_start_topic =
      declare_parameter("experiment_start_topic", "/experiment/start");
  const std::string experiment_stop_topic =
      declare_parameter("experiment_stop_topic", "/experiment/stop");
  const std::string experiment_abort_topic =
      declare_parameter("experiment_abort_topic", "/experiment/abort");
  const std::string experiment_ready_topic =
      declare_parameter("experiment_ready_topic", "/experiment/follower_ready");

  const int m_p = declare_parameter("m_p", 4);
  const double radius = declare_parameter("radius", 1.0);
  const double tol = declare_parameter("tol", 0.1);

  control_rate_ = declare_parameter("control_rate", 20.0);
  horizon_ = declare_parameter("horizon", 20);
  Td_ = declare_parameter("Td", 0.35);
  tau_ = declare_parameter("tau", 0.43);
  tau_yaw_ = declare_parameter("tau_yaw", 0.43);
  // 是否在 MPC 模型中考虑输入时延；false 时 delay_steps=0 且前馈无 Td 前瞻。
  enable_input_delay_ = declare_parameter("enable_input_delay", true);

  const double q_pos = declare_parameter("q_pos", 4.0);
  const double q_yaw = declare_parameter("q_yaw", 80.0);
  const double q_vel = declare_parameter("q_vel", 2.0);
  const double q_omega = declare_parameter("q_omega", 10.0);
  const double qf_pos = declare_parameter("qf_pos", 20.0);
  const double qf_yaw = declare_parameter("qf_yaw", 400.0);
  const double qf_vel = declare_parameter("qf_vel", 8.0);
  const double qf_omega = declare_parameter("qf_omega", 40.0);
  const double r_linear = declare_parameter("r_linear", 0.1);
  const double r_omega = declare_parameter("r_omega", 0.1);
  const double r_slew_linear = declare_parameter("r_slew_linear", 0.2);
  const double r_slew_omega = declare_parameter("r_slew_omega", 0.2);

  max_linear_vel_ = declare_parameter("max_linear_vel", 0.45);
  max_angular_vel_ = declare_parameter("max_angular_vel", 0.8);
  const bool enforce_command_slew = declare_parameter("enforce_command_slew", false);
  const double slew_linear = declare_parameter("slew_linear", 2.0);
  const double slew_omega = declare_parameter("slew_omega", 1.6);
  min_cmd_vel_ = declare_parameter("min_cmd_vel", 0.0);

  const double wheel_radius = declare_parameter("wheel_radius", 0.03);
  const double base_radius = declare_parameter("base_radius", 0.11);
  const double wheel_max_omega = declare_parameter("wheel_max_omega", 20.0);
  const double max_linear_accel = declare_parameter("max_linear_accel", 0.6);
  const double max_angular_accel = declare_parameter("max_angular_accel", 1.0);

  if (state_source_ != "ekf_tf" && state_source_ != "mocap" &&
      state_source_ != "sim_odom") {
    throw std::invalid_argument(
        "6D LTV-MPC: state_source must be ekf_tf, mocap, or sim_odom");
  }
  if (control_rate_ <= 0.0 || horizon_ <= 0 || Td_ < 0.0 || tau_ <= 0.0 || tau_yaw_ <= 0.0) {
    throw std::invalid_argument("6D LTV-MPC: invalid control/MPC timing parameters");
  }
  if (mocap_state_timeout_ <= 0.0 || ready_rate_ <= 0.0) {
    throw std::invalid_argument("6D LTV-MPC: mocap_state_timeout and ready_rate must be positive");
  }

  dt_ = 1.0 / control_rate_;
  mpc_cfg_.dt = dt_;
  mpc_cfg_.tau = Eigen::Vector3d(tau_, tau_, tau_yaw_);
  mpc_cfg_.delay_steps =
      enable_input_delay_ ? static_cast<int>(std::llround(Td_ / dt_)) : 0;
  mpc_cfg_.horizon = horizon_;
  mpc_cfg_.q << q_pos, q_pos, q_yaw, q_vel, q_vel, q_omega;
  mpc_cfg_.q_terminal << qf_pos, qf_pos, qf_yaw, qf_vel, qf_vel, qf_omega;
  mpc_cfg_.r << r_linear, r_linear, r_omega;
  mpc_cfg_.r_delta << r_slew_linear, r_slew_linear, r_slew_omega;
  mpc_cfg_.command_abs << max_linear_vel_, max_linear_vel_, max_angular_vel_;
  mpc_cfg_.enforce_command_slew = enforce_command_slew;
  mpc_cfg_.slew_max << slew_linear, slew_linear, slew_omega;
  mpc_cfg_.osqp_eps_abs = declare_parameter("osqp_eps_abs", 1e-5);
  mpc_cfg_.osqp_eps_rel = declare_parameter("osqp_eps_rel", 1e-5);
  mpc_cfg_.osqp_max_iter = declare_parameter("osqp_max_iter", 4000);

  mpc_ = std::make_unique<BodyLtvMpc>(mpc_cfg_);
  selector_ = MapPolygonTargetSelector(m_p, radius, tol);
  constraint_ = KinematicConstraint(wheel_radius, base_radius, wheel_max_omega, max_linear_accel,
                                    max_angular_accel);
  experiment_gate_ = ExperimentSyncGate(wait_for_experiment_start_, trial_id_);

  tf_buffer_ = std::make_unique<tf2_ros::Buffer>(get_clock());
  tf_listener_ = std::make_unique<tf2_ros::TransformListener>(*tf_buffer_);

  auto qos = rclcpp::SensorDataQoS();
  if (state_source_ == "ekf_tf") {
    leader_sub_ = create_subscription<nav_msgs::msg::Odometry>(
        leader_ns_ + "/odometry/filtered", qos, [this](nav_msgs::msg::Odometry::SharedPtr m) {
          leader_odom_ = m;
          leader_ok_ = true;
          leader_odom_stamp_ = m->header.stamp;
        });
    follower_sub_ = create_subscription<nav_msgs::msg::Odometry>(
        follower_ns_ + "/odometry/filtered", qos, [this](nav_msgs::msg::Odometry::SharedPtr m) {
          follower_odom_ = m;
          follower_ok_ = true;
          follower_odom_stamp_ = m->header.stamp;
        });
  } else if (state_source_ == "sim_odom") {
    // Gazebo 原生 odom：pose 已是 world/map 坐标，不查 TF；twist 按 body 系处理。
    leader_sub_ = create_subscription<nav_msgs::msg::Odometry>(
        leader_ns_ + "/" + odom_topic_, qos, [this](nav_msgs::msg::Odometry::SharedPtr m) {
          leader_odom_ = m;
          leader_ok_ = true;
          leader_odom_stamp_ = m->header.stamp;
        });
    follower_sub_ = create_subscription<nav_msgs::msg::Odometry>(
        follower_ns_ + "/" + odom_topic_, qos, [this](nav_msgs::msg::Odometry::SharedPtr m) {
          follower_odom_ = m;
          follower_ok_ = true;
          follower_odom_stamp_ = m->header.stamp;
        });
  } else {
    leader_mocap_pose_sub_ = create_subscription<geometry_msgs::msg::PoseStamped>(
        leader_ns_ + "/mocap/pose", qos, [this](geometry_msgs::msg::PoseStamped::SharedPtr m) {
          leader_mocap_pose_ = m;
          leader_mocap_received_ = now();
          leader_ok_ = true;
        });
    follower_mocap_pose_sub_ = create_subscription<geometry_msgs::msg::PoseStamped>(
        follower_ns_ + "/mocap/pose", qos, [this](geometry_msgs::msg::PoseStamped::SharedPtr m) {
          follower_mocap_pose_ = m;
          follower_mocap_received_ = now();
          follower_ok_ = true;
        });
    leader_mocap_twist_sub_ = create_subscription<geometry_msgs::msg::TwistStamped>(
        leader_ns_ + "/mocap/twist", qos, [this](geometry_msgs::msg::TwistStamped::SharedPtr m) {
          leader_mocap_twist_ = m;
          leader_mocap_twist_received_ = now();
        });
    follower_mocap_twist_sub_ = create_subscription<geometry_msgs::msg::TwistStamped>(
        follower_ns_ + "/mocap/twist", qos, [this](geometry_msgs::msg::TwistStamped::SharedPtr m) {
          follower_mocap_twist_ = m;
          follower_mocap_twist_received_ = now();
        });
  }

  cmd_pub_ = create_publisher<geometry_msgs::msg::Twist>("cmd_vel", 10);

  if (wait_for_experiment_start_) {
    const auto event_qos = rclcpp::QoS(1).reliable().transient_local();
    follower_ready_pub_ = create_publisher<std_msgs::msg::String>(experiment_ready_topic, event_qos);
    experiment_start_sub_ = create_subscription<std_msgs::msg::String>(
        experiment_start_topic, event_qos, [this](std_msgs::msg::String::SharedPtr message) {
          if (experiment_gate_.handle_start(message->data)) {
            reset_for_experiment_start();
            RCLCPP_INFO(get_logger(), "Experiment %s started.", trial_id_.c_str());
          }
        });
    experiment_stop_sub_ = create_subscription<std_msgs::msg::String>(
        experiment_stop_topic, event_qos, [this](std_msgs::msg::String::SharedPtr message) {
          if (experiment_gate_.handle_stop(message->data)) {
            reset_for_experiment_start();
            cmd_pub_->publish(geometry_msgs::msg::Twist{});
          }
        });
    experiment_abort_sub_ = create_subscription<std_msgs::msg::String>(
        experiment_abort_topic, event_qos, [this](std_msgs::msg::String::SharedPtr message) {
          if (experiment_gate_.handle_abort(message->data)) {
            reset_for_experiment_start();
            cmd_pub_->publish(geometry_msgs::msg::Twist{});
          }
        });
  }

  last_diag_time_ = get_clock()->now();
  last_ready_time_ = last_diag_time_;
  const int ms = static_cast<int>(1000.0 / control_rate_);
  timer_ = create_wall_timer(std::chrono::milliseconds(ms), [this]() { timer_cb(); });

  RCLCPP_INFO(get_logger(),
              "6D LTV-MPC node started (Td=%.3fs tau=%.3fs tau_yaw=%.3fs N=%d delay_steps=%d).",
              Td_, tau_, tau_yaw_, horizon_, mpc_cfg_.delay_steps);
  RCLCPP_INFO(get_logger(), "  Leader: %s, Follower: %s", leader_ns_.c_str(), follower_ns_.c_str());
}

bool FormationController6DLtvMpc::odom_to_state(const std::string& ns,
                                                const nav_msgs::msg::Odometry::SharedPtr& odom,
                                                State6D& state) {
  if (!odom) return false;
  std::string odom_frame = ns;
  if (!odom_frame.empty() && odom_frame[0] == '/') odom_frame = odom_frame.substr(1);
  odom_frame += "_odom";
  try {
    auto t = tf_buffer_->lookupTransform("map", odom_frame, tf2::TimePoint());
    const double tf_x = t.transform.translation.x;
    const double tf_y = t.transform.translation.y;
    const double tf_yaw = tf2_yaw(t.transform.rotation.x, t.transform.rotation.y,
                                  t.transform.rotation.z, t.transform.rotation.w);
    const double ekf_px = odom->pose.pose.position.x;
    const double ekf_py = odom->pose.pose.position.y;
    const double ekf_yaw = msg_yaw(odom->pose.pose.orientation);
    const double yaw = wrap_to_pi(tf_yaw + ekf_yaw);
    state.x(0) = tf_x + ekf_px * std::cos(tf_yaw) - ekf_py * std::sin(tf_yaw);
    state.x(1) = tf_y + ekf_px * std::sin(tf_yaw) + ekf_py * std::cos(tf_yaw);
    state.x(2) = yaw;
    state.x(3) = odom->twist.twist.linear.x;  // body 系
    state.x(4) = odom->twist.twist.linear.y;  // body 系
    state.x(5) = odom->twist.twist.angular.z;
    state.v_map = body_to_map(yaw, Eigen::Vector2d(state.x(3), state.x(4)));
    return true;
  } catch (const tf2::TransformException&) {
    return false;
  }
}

bool FormationController6DLtvMpc::sim_odom_to_state(
    const nav_msgs::msg::Odometry::SharedPtr& odom, State6D& state) {
  if (!odom) return false;
  state.x(0) = odom->pose.pose.position.x;
  state.x(1) = odom->pose.pose.position.y;
  state.x(2) = msg_yaw(odom->pose.pose.orientation);
  state.x(3) = odom->twist.twist.linear.x;  // body 系
  state.x(4) = odom->twist.twist.linear.y;  // body 系
  state.x(5) = odom->twist.twist.angular.z;
  state.v_map = body_to_map(state.x(2), Eigen::Vector2d(state.x(3), state.x(4)));
  return true;
}

void FormationController6DLtvMpc::build_reference(const State6D& leader,
                                                  const Eigen::Vector2d& offset,
                                                  BodyLtvReference& ref) const {
  const Eigen::Vector2d v_map = leader.v_map;
  const double omega = leader.x(5);
  ref.states.resize(horizon_ + 1, 6);
  ref.body_commands.resize(horizon_, 3);
  for (int k = 0; k <= horizon_; ++k) {
    const double t = k * dt_;
    const double yaw_k = leader.x(2) + omega * t;  // 连续航向，不 wrap
    const Eigen::Vector2d pos = leader.x.head<2>() + v_map * t + offset;
    const Eigen::Vector2d v_body = map_to_body(yaw_k, v_map);
    ref.states.row(k) << pos(0), pos(1), yaw_k, v_body(0), v_body(1), omega;
  }
  // 前馈前瞻：仅在模型考虑输入时延时提前 Td 秒抵消延迟；关闭时无前瞻。
  const double feedforward_lead = enable_input_delay_ ? Td_ : 0.0;
  for (int k = 0; k < horizon_; ++k) {
    const double t = k * dt_ + feedforward_lead;
    const double yaw_k = leader.x(2) + omega * t;
    const Eigen::Vector2d v_body = map_to_body(yaw_k, v_map);
    ref.body_commands.row(k) << v_body(0), v_body(1), omega;
  }
}

void FormationController6DLtvMpc::reset_for_experiment_start() {
  controller_initialized_ = false;
  if (mpc_) mpc_->reset(Eigen::Vector3d::Zero());
}

void FormationController6DLtvMpc::stop_and_publish_zero() {
  reset_for_experiment_start();
  cmd_pub_->publish(geometry_msgs::msg::Twist{});
}

void FormationController6DLtvMpc::publish_ready_if_fresh(const rclcpp::Time& current_time) {
  if (!follower_ready_pub_) return;
  const double period = 1.0 / ready_rate_;
  if ((current_time - last_ready_time_).seconds() < period) return;
  std_msgs::msg::String message;
  message.data = trial_id_;
  follower_ready_pub_->publish(message);
  last_ready_time_ = current_time;
}

void FormationController6DLtvMpc::timer_cb() {
  if (!leader_ok_ || !follower_ok_) return;

  const auto current_time = now();
  State6D leader, follower;
  if (state_source_ == "ekf_tf") {
    if (!odom_to_state(leader_ns_, leader_odom_, leader) ||
        !odom_to_state(follower_ns_, follower_odom_, follower)) {
      return;
    }
  } else if (state_source_ == "sim_odom") {
    if (!sim_odom_to_state(leader_odom_, leader) ||
        !sim_odom_to_state(follower_odom_, follower)) {
      return;
    }
  } else {
    if (!leader_mocap_pose_ || !leader_mocap_twist_ || !follower_mocap_pose_ ||
        !follower_mocap_twist_ ||
        (current_time - leader_mocap_received_).seconds() > mocap_state_timeout_ ||
        (current_time - follower_mocap_received_).seconds() > mocap_state_timeout_ ||
        (current_time - leader_mocap_twist_received_).seconds() > mocap_state_timeout_ ||
        (current_time - follower_mocap_twist_received_).seconds() > mocap_state_timeout_) {
      stop_and_publish_zero();
      return;
    }
    auto fill = [](const auto& pose, const auto& twist, State6D& state) {
      const double yaw = FormationController6DLtvMpc::msg_yaw(pose->pose.orientation);
      const Eigen::Vector2d v_map(twist->twist.linear.x, twist->twist.linear.y);
      const Eigen::Vector2d v_body = map_to_body(yaw, v_map);
      state.x << pose->pose.position.x, pose->pose.position.y, yaw, v_body(0), v_body(1),
          twist->twist.angular.z;
      state.v_map = v_map;
    };
    fill(leader_mocap_pose_, leader_mocap_twist_, leader);
    fill(follower_mocap_pose_, follower_mocap_twist_, follower);
  }

  if (!experiment_gate_.running()) {
    publish_ready_if_fresh(current_time);
    return;
  }

  selector_.select(leader.x, follower.x);
  const Eigen::Vector2d offset = selector_.offset().head<2>();

  if (!controller_initialized_) {
    mpc_->reset(follower.x.tail<3>());
    controller_initialized_ = true;
  }

  BodyLtvReference reference;
  build_reference(leader, offset, reference);
  const BodyLtvMpcResult result = mpc_->solve(follower.x, reference);

  if (!result.acceptable) {
    RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000,
                         "6D LTV-MPC QP rejected (status=%d fallback=%d).", result.status,
                         result.fallback ? 1 : 0);
    stop_and_publish_zero();
    return;
  }

  geometry_msgs::msg::Twist cmd;
  cmd.linear.x = std::clamp(result.command(0), -max_linear_vel_, max_linear_vel_);
  cmd.linear.y = std::clamp(result.command(1), -max_linear_vel_, max_linear_vel_);
  cmd.angular.z = std::clamp(result.command(2), -max_angular_vel_, max_angular_vel_);

  if (min_cmd_vel_ > 0.0) {
    const double raw_mag = result.command.head<2>().norm();
    const double cmd_mag = std::hypot(cmd.linear.x, cmd.linear.y);
    if (raw_mag > 1e-3 && cmd_mag > 0.0 && cmd_mag < min_cmd_vel_) {
      const double scale = min_cmd_vel_ / cmd_mag;
      cmd.linear.x *= scale;
      cmd.linear.y *= scale;
    }
  }

  const double wheel_scale = constraint_.apply(cmd.linear.x, cmd.linear.y, cmd.angular.z, dt_);

  RCLCPP_INFO_THROTTLE(get_logger(), *get_clock(), 1000,
                       "LTV_DIAG solve=%.2fms iter=%d cmd=(%+.3f,%+.3f,%+.3f) "
                       "scale=%.2f target=%d viol=%.2e",
                       result.solve_ms, result.iterations, cmd.linear.x, cmd.linear.y,
                       cmd.angular.z, wheel_scale, selector_.target_index(),
                       result.max_primal_violation);

  cmd_pub_->publish(cmd);
  // 将实际发布（约束后）的 body 命令回写延迟历史。
  mpc_->push_applied_command(Eigen::Vector3d(cmd.linear.x, cmd.linear.y, cmd.angular.z));

  ++diag_tick_;
  const auto now_time = get_clock()->now();
  if (state_source_ == "mocap") {
    sum_leader_age_ += (now_time - leader_mocap_received_).seconds();
    sum_ekf_age_ += (now_time - follower_mocap_received_).seconds();
  } else {
    sum_leader_age_ += (now_time - leader_odom_stamp_).seconds();
    sum_ekf_age_ += (now_time - follower_odom_stamp_).seconds();
  }
  const double diag_elapsed = (now_time - last_diag_time_).seconds();
  if (diag_elapsed >= 5.0) {
    const double real_freq = diag_tick_ / diag_elapsed;
    RCLCPP_INFO(get_logger(), "DIAG: freq=%.1fHz avg_leader_age=%.0fms avg_ekf_age=%.0fms",
                real_freq, sum_leader_age_ / diag_tick_ * 1000.0,
                sum_ekf_age_ / diag_tick_ * 1000.0);
    diag_tick_ = 0;
    sum_leader_age_ = 0.0;
    sum_ekf_age_ = 0.0;
    last_diag_time_ = now_time;
  }

  if (wheel_scale < 0.99) {
    RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000, "轮速约束触发: scale=%.2f", wheel_scale);
  }
}
