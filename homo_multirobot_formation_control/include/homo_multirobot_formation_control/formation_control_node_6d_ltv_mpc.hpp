#pragma once

/// @file body 系航向耦合 LTV-MPC 编队控制 ROS 2 节点。
///
/// 工程骨架对齐 6d_map_hpc_artstein：
///   1. EKF/TF 或动捕得到 map 位姿 + body 速度（6 维 body 系状态）；
///   2. 从实测 Leader 做常速度外推生成 N 步参考域（states + body 前馈）；
///   3. 送入 BodyLtvMpc（复步雅可比 + 时延增广 + 凝聚 QP + OSQP）求解；
///   4. 经 KinematicConstraint 轮速/加速度保护后发布 body 系 cmd_vel；
///   5. 将实际发布命令回写 MPC 延迟历史（历史仅存 body 命令）。

#include <Eigen/Dense>

#include <deque>
#include <memory>
#include <string>

#include <geometry_msgs/msg/pose_stamped.hpp>
#include <geometry_msgs/msg/twist.hpp>
#include <geometry_msgs/msg/twist_stamped.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/string.hpp>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>

#include "homo_multirobot_formation_control/body_ltv_mpc_6d.hpp"
#include "homo_multirobot_formation_control/delay_aware_mpc_6d.hpp"
#include "homo_multirobot_formation_control/experiment_sync_gate.hpp"
#include "homo_multirobot_formation_control/kinematic_constraint.hpp"

class FormationController6DLtvMpc : public rclcpp::Node {
 public:
  FormationController6DLtvMpc();

 private:
  struct State6D {
    Eigen::VectorXd x = Eigen::VectorXd::Zero(6);  // [px,py,yaw,vx_body,vy_body,omega]
    Eigen::Vector2d v_map = Eigen::Vector2d::Zero();
  };

  void timer_cb();
  bool odom_to_state(const std::string& ns, const nav_msgs::msg::Odometry::SharedPtr& odom,
                     State6D& state);
  // Gazebo 原生 odom：pose 已是 world/map 坐标，不查 TF；twist 按 body 系处理。
  bool sim_odom_to_state(const nav_msgs::msg::Odometry::SharedPtr& odom, State6D& state);
  void build_reference(const State6D& leader, const Eigen::Vector2d& offset,
                       formation_control::BodyLtvReference& ref) const;
  void reset_for_experiment_start();
  void publish_ready_if_fresh(const rclcpp::Time& now);
  void stop_and_publish_zero();

  static double msg_yaw(const geometry_msgs::msg::Quaternion& q);
  static double tf2_yaw(double x, double y, double z, double w);

  // 节点/状态来源参数。
  std::string leader_ns_, follower_ns_;
  std::string state_source_;
  std::string odom_topic_ = "odom";  // sim_odom 模式订阅的话题（相对 <ns>）
  double mocap_state_timeout_ = 0.10;
  bool wait_for_experiment_start_ = false;
  std::string trial_id_ = "trial_01";
  double ready_rate_ = 2.0;

  // MPC 模型参数。
  double control_rate_ = 20.0;
  double dt_ = 0.05;
  int horizon_ = 20;
  double Td_ = 0.35;
  double tau_ = 0.43;
  double tau_yaw_ = 0.43;
  // 是否在 MPC 模型中考虑输入时延（仅 Td，不含 tau 速度滞后）。
  bool enable_input_delay_ = true;

  // 编队与约束。
  double max_linear_vel_ = 0.45;
  double max_angular_vel_ = 0.8;
  double min_cmd_vel_ = 0.0;

  formation_control::BodyLtvMpcConfig mpc_cfg_;
  std::unique_ptr<formation_control::BodyLtvMpc> mpc_;
  formation_control::MapPolygonTargetSelector selector_{4, 1.0, 0.1};
  formation_control::KinematicConstraint constraint_;
  formation_control::ExperimentSyncGate experiment_gate_{false, "trial_01"};

  std::unique_ptr<tf2_ros::Buffer> tf_buffer_;
  std::unique_ptr<tf2_ros::TransformListener> tf_listener_;

  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr leader_sub_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr follower_sub_;
  rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr leader_mocap_pose_sub_;
  rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr follower_mocap_pose_sub_;
  rclcpp::Subscription<geometry_msgs::msg::TwistStamped>::SharedPtr leader_mocap_twist_sub_;
  rclcpp::Subscription<geometry_msgs::msg::TwistStamped>::SharedPtr follower_mocap_twist_sub_;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr experiment_start_sub_;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr experiment_stop_sub_;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr experiment_abort_sub_;

  nav_msgs::msg::Odometry::SharedPtr leader_odom_;
  nav_msgs::msg::Odometry::SharedPtr follower_odom_;
  geometry_msgs::msg::PoseStamped::SharedPtr leader_mocap_pose_, follower_mocap_pose_;
  geometry_msgs::msg::TwistStamped::SharedPtr leader_mocap_twist_, follower_mocap_twist_;

  rclcpp::Time leader_mocap_received_{0, 0, RCL_ROS_TIME};
  rclcpp::Time follower_mocap_received_{0, 0, RCL_ROS_TIME};
  rclcpp::Time leader_mocap_twist_received_{0, 0, RCL_ROS_TIME};
  rclcpp::Time follower_mocap_twist_received_{0, 0, RCL_ROS_TIME};
  rclcpp::Time leader_odom_stamp_{0, 0, RCL_ROS_TIME};
  rclcpp::Time follower_odom_stamp_{0, 0, RCL_ROS_TIME};

  rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr cmd_pub_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr follower_ready_pub_;
  rclcpp::TimerBase::SharedPtr timer_;

  rclcpp::Time last_diag_time_{0, 0, RCL_ROS_TIME};
  rclcpp::Time last_ready_time_{0, 0, RCL_ROS_TIME};
  int diag_tick_ = 0;
  double sum_leader_age_ = 0.0;
  double sum_ekf_age_ = 0.0;

  bool leader_ok_ = false;
  bool follower_ok_ = false;
  bool controller_initialized_ = false;
};
