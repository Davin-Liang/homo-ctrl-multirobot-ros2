#pragma once

#include <memory>
#include <string>

#include <geometry_msgs/msg/pose_stamped.hpp>
#include <geometry_msgs/msg/twist.hpp>
#include <geometry_msgs/msg/twist_stamped.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <rclcpp/rclcpp.hpp>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>

#include "homo_multirobot_formation_control/delay_aware_mpc_6d.hpp"
#include "homo_multirobot_formation_control/kinematic_constraint.hpp"

class FormationController6DDelayMpc : public rclcpp::Node {
public:
  FormationController6DDelayMpc();
private:
  using State = Eigen::Matrix<double, 6, 1>;
  bool state_from_odom(const std::string& ns, const nav_msgs::msg::Odometry::SharedPtr& odom, State& out);
  static double yaw(const geometry_msgs::msg::Quaternion& q);
  static Eigen::Vector2d body_to_map(double yaw, const Eigen::Vector2d& value);
  static Eigen::Vector2d map_to_body(double yaw, const Eigen::Vector2d& value);
  void stop_and_reset();
  void tick();
  std::string leader_ns_, follower_ns_, state_source_;
  double rate_{20.0}, timeout_{0.10};
  std::unique_ptr<formation_control::DelayAwareMpc6D> mpc_;
  formation_control::MapPolygonTargetSelector selector_{4, 2.0, 0.1};
  formation_control::KinematicConstraint constraint_;
  std::unique_ptr<tf2_ros::Buffer> tf_buffer_;
  std::unique_ptr<tf2_ros::TransformListener> tf_listener_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr leader_odom_sub_, follower_odom_sub_;
  rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr leader_pose_sub_, follower_pose_sub_;
  rclcpp::Subscription<geometry_msgs::msg::TwistStamped>::SharedPtr leader_twist_sub_, follower_twist_sub_;
  nav_msgs::msg::Odometry::SharedPtr leader_odom_, follower_odom_;
  geometry_msgs::msg::PoseStamped::SharedPtr leader_pose_, follower_pose_;
  geometry_msgs::msg::TwistStamped::SharedPtr leader_twist_, follower_twist_;
  rclcpp::Time leader_received_{0,0,RCL_ROS_TIME}, follower_received_{0,0,RCL_ROS_TIME};
  rclcpp::Time leader_odom_stamp_{0,0,RCL_ROS_TIME}, follower_odom_stamp_{0,0,RCL_ROS_TIME};
  rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr cmd_pub_;
  rclcpp::TimerBase::SharedPtr timer_;
  bool initialized_{false};
};
