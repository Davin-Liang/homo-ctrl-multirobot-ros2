#include "homo_multirobot_formation_control/formation_control_node_6d_delay_mpc.hpp"

#include <algorithm>
#include <cmath>
#include <tf2/LinearMath/Matrix3x3.h>
#include <tf2/LinearMath/Quaternion.h>

FormationController6DDelayMpc::FormationController6DDelayMpc()
	: Node("formation_control_node_6d_delay_mpc")
{
	leader_ns_ = declare_parameter("leader_ns", "/robot1"); follower_ns_ = declare_parameter("follower_ns", "/robot2");
	state_source_ = declare_parameter("state_source", "ekf_tf"); timeout_ = declare_parameter("mocap_state_timeout", 0.10); rate_ = declare_parameter("control_rate", 20.0);
	formation_control::DelayAwareMpc6D::Config cfg; cfg.dt = 1.0 / rate_; cfg.delay_steps = static_cast<int>(std::llround(declare_parameter("Td", 0.35) / cfg.dt)); const double tau = declare_parameter("tau", 0.43); cfg.tau = Eigen::Vector3d(tau, tau, declare_parameter("tau_yaw", 0.43)); cfg.horizon = declare_parameter("horizon", 20); const double q_pos = declare_parameter("q_pos", 32.0), q_yaw = declare_parameter("q_yaw", 16.0), q_vel = declare_parameter("q_vel", 4.0), q_omega = declare_parameter("q_omega", 2.0); cfg.q << q_pos, q_pos, q_yaw, q_vel, q_vel, q_omega; const double qf_pos = declare_parameter("qf_pos", 120.0), qf_yaw = declare_parameter("qf_yaw", 60.0), qf_vel = declare_parameter("qf_vel", 14.0), qf_omega = declare_parameter("qf_omega", 7.0); cfg.q_terminal << qf_pos, qf_pos, qf_yaw, qf_vel, qf_vel, qf_omega; const double r_linear = declare_parameter("r_linear", 0.18), r_omega = declare_parameter("r_omega", 0.10); cfg.r << r_linear, r_linear, r_omega; const double rs_linear = declare_parameter("r_slew_linear", 1.2), rs_omega = declare_parameter("r_slew_omega", 0.7); cfg.r_slew << rs_linear, rs_linear, rs_omega; const double vmax = declare_parameter("max_linear_vel", 0.45), wmax = declare_parameter("max_angular_vel", 0.8), slew = declare_parameter("slew_linear", 0.03), slew_w = declare_parameter("slew_omega", 0.05); cfg.input_min << -vmax, -vmax, -wmax; cfg.input_max << vmax, vmax, wmax; cfg.slew_max << slew, slew, slew_w; cfg.osqp_eps_abs = declare_parameter("osqp_eps_abs", 1e-5); cfg.osqp_eps_rel = declare_parameter("osqp_eps_rel", 1e-5); cfg.osqp_max_iter = declare_parameter("osqp_max_iter", 4000);

	mpc_ = std::make_unique<formation_control::DelayAwareMpc6D>(cfg);
	selector_ = formation_control::MapPolygonTargetSelector(declare_parameter("m_p", 4), declare_parameter("radius", 2.0), declare_parameter("tol", 0.1));
	constraint_ = formation_control::KinematicConstraint(declare_parameter("wheel_radius", 0.03), declare_parameter("base_radius", 0.11), declare_parameter("wheel_max_omega", 20.0), declare_parameter("max_linear_accel", 0.6), declare_parameter("max_angular_accel", 1.0));
	tf_buffer_ = std::make_unique<tf2_ros::Buffer>(get_clock()); tf_listener_ = std::make_unique<tf2_ros::TransformListener>(*tf_buffer_); auto qos = rclcpp::SensorDataQoS();
	if (state_source_ == "ekf_tf") {
		leader_odom_sub_ = create_subscription<nav_msgs::msg::Odometry>(leader_ns_ + "/odometry/filtered", qos, [this](nav_msgs::msg::Odometry::SharedPtr m){
			leader_odom_ = m; leader_odom_stamp_ = m->header.stamp; leader_received_ = now();
		}); follower_odom_sub_ = create_subscription<nav_msgs::msg::Odometry>(follower_ns_ + "/odometry/filtered", qos, [this](nav_msgs::msg::Odometry::SharedPtr m){
			follower_odom_ = m; follower_odom_stamp_ = m->header.stamp; follower_received_ = now();
		});
	} else {
		leader_pose_sub_ = create_subscription<geometry_msgs::msg::PoseStamped>(leader_ns_ + "/mocap/pose", qos, [this](geometry_msgs::msg::PoseStamped::SharedPtr m){
			leader_pose_ = m; leader_received_ = now();
		}); follower_pose_sub_ = create_subscription<geometry_msgs::msg::PoseStamped>(follower_ns_ + "/mocap/pose", qos, [this](geometry_msgs::msg::PoseStamped::SharedPtr m){
			follower_pose_ = m; follower_received_ = now();
		}); leader_twist_sub_ = create_subscription<geometry_msgs::msg::TwistStamped>(leader_ns_ + "/mocap/twist", qos, [this](geometry_msgs::msg::TwistStamped::SharedPtr m){
			leader_twist_ = m;
		}); follower_twist_sub_ = create_subscription<geometry_msgs::msg::TwistStamped>(follower_ns_ + "/mocap/twist", qos, [this](geometry_msgs::msg::TwistStamped::SharedPtr m){
			follower_twist_ = m;
		});
	}
	cmd_pub_ = create_publisher<geometry_msgs::msg::Twist>("cmd_vel", 10); timer_ = create_wall_timer(std::chrono::milliseconds(static_cast<int>(1000.0 / rate_)), [this] {
		tick();
	});
}
double FormationController6DDelayMpc::yaw(const geometry_msgs::msg::Quaternion& q)
{
	return std::atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z));
}
Eigen::Vector2d FormationController6DDelayMpc::body_to_map(double a, const Eigen::Vector2d& v)
{
	return { std::cos(a) * v(0) - std::sin(a) * v(1), std::sin(a) * v(0) + std::cos(a) * v(1) };
}
Eigen::Vector2d FormationController6DDelayMpc::map_to_body(double a, const Eigen::Vector2d& v)
{
	return { std::cos(a) * v(0) + std::sin(a) * v(1), -std::sin(a) * v(0) + std::cos(a) * v(1) };
}
bool FormationController6DDelayMpc::state_from_odom(const std::string& ns, const nav_msgs::msg::Odometry::SharedPtr& odom, State& out)
{
	if (!odom) return false; std::string frame = ns.substr(ns[0] == '/'?1:0) + "_odom"; try{ auto t = tf_buffer_->lookupTransform("map", frame, tf2::TimePoint()); double a = yaw(t.transform.rotation), b = yaw(odom->pose.pose.orientation); out << t.transform.translation.x + std::cos(a) * odom->pose.pose.position.x - std::sin(a) * odom->pose.pose.position.y, t.transform.translation.y + std::sin(a) * odom->pose.pose.position.x + std::cos(a) * odom->pose.pose.position.y, std::atan2(std::sin(a + b), std::cos(a + b)), 0, 0, odom->twist.twist.angular.z; auto vm = body_to_map(out(2), { odom->twist.twist.linear.x, odom->twist.twist.linear.y }); out(3) = vm(0); out(4) = vm(1); return true; }catch (const tf2::TransformException&) { return false; }
}
void FormationController6DDelayMpc::stop_and_reset()
{
	cmd_pub_->publish(geometry_msgs::msg::Twist{}); mpc_->reset(Eigen::Vector3d::Zero()); initialized_ = false;
}
void FormationController6DDelayMpc::tick()
{
	State l, f; if (state_source_ == "ekf_tf") {
		if (!leader_odom_ || !follower_odom_ || (now() - leader_odom_stamp_).seconds() > timeout_ || (now() - follower_odom_stamp_).seconds() > timeout_ || !state_from_odom(leader_ns_, leader_odom_, l) || !state_from_odom(follower_ns_, follower_odom_, f)) {
			stop_and_reset(); return;
		}
	} else {
		if (!leader_pose_ || !follower_pose_ || !leader_twist_ || !follower_twist_ || (now() - leader_received_).seconds() > timeout_ || (now() - follower_received_).seconds() > timeout_) {
			stop_and_reset(); return;
		}
		auto fill = [](const geometry_msgs::msg::PoseStamped::SharedPtr& p, const geometry_msgs::msg::TwistStamped::SharedPtr& t, State& s){
				    s << p->pose.position.x, p->pose.position.y, FormationController6DDelayMpc::yaw(p->pose.orientation), t->twist.linear.x, t->twist.linear.y, t->twist.angular.z;
			    }; fill(leader_pose_, leader_twist_, l); fill(follower_pose_, follower_twist_, f);
	} if (!initialized_) {
		mpc_->reset(f.tail<3>()); initialized_ = true;
	}
	selector_.select(l, f); auto r = mpc_->solve(f, l, selector_.offset()); if (!r.acceptable()) {
		stop_and_reset(); return;
	}
	auto b = map_to_body(f(2), r.command_map.head<2>()); geometry_msgs::msg::Twist cmd; cmd.linear.x = b(0); cmd.linear.y = b(1); cmd.angular.z = r.command_map(2); const double scale = constraint_.apply(cmd.linear.x, cmd.linear.y, cmd.angular.z, 1.0 / rate_); auto final = body_to_map(f(2), { cmd.linear.x, cmd.linear.y }); mpc_->push_applied_command({ final (0), final (1), cmd.angular.z }); RCLCPP_INFO_THROTTLE(get_logger(), *get_clock(), 1000, "MPC_DIAG status=%d solve=%.2fms target=%d scale=%.3f cmd=(%.3f,%.3f,%.3f)", r.status, r.solve_ms, selector_.target_index(), scale, cmd.linear.x, cmd.linear.y, cmd.angular.z); cmd_pub_->publish(cmd);
}
