#!/usr/bin/env python3
"""Coordinate deterministic prepositioning and synchronized real trials."""

import math
import sys

import rclpy
from geometry_msgs.msg import PoseStamped, Twist, TwistStamped
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from std_msgs.msg import String
import tf2_ros

from experiment_sync import event_qos, format_abort, format_context
from experiment_trial_core import (
    Phase,
    PlanarState,
    PoseTarget,
    PositioningConfig,
    ReadyTimes,
    TrialCoordinatorCore,
)


START_TOPIC = "/experiment/start"
STOP_TOPIC = "/experiment/stop"
ABORT_TOPIC = "/experiment/abort"
CONTEXT_TOPIC = "/experiment/context"
LEADER_READY_TOPIC = "/experiment/leader_ready"
FOLLOWER_READY_TOPIC = "/experiment/follower_ready"
RECORDER_READY_TOPIC = "/experiment/recorder_ready"
RECORDING_DONE_TOPIC = "/experiment/recording_done"


def _yaw(quaternion) -> float:
    siny = 2.0 * (
        quaternion.w * quaternion.z + quaternion.x * quaternion.y)
    cosy = 1.0 - 2.0 * (
        quaternion.y * quaternion.y + quaternion.z * quaternion.z)
    return math.atan2(siny, cosy)


def planar_state_from_messages(
    pose: PoseStamped,
    twist: TwistStamped,
    received_sec: float,
) -> PlanarState:
    return PlanarState(
        pose.pose.position.x,
        pose.pose.position.y,
        _yaw(pose.pose.orientation),
        twist.twist.linear.x,
        twist.twist.linear.y,
        twist.twist.angular.z,
        received_sec,
    )


def validate_trial_configuration(
    targets_configured: bool,
    trial_id: str,
    leader_target: PoseTarget,
    follower_target: PoseTarget,
    config: PositioningConfig,
    enable_leader_trajectory: bool = True,
    enable_follower_control: bool = True,
    enable_recording: bool = True,
):
    if not targets_configured:
        raise ValueError("targets_configured must be true before motion")
    if not trial_id:
        raise ValueError("trial_id must not be empty")
    values = list(vars(leader_target).values()) + list(
        vars(follower_target).values())
    if not all(math.isfinite(value) for value in values):
        raise ValueError("target poses must be finite")
    return TrialCoordinatorCore(
        trial_id, leader_target, follower_target, config,
        enable_leader_trajectory, enable_follower_control, enable_recording)


def publish_command(command, publisher):
    if command is None:
        return
    message = Twist()
    message.linear.x, message.linear.y, message.angular.z = command
    publisher.publish(message)


def publish_repeated_stop(leader_publisher, follower_publisher, count=3):
    for _ in range(count):
        publish_command((0.0, 0.0, 0.0), leader_publisher)
        publish_command((0.0, 0.0, 0.0), follower_publisher)


class RobotStateCache:
    def __init__(self):
        self.pose = None
        self.twist = None
        self.pose_sec = None
        self.twist_sec = None

    def state(self):
        if self.pose is None or self.twist is None:
            return None
        return planar_state_from_messages(
            self.pose, self.twist, min(self.pose_sec, self.twist_sec))


class ExperimentTrialCoordinator(Node):
    def __init__(self):
        super().__init__("experiment_trial_coordinator")
        self._declare_parameters()
        self.trial_id = str(self.get_parameter("trial_id").value)
        self.leader_ns = self._namespace("leader_ns")
        self.follower_ns = self._namespace("follower_ns")
        self.state_source = str(self.get_parameter("state_source").value)
        if self.state_source not in ("mocap", "ekf_tf", "sim_odom"):
            raise ValueError(
                "state_source must be 'mocap', 'ekf_tf', or 'sim_odom'")
        self.odom_topic = str(self.get_parameter("odom_topic").value)
        self.tf_buffer = None
        self.tf_listener = None
        if self.state_source == "ekf_tf":
            self.tf_buffer = tf2_ros.Buffer()
            self.tf_listener = tf2_ros.TransformListener(self.tf_buffer, self)
        leader_target = self._target("leader")
        follower_target = self._target("follower")
        config = self._positioning_config()
        self.core = validate_trial_configuration(
            bool(self.get_parameter("targets_configured").value),
            self.trial_id,
            leader_target,
            follower_target,
            config,
            bool(self.get_parameter("enable_leader_trajectory").value),
            bool(self.get_parameter("enable_follower_control").value),
            bool(self.get_parameter("enable_recording").value),
        )
        self.rate = float(self.get_parameter("rate").value)
        if not math.isfinite(self.rate) or self.rate <= 0.0:
            raise ValueError("rate must be positive and finite")

        self.leader_cache = RobotStateCache()
        self.follower_cache = RobotStateCache()
        self.ready = ReadyTimes()
        self.recording_done_trial = None
        self.last_phase = self.core.phase
        self.exit_code = 0
        self.terminal_ticks = 0

        self.leader_cmd_pub = self.create_publisher(
            Twist, f"{self.leader_ns}/cmd_vel", 10)
        self.follower_cmd_pub = self.create_publisher(
            Twist, f"{self.follower_ns}/cmd_vel", 10)
        qos = event_qos()
        self.start_pub = self.create_publisher(String, START_TOPIC, qos)
        self.stop_pub = self.create_publisher(String, STOP_TOPIC, qos)
        self.abort_pub = self.create_publisher(String, ABORT_TOPIC, qos)
        self.context_pub = self.create_publisher(String, CONTEXT_TOPIC, qos)
        self.create_subscription(
            String, LEADER_READY_TOPIC,
            lambda msg: self._ready_callback("leader_sec", msg), qos)
        self.create_subscription(
            String, FOLLOWER_READY_TOPIC,
            lambda msg: self._ready_callback("follower_sec", msg), qos)
        self.create_subscription(
            String, RECORDER_READY_TOPIC,
            lambda msg: self._ready_callback("recorder_sec", msg), qos)
        self.create_subscription(
            String, RECORDING_DONE_TOPIC, self._done_callback, qos)
        self._create_state_subscriptions(self.leader_ns, self.leader_cache)
        self._create_state_subscriptions(self.follower_ns, self.follower_cache)
        self.timer = self.create_timer(1.0 / self.rate, self._tick)

    def _declare_parameters(self):
        defaults = {
            "targets_configured": False,
            "trial_id": "trial_01",
            "leader_ns": "/robot1",
            "follower_ns": "/robot2",
            "enable_leader_trajectory": False,
            "enable_follower_control": False,
            "enable_recording": False,
            "leader_start_x": 0.0,
            "leader_start_y": 0.0,
            "leader_start_yaw": 0.0,
            "follower_start_x": 2.0,
            "follower_start_y": 0.0,
            "follower_start_yaw": 0.0,
            "rate": 20.0,
            "state_source": "mocap",
            "odom_topic": "odom",
        }
        for name, value in vars(PositioningConfig()).items():
            defaults[name] = value
        for name, value in defaults.items():
            self.declare_parameter(name, value)

    def _namespace(self, parameter_name):
        value = str(self.get_parameter(parameter_name).value).rstrip("/")
        if not value:
            raise ValueError(f"{parameter_name} must not be empty")
        return value if value.startswith("/") else "/" + value

    def _target(self, prefix):
        return PoseTarget(*(
            float(self.get_parameter(f"{prefix}_start_{axis}").value)
            for axis in ("x", "y", "yaw")
        ))

    def _positioning_config(self):
        return PositioningConfig(**{
            name: float(self.get_parameter(name).value)
            for name in vars(PositioningConfig())
        })

    def _now_sec(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def _create_state_subscriptions(self, namespace, cache):
        if self.state_source == "mocap":
            def pose_callback(message):
                cache.pose = message
                cache.pose_sec = self._now_sec()

            def twist_callback(message):
                cache.twist = message
                cache.twist_sec = self._now_sec()

            self.create_subscription(
                PoseStamped, f"{namespace}/mocap/pose", pose_callback,
                qos_profile_sensor_data)
            self.create_subscription(
                TwistStamped, f"{namespace}/mocap/twist", twist_callback,
                qos_profile_sensor_data)
            return

        topic = (self.odom_topic if self.state_source == "sim_odom"
                 else "odometry/filtered")

        def odom_callback(message):
            pair = self._odom_to_pose_twist(namespace, message)
            if pair is None:
                return
            pose, twist = pair
            cache.pose = pose
            cache.twist = twist
            now = self._now_sec()
            cache.pose_sec = now
            cache.twist_sec = now

        self.create_subscription(
            Odometry, f"{namespace}/{topic}", odom_callback, 10)

    def _odom_to_pose_twist(self, namespace, message):
        """把 Odometry 转成 map 系 PoseStamped + body 系 TwistStamped。"""
        pose = PoseStamped()
        pose.header = message.header
        twist = TwistStamped()
        twist.header = message.header
        twist.twist = message.twist.twist
        if self.state_source == "sim_odom":
            pose.pose = message.pose.pose
            return pose, twist
        odom_frame = message.header.frame_id or (
            namespace.lstrip("/") + "_odom")
        if odom_frame == "map":
            pose.pose = message.pose.pose
            return pose, twist
        try:
            transform = self.tf_buffer.lookup_transform(
                "map", odom_frame, Time())
        except tf2_ros.TransformException as exc:
            self.get_logger().warn(
                f"{namespace}: TF map->{odom_frame} 不可用，状态未更新: {exc}",
                throttle_duration_sec=2.0)
            return None
        tf_x = transform.transform.translation.x
        tf_y = transform.transform.translation.y
        tf_yaw = _yaw(transform.transform.rotation)
        ekf_x = message.pose.pose.position.x
        ekf_y = message.pose.pose.position.y
        yaw_odom = _yaw(message.pose.pose.orientation)
        yaw = math.atan2(math.sin(tf_yaw + yaw_odom),
                         math.cos(tf_yaw + yaw_odom))
        pose.pose.position.x = (
            tf_x + ekf_x * math.cos(tf_yaw) - ekf_y * math.sin(tf_yaw))
        pose.pose.position.y = (
            tf_y + ekf_x * math.sin(tf_yaw) + ekf_y * math.cos(tf_yaw))
        pose.pose.orientation.z = math.sin(0.5 * yaw)
        pose.pose.orientation.w = math.cos(0.5 * yaw)
        return pose, twist

    def _ready_callback(self, field, message):
        if message.data != self.trial_id:
            return
        values = vars(self.ready).copy()
        values[field] = self._now_sec()
        self.ready = ReadyTimes(**values)

    def _done_callback(self, message):
        if message.data == self.trial_id:
            self.recording_done_trial = message.data

    @staticmethod
    def _string_message(value):
        message = String()
        message.data = value
        return message

    def _publish_event(self, result):
        if result.event == "context":
            self.context_pub.publish(
                self._string_message(format_context(result.context)))
        elif result.event == "start":
            self.start_pub.publish(self._string_message(self.trial_id))
        elif result.event == "stop":
            self.stop_pub.publish(self._string_message(self.trial_id))
        elif result.event == "abort":
            self.abort_pub.publish(self._string_message(
                format_abort(self.trial_id, result.reason)))

    def _report_state_health(self, now):
        timeout = self.core.config.state_timeout
        for name, cache in (("leader", self.leader_cache),
                            ("follower", self.follower_cache)):
            state = cache.state()
            if state is None:
                self.get_logger().warn(
                    f"{name}: 尚未收到状态，等待 {self.state_source} 数据",
                    throttle_duration_sec=2.0)
            elif now - state.received_sec > timeout:
                self.get_logger().warn(
                    f"{name}: 状态过期 {now - state.received_sec:.2f}s"
                    f"（阈值 {timeout:.2f}s）",
                    throttle_duration_sec=1.0)

    def _tick(self):
        now = self._now_sec()
        self._report_state_health(now)
        result = self.core.tick(
            now,
            self.leader_cache.state(),
            self.follower_cache.state(),
            self.ready,
            self.recording_done_trial,
        )
        publish_command(result.leader_cmd, self.leader_cmd_pub)
        publish_command(result.follower_cmd, self.follower_cmd_pub)
        self._publish_event(result)
        if result.phase is not self.last_phase:
            self.get_logger().info(
                f"experiment phase: {self.last_phase.name} -> {result.phase.name}")
            self.last_phase = result.phase
        if result.phase in (Phase.FINISHED, Phase.ABORT):
            self.exit_code = 0 if result.phase is Phase.FINISHED else 1
            self.terminal_ticks += 1
            if self.terminal_ticks >= 3:
                rclpy.shutdown()


def main():
    rclpy.init()
    node = None
    exit_code = 1
    try:
        node = ExperimentTrialCoordinator()
        rclpy.spin(node)
        exit_code = node.exit_code
    except KeyboardInterrupt:
        exit_code = 130
    finally:
        if node is not None:
            publish_repeated_stop(node.leader_cmd_pub, node.follower_cmd_pub)
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    raise SystemExit(exit_code)


if __name__ == "__main__":
    main()
