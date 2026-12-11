#!/usr/bin/env python3
"""Delay-aware closed-loop circular trajectory generator for a Leader robot.

The node holds a fixed map-frame heading while tracking a circular position
reference from EKF/odometry feedback.  It predicts the translational state over
the configured command dead time and first-order velocity-response horizon.
"""

from __future__ import annotations

from collections import deque
import math
from typing import Deque, Iterable, Tuple

import numpy as np
import rclpy
from geometry_msgs.msg import Twist
from geometry_msgs.msg import PoseStamped, TwistStamped
from nav_msgs.msg import Odometry
from rclpy.clock import Clock, ClockType
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from std_msgs.msg import String
import tf2_ros

from experiment_sync import ExperimentGate, event_qos, parse_abort


def wrap_angle(angle: float) -> float:
    """Wrap an angle to [-pi, pi]."""
    return math.atan2(math.sin(angle), math.cos(angle))


def yaw_from_quaternion(x: float, y: float, z: float, w: float) -> float:
    """Return planar yaw from a quaternion."""
    return math.atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z))


def body_to_map(vector: np.ndarray, yaw: float) -> np.ndarray:
    c = math.cos(yaw)
    s = math.sin(yaw)
    return np.array([c * vector[0] - s * vector[1],
                     s * vector[0] + c * vector[1]])


def map_to_body(vector: np.ndarray, yaw: float) -> np.ndarray:
    c = math.cos(yaw)
    s = math.sin(yaw)
    return np.array([c * vector[0] + s * vector[1],
                     -s * vector[0] + c * vector[1]])


def odom_state_to_map(
    position_odom: np.ndarray,
    yaw_odom: float,
    velocity_body: np.ndarray,
    map_translation: np.ndarray,
    map_to_odom_yaw: float,
) -> Tuple[np.ndarray, np.ndarray, float]:
    """Transform a planar odometry pose and body twist into the map frame."""
    position_map = map_translation + body_to_map(
        position_odom, map_to_odom_yaw)
    yaw_map = wrap_angle(map_to_odom_yaw + yaw_odom)
    velocity_map = body_to_map(velocity_body, yaw_map)
    return position_map, velocity_map, yaw_map


def circle_reference(
    p0: np.ndarray,
    radius: float,
    speed: float,
    omega: float,
    elapsed: float,
    start_side: str = 'top',
    phase_offset: float = 0.0,
) -> Tuple[np.ndarray, np.ndarray]:
    """Return a circle reference with p0 at the selected vertical endpoint."""
    if start_side not in ('top', 'bottom'):
        raise ValueError("start_side must be 'top' or 'bottom'")

    initial_phase = math.pi / 2.0 if start_side == 'top' else 3.0 * math.pi / 2.0
    phase = initial_phase + phase_offset + omega * elapsed
    center = p0 - radius * np.array([
        math.cos(initial_phase), math.sin(initial_phase)])
    position = center + radius * np.array([math.cos(phase), math.sin(phase)])
    direction_sign = 1.0 if omega >= 0.0 else -1.0
    velocity = direction_sign * speed * np.array([
        -math.sin(phase), math.cos(phase)])
    return position, velocity


def reference_heading(
    heading_mode: str,
    fixed_heading: float,
    reference_velocity: np.ndarray,
) -> float:
    """Return fixed yaw or the forward tangent yaw of a circle reference."""
    if heading_mode == 'tangent':
        return math.atan2(reference_velocity[1], reference_velocity[0])
    return fixed_heading


def artstein_integral(
    command_history: Iterable[np.ndarray],
    dt: float,
    td: float,
    tau_v: float,
) -> np.ndarray:
    """Right-endpoint approximation of the 2-D first-order Artstein integral."""
    if td <= 0.0:
        return np.zeros(4)

    integral = np.zeros(4)
    segments = max(1, math.ceil(td / dt))
    for index, command in enumerate(command_history):
        if index >= segments:
            break
        weight = dt if index < segments - 1 else td - (segments - 1) * dt
        if weight <= 0.0:
            continue
        q = index * dt - td
        decay = math.exp(-q / tau_v)
        integral[0:2] += (1.0 - decay) * command * weight
        integral[2:4] += (decay / tau_v) * command * weight
    return integral


def predict_delayed_state(
    position: np.ndarray,
    velocity_map: np.ndarray,
    command_history: Iterable[np.ndarray],
    dt: float,
    td: float,
    tau_v: float,
) -> Tuple[np.ndarray, np.ndarray]:
    """Predict map-frame state at t + td + tau_v using final command history."""
    history = list(command_history)
    last_command = history[0] if history else np.zeros(2)
    z = np.r_[position, velocity_map] + artstein_integral(
        history, dt, td, tau_v)

    dead_time_decay = math.exp(-td / tau_v)
    delayed_velocity = dead_time_decay * z[2:4]
    delayed_position = z[0:2] + tau_v * (1.0 - dead_time_decay) * z[2:4]

    response_decay = math.exp(-1.0)
    predicted_velocity = last_command + response_decay * (
        delayed_velocity - last_command)
    predicted_position = delayed_position + last_command * tau_v + tau_v * (
        1.0 - response_decay) * (delayed_velocity - last_command)
    return predicted_position, predicted_velocity


def limit_norm(vector: np.ndarray, maximum: float) -> np.ndarray:
    norm = float(np.linalg.norm(vector))
    if norm <= maximum or norm <= 1e-12:
        return vector.copy()
    return vector * (maximum / norm)


def limit_delta(
    command: np.ndarray,
    previous: np.ndarray,
    max_rate: float,
    dt: float,
) -> np.ndarray:
    delta = command - previous
    maximum = max_rate * dt
    delta_norm = float(np.linalg.norm(delta))
    if delta_norm > maximum and delta_norm > 1e-12:
        delta *= maximum / delta_norm
    return previous + delta


class LeaderCircleClosedLoop(Node):
    def __init__(self) -> None:
        super().__init__('leader_circle_closed_loop_map')

        self.declare_parameter('radius', 2.0)
        self.declare_parameter('speed', 0.2)
        self.declare_parameter('heading', 0.0)
        self.declare_parameter('heading_mode', 'fixed')
        self.declare_parameter('direction', 'ccw')
        self.declare_parameter('start_side', 'top')
        self.declare_parameter('rate', 20.0)
        self.declare_parameter('odom_topic', 'odometry/filtered')
        self.declare_parameter('sim_odom_topic', 'odom')
        self.declare_parameter('state_source', 'odom_tf')
        self.declare_parameter('mocap_pose_topic', 'mocap/pose')
        self.declare_parameter('mocap_twist_topic', 'mocap/twist')
        self.declare_parameter('mocap_state_timeout', 0.10)
        self.declare_parameter('map_frame', 'map')
        self.declare_parameter('Td', 0.22)
        self.declare_parameter('tau_v', 0.43)
        self.declare_parameter('kp', 0.8)
        self.declare_parameter('kv', 0.2)
        self.declare_parameter('k_yaw', 1.5)
        self.declare_parameter('max_linear_vel', 0.4)
        self.declare_parameter('max_linear_accel', 0.25)
        self.declare_parameter('max_angular_vel', 0.8)
        self.declare_parameter('max_angular_accel', 1.0)
        self.declare_parameter('wait_for_experiment_start', False)
        self.declare_parameter('trial_id', 'trial_01')
        self.declare_parameter('experiment_start_topic', '/experiment/start')
        self.declare_parameter('experiment_stop_topic', '/experiment/stop')
        self.declare_parameter('experiment_abort_topic', '/experiment/abort')
        self.declare_parameter('experiment_ready_topic', '/experiment/leader_ready')
        self.declare_parameter('ready_rate', 2.0)

        self.radius = float(self.get_parameter('radius').value)
        self.speed = float(self.get_parameter('speed').value)
        self.heading = math.radians(float(self.get_parameter('heading').value))
        self.heading_mode = str(self.get_parameter('heading_mode').value)
        self.direction = str(self.get_parameter('direction').value)
        self.start_side = str(self.get_parameter('start_side').value)
        self.rate = float(self.get_parameter('rate').value)
        self.map_frame = str(self.get_parameter('map_frame').value)
        self.state_source = str(self.get_parameter('state_source').value)
        self.mocap_state_timeout = float(
            self.get_parameter('mocap_state_timeout').value)
        self.td = float(self.get_parameter('Td').value)
        self.tau_v = float(self.get_parameter('tau_v').value)
        self.kp = float(self.get_parameter('kp').value)
        self.kv = float(self.get_parameter('kv').value)
        self.k_yaw = float(self.get_parameter('k_yaw').value)
        self.max_linear_vel = float(self.get_parameter('max_linear_vel').value)
        self.max_linear_accel = float(
            self.get_parameter('max_linear_accel').value)
        self.max_angular_vel = float(
            self.get_parameter('max_angular_vel').value)
        self.max_angular_accel = float(
            self.get_parameter('max_angular_accel').value)
        self.wait_for_experiment_start = bool(
            self.get_parameter('wait_for_experiment_start').value)
        self.trial_id = str(self.get_parameter('trial_id').value)
        self.ready_rate = float(self.get_parameter('ready_rate').value)
        self.experiment_gate = ExperimentGate(
            self.wait_for_experiment_start, self.trial_id)

        if self.radius <= 0.0 or self.speed < 0.0 or self.rate <= 0.0:
            raise ValueError('radius and rate must be positive; speed must be non-negative')
        if self.td < 0.0 or self.tau_v <= 0.0:
            raise ValueError('Td must be non-negative and tau_v must be positive')
        if self.start_side not in ('top', 'bottom'):
            raise ValueError("start_side must be 'top' or 'bottom'")
        if self.state_source == 'ekf_tf':
            self.state_source = 'odom_tf'  # alias: ekf_tf 与 odom_tf 等价
        if self.state_source not in ('odom_tf', 'mocap', 'sim_odom'):
            raise ValueError(
                "state_source must be 'odom_tf' (or 'ekf_tf'), 'mocap', or 'sim_odom'")
        if self.heading_mode not in ('fixed', 'tangent'):
            raise ValueError("heading_mode must be 'fixed' or 'tangent'")
        if self.mocap_state_timeout <= 0.0:
            raise ValueError('mocap_state_timeout must be positive')
        if self.ready_rate <= 0.0:
            raise ValueError('ready_rate must be positive')

        direction_sign = 1.0 if self.direction == 'ccw' else -1.0
        if self.direction not in ('ccw', 'cw'):
            self.get_logger().warn(
                f'unknown direction {self.direction!r}; using cw')
        self.omega_ref = direction_sign * self.speed / self.radius
        self.dt = 1.0 / self.rate
        history_length = max(1, math.ceil(self.td / self.dt)) + 2
        self.command_history: Deque[np.ndarray] = deque(maxlen=history_length)

        self.position: np.ndarray | None = None
        self.velocity_map: np.ndarray | None = None
        self.yaw: float | None = None
        self.p0: np.ndarray | None = None
        self.start_time: float | None = None
        self.frame_id = ''
        self.localization_valid = False
        self.tf_warning_emitted = False
        self.mocap_pose_time: float | None = None
        self.mocap_twist_time: float | None = None
        self.last_command_map = np.zeros(2)
        self.last_omega_command = 0.0
        self.last_ready_time = 0.0
        self.stale_since: float | None = None
        self.last_timer_sec: float | None = None
        self.last_slip_warn = 0.0
        self.last_zero_warn = 0.0
        self.last_status_log = 0.0
        self.stall_since: float | None = None
        self.last_stall_warn = 0.0
        self.pose_track: Deque[Tuple[float, np.ndarray]] = deque(maxlen=400)

        self.publisher = self.create_publisher(Twist, 'cmd_vel', 10)
        if self.state_source == 'odom_tf':
            self.tf_buffer = tf2_ros.Buffer()
            self.tf_listener = tf2_ros.TransformListener(self.tf_buffer, self)
            odom_topic = str(self.get_parameter('odom_topic').value)
            self.subscription = self.create_subscription(
                Odometry, odom_topic, self.odom_callback, 10)
        elif self.state_source == 'sim_odom':
            # Gazebo 原生 odom：pose 直接当 map，不查 TF；twist 按 body 系。
            self.tf_buffer = None
            self.tf_listener = None
            odom_topic = str(self.get_parameter('sim_odom_topic').value)
            self.subscription = self.create_subscription(
                Odometry, odom_topic, self.sim_odom_callback,
                qos_profile_sensor_data)
        else:
            self.tf_buffer = None
            self.tf_listener = None
            pose_topic = str(self.get_parameter('mocap_pose_topic').value)
            twist_topic = str(self.get_parameter('mocap_twist_topic').value)
            self.mocap_pose_subscription = self.create_subscription(
                PoseStamped, pose_topic, self.mocap_pose_callback,
                qos_profile_sensor_data)
            self.mocap_twist_subscription = self.create_subscription(
                TwistStamped, twist_topic, self.mocap_twist_callback,
                qos_profile_sensor_data)
        if self.wait_for_experiment_start:
            qos = event_qos()
            self.ready_publisher = self.create_publisher(
                String, str(self.get_parameter('experiment_ready_topic').value), qos)
            self.start_subscription = self.create_subscription(
                String, str(self.get_parameter('experiment_start_topic').value),
                self.handle_experiment_start, qos)
            self.stop_subscription = self.create_subscription(
                String, str(self.get_parameter('experiment_stop_topic').value),
                self.handle_experiment_stop, qos)
            self.abort_subscription = self.create_subscription(
                String, str(self.get_parameter('experiment_abort_topic').value),
                self.handle_experiment_abort, qos)
        else:
            self.ready_publisher = None
        # 控制循环使用单调时钟：本机（WSL2）墙钟会被 NTP 周期性回拨，
        # rclpy 默认的 ROS 时钟定时器会因此停摆约 1 s，导致 cmd_vel 断流、
        # leader 掉速；同时 elapsed 用墙钟会倒退，圆周参考点会往回跳。
        self.control_clock = Clock(clock_type=ClockType.STEADY_TIME)
        self.timer = self.create_timer(
            self.dt, self.timer_callback, clock=self.control_clock)

        self.get_logger().info(
            'closed-loop circle: '
            f'R={self.radius:.2f} m v={self.speed:.2f} m/s '
            f'omega={self.omega_ref:.3f} rad/s heading='
            f'{math.degrees(self.heading):.1f} deg ({self.heading_mode}) '
            f'start_side={self.start_side} '
            f'map_frame={self.map_frame} state_source={self.state_source} '
            f'Td={self.td:.2f} s tau_v={self.tau_v:.2f} s')

    def now_seconds(self) -> float:
        """控制循环内部计时（单调时钟，不受 NTP 回拨影响）。"""
        return self.control_clock.now().nanoseconds * 1e-9

    def odom_callback(self, message: Odometry) -> None:
        orientation = message.pose.pose.orientation
        yaw_odom = yaw_from_quaternion(
            orientation.x, orientation.y, orientation.z, orientation.w)
        body_velocity = np.array([
            message.twist.twist.linear.x,
            message.twist.twist.linear.y,
        ])
        position_odom = np.array([
            message.pose.pose.position.x,
            message.pose.pose.position.y,
        ])
        odom_frame = message.header.frame_id

        try:
            if odom_frame == self.map_frame:
                map_translation = np.zeros(2)
                map_to_odom_yaw = 0.0
            else:
                transform = self.tf_buffer.lookup_transform(
                    self.map_frame, odom_frame, rclpy.time.Time())
                translation = transform.transform.translation
                rotation = transform.transform.rotation
                map_translation = np.array([translation.x, translation.y])
                map_to_odom_yaw = yaw_from_quaternion(
                    rotation.x, rotation.y, rotation.z, rotation.w)
        except tf2_ros.TransformException as error:
            self.localization_valid = False
            if not self.tf_warning_emitted:
                self.get_logger().warn(
                    f'waiting for {self.map_frame} -> {odom_frame} TF: {error}')
                self.tf_warning_emitted = True
            return

        position, velocity_map, yaw = odom_state_to_map(
            position_odom, yaw_odom, body_velocity, map_translation,
            map_to_odom_yaw)
        self.accept_state(position, velocity_map, yaw)
        self.localization_valid = True
        self.tf_warning_emitted = False

    def sim_odom_callback(self, message: Odometry) -> None:
        """Gazebo 原生 odom：pose 直接当 map 坐标，body 系 twist 转到 map 速度。"""
        position = np.array([
            message.pose.pose.position.x, message.pose.pose.position.y])
        yaw = yaw_from_quaternion(
            message.pose.pose.orientation.x, message.pose.pose.orientation.y,
            message.pose.pose.orientation.z, message.pose.pose.orientation.w)
        body_velocity = np.array([
            message.twist.twist.linear.x, message.twist.twist.linear.y])
        velocity_map = body_to_map(body_velocity, yaw)
        self.accept_state(position, velocity_map, yaw)
        self.localization_valid = True

    def mocap_pose_callback(self, message: PoseStamped) -> None:
        if message.header.frame_id != self.map_frame:
            self.get_logger().error(
                f'mocap pose frame {message.header.frame_id!r} is not '
                f'{self.map_frame!r}')
            self.localization_valid = False
            return
        position = np.array([message.pose.position.x, message.pose.position.y])
        yaw = yaw_from_quaternion(
            message.pose.orientation.x, message.pose.orientation.y,
            message.pose.orientation.z, message.pose.orientation.w)
        self.position = position
        self.yaw = yaw
        self.mocap_pose_time = self.now_seconds()
        self.pose_track.append((self.mocap_pose_time, position.copy()))
        while (len(self.pose_track) > 2
               and self.mocap_pose_time - self.pose_track[0][0] > 2.0):
            self.pose_track.popleft()
        self.initialize_if_ready()

    def mocap_twist_callback(self, message: TwistStamped) -> None:
        if message.header.frame_id != self.map_frame:
            self.get_logger().error(
                f'mocap twist frame {message.header.frame_id!r} is not '
                f'{self.map_frame!r}')
            self.localization_valid = False
            return
        self.velocity_map = np.array([
            message.twist.linear.x, message.twist.linear.y])
        self.mocap_twist_time = self.now_seconds()
        self.initialize_if_ready()

    def accept_state(self, position: np.ndarray, velocity_map: np.ndarray,
                     yaw: float) -> None:
        self.position = position
        self.velocity_map = velocity_map
        self.yaw = yaw
        self.initialize_if_ready()

    def initialize_if_ready(self) -> None:
        if self.position is None or self.velocity_map is None or self.yaw is None:
            return
        self.localization_valid = True

        if self.p0 is None:
            self.p0 = self.position.copy()
            self.start_time = self.now_seconds()
            self.frame_id = self.map_frame
            self.command_history.extend(
                [self.velocity_map.copy()] * self.command_history.maxlen)
            self.last_command_map = self.velocity_map.copy()
            self.get_logger().info(
                f'map reference initialized in frame {self.frame_id!r} at '
                f'({self.p0[0]:.3f}, {self.p0[1]:.3f})')

    def publish_zero(self) -> None:
        self.publisher.publish(Twist())

    def reset_for_experiment_start(self) -> None:
        self.p0 = self.position.copy()
        self.start_time = self.now_seconds()
        self.command_history.clear()
        self.command_history.extend(
            np.zeros(2) for _ in range(self.command_history.maxlen))
        self.last_command_map = np.zeros(2)
        self.last_omega_command = 0.0

    def experiment_state_fresh(self, now: float) -> bool:
        if (self.position is None or self.velocity_map is None or
                self.yaw is None or not self.localization_valid):
            return False
        if self.state_source != 'mocap':
            return True
        return (
            self.mocap_pose_time is not None and
            self.mocap_twist_time is not None and
            now - self.mocap_pose_time <= self.mocap_state_timeout and
            now - self.mocap_twist_time <= self.mocap_state_timeout)

    def publish_ready_if_fresh(self, now: float) -> None:
        if (self.ready_publisher is None or
                not self.experiment_state_fresh(now) or
                now - self.last_ready_time < 1.0 / self.ready_rate):
            return
        message = String()
        message.data = self.trial_id
        self.ready_publisher.publish(message)
        self.last_ready_time = now

    def handle_experiment_start(self, message: String) -> None:
        if self.experiment_gate.accept_start(message.data):
            self.reset_for_experiment_start()

    def handle_experiment_stop(self, message: String) -> None:
        if self.experiment_gate.accept_stop(message.data):
            self.publish_zero()

    def handle_experiment_abort(self, message: String) -> None:
        if self.experiment_gate.accept_abort(message.data):
            _, reason = parse_abort(message.data)
            self.get_logger().error(f'experiment aborted: {reason}')
            self.publish_zero()

    def mocap_stale_reason(self, now: float) -> str:
        """返回动捕状态过期原因，空字符串表示 pose/twist 均新鲜。"""
        if self.state_source != 'mocap':
            return ''
        pose_age = (
            None if self.mocap_pose_time is None
            else now - self.mocap_pose_time)
        twist_age = (
            None if self.mocap_twist_time is None
            else now - self.mocap_twist_time)
        stale_pose = pose_age is None or pose_age > self.mocap_state_timeout
        stale_twist = (
            twist_age is None or twist_age > self.mocap_state_timeout)
        if not (stale_pose or stale_twist):
            if self.stale_since is not None:
                self.get_logger().info(
                    'mocap state recovered after '
                    f'{now - self.stale_since:.3f} s of zero cmd_vel')
                self.stale_since = None
            return ''
        if self.stale_since is None:
            self.stale_since = now
        pose_text = 'never' if pose_age is None else f'{pose_age * 1e3:.0f} ms'
        twist_text = (
            'never' if twist_age is None else f'{twist_age * 1e3:.0f} ms')
        return (
            f'mocap stale pose={pose_text} twist={twist_text} '
            f'limit={self.mocap_state_timeout * 1e3:.0f} ms')

    def pose_speed_over_window(self, window: float = 0.3) -> float | None:
        """用动捕位姿差分估计真实速度，避免 twist 单路抖动造成误判。"""
        if len(self.pose_track) < 2:
            return None
        latest_time, latest_position = self.pose_track[-1]
        for sample_time, sample_position in reversed(self.pose_track):
            span = latest_time - sample_time
            if span >= window:
                return float(
                    np.linalg.norm(latest_position - sample_position) / span)
        return None

    def timer_callback(self) -> None:
        now = self.now_seconds()
        if not self.experiment_gate.running:
            self.publish_ready_if_fresh(now)
            return
        if self.last_timer_sec is not None:
            loop_gap = now - self.last_timer_sec
            if loop_gap > 3.0 * self.dt and now - self.last_slip_warn >= 1.0:
                self.last_slip_warn = now
                self.get_logger().warn(
                    f'control loop slipped: {loop_gap * 1e3:.0f} ms gap '
                    f'(nominal {self.dt * 1e3:.0f} ms)')
        self.last_timer_sec = now
        stale_reason = self.mocap_stale_reason(now)
        if stale_reason:
            self.localization_valid = False
        missing = []
        if self.position is None:
            missing.append('pose')
        if self.velocity_map is None:
            missing.append('twist')
        if self.yaw is None:
            missing.append('yaw')
        if self.p0 is None or self.start_time is None:
            missing.append('reference')
        if not self.localization_valid and not stale_reason:
            missing.append('localization_invalid')
        if stale_reason:
            missing.append(stale_reason)
        if missing:
            if now - self.last_zero_warn >= 1.0:
                self.last_zero_warn = now
                self.get_logger().warn(
                    'publishing zero cmd_vel: ' + ', '.join(missing))
            self.publish_zero()
            return

        elapsed = max(0.0, now - self.start_time)
        predicted_position, predicted_velocity = predict_delayed_state(
            self.position, self.velocity_map, self.command_history, self.dt,
            self.td, self.tau_v)
        lookahead = self.td + self.tau_v
        reference_position, reference_velocity = circle_reference(
            self.p0, self.radius, self.speed, self.omega_ref,
            elapsed + lookahead, self.start_side,
            phase_offset=-self.omega_ref * lookahead)

        map_command = reference_velocity - self.kp * (
            predicted_position - reference_position) - self.kv * (
            predicted_velocity - reference_velocity)
        map_command = limit_norm(map_command, self.max_linear_vel)
        map_command = limit_delta(
            map_command, self.last_command_map, self.max_linear_accel,
            self.dt)
        map_command = limit_norm(map_command, self.max_linear_vel)

        desired_heading = reference_heading(
            self.heading_mode, self.heading, reference_velocity)
        yaw_error = wrap_angle(desired_heading - self.yaw)
        omega_command = max(
            -self.max_angular_vel,
            min(self.max_angular_vel, self.k_yaw * yaw_error))
        max_omega_delta = self.max_angular_accel * self.dt
        omega_command = max(
            self.last_omega_command - max_omega_delta,
            min(self.last_omega_command + max_omega_delta, omega_command))

        body_command = map_to_body(map_command, self.yaw)
        message = Twist()
        message.linear.x = float(body_command[0])
        message.linear.y = float(body_command[1])
        message.angular.z = float(omega_command)
        self.publisher.publish(message)

        final_map_command = body_to_map(body_command, self.yaw)
        self.last_command_map = final_map_command
        self.last_omega_command = omega_command
        self.command_history.appendleft(final_map_command.copy())

        pose_speed = self.pose_speed_over_window()
        twist_speed = math.hypot(
            self.velocity_map[0], self.velocity_map[1])
        pose_text = 'n/a' if pose_speed is None else f'{pose_speed:.3f}'

        if now - self.last_status_log >= 5.0:
            self.last_status_log = now
            pose_age = (
                'n/a' if self.mocap_pose_time is None
                else f'{(now - self.mocap_pose_time) * 1e3:.0f} ms')
            twist_age = (
                'n/a' if self.mocap_twist_time is None
                else f'{(now - self.mocap_twist_time) * 1e3:.0f} ms')
            self.get_logger().info(
                'cmd health: cmd=(%+.3f,%+.3f) omega=%+.3f '
                '|v|=%.3f m/s pose_v=%s m/s twist_v=%.3f m/s '
                'pose_age=%s twist_age=%s'
                % (
                    message.linear.x, message.linear.y,
                    message.angular.z, math.hypot(*body_command),
                    pose_text, twist_speed, pose_age, twist_age))

        # 指令明显非零但车没动：摩擦/驱动/串口/急停等底盘侧问题。
        # 用位姿差分判断"是不是真的没动"，避免 twist 单路抖动造成误报。
        cmd_speed = math.hypot(body_command[0], body_command[1])
        motion_speed = twist_speed if pose_speed is None else pose_speed
        if cmd_speed >= 0.08 and motion_speed <= 0.02:
            if self.stall_since is None:
                self.stall_since = now
            elif (now - self.stall_since >= 1.0
                  and now - self.last_stall_warn >= 1.0):
                self.last_stall_warn = now
                self.get_logger().warn(
                    f'cmd {cmd_speed:.3f} m/s but pose_v={pose_text} '
                    f'twist_v={twist_speed:.3f} m/s for '
                    f'{now - self.stall_since:.2f} s at '
                    f'({self.position[0]:+.3f},{self.position[1]:+.3f}) '
                    '-> robot not following command '
                    '(friction/driver/serial/estop?)')
        elif self.stall_since is not None:
            if motion_speed > 0.02 and now - self.stall_since >= 0.3:
                self.get_logger().info(
                    'robot motion restored after '
                    f'{now - self.stall_since:.2f} s '
                    f'(pose_v={motion_speed:.3f} m/s at '
                    f'({self.position[0]:+.3f},{self.position[1]:+.3f}))')
            self.stall_since = None


def main(args=None) -> None:
    rclpy.init(args=args)
    node = LeaderCircleClosedLoop()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if rclpy.ok():
            node.publish_zero()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
