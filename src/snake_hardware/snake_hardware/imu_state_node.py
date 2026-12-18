#!/usr/bin/env python3
"""Display lift estimates from module gravity without feeding actuator commands."""

import math
import time

import rclpy
from geometry_msgs.msg import TransformStamped
from rclpy.node import Node
from sensor_msgs.msg import JointState
from std_msgs.msg import BoolMultiArray, Float64MultiArray
from tf2_ros import TransformBroadcaster

from .gravity_estimation import (
    axis_rotation, estimate_lift, local_gravity, module_orientation,
    multiply, normalized, read_joints,
)


class ImuStateNode(Node):
    def __init__(self):
        super().__init__('snake_imu_state')
        defaults = {
            'robot_description': '',
            'lift_joint_names': [f'pitch_joint_{i}' for i in range(1, 5)],
            'steer_joint_names': [f'yaw_joint_{i}' for i in range(1, 5)],
            'module_links': ['base_link'] + [f'yaw_link_{i}' for i in range(1, 5)],
            # q_sensor_from_module, wxyz for 0x101..105. Initial mounting
            # assumption: board upside down by 180 degrees about module X.
            'sensor_from_module_wxyz': [0.0, 1.0, 0.0, 0.0] * 5,
            'telemetry_timeout_s': 0.5,
            'filter_time_constant_s': 0.15,
            'min_gravity_projection': 0.15,
            'max_gravity_residual': 0.25,
            'reference_frame': 'world',
            'zero_initial_heading': True,
        }
        for name, default in defaults.items():
            self.declare_parameter(name, default)
        param = lambda name: self.get_parameter(name).value
        self.joints = read_joints(str(param('robot_description')))
        self.lifts = list(param('lift_joint_names'))
        self.steers = list(param('steer_joint_names'))
        self.links = list(param('module_links'))
        if len(self.lifts) != 4 or len(self.steers) != 4 or len(self.links) != 5:
            raise ValueError('Expected five module links and four lift/steer joints')
        for i, (lift_name, steer_name) in enumerate(zip(self.lifts, self.steers)):
            lift, steer = self.joints[lift_name], self.joints[steer_name]
            if (lift.parent != self.links[i] or lift.child != steer.parent or
                    steer.child != self.links[i + 1]):
                raise ValueError(f'Expected module -> lift -> steer -> module at {lift_name}')
        mounting = list(param('sensor_from_module_wxyz'))
        if len(mounting) != 20:
            raise ValueError('sensor_from_module_wxyz needs five wxyz quaternions')
        self.mounts = [normalized(mounting[i:i + 4]) for i in range(0, 20, 4)]
        self.timeout = float(param('telemetry_timeout_s'))
        self.tau = float(param('filter_time_constant_s'))
        self.min_projection = float(param('min_gravity_projection'))
        self.max_residual = float(param('max_gravity_residual'))
        if (not all(math.isfinite(v) for v in
                    (self.timeout, self.tau, self.min_projection, self.max_residual)) or
                self.timeout <= 0 or self.tau < 0 or
                not 0 < self.min_projection <= 1 or not 0 < self.max_residual <= 2):
            raise ValueError('Invalid gravity filter/timeout parameters')
        self.reference_frame = str(param('reference_frame'))
        self.zero_heading = bool(param('zero_initial_heading'))
        self.positions = {name: 0.0 for name in self.joints}
        self.steer_received = set()
        self.valid = [False] * 4
        self.last_estimate = [None] * 4
        self.last_telemetry = None
        self.base_orientation = (1.0, 0.0, 0.0, 0.0)
        self.base_valid = False
        self.heading_offset = None
        self.last_status = None
        self.tf = TransformBroadcaster(self)
        self.states_pub = self.create_publisher(JointState, '/joint_states_hardware', 10)
        self.valid_pub = self.create_publisher(
            BoolMultiArray, '/snake/hardware/lift_estimate_valid', 10)
        self.create_subscription(JointState, '/joint_states_ideal', self.on_commands, 10)
        self.create_subscription(Float64MultiArray, '/snake/hardware/telemetry',
                                 self.on_telemetry, 10)
        self.create_timer(0.05, self.publish)
        self.get_logger().info(
            'Gravity lift estimation enabled; steering uses commanded angles; '
            'base attitude is fixed to module 0x101. Initial display is zero until data arrives.')

    def on_commands(self, msg):
        for name, value in zip(msg.name, msg.position):
            # Lift slider commands must never replace the estimated display.
            if name not in self.joints or name in self.lifts or not math.isfinite(value):
                continue
            joint = self.joints[name]
            self.positions[name] = max(joint.lower, min(joint.upper, value))
            if name in self.steers:
                self.steer_received.add(name)

    def on_telemetry(self, msg):
        if len(msg.data) != 50:
            return
        now = time.monotonic()
        self.last_telemetry = now
        orientations = []
        for i in range(5):
            row = msg.data[i * 10:(i + 1) * 10]
            q = row[6:10]
            if row[1] != 1.0 or not all(math.isfinite(x) and abs(x) <= 16384 for x in q):
                orientations.append(None)
                continue
            try:
                orientations.append(module_orientation(q, self.mounts[i]))
            except ValueError:
                orientations.append(None)
        self.base_valid = orientations[0] is not None
        if self.base_valid:
            q = orientations[0]
            if self.heading_offset is None:
                w, x, y, z = q
                yaw = math.atan2(2 * (w*z + x*y), 1 - 2 * (y*y + z*z))
                self.heading_offset = axis_rotation((0, 0, 1), -yaw if self.zero_heading else 0)
            self.base_orientation = multiply(self.heading_offset, q)
        gravity = [local_gravity(q) if q is not None else None for q in orientations]
        for i, name in enumerate(self.lifts):
            angle = None
            steer_name = self.steers[i]
            if (gravity[i] is not None and gravity[i + 1] is not None and
                    steer_name in self.steer_received):
                angle = estimate_lift(
                    gravity[i], gravity[i + 1], self.positions[steer_name],
                    self.joints[name], self.joints[steer_name],
                    self.min_projection, self.max_residual)
            self.valid[i] = angle is not None
            if angle is None:
                continue
            previous = self.last_estimate[i]
            alpha = (1.0 if previous is None or self.tau == 0 else
                     1.0 - math.exp(-(now - previous) / self.tau))
            self.positions[name] += alpha * (angle - self.positions[name])
            self.last_estimate[i] = now

    def publish(self):
        stale = (self.last_telemetry is None or
                 time.monotonic() - self.last_telemetry > self.timeout)
        valid = [bool(v and not stale) for v in self.valid]
        status = (bool(self.base_valid and not stale), *valid)
        if status != self.last_status:
            self.get_logger().info(
                f'IMU estimate valid: base={status[0]}, lifts={valid}; '
                'invalid estimates hold their last value (initially zero)')
            self.last_status = status
        self.valid_pub.publish(BoolMultiArray(data=valid))
        stamp = self.get_clock().now().to_msg()
        state = JointState()
        state.header.stamp = stamp
        state.name = list(self.positions)
        state.position = list(self.positions.values())
        self.states_pub.publish(state)
        # Keep RViz connected during dropouts; status above marks held data.
        transform = TransformStamped()
        transform.header.stamp = stamp
        transform.header.frame_id = self.reference_frame
        transform.child_frame_id = self.links[0]
        q = self.base_orientation
        transform.transform.rotation.w = q[0]
        transform.transform.rotation.x = q[1]
        transform.transform.rotation.y = q[2]
        transform.transform.rotation.z = q[3]
        self.tf.sendTransform(transform)


def main(args=None):
    rclpy.init(args=args)
    node = ImuStateNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()
