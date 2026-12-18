#!/usr/bin/env python3
"""Bridge named ROS JointState commands and telemetry to CAN2Ethernet UDP."""

import math
import socket
import struct
import time

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import TransformStamped
from sensor_msgs.msg import JointState
from std_msgs.msg import Bool, Float64, Float64MultiArray
from tf2_ros import TransformBroadcaster


MODULES = 5
STS_MAX_TRAVEL_DEG = 90.0
# C2E transmits the five module CAN frames sequentially after each UDP update.
# Coalesce the many per-joint ROS updates so a new packet cannot continually
# restart that five-module sequence before it reaches the tail module.
CONTROL_PACKET_PERIOD_S = 0.02
# The firmware expects raw STS3215 single-turn counts: 0..4095, center 2048.
TAIL_STS_COUNT = 2048
LIFTS = ('lift_base', 'lift1', 'lift3', 'lift4')
STEERS = ('steer_base', 'steer1', 'steer3', 'steer4')
WHEELS = (
    ('wheel_left_base', 'wheel_right_base'),
    ('wheel_left1', 'wheel_right1'),
    ('wheel_left3', 'wheel_right3'),
    ('wheel_left4', 'wheel_right4'),
    ('wheel_left_end', 'wheel_right_end'),
)


def encode_control(records):
    """Encode five (enable, pwm_deg, sts_count, direction, duty) records."""
    packet = bytearray((0x04,))
    for enabled, pwm_deg, sts, direction, duty in records:
        packet.extend(struct.pack('<BHHBB', enabled, pwm_deg, sts, direction, duty))
    return bytes(packet)


def decode_telemetry(packet):
    """Return five records of (flags, cells mV x3, pack mV, quaternion Q14)."""
    if len(packet) != 86 or packet[0] != 0x03:
        return None
    out = []
    for i in range(MODULES):
        off = 1 + i * 17
        flags = packet[off]
        if flags & ~3:
            return None
        cells = struct.unpack_from('<hhhH', packet, off + 1)
        quat = struct.unpack_from('<4h', packet, off + 9)
        if not flags & 1 and any(packet[off + 1:off + 9]):
            return None
        if not flags & 2 and any(packet[off + 9:off + 17]):
            return None
        out.append((flags, cells, quat))
    return out


class Can2EthernetNode(Node):
    def __init__(self):
        super().__init__('can2ethernet_node')
        self.declare_parameter('board_ip', '192.168.1.107')
        self.declare_parameter('board_port', 5000)
        self.declare_parameter('local_port', 5001)
        self.declare_parameter('jsp_topic', '/joint_states_ideal')
        self.declare_parameter('steering_source', 'ik')
        self.declare_parameter('lift_joint_names', list(LIFTS))
        self.declare_parameter('steer_joint_names', list(STEERS))
        self.declare_parameter('extra_servo_topic', '/snake/hardware/extra_servos')
        self.declare_parameter('telemetry_topic', '/snake/hardware/telemetry')
        self.declare_parameter('enable', False)
        self.declare_parameter('max_wheel_rad_s', 20.0)
        self.declare_parameter('lift_zero_deg', [135.0] * 4)
        self.declare_parameter('lift_sign', [1.0, -1.0, 1.0, -1.0])
        self.declare_parameter('steer_zero_count', [2048.0] * 4)
        self.declare_parameter('steer_sign', [1.0] * 4)
        self.declare_parameter('dc_forward_direction', [0, 1, 1, 1, 1])

        self.board = (str(self.get_parameter('board_ip').value),
                      int(self.get_parameter('board_port').value))
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        self.sock.bind(('0.0.0.0', int(self.get_parameter('local_port').value)))
        self.sock.setblocking(False)
        self.records = [[0, 90, 2048, 0, 0] for _ in range(MODULES)]
        self.lift_joints = list(self.get_parameter('lift_joint_names').value)
        self.steer_joints = list(self.get_parameter('steer_joint_names').value)
        # The fifth module is the tail: it has DC drive only and no steering.
        self.records[4][2] = TAIL_STS_COUNT
        self.enabled = bool(self.get_parameter('enable').value)
        self.control_dirty = False
        self.last_control_send = 0.0
        self.manual_steering = False
        self.last_registration = 0.0
        self.jsp_sub = self.create_subscription(
            JointState, str(self.get_parameter('jsp_topic').value), self.on_jsp_state, 10)
        self.enable_sub = self.create_subscription(
            Bool, '/snake/hardware/enable', self.on_enable, 10)
        self.manual_mode_sub = self.create_subscription(
            Bool, '/snake/hardware/manual_steering_mode', self.on_manual_mode, 10)
        self.manual_steer_sub = self.create_subscription(
            Float64MultiArray, '/snake/hardware/manual_steer_angles',
            self.on_manual_steering, 10)
        self.command_subs = []
        for name in self.steer_joints:
            self.command_subs.append(self.create_subscription(
                Float64, f'/model/snake/joint/{name}/cmd_pos',
                lambda msg, joint=name: self.on_joint_command(joint, msg.data), 10))
        for pair in WHEELS:
            for name in pair:
                self.command_subs.append(self.create_subscription(
                    Float64, f'/model/snake/joint/{name}/cmd_vel',
                    lambda msg, joint=name: self.on_wheel_command(joint, msg.data), 10))
        self.servo_sub = self.create_subscription(
            Float64MultiArray, str(self.get_parameter('extra_servo_topic').value),
            self.on_extra_servos, 10)
        self.telemetry_pub = self.create_publisher(
            Float64MultiArray, str(self.get_parameter('telemetry_topic').value), 10)
        self.joint_state_pub = self.create_publisher(JointState, '/joint_states_ideal', 10)
        self.tf_broadcaster = TransformBroadcaster(self)
        self.declare_parameter('attitude_reference_frame', 'world')
        self.declare_parameter('publish_base_tf', True)
        # -1 selects the first module reporting a valid quaternion.
        self.declare_parameter('attitude_module_index', -1)
        self.telemetry_status_logged = False
        self.attitude_source_logged = False
        self.timer = self.create_timer(0.01, self.poll_udp)
        self.sock.sendto(b'C2E_VIEW', self.board)
        self.get_logger().info(f'CAN2Ethernet UDP {self.board[0]}:{self.board[1]}')

    @staticmethod
    def positions(msg):
        return {n: p for n, p in zip(msg.name, msg.position) if math.isfinite(p)}

    def on_jsp_state(self, msg):
        p = self.positions(msg)
        zeros = list(self.get_parameter('lift_zero_deg').value)
        lift_signs = list(self.get_parameter('lift_sign').value)
        steer_zeros = list(self.get_parameter('steer_zero_count').value)
        steer_signs = list(self.get_parameter('steer_sign').value)
        for i, name in enumerate(self.lift_joints):
            if name in p:
                deg = zeros[i] + lift_signs[i] * math.degrees(p[name])
                self.records[i][1] = max(0, min(270, round(deg)))
        if str(self.get_parameter('steering_source').value).lower() == 'jsp':
            for i, name in enumerate(self.steer_joints):
                if name not in p:
                    continue
                self.set_steering(i, p[name], steer_zeros, steer_signs)
        self.control_dirty = True

    def set_steering(self, index, angle_rad, zeros=None, signs=None):
        zeros = zeros or list(self.get_parameter('steer_zero_count').value)
        signs = signs or list(self.get_parameter('steer_sign').value)
        angle_deg = max(-STS_MAX_TRAVEL_DEG,
                        min(STS_MAX_TRAVEL_DEG, math.degrees(angle_rad)))
        count = zeros[index] + signs[index] * angle_deg * 4095.0 / 360.0
        self.records[index][2] = max(0, min(4095, round(count)))

    def on_joint_command(self, name, angle):
        if (self.manual_steering or
                str(self.get_parameter('steering_source').value).lower() != 'ik'):
            return
        i = self.steer_joints.index(name)
        self.set_steering(i, angle)
        self.publish_steering_state(name, angle)
        self.control_dirty = True

    def on_manual_mode(self, msg):
        self.manual_steering = bool(msg.data)

    def on_manual_steering(self, msg):
        if not self.manual_steering:
            return
        if len(msg.data) != len(self.steer_joints) or not all(
                math.isfinite(x) for x in msg.data):
            self.get_logger().warning(
                'manual steering expects four finite angles in radians')
            return
        for index, angle_rad in enumerate(msg.data):
            self.set_steering(index, angle_rad)
            self.publish_steering_state(self.steer_joints[index], angle_rad)
        self.control_dirty = True

    def publish_steering_state(self, name, angle_rad):
        state = JointState()
        state.header.stamp = self.get_clock().now().to_msg()
        state.name = [name]
        state.position = [angle_rad]
        self.joint_state_pub.publish(state)

    def on_wheel_command(self, name, speed):
        pair_index = next(i for i, pair in enumerate(WHEELS) if name in pair)
        pair = WHEELS[pair_index]
        # Controller publishes mirrored wheel velocities; averaging removes the
        # model's left/right sign convention and preserves forward/reverse.
        self.wheel_speeds = getattr(self, 'wheel_speeds', [0.0] * MODULES)
        previous = getattr(self, 'wheel_pair_values', [{} for _ in range(MODULES)])
        previous[pair_index][name] = speed * (-1.0 if 'right' in name else 1.0)
        self.wheel_pair_values = previous
        values = list(previous[pair_index].values())
        mean_speed = sum(values) / len(values)
        self.wheel_speeds[pair_index] = mean_speed
        dirs = list(self.get_parameter('dc_forward_direction').value)
        max_speed = max(1e-6, float(self.get_parameter('max_wheel_rad_s').value))
        self.records[pair_index][3] = int(dirs[pair_index]) ^ int(mean_speed < 0.0)
        self.records[pair_index][4] = min(100, round(abs(mean_speed) / max_speed * 100))
        self.control_dirty = True

    def send_control(self):
        enabled = int(self.enabled)
        for record in self.records:
            record[0] = enabled
        # Keep the DC-only tail steering field at its centered 180-degree pose.
        self.records[4][2] = TAIL_STS_COUNT
        self.sock.sendto(encode_control(self.records), self.board)
        self.control_dirty = False
        self.last_control_send = time.monotonic()

    def on_enable(self, msg):
        self.enabled = bool(msg.data)
        self.control_dirty = True

    def on_extra_servos(self, msg):
        if len(msg.data) != 2 or not all(math.isfinite(x) for x in msg.data):
            self.get_logger().warning('extra servo command expects two finite degree values')
            return
        a, b = (max(0, min(180, round(x))) for x in msg.data)
        self.sock.sendto(bytes((0x05, a, b, 0)), self.board)

    def poll_udp(self):
        # Periodic registration keeps the bridge's telemetry destination current.
        now = time.monotonic()
        if (self.control_dirty and
                now - self.last_control_send >= CONTROL_PACKET_PERIOD_S):
            self.send_control()
        if now - self.last_registration >= 1.0:
            self.sock.sendto(b'C2E_VIEW', self.board)
            self.last_registration = now
        while True:
            try:
                packet, peer = self.sock.recvfrom(1500)
            except BlockingIOError:
                break
            if peer[0] != self.board[0] or peer[1] != self.board[1]:
                continue
            decoded = decode_telemetry(packet)
            if decoded is None:
                continue
            if not self.telemetry_status_logged:
                flags = [f'{index + 1}:battery={int(bool(row[0] & 1))},'
                         f'attitude={int(bool(row[0] & 2))}'
                         for index, row in enumerate(decoded)]
                self.get_logger().info(
                    'C2E telemetry received; modules ' + ' '.join(flags))
                self.telemetry_status_logged = True
            msg = Float64MultiArray()
            # Five rows: battery valid, attitude valid, cell1..3 mV, pack mV, then wxyz.
            msg.data = []
            requested_index = int(self.get_parameter('attitude_module_index').value)
            attitude_published = False
            for index, (flags, cells, quat) in enumerate(decoded):
                msg.data.extend([float(flags & 1), float((flags >> 1) & 1)])
                msg.data.extend(float(v) for v in cells)
                msg.data.extend(float(v) for v in quat)
                if (self.get_parameter('publish_base_tf').value and
                        flags & 2 and not attitude_published and
                        (requested_index < 0 or index == requested_index)):
                    self.publish_base_attitude(quat)
                    attitude_published = True
                    if not self.attitude_source_logged:
                        self.get_logger().info(
                            f'RViz base attitude uses module 0x{0x101 + index:03X}')
                        self.attitude_source_logged = True
            if (self.get_parameter('publish_base_tf').value and requested_index >= 0 and
                    not attitude_published and not self.attitude_source_logged):
                self.get_logger().warning(
                    f'Module 0x{0x101 + requested_index:03X} has no valid quaternion yet')
            self.telemetry_pub.publish(msg)

    def publish_base_attitude(self, quaternion_q14):
        values = [float(value) / 16384.0 for value in quaternion_q14]
        norm = math.sqrt(sum(value * value for value in values))
        if not math.isfinite(norm) or norm < 1e-6:
            return
        w, x, y, z = (value / norm for value in values)
        transform = TransformStamped()
        transform.header.stamp = self.get_clock().now().to_msg()
        transform.header.frame_id = str(
            self.get_parameter('attitude_reference_frame').value)
        transform.child_frame_id = 'base_link'
        transform.transform.rotation.w = w
        transform.transform.rotation.x = x
        transform.transform.rotation.y = y
        transform.transform.rotation.z = z
        self.tf_broadcaster.sendTransform(transform)

    def destroy_node(self):
        self.sock.close()
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = Can2EthernetNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
