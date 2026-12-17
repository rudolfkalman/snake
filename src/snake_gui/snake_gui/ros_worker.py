import math
from PyQt5.QtCore import QThread, pyqtSignal as Signal
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Imu
from std_msgs.msg import Bool, Int32, String, UInt8MultiArray


def quaternion_to_euler(x: float, y: float, z: float, w: float):
  """クォータニオンをロール・ピッチ・ヨー（度数法）に変換"""
  sinr_cosp = 2.0 * (w * x + y * z)
  cosr_cosp = 1.0 - 2.0 * (x * x + y * y)
  roll = math.degrees(math.atan2(sinr_cosp, cosr_cosp))

  sinp = 2.0 * (w * y - z * x)
  if abs(sinp) >= 1.0:
    pitch = math.degrees(math.copysign(math.pi / 2.0, sinp))
  else:
    pitch = math.degrees(math.asin(sinp))

  siny_cosp = 2.0 * (w * z + x * y)
  cosy_cosp = 1.0 - 2.0 * (y * y + z * z)
  yaw = math.degrees(math.atan2(siny_cosp, cosy_cosp))

  return roll, pitch, yaw


class RosBridgeWorker(QThread):
  c2e_connected = Signal(bool)
  attitude_updated = Signal(float, float, float)
  snapshot_received = Signal(bytes)
  log_received = Signal(str)

  def __init__(self):
    super().__init__()
    if not rclpy.ok():
      rclpy.init()
    self.node = rclpy.create_node("snake_gui_node")

    # GUI -> ROS 2 Publishers
    self.pub_estop = self.node.create_publisher(
        Bool, "/robot/emergency_stop", 10
    )
    self.pub_mode = self.node.create_publisher(String, "/robot/drive_mode", 10)
    self.pub_light = self.node.create_publisher(Bool, "/robot/light_cmd", 10)
    self.pub_seq = self.node.create_publisher(Int32, "/robot/sequence_cmd", 10)

    # ROS 2 -> GUI Subscribers
    self.node.create_subscription(
        Bool, "/c2e/link_status", self._on_link_status, 10
    )
    self.node.create_subscription(Imu, "/imu/data", self._on_imu, 10)
    self.node.create_subscription(
        UInt8MultiArray, "/c2e/can_snapshot", self._on_snapshot, 10
    )

  def run(self):
    rclpy.spin(self.node)

  def send_estop(self, active: bool):
    self.pub_estop.publish(Bool(data=active))

  def send_mode(self, mode_str: str):
    self.pub_mode.publish(String(data=mode_str))

  def send_light(self, on: bool):
    self.pub_light.publish(Bool(data=on))

  def send_sequence_step(self, step: int):
    self.pub_seq.publish(Int32(data=step))

  def _on_link_status(self, msg: Bool):
    self.c2e_connected.emit(msg.data)

  def _on_imu(self, msg: Imu):
    r, p, y = quaternion_to_euler(
        msg.orientation.x,
        msg.orientation.y,
        msg.orientation.z,
        msg.orientation.w,
    )
    self.attitude_updated.emit(r, p, y)

  def _on_snapshot(self, msg: UInt8MultiArray):
    self.snapshot_received.emit(bytes(msg.data))

  def stop(self):
    self.node.destroy_node()
    if rclpy.ok():
      rclpy.shutdown()
    self.quit()
    self.wait()