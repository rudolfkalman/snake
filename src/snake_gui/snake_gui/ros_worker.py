import math
import numpy as np
from PyQt5.QtCore import QThread, pyqtSignal as Signal
from PyQt5.QtGui import QImage
import rclpy
from sensor_msgs.msg import Imu, PointCloud2
from sensor_msgs_py import point_cloud2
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
  lidar_image_ready = Signal(QImage, int)  # (俯瞰マップ画像, 点数)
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
    self.node.create_subscription(
        UInt8MultiArray, "/c2e/can_snapshot", self._on_snapshot, 10
    )
    # Livox Mid-360 内蔵IMU & 点群
    self.node.create_subscription(Imu, "/livox/imu", self._on_imu, 10)
    self.node.create_subscription(
        PointCloud2, "/livox/lidar", self._on_lidar, 5
    )

    self._lidar_frame_count = 0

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

  def _on_lidar(self, msg: PointCloud2):
    # GUI負荷を下げるため 3フレームに1回描画
    self._lidar_frame_count += 1
    if self._lidar_frame_count % 3 != 0:
      return

    # 俯瞰マップ用キャンバス (360x360, ±6mの範囲を表示)
    size = 360
    max_range = 6.0
    img = np.zeros((size, size, 3), dtype=np.uint8)
    img[:] = (15, 30, 42)  # 背景色

    # 中心（ロボット位置）の十字線
    half = size // 2
    img[half, :, :] = (40, 65, 85)
    img[:, half, :] = (40, 65, 85)

    # XYZ座標を読み出し
    pts = point_cloud2.read_points(
        msg, field_names=("x", "y", "z"), skip_nans=True
    )
    num_pts = len(pts)
    if num_pts > 0:
      x = pts["x"]
      y = pts["y"]
      z = pts["z"]

      # ロボット前方を上(+Y画面上方向)、右を右にする変換
      px = (half - (y / max_range) * half).astype(np.int32)
      py = (half - (x / max_range) * half).astype(np.int32)

      valid = (px >= 0) & (px < size) & (py >= 0) & (py < size)
      px, py, z = px[valid], py[valid], z[valid]

      # 高さ(z)で色分け（低い: シアン系、高い: 黄・赤系）
      norm_z = np.clip((z + 0.5) / 2.0, 0.0, 1.0)
      img[py, px, 0] = (norm_z * 255).astype(np.uint8)  # R
      img[py, px, 1] = ((1.0 - np.abs(norm_z - 0.5)) * 230).astype(
          np.uint8
      )  # G
      img[py, px, 2] = ((1.0 - norm_z) * 255).astype(np.uint8)  # B

    # 自機位置マーカー（中心に緑の点）
    img[half - 2 : half + 3, half - 2 : half + 3, :] = (74, 222, 128)

    qimg = QImage(
        img.data, size, size, size * 3, QImage.Format_RGB888
    ).copy()
    self.lidar_image_ready.emit(qimg, num_pts)

  def stop(self):
    self.node.destroy_node()
    if rclpy.ok():
      rclpy.shutdown()
    self.quit()
    self.wait()