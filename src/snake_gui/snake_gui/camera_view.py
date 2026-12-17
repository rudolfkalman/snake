import os
import threading
import time
import cv2
from PyQt5.QtCore import Qt, QThread, pyqtSignal as Signal
from PyQt5.QtGui import QImage, QPixmap
from PyQt5.QtWidgets import (
    QFrame,
    QHBoxLayout,
    QLabel,
    QLineEdit,
    QPushButton,
    QSizePolicy,
    QVBoxLayout,
    QWidget,
)

# OpenCVのFFmpegバックエンドをTCP強制＋低遅延バッファに設定
os.environ["OPENCV_FFMPEG_CAPTURE_OPTIONS"] = (
    "rtsp_transport;tcp|fflags;nobuffer|flags;low_delay"
)


class SingleCameraThread(QThread):
  """1台分のIMX662カメラ（RTSPまたはUSB）を非同期で取得するスレッド"""

  frame_ready = Signal(QImage)
  status_changed = Signal(str)

  def __init__(self, source):
    super().__init__()
    self.source = source  # RTSP URL(str) または USB番号(int)
    self._running = False

  def run(self):
    self._running = True
    while self._running:
      self.status_changed.emit(f"接続試行中: {self.source}")
      src = int(self.source) if str(self.source).isdigit() else self.source

      if isinstance(src, int):
        cap = cv2.VideoCapture(src, cv2.CAP_V4L2)
        cap.set(cv2.CAP_PROP_FRAME_WIDTH, 1920)
        cap.set(cv2.CAP_PROP_FRAME_HEIGHT, 1080)
        cap.set(cv2.CAP_PROP_FPS, 60)
      else:
        cap = cv2.VideoCapture(src, cv2.CAP_FFMPEG)

      cap.set(cv2.CAP_PROP_BUFFERSIZE, 1)

      if not cap.isOpened():
        self.status_changed.emit(f"接続失敗（再試行待機）: {self.source}")
        cap.release()
        time.sleep(2.0)
        continue

      self.status_changed.emit(f"映像受信中: {self.source}")
      while self._running:
        ret, frame = cap.read()
        if not ret:
          self.status_changed.emit(f"映像途絶（再接続中）: {self.source}")
          break

        rgb = cv2.cvtColor(frame, cv2.COLOR_BGR2RGB)
        h, w, ch = rgb.shape
        qimg = QImage(
            rgb.data, w, h, ch * w, QImage.Format_RGB888
        ).copy()
        self.frame_ready.emit(qimg)

      cap.release()
      if self._running:
        time.sleep(1.0)

  def stop(self):
    self._running = False
    self.wait(1500)


class SingleCameraPane(QFrame):
  """1台分の映像表示＋接続先切り替えバー"""

  message = Signal(str)

  def __init__(self, title: str, default_source: str):
    super().__init__()
    self.setStyleSheet(
        "QFrame { background: #0b1118; border: 1px solid #263544;"
        " border-radius: 2px; }"
    )
    layout = QVBoxLayout(self)
    layout.setContentsMargins(6, 6, 6, 6)
    layout.setSpacing(4)

    # 上部：カメラ名とRTSP URL / USB番号の入力欄
    top = QHBoxLayout()
    lbl = QLabel(title)
    lbl.setStyleSheet(
        "color: #38bdf8; font-weight: 800; border: none;"
    )
    top.addWidget(lbl)

    self.url_edit = QLineEdit(default_source)
    self.url_edit.setPlaceholderText("rtsp://192.168.1.xxx:554/... または 0")
    self.url_edit.setStyleSheet(
        "background: #151e28; color: #e2e8f0; border: 1px solid #334155;"
        " padding: 2px 6px; font-size: 11px;"
    )
    top.addWidget(self.url_edit, 1)

    self.reconnect_btn = QPushButton("接続")
    self.reconnect_btn.setStyleSheet(
        "padding: 2px 8px; min-height: 20px; font-size: 11px;"
    )
    self.reconnect_btn.clicked.connect(self.restart_stream)
    top.addWidget(self.reconnect_btn)
    layout.addLayout(top)

    # 中央：映像表示エリア
    self.video_label = QLabel(f"{title}\nNO SIGNAL")
    self.video_label.setAlignment(Qt.AlignCenter)
    self.video_label.setMinimumSize(160, 120)
    self.video_label.setSizePolicy(
        QSizePolicy.Ignored, QSizePolicy.Ignored
    )
    self.video_label.setStyleSheet(
        "background: #05080c; color: #64748b; font-weight: 800; border: none;"
    )
    layout.addWidget(self.video_label, 1)

    self.worker = None
    self.start_stream(default_source)

  def start_stream(self, source: str):
    if self.worker is not None:
      self.worker.stop()
    self.worker = SingleCameraThread(source)
    self.worker.frame_ready.connect(self._update_pixmap)
    self.worker.status_changed.connect(
        lambda msg: self.message.emit(f"[{self.url_edit.text()}] {msg}")
    )
    self.worker.start()

  def restart_stream(self):
    src = self.url_edit.text().strip()
    if src:
      self.start_stream(src)

  def _update_pixmap(self, qimg: QImage):
    pix = QPixmap.fromImage(qimg)
    scaled = pix.scaled(
        self.video_label.size(),
        Qt.KeepAspectRatio,
        Qt.FastTransformation,
    )
    self.video_label.setPixmap(scaled)

  def stop(self):
    if self.worker is not None:
      self.worker.stop()
      self.worker = None


class CameraView(QWidget):
  """IMX662カメラ2台を並べて表示する統合ウィジェット"""

  message = Signal(str)

  def __init__(
      self,
      cam1_source: str = (
          "rtsp://192.168.1.101:554/user=admin&password=&channel=1&stream=0.sdp"
      ),
      cam2_source: str = (
          "rtsp://192.168.1.102:554/user=admin&password=&channel=1&stream=0.sdp"
      ),
      parent=None,
  ):
    super().__init__(parent)
    layout = QHBoxLayout(self)
    layout.setContentsMargins(0, 0, 0, 0)
    layout.setSpacing(6)

    self.cam1 = SingleCameraPane("CAM 1（前方）", cam1_source)
    self.cam2 = SingleCameraPane("CAM 2（俯瞰/作業）", cam2_source)

    self.cam1.message.connect(self.message.emit)
    self.cam2.message.connect(self.message.emit)

    layout.addWidget(self.cam1, 1)
    layout.addWidget(self.cam2, 1)

  def stop(self, message=None):
    self.cam1.stop()
    self.cam2.stop()
    if message:
      self.message.emit(message)