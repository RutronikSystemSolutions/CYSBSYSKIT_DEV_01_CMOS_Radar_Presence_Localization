#!/usr/bin/env python3
"""
Radar GUI (PySide6)
- Reads radar frames from a COM port (little-endian), format "<BIBBBfffB"
- Sends 0x42 to start the stream, 0x63 to stop it
- Displays the motion (type / range / velocity / azimuth / elevation /
  magnitude); the motion disappears after a configurable time
- Displays a USB webcam stream
- Records motion data and webcam frames (4 frames per second) into one
  NumPy .npz file

Frame (21 bytes, little-endian):
    u8   header      = 0x55
    u32  timestamp   (ms)
    u8   motion type (ULP / RD)
    u8   range bin
    u8   velocity bin
    f32  magnitude
    f32  azimuth
    f32  elevation
    u8   crc

Requirements:  pip install PySide6 numpy
"""

import math
import os
import struct
import sys
import tempfile
import time
from datetime import datetime
from typing import NamedTuple

import numpy as np
from PySide6.QtCore import QPointF, QRectF, Qt, QTimer
from PySide6.QtGui import QColor, QFont, QImage, QPainter, QPen
from PySide6.QtMultimedia import QCamera, QMediaCaptureSession, QMediaDevices
from PySide6.QtMultimediaWidgets import QVideoWidget
from PySide6.QtSerialPort import QSerialPort, QSerialPortInfo
from PySide6.QtWidgets import (
    QApplication, QCheckBox, QComboBox, QDoubleSpinBox, QFileDialog,
    QFormLayout, QGroupBox, QHBoxLayout, QLabel, QLineEdit, QMainWindow,
    QPushButton, QSpinBox, QSplitter, QVBoxLayout, QWidget,
)

# --------------------------------------------------------------------------
# Protocol configuration - adapt to your sensor
# --------------------------------------------------------------------------
CMD_START = b"\x42"
CMD_STOP = b"\x63"

HEADER = 0x55
FRAME_FORMAT = "<BIBBBfffB"                    # little-endian
FRAME_SIZE = struct.calcsize(FRAME_FORMAT)     # 21 bytes

# Motion type codes (adapt to your firmware)
MOTION_TYPES = {1: "ULP", 2: "RD"}
MOTION_COLORS = {1: QColor(255, 180, 0), 2: QColor(255, 80, 60)}

# Bin -> physical units (adapt to your radar configuration)
RD_RANGE_RESOLUTION_M = 0.36527864281192735
ULP_RANGE_RESOLUTION_M = 0.07817353628520499

VELOCITY_BIN_RESOLUTION = 0.1   # m/s per velocity bin
VELOCITY_BIN_OFFSET = 0         # subtract from the bin if it is centred (e.g. 128)
DISTANCE_UNIT = "m"

# Recording
CAMERA_RECORD_FPS = 4
CAMERA_MAX_WIDTH = 640          # stored frames are scaled down to this width (0 = native)


def crc8(data: bytes, poly: int = 0x07, init: int = 0x00) -> int:
    """CRC-8 (poly 0x07) over the given bytes.
    The CRC algorithm is not specified: change it here if your device differs."""
    crc = init
    for b in data:
        crc ^= b
        for _ in range(8):
            crc = ((crc << 1) ^ poly) & 0xFF if crc & 0x80 else (crc << 1) & 0xFF
    return crc


class Motion(NamedTuple):
    timestamp_ms: int
    motion_type: int
    range_bin: int
    velocity_bin: int
    magnitude: float
    azimuth: float
    elevation: float

    @property
    def range_m(self):
        if self.motion_type == 1:
            return self.range_bin * ULP_RANGE_RESOLUTION_M
        elif self.motion_type == 2:
            return self.range_bin * RD_RANGE_RESOLUTION_M
        else:
            return 0

    @property
    def velocity(self):
        return (self.velocity_bin - VELOCITY_BIN_OFFSET) * VELOCITY_BIN_RESOLUTION

    @property
    def type_name(self):
        return MOTION_TYPES.get(self.motion_type, f"type {self.motion_type}")


class FrameParser:
    """Resynchronising stream parser for radar frames."""

    def __init__(self):
        self.buf = bytearray()
        self.check_crc = True
        self.crc_errors = 0

    def feed(self, data: bytes):
        self.buf += data
        out = []
        while True:
            idx = self.buf.find(bytes([HEADER]))
            if idx < 0:
                self.buf.clear()
                break
            if idx > 0:
                del self.buf[:idx]
            if len(self.buf) < FRAME_SIZE:
                break
            raw = bytes(self.buf[:FRAME_SIZE])
            _, ts, mtype, rbin, vbin, mag, az, el, crc = struct.unpack(FRAME_FORMAT, raw)
            if self.check_crc and crc != crc8(raw[:-1]):
                self.crc_errors += 1
                del self.buf[0]          # false sync, skip one byte
                continue
            del self.buf[:FRAME_SIZE]
            out.append(Motion(ts, mtype, rbin, vbin, mag, az, el))
        return out


# --------------------------------------------------------------------------
# NumPy recorder
# --------------------------------------------------------------------------
MOTION_DTYPE = np.dtype([
    ("host_time_s", "f8"),      # seconds since recording start (PC clock)
    ("timestamp_ms", "u4"),     # radar timestamp
    ("motion_type", "u1"),
    ("range_bin", "u1"),
    ("velocity_bin", "u1"),
    ("magnitude", "f4"),
    ("azimuth", "f4"),
    ("elevation", "f4"),
    ("range_m", "f4"),
    ("velocity", "f4"),
])


class Recorder:
    """Stores motion rows in memory and camera frames in a temporary raw file
    (so long recordings do not fill the RAM); everything is written to a single
    .npz file when recording stops."""

    def __init__(self, path, rec_motion, rec_camera):
        self.path = path
        self.rec_motion = rec_motion
        self.rec_camera = rec_camera
        self.t0 = time.monotonic()
        self.rows = []
        self.cam_times = []
        self.cam_shape = None            # (h, w, 3)
        self.last_cam = -1e9
        self.tmp = None
        if rec_camera:
            self.tmp = tempfile.NamedTemporaryFile(prefix="radar_cam_", suffix=".raw", delete=False)

    def add_motion(self, m: Motion):
        if self.rec_motion:
            self.rows.append((time.monotonic() - self.t0, m.timestamp_ms, m.motion_type,
                              m.range_bin, m.velocity_bin, m.magnitude, m.azimuth,
                              m.elevation, m.range_m, m.velocity))

    def want_frame(self):
        return self.rec_camera and (time.monotonic() - self.last_cam) >= 1.0 / CAMERA_RECORD_FPS

    def add_frame(self, img: QImage):
        if img.isNull():
            return
        now = time.monotonic()
        img = img.convertToFormat(QImage.Format_RGB888)
        if CAMERA_MAX_WIDTH and img.width() > CAMERA_MAX_WIDTH:
            img = img.scaledToWidth(CAMERA_MAX_WIDTH, Qt.SmoothTransformation)
        if self.cam_shape is None:
            self.cam_shape = (img.height(), img.width(), 3)
        elif (img.height(), img.width()) != self.cam_shape[:2]:
            img = img.scaled(self.cam_shape[1], self.cam_shape[0], Qt.IgnoreAspectRatio)
        h, w = self.cam_shape[:2]
        arr = np.frombuffer(img.constBits(), dtype=np.uint8, count=img.sizeInBytes())
        arr = arr.reshape(h, img.bytesPerLine())[:, : w * 3]   # drop row padding
        self.tmp.write(np.ascontiguousarray(arr).tobytes())
        self.cam_times.append(now - self.t0)
        self.last_cam = now

    def stop(self):
        data = {"motion": np.array(self.rows, dtype=MOTION_DTYPE)}
        frames = None
        if self.tmp is not None:
            self.tmp.close()
            n = len(self.cam_times)
            if n:
                frames = np.memmap(self.tmp.name, dtype=np.uint8, mode="r",
                                   shape=(n,) + self.cam_shape)
                data["camera_frames"] = frames           # (N, H, W, 3) RGB uint8
                data["camera_time_s"] = np.array(self.cam_times, dtype=np.float64)
        np.savez(self.path, **data)
        del frames, data
        if self.tmp is not None:
            try:
                os.remove(self.tmp.name)
            except OSError:
                pass
        return len(self.rows), len(self.cam_times)


# --------------------------------------------------------------------------
# Radar display widget
# --------------------------------------------------------------------------
class RadarView(QWidget):
    """Polar sector view (azimuth -90..+90 deg, 0 deg pointing up)."""

    def __init__(self):
        super().__init__()
        self.setMinimumSize(360, 280)
        self.max_range = 10.0
        self.persistence = 2.0
        self.targets = []   # (timestamp, Motion)

    def set_max_range(self, v):
        self.max_range = max(v, 0.001)
        self.update()

    def set_persistence(self, s):
        self.persistence = s

    def add_target(self, m: Motion):
        self.targets.append((time.monotonic(), m))

    def purge(self):
        now = time.monotonic()
        self.targets = [t for t in self.targets if now - t[0] < self.persistence]

    def paintEvent(self, _):
        p = QPainter(self)
        p.setRenderHint(QPainter.Antialiasing)
        p.fillRect(self.rect(), QColor(15, 25, 20))

        w, h = self.width(), self.height()
        margin = 30
        radius = min((w - 2 * margin) / 2, h - 2 * margin)
        origin = QPointF(w / 2, h - margin)

        p.setPen(QPen(QColor(40, 120, 70), 1))
        p.setFont(QFont("Sans", 8))
        for i in range(1, 5):
            r = radius * i / 4
            p.drawArc(QRectF(origin.x() - r, origin.y() - r, 2 * r, 2 * r), 0, 180 * 16)
            p.drawText(QPointF(origin.x() + 4, origin.y() - r + 12),
                       f"{self.max_range * i / 4:g} {DISTANCE_UNIT}")
        for a in range(-90, 91, 30):
            ex = origin.x() + radius * math.sin(math.radians(a))
            ey = origin.y() - radius * math.cos(math.radians(a))
            p.drawLine(origin, QPointF(ex, ey))
            p.drawText(QPointF(ex - 12, ey - 4), f"{a}°")

        now = time.monotonic()
        for ts, m in self.targets:
            age = (now - ts) / self.persistence
            if age >= 1.0:
                continue
            r = min(m.range_m / self.max_range, 1.0) * radius
            x = origin.x() + r * math.sin(math.radians(m.azimuth))
            y = origin.y() - r * math.cos(math.radians(m.azimuth))
            color = QColor(MOTION_COLORS.get(m.motion_type, QColor(200, 200, 200)))
            color.setAlpha(int(255 * (1 - age)))
            size = 5 + min(math.log10(1 + abs(m.magnitude)) * 4, 15)
            p.setPen(Qt.NoPen)
            p.setBrush(color)
            p.drawEllipse(QPointF(x, y), size, size)
        p.end()


# --------------------------------------------------------------------------
# Main window
# --------------------------------------------------------------------------
class MainWindow(QMainWindow):
    def __init__(self):
        super().__init__()
        self.setWindowTitle("Radar + Webcam viewer")
        self.resize(1250, 780)

        self.serial = QSerialPort(self)
        self.serial.readyRead.connect(self.on_ready_read)
        self.serial.errorOccurred.connect(self.on_serial_error)
        self.parser = FrameParser()
        self.last_motion = 0.0
        self.frame_count = 0

        self.camera = None
        self.session = QMediaCaptureSession()
        self.recorder = None

        self._build_ui()
        self.refresh_ports()
        self.refresh_cameras()

        self.timer = QTimer(self)
        self.timer.timeout.connect(self.on_tick)
        self.timer.start(50)

    # ---------------- UI ----------------
    def _build_ui(self):
        # Serial group
        self.port_combo = QComboBox()
        self.baud_combo = QComboBox()
        #self.baud_combo.addItems(["9600", "19200", "38400", "57600", "115200",
        #                          "230400", "460800", "921600"])
        self.baud_combo.addItems(["2000000"])
        self.baud_combo.setCurrentText("2000000")
        self.btn_refresh = QPushButton("Refresh")
        self.btn_refresh.clicked.connect(self.refresh_ports)
        self.btn_connect = QPushButton("Connect")
        self.btn_connect.setCheckable(True)
        self.btn_connect.toggled.connect(self.toggle_connection)
        self.btn_stream = QPushButton("Start stream")
        self.btn_stream.setCheckable(True)
        self.btn_stream.setEnabled(False)
        self.btn_stream.toggled.connect(self.toggle_stream)
        self.chk_crc = QCheckBox("Verify CRC")
        self.chk_crc.setChecked(True)
        self.chk_crc.toggled.connect(lambda v: setattr(self.parser, "check_crc", v))

        row = QHBoxLayout()
        row.addWidget(self.port_combo, 1)
        row.addWidget(self.btn_refresh)
        ser_form = QFormLayout()
        ser_form.addRow("Port", row)
        ser_form.addRow("Baud rate", self.baud_combo)
        ser_form.addRow(self.btn_connect)
        ser_form.addRow(self.btn_stream)
        ser_form.addRow(self.chk_crc)
        ser_box = QGroupBox("Serial port")
        ser_box.setLayout(ser_form)

        # Display settings
        self.spin_timeout = QDoubleSpinBox()
        self.spin_timeout.setRange(0.1, 60)
        self.spin_timeout.setValue(2.0)
        self.spin_timeout.setSuffix(" s")
        self.spin_timeout.valueChanged.connect(lambda v: self.radar.set_persistence(v))
        self.spin_range = QDoubleSpinBox()
        self.spin_range.setRange(0.1, 100000)
        self.spin_range.setValue(10.0)
        self.spin_range.setSuffix(f" {DISTANCE_UNIT}")
        self.spin_range.valueChanged.connect(lambda v: self.radar.set_max_range(v))
        set_form = QFormLayout()
        set_form.addRow("Motion timeout", self.spin_timeout)
        set_form.addRow("Max range", self.spin_range)
        set_box = QGroupBox("Display")
        set_box.setLayout(set_form)

        # Readout
        big = QFont()
        big.setPointSize(13)
        big.setBold(True)
        self.lbl_status = QLabel("NO MOTION")
        self.lbl_status.setFont(big)
        self.readouts = {k: QLabel("-") for k in
                         ("Type", "Timestamp", "Range", "Velocity", "Azimuth",
                          "Elevation", "X / Y", "Magnitude")}
        self.lbl_frames = QLabel("0")
        rd_form = QFormLayout()
        rd_form.addRow(self.lbl_status)
        for k, lbl in self.readouts.items():
            rd_form.addRow(k, lbl)
        rd_form.addRow("Frames", self.lbl_frames)
        rd_box = QGroupBox("Motion")
        rd_box.setLayout(rd_form)

        # Recording
        self.edit_folder = QLineEdit(os.getcwd())
        btn_browse = QPushButton("...")
        btn_browse.setMaximumWidth(30)
        btn_browse.clicked.connect(self.browse_folder)
        folder_row = QHBoxLayout()
        folder_row.addWidget(self.edit_folder, 1)
        folder_row.addWidget(btn_browse)
        self.chk_rec_motion = QCheckBox("Motion data")
        self.chk_rec_motion.setChecked(True)
        self.chk_rec_cam = QCheckBox(f"Camera ({CAMERA_RECORD_FPS} frames/s)")
        self.chk_rec_cam.setChecked(True)
        self.btn_record = QPushButton("Start recording")
        self.btn_record.setCheckable(True)
        self.btn_record.toggled.connect(self.toggle_recording)
        self.lbl_rec = QLabel("Not recording")
        rec_form = QFormLayout()
        rec_form.addRow("Folder", folder_row)
        rec_form.addRow(self.chk_rec_motion)
        rec_form.addRow(self.chk_rec_cam)
        rec_form.addRow(self.btn_record)
        rec_form.addRow(self.lbl_rec)
        rec_box = QGroupBox("Recording (.npz)")
        rec_box.setLayout(rec_form)

        self.radar = RadarView()
        self.radar.set_persistence(self.spin_timeout.value())

        left = QWidget()
        lv = QVBoxLayout(left)
        lv.addWidget(ser_box)
        lv.addWidget(set_box)
        lv.addWidget(rd_box)
        lv.addWidget(rec_box)
        lv.addStretch(1)
        left.setMaximumWidth(320)

        # Camera panel
        self.video = QVideoWidget()
        self.video.setMinimumSize(320, 240)
        self.session.setVideoOutput(self.video)
        self.video.videoSink().videoFrameChanged.connect(self.on_video_frame)
        self.cam_combo = QComboBox()
        self.cam_combo.currentIndexChanged.connect(self.on_camera_selected)
        self.btn_cam = QPushButton("Start camera")
        self.btn_cam.setCheckable(True)
        self.btn_cam.toggled.connect(self.toggle_camera)
        cam_row = QHBoxLayout()
        cam_row.addWidget(self.cam_combo, 1)
        cam_row.addWidget(self.btn_cam)
        cam_panel = QWidget()
        cv = QVBoxLayout(cam_panel)
        cv.addLayout(cam_row)
        cv.addWidget(self.video, 1)

        splitter = QSplitter(Qt.Horizontal)
        splitter.addWidget(self.radar)
        splitter.addWidget(cam_panel)
        splitter.setSizes([550, 450])

        central = QWidget()
        lay = QHBoxLayout(central)
        lay.addWidget(left)
        lay.addWidget(splitter, 1)
        self.setCentralWidget(central)
        self.statusBar().showMessage("Disconnected")

    # ---------------- Serial ----------------
    def refresh_ports(self):
        current = self.port_combo.currentText()
        self.port_combo.clear()
        for info in QSerialPortInfo.availablePorts():
            self.port_combo.addItem(info.portName())
        i = self.port_combo.findText(current)
        if i >= 0:
            self.port_combo.setCurrentIndex(i)

    def toggle_connection(self, on):
        if on:
            name = self.port_combo.currentText()
            if not name:
                self.btn_connect.setChecked(False)
                self.statusBar().showMessage("No serial port selected")
                return
            self.serial.setPortName(name)
            self.serial.setBaudRate(int(self.baud_combo.currentText()))
            self.serial.setDataBits(QSerialPort.Data8)
            self.serial.setParity(QSerialPort.NoParity)
            self.serial.setStopBits(QSerialPort.OneStop)
            self.serial.setFlowControl(QSerialPort.NoFlowControl)
            if self.serial.open(QSerialPort.ReadWrite):
                self.parser = FrameParser()
                self.parser.check_crc = self.chk_crc.isChecked()
                self.btn_connect.setText("Disconnect")
                self.btn_stream.setEnabled(True)
                self.statusBar().showMessage(f"Connected to {name}")
            else:
                self.statusBar().showMessage(f"Open failed: {self.serial.errorString()}")
                self.btn_connect.blockSignals(True)
                self.btn_connect.setChecked(False)
                self.btn_connect.blockSignals(False)
        else:
            if self.btn_stream.isChecked():
                self.btn_stream.setChecked(False)   # sends the stop command
            self.serial.close()
            self.btn_connect.setText("Connect")
            self.btn_stream.setEnabled(False)
            self.statusBar().showMessage("Disconnected")

    def toggle_stream(self, on):
        if not self.serial.isOpen():
            return
        self.serial.write(CMD_START if on else CMD_STOP)
        self.btn_stream.setText("Stop stream" if on else "Start stream")
        if on:
            self.parser.buf.clear()

    def on_serial_error(self, err):
        if err not in (QSerialPort.NoError, QSerialPort.TimeoutError):
            self.statusBar().showMessage(f"Serial error: {self.serial.errorString()}")
            if err == QSerialPort.ResourceError and self.btn_connect.isChecked():
                self.btn_connect.setChecked(False)

    def on_ready_read(self):
        data = bytes(self.serial.readAll())
        for m in self.parser.feed(data):
            self.frame_count += 1
            self.last_motion = time.monotonic()
            self.radar.add_target(m)
            if self.recorder:
                self.recorder.add_motion(m)
            x = m.range_m * math.sin(math.radians(m.azimuth))
            y = m.range_m * math.cos(math.radians(m.azimuth))
            self.lbl_status.setText("MOTION DETECTED")
            self.lbl_status.setStyleSheet("color: #d33;")
            r = self.readouts
            r["Type"].setText(m.type_name)
            r["Timestamp"].setText(f"{m.timestamp_ms} ms")
            r["Range"].setText(f"{m.range_m:.2f} {DISTANCE_UNIT} (bin {m.range_bin})")
            r["Velocity"].setText(f"{m.velocity:.2f} m/s (bin {m.velocity_bin})")
            r["Azimuth"].setText(f"{m.azimuth:.1f}°")
            r["Elevation"].setText(f"{m.elevation:.1f}°")
            r["X / Y"].setText(f"{x:.2f} / {y:.2f} {DISTANCE_UNIT}")
            r["Magnitude"].setText(f"{m.magnitude:.3f}")
        self.lbl_frames.setText(f"{self.frame_count}  (CRC errors: {self.parser.crc_errors})")

    # ---------------- Motion timeout / periodic ----------------
    def on_tick(self):
        self.radar.purge()
        self.radar.update()   # keeps the fade-out smooth
        if self.last_motion and time.monotonic() - self.last_motion > self.spin_timeout.value():
            self.last_motion = 0.0
            self.lbl_status.setText("NO MOTION")
            self.lbl_status.setStyleSheet("")
            for l in self.readouts.values():
                l.setText("-")
        if self.recorder:
            self.lbl_rec.setText(
                f"Recording: {len(self.recorder.rows)} motions, "
                f"{len(self.recorder.cam_times)} camera frames")

    # ---------------- Recording ----------------
    def browse_folder(self):
        d = QFileDialog.getExistingDirectory(self, "Output folder", self.edit_folder.text())
        if d:
            self.edit_folder.setText(d)

    def toggle_recording(self, on):
        if on:
            rec_motion = self.chk_rec_motion.isChecked()
            rec_cam = self.chk_rec_cam.isChecked()
            folder = self.edit_folder.text().strip() or os.getcwd()
            if not (rec_motion or rec_cam):
                self._rec_fail("Select motion and/or camera to record")
                return
            if not os.path.isdir(folder):
                self._rec_fail("Output folder does not exist")
                return
            if rec_cam and self.camera is None:
                self.statusBar().showMessage("Camera is not running: no frames will be recorded")
            self.rec_path = os.path.join(
                folder, datetime.now().strftime("recording_%Y%m%d_%H%M%S.npz"))
            self.recorder = Recorder(self.rec_path, rec_motion, rec_cam)
            self.btn_record.setText("Stop recording")
            for w in (self.chk_rec_motion, self.chk_rec_cam, self.edit_folder):
                w.setEnabled(False)
        else:
            self.finish_recording()

    def _rec_fail(self, msg):
        self.statusBar().showMessage(msg)
        self.btn_record.blockSignals(True)
        self.btn_record.setChecked(False)
        self.btn_record.blockSignals(False)

    def finish_recording(self):
        if not self.recorder:
            return
        rec, self.recorder = self.recorder, None
        try:
            n_m, n_f = rec.stop()
            msg = f"Saved {rec.path} ({n_m} motions, {n_f} camera frames)"
        except Exception as e:  # disk full, permission...
            msg = f"Saving failed: {e}"
        self.statusBar().showMessage(msg)
        self.lbl_rec.setText(msg)
        self.btn_record.setText("Start recording")
        for w in (self.chk_rec_motion, self.chk_rec_cam, self.edit_folder):
            w.setEnabled(True)
        if self.btn_record.isChecked():
            self.btn_record.blockSignals(True)
            self.btn_record.setChecked(False)
            self.btn_record.blockSignals(False)

    # ---------------- Camera ----------------
    def refresh_cameras(self):
        self.cam_combo.blockSignals(True)
        self.cam_combo.clear()
        self.cameras = QMediaDevices.videoInputs()
        for dev in self.cameras:
            self.cam_combo.addItem(dev.description())
        self.cam_combo.blockSignals(False)
        self.btn_cam.setEnabled(bool(self.cameras))

    def on_camera_selected(self, _):
        if self.btn_cam.isChecked():
            self.start_camera()

    def toggle_camera(self, on):
        if on:
            self.start_camera()
            self.btn_cam.setText("Stop camera")
        else:
            self.stop_camera()
            self.btn_cam.setText("Start camera")

    def start_camera(self):
        self.stop_camera()
        i = self.cam_combo.currentIndex()
        if i < 0 or i >= len(self.cameras):
            return
        self.camera = QCamera(self.cameras[i])
        self.camera.errorOccurred.connect(
            lambda _e, msg: self.statusBar().showMessage(f"Camera error: {msg}"))
        self.session.setCamera(self.camera)
        self.camera.start()

    def stop_camera(self):
        if self.camera is not None:
            self.camera.stop()
            self.session.setCamera(None)
            self.camera.deleteLater()
            self.camera = None

    def on_video_frame(self, frame):
        """Called for every camera frame; only 4 per second are converted and stored."""
        rec = self.recorder
        if rec and rec.want_frame() and frame.isValid():
            rec.add_frame(frame.toImage())

    # ---------------- Cleanup ----------------
    def closeEvent(self, e):
        self.finish_recording()
        if self.serial.isOpen():
            self.serial.write(CMD_STOP)
            self.serial.waitForBytesWritten(200)
            self.serial.close()
        self.stop_camera()
        super().closeEvent(e)


if __name__ == "__main__":
    app = QApplication(sys.argv)
    w = MainWindow()
    w.show()
    sys.exit(app.exec())