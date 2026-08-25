"""PyQt5 gamepad ground station for the current AUV firmware."""

from __future__ import annotations

from collections import deque
from dataclasses import dataclass
from datetime import datetime
import json
import math
from pathlib import Path
import socket
import sys
import threading
import time

import pygame
from PyQt5.QtCore import QObject, QPointF, Qt, QTimer, pyqtSignal
from PyQt5.QtGui import QColor, QFont, QPainter, QPen
from PyQt5.QtWidgets import (
    QApplication,
    QAbstractItemView,
    QButtonGroup,
    QCheckBox,
    QComboBox,
    QDoubleSpinBox,
    QFileDialog,
    QFrame,
    QGridLayout,
    QHBoxLayout,
    QLabel,
    QLineEdit,
    QMainWindow,
    QMessageBox,
    QPushButton,
    QProgressBar,
    QRadioButton,
    QSpinBox,
    QStackedWidget,
    QTabWidget,
    QTableWidget,
    QTableWidgetItem,
    QTextEdit,
    QVBoxLayout,
    QWidget,
)
from serial.tools import list_ports

from auv_protocol import (
    FLAG_ARMED,
    FLAG_ESTOP,
    PID_FIELD_NAMES,
    PID_LOOP_NAMES,
    AtLine,
    ControlCommand,
    MixedStreamDecoder,
    ParameterDebugSnapshot,
    PidConfig,
    TestAtSnapshot,
    TestControlSnapshot,
    TestI2cSnapshot,
    TestStageSnapshot,
    build_control_frame,
    cyclic_degrees_to_cdeg,
    build_crash_query_command,
    build_motor_query_command,
    build_motor_set_command,
    build_motor_stop_command,
    build_pid_get_all_command,
    build_pid_get_loop_command,
    build_pid_set_command,
    build_pid_target_query_command,
    build_sensor_query_command,
    build_test_query_command,
    parse_pid_loop_line,
    parse_motor_line,
    parse_parameter_debug_line,
    parse_pid_target_line,
    parse_sensor_line,
    parse_test_control_line,
    parse_test_at_line,
    parse_test_i2c_line,
    parse_test_stage_line,
    parse_test_uart_line,
)
from send_firmware_ymodem import (
    DEFAULT_FIRMWARE,
    TcpByteStream,
    prepare_bootloader,
    read_validated_firmware,
    send_firmware,
)
BG = "#F3F5F6"
PANEL = "#FFFFFF"
INK = "#182126"
MUTED = "#607077"
BORDER = "#CBD5D9"
TEAL = "#087E8B"
GREEN = "#147D64"
RED = "#C0392B"

I2C_HAL_ERROR_NAMES = {
    0x00000001: "BERR",
    0x00000002: "ARLO",
    0x00000004: "AF",
    0x00000008: "OVR",
    0x00000010: "DMA",
    0x00000020: "TIMEOUT",
    0x00000040: "SIZE",
    0x00000080: "DMA_PARAM",
    0x00000100: "INVALID_CALLBACK",
    0x00000200: "WRONG_START",
}

PID_LOOP_DISPLAY_NAMES = (
    "深度位置环",
    "深度速度环",
    "深度加速度环",
    "横滚角度环 (Roll Angle)",
    "横滚角速度环 (Roll Rate)",
    "俯仰角度环 (Pitch Angle)",
    "俯仰角速度环 (Pitch Rate)",
    "偏航角度环",
    "偏航角速度环",
)
PID_TABLE_HEADERS = (
    "PID 环",
    "KP",
    "KI",
    "KD",
    "输出限幅",
    "误差死区",
    "改进功能",
    "积分限幅",
    "变速积分 A",
    "全积分阈值 B",
    "输出滤波 RC",
    "微分滤波 RC",
)
PID_FIELD_DISPLAY_NAMES = PID_TABLE_HEADERS[1:]

SEND_PERIOD_S = 0.040
ATTITUDE_REPEAT_DELAY_S = 0.500
ATTITUDE_REPEAT_PERIOD_S = 0.150
PID_REQUEST_TIMEOUT_S = 2.0
MOTOR_REQUEST_TIMEOUT_S = 2.0
MOTOR_KEEPALIVE_PERIOD_S = 5.0
SENSOR_REQUEST_TIMEOUT_S = 2.0
TEST_REQUEST_TIMEOUT_S = 2.0
CRASH_REQUEST_TIMEOUT_S = 2.0
DEFAULT_SERIAL_PORT = "COM4"
DEFAULT_HOST = "192.168.3.7"
DEFAULT_PORT = 8887
DEFAULT_BAUD = 230400


@dataclass(frozen=True)
class PidAtRequest:
    operation: str
    loop: int
    field: int
    command: bytes


class SessionRecorder:
    def __init__(self, directory: Path) -> None:
        self._lock = threading.Lock()
        self._file = None
        self.path = None
        self.error = None
        try:
            directory.mkdir(parents=True, exist_ok=True)
            timestamp = datetime.now().strftime("%Y%m%d_%H%M%S_%f")[:-3]
            self.path = directory / f"auv_station_{timestamp}.log"
            self._file = self.path.open(
                "a", encoding="utf-8", buffering=1)
        except OSError as exc:
            self.error = str(exc)

    @staticmethod
    def _wire_text(data: bytes) -> str:
        parts = []
        for value in data:
            if value == 0x0D:
                parts.append(r"\r")
            elif value == 0x0A:
                parts.append(r"\n")
            elif value == 0x5C:
                parts.append(r"\\")
            elif 0x20 <= value <= 0x7E:
                parts.append(chr(value))
            else:
                parts.append(f"\\x{value:02x}")
        return "".join(parts)

    def record(self, category: str, message: str) -> None:
        text = str(message).replace("\r", r"\r").replace("\n", r"\n")
        timestamp = datetime.now().strftime("%Y-%m-%d %H:%M:%S.%f")[:-3]
        with self._lock:
            if self._file is not None:
                self._file.write(f"[{timestamp}] {category} {text}\n")
                self._file.flush()

    def record_bytes(self, direction: str, data: bytes) -> None:
        self.record(
            direction,
            f"[{len(data)} B] {self._wire_text(data)}",
        )

    def close(self) -> None:
        with self._lock:
            if self._file is not None:
                self._file.flush()
                self._file.close()
                self._file = None


class RecordingTransport:
    def __init__(self, transport, recorder: SessionRecorder) -> None:
        self._transport = transport
        self._recorder = recorder

    def send(self, data: bytes) -> None:
        self._recorder.record_bytes("TX", data)
        try:
            self._transport.send(data)
        except Exception as exc:
            self._recorder.record("TX_ERROR", str(exc))
            raise

    def receive(self, size: int = 512) -> bytes:
        try:
            data = self._transport.receive(size)
        except Exception as exc:
            is_closing = getattr(self._transport, "is_closing", None)
            if not callable(is_closing) or not is_closing():
                self._recorder.record("RX_ERROR", str(exc))
            raise
        if data:
            self._recorder.record_bytes("RX", data)
        return data

    def close(self) -> None:
        self._transport.close()


class TcpTransport:
    def __init__(self, host: str, port: int) -> None:
        self._closed = False
        self._socket = socket.create_connection((host, port), timeout=3.0)
        self._socket.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
        self._socket.settimeout(0.1)

    def send(self, data: bytes) -> None:
        self._socket.sendall(data)

    def receive(self, size: int = 512) -> bytes:
        if self._closed:
            raise ConnectionError("TCP transport closed")
        try:
            data = self._socket.recv(size)
        except socket.timeout:
            return b""
        except OSError as exc:
            if self._closed:
                raise ConnectionError("TCP transport closed") from exc
            raise
        if not data:
            raise ConnectionError("TCP peer closed the connection")
        return data

    def is_closing(self) -> bool:
        return self._closed

    def close(self) -> None:
        self._closed = True
        self._socket.close()


class SerialTransport:
    def __init__(self, port: str, baud: int) -> None:
        import serial

        self._closed = False
        self._serial = serial.Serial(
            port=port,
            baudrate=baud,
            bytesize=8,
            parity="N",
            stopbits=1,
            timeout=0.1,
            write_timeout=0.2,
        )

    def send(self, data: bytes) -> None:
        self._serial.write(data)

    def receive(self, size: int = 512) -> bytes:
        if self._closed:
            raise ConnectionError("serial transport closed")
        return self._serial.read(size)

    def is_closing(self) -> bool:
        return self._closed

    def close(self) -> None:
        self._closed = True
        self._serial.close()


def scale_axis(value: float, inverted: bool, deadzone: float) -> int:
    if inverted:
        value = -value
    if abs(value) <= deadzone:
        return 0
    normalized = (abs(value) - deadzone) / (1.0 - deadzone)
    scaled = round(min(normalized, 1.0) * 1000.0)
    return scaled if value > 0.0 else -scaled


STYLE = f"""
QMainWindow, QWidget#root {{ background: {BG}; color: {INK}; }}
QWidget {{ font-family: "Microsoft YaHei UI"; font-size: 14px; }}
QFrame#panel {{ background: {PANEL}; border: 1px solid {BORDER}; }}
QLabel#title {{ font-size: 24px; font-weight: 700; }}
QLabel#section {{ font-size: 16px; font-weight: 700; }}
QLabel#muted {{ color: {MUTED}; }}
QLabel#data {{ font-family: Consolas; font-size: 15px; }}
QLabel#state {{ font-family: Consolas; font-size: 30px; font-weight: 700; }}
QPushButton {{
    min-height: 34px; padding: 0 14px; background: #FFFFFF;
    border: 1px solid {BORDER}; border-radius: 4px;
}}
QPushButton:hover {{ background: #EDF2F3; }}
QPushButton#connect, QPushButton#arm {{
    color: white; background: {TEAL}; border-color: {TEAL};
}}
QPushButton#connect:hover, QPushButton#arm:hover {{ background: #096D78; }}
QPushButton#estop {{ color: white; background: {RED}; border-color: {RED}; }}
QPushButton#estop:hover {{ background: #9F3025; }}
QComboBox, QLineEdit, QSpinBox, QDoubleSpinBox {{
    min-height: 32px; background: white; border: 1px solid {BORDER};
    border-radius: 3px; padding: 0 7px;
}}
QRadioButton, QCheckBox {{ spacing: 6px; }}
QProgressBar {{
    min-height: 20px; border: 1px solid {BORDER}; border-radius: 3px;
    background: white; text-align: center;
}}
QProgressBar::chunk {{ background: {GREEN}; }}
QTextEdit {{
    background: #F7F9FA; border: 1px solid {BORDER};
    font-family: Consolas; font-size: 12px;
}}
"""


class AxisScope(QWidget):
    """Two-axis vector instrument drawn at stable dimensions."""

    def __init__(self, title: str, x_name: str, y_name: str, parent=None):
        super().__init__(parent)
        self.title = title
        self.x_name = x_name
        self.y_name = y_name
        self.x_value = 0
        self.y_value = 0
        self.setMinimumSize(180, 170)
        self.setMaximumHeight(190)

    def set_values(self, x_value: int, y_value: int) -> None:
        self.x_value = x_value
        self.y_value = y_value
        self.update()

    def paintEvent(self, _event) -> None:
        painter = QPainter(self)
        painter.setRenderHint(QPainter.Antialiasing)
        painter.setPen(QColor(INK))
        painter.setFont(QFont("Microsoft YaHei UI", 11, QFont.Bold))
        painter.drawText(8, 22, self.title)

        center = QPointF(self.width() / 2.0, 88.0)
        radius = min(58.0, (self.width() - 42.0) / 2.0)
        painter.setPen(QPen(QColor(BORDER), 2))
        painter.drawEllipse(center, radius, radius)
        painter.setPen(QPen(QColor(BORDER), 1))
        painter.drawLine(QPointF(center.x() - radius, center.y()),
                         QPointF(center.x() + radius, center.y()))
        painter.drawLine(QPointF(center.x(), center.y() - radius),
                         QPointF(center.x(), center.y() + radius))

        end = QPointF(
            center.x() + radius * self.x_value / 1000.0,
            center.y() - radius * self.y_value / 1000.0,
        )
        painter.setPen(QPen(QColor(TEAL), 4, Qt.SolidLine, Qt.RoundCap))
        painter.drawLine(center, end)
        painter.setBrush(QColor(TEAL))
        painter.setPen(Qt.NoPen)
        painter.drawEllipse(end, 6, 6)

        painter.setPen(QColor(MUTED))
        painter.setFont(QFont("Consolas", 9))
        painter.drawText(int(center.x() + radius + 8), int(center.y() + 4),
                         f"{self.x_name}+")
        painter.drawText(int(center.x() - 10), int(center.y() - radius - 8),
                         f"{self.y_name}+")
        painter.setPen(QColor(INK))
        painter.setFont(QFont("Consolas", 11))
        value_text = (f"{self.x_name}={self.x_value:5}  "
                      f"{self.y_name}={self.y_value:5}")
        painter.drawText(self.rect().adjusted(0, 0, 0, -7),
                         Qt.AlignHCenter | Qt.AlignBottom, value_text)


class LinkSignals(QObject):
    connected = pyqtSignal(object, object)
    failed = pyqtSignal(str)
    stream_event_received = pyqtSignal(object, object)
    receive_failed = pyqtSignal(object, str)
    firmware_status = pyqtSignal(str)
    firmware_progress = pyqtSignal(int, int)
    firmware_finished = pyqtSignal(str)
    firmware_failed = pyqtSignal(str)


class AuvStationWindow(QMainWindow):
    def __init__(self, smoke_test: bool = False):
        super().__init__()
        self.setWindowTitle("FangZhou AUV Control Station")
        self.resize(1080, 760)
        self.setMinimumSize(940, 680)
        self.setStyleSheet(STYLE)
        self.session_recorder = SessionRecorder(
            Path(__file__).resolve().parent / "logs")

        self.transport = None
        self._receive_thread = None
        self._receive_stop_event = threading.Event()
        self.connecting = False
        self.sequence = 0
        self.armed = False
        self.estop = False
        self.joystick = None
        self.previous_buttons = {
            "start": False, "back": False, "lb": False, "rb": False,
            "roll_dec": False, "roll_inc": False,
            "pitch_dec": False, "pitch_inc": False,
            "tilt_reset": False,
        }
        self.button_repeat_deadlines = {}
        self.roll_target_deg = 3.3
        self.pitch_target_deg = 7.1
        self.previous_pressed_button_ids = set()
        self.previous_hat_value = (0, 0)
        self.send_times = deque(maxlen=80)
        self.parameter_requests = deque()
        self.pending_parameter_request = None
        self.pending_parameter_deadline = 0.0
        self.pending_pid_loops_received = set()
        self.parameter_batch_label = ""
        self.motor_speed_spins = []
        self.motor_test_active = False
        self.motor_command_speeds = (0,) * 8
        self.motor_pending_operation = None
        self.motor_pending_deadline = 0.0
        self.motor_query_received = False
        self.next_motor_keepalive = 0.0
        self.sensor_pending = False
        self.sensor_pending_deadline = 0.0
        self.sensor_response_received = False
        self.sensor_request_stage = None
        self.test_enabled = False
        self.crash_query_requested = False
        self.crash_pending = False
        self.crash_pending_deadline = 0.0
        self.crash_response_lines = []
        self.test_pending = False
        self.test_pending_deadline = 0.0
        self.next_test_query = 0.0
        self.test_control_snapshot = None
        self.test_i2c_snapshot = None
        self.test_uart_snapshot = None
        self.test_at_snapshot = None
        self.firmware_active = False
        self.joystick_count = 0
        self.next_joystick_poll = 0.0
        self.axis_spins = {}
        self.invert_checks = {}
        self.button_spins = {}
        self.hat_spin = None
        self.link_signals = LinkSignals()
        self.link_signals.connected.connect(self._connected)
        self.link_signals.failed.connect(self._connect_failed)
        self.link_signals.stream_event_received.connect(
            self._stream_event_received)
        self.link_signals.receive_failed.connect(self._receive_failed)
        self.link_signals.firmware_status.connect(self._firmware_status)
        self.link_signals.firmware_progress.connect(self._firmware_progress)
        self.link_signals.firmware_finished.connect(
            self._firmware_finished)
        self.link_signals.firmware_failed.connect(self._firmware_failed)

        self._build_ui()
        self._load_joystick_config()
        self._connect_config_signals()
        pygame.init()
        pygame.joystick.init()
        self.refresh_serial_ports()
        self.refresh_joysticks()

        self.control_timer = QTimer(self)
        self.control_timer.timeout.connect(self._control_tick)
        self.control_timer.start(round(SEND_PERIOD_S * 1000))
        self.log("地面站已启动，默认保持锁定")
        if self.session_recorder.path is not None:
            self.log(f"自动日志文件：{self.session_recorder.path}")
        else:
            self.log(f"自动日志创建失败：{self.session_recorder.error}")
        if smoke_test:
            QTimer.singleShot(3000, self.close)

    @staticmethod
    def _panel() -> QFrame:
        frame = QFrame()
        frame.setObjectName("panel")
        return frame

    @staticmethod
    def _section(text: str) -> QLabel:
        label = QLabel(text)
        label.setObjectName("section")
        return label

    @staticmethod
    def _muted(text: str) -> QLabel:
        label = QLabel(text)
        label.setObjectName("muted")
        return label

    def _joystick_config_path(self) -> Path:
        return Path(__file__).resolve().parent / "joystick_config.json"

    @staticmethod
    def _clamp_spin(spin, value) -> None:
        if spin is None or not isinstance(value, int):
            return
        spin.setValue(max(spin.minimum(), min(spin.maximum(), value)))

    def _load_joystick_config(self) -> None:
        path = self._joystick_config_path()
        if not path.exists():
            return
        try:
            config = json.loads(path.read_text(encoding="utf-8"))
        except (OSError, ValueError) as exc:
            self.log(f"手柄配置读取失败：{exc}")
            return
        axes = config.get("axes")
        if isinstance(axes, dict):
            for name in ("lx", "ly", "rx", "ry"):
                item = axes.get(name)
                if isinstance(item, dict):
                    self._clamp_spin(self.axis_spins.get(name), item.get("id"))
                    check = self.invert_checks.get(name)
                    if check is not None and isinstance(
                            item.get("inverted"), bool):
                        check.setChecked(item["inverted"])
        buttons = config.get("buttons")
        if isinstance(buttons, dict):
            for name in self.previous_buttons:
                self._clamp_spin(self.button_spins.get(name),
                                 buttons.get(name))
        hats = config.get("hats")
        if isinstance(hats, dict):
            self._clamp_spin(self.hat_spin, hats.get("attitude"))
        deadzone = config.get("deadzone")
        if isinstance(deadzone, (int, float)):
            self.deadzone_spin.setValue(float(deadzone))

    def _save_joystick_config(self, *_args) -> None:
        config = {
            "axes": {
                name: {
                    "id": self.axis_spins[name].value(),
                    "inverted": self.invert_checks[name].isChecked(),
                }
                for name in ("lx", "ly", "rx", "ry")
            },
            "buttons": {
                name: self.button_spins[name].value()
                for name in self.previous_buttons
            },
            "hats": {
                "attitude": self.hat_spin.value(),
            },
            "deadzone": self.deadzone_spin.value(),
        }
        try:
            self._joystick_config_path().write_text(
                json.dumps(config, indent=2, ensure_ascii=False),
                encoding="utf-8",
            )
        except OSError as exc:
            self.log(f"手柄配置保存失败：{exc}")

    def _connect_config_signals(self) -> None:
        for name in ("lx", "ly", "rx", "ry"):
            self.axis_spins[name].valueChanged.connect(
                self._save_joystick_config)
            self.invert_checks[name].toggled.connect(
                self._save_joystick_config)
        for name in self.previous_buttons:
            self.button_spins[name].valueChanged.connect(
                self._save_joystick_config)
        self.hat_spin.valueChanged.connect(self._save_joystick_config)
        self.deadzone_spin.valueChanged.connect(self._save_joystick_config)

    def _build_ui(self) -> None:
        root = QWidget()
        root.setObjectName("root")
        self.setCentralWidget(root)
        page = QVBoxLayout(root)
        page.setContentsMargins(20, 16, 20, 16)
        page.setSpacing(12)

        header = QHBoxLayout()
        title = QLabel("FangZhou AUV 地面站")
        title.setObjectName("title")
        header.addWidget(title)
        header.addStretch()
        self.link_status = QLabel("链路断开")
        self.gamepad_status = QLabel("手柄未连接")
        self.test_status = QLabel("TEST 关闭")
        self.rate_label = QLabel("TX 0 Hz")
        for label in (self.link_status, self.gamepad_status,
                      self.test_status, self.rate_label):
            header.addWidget(label)
        page.addLayout(header)

        link_panel = self._panel()
        link_layout = QHBoxLayout(link_panel)
        link_layout.setContentsMargins(14, 10, 14, 10)
        link_layout.addWidget(self._section("通信链路"))
        self.serial_radio = QRadioButton("串口")
        self.tcp_radio = QRadioButton("TCP")
        self.tcp_radio.setChecked(True)
        self.link_mode_group = QButtonGroup(self)
        self.link_mode_group.addButton(self.serial_radio, 0)
        self.link_mode_group.addButton(self.tcp_radio, 1)
        self.link_mode_group.buttonClicked.connect(self._show_link_page)
        link_layout.addWidget(self.serial_radio)
        link_layout.addWidget(self.tcp_radio)

        self.link_stack = QStackedWidget()
        serial_page = QWidget()
        serial_layout = QHBoxLayout(serial_page)
        serial_layout.setContentsMargins(0, 0, 0, 0)
        self.serial_combo = QComboBox()
        self.serial_combo.setMinimumWidth(130)
        refresh_serial = QPushButton("刷新串口")
        refresh_serial.clicked.connect(self.refresh_serial_ports)
        self.baud_edit = QLineEdit(str(DEFAULT_BAUD))
        self.baud_edit.setMaximumWidth(90)
        serial_layout.addWidget(self.serial_combo)
        serial_layout.addWidget(refresh_serial)
        serial_layout.addWidget(self.baud_edit)
        serial_layout.addStretch()

        tcp_page = QWidget()
        tcp_layout = QHBoxLayout(tcp_page)
        tcp_layout.setContentsMargins(0, 0, 0, 0)
        self.host_edit = QLineEdit(DEFAULT_HOST)
        self.host_edit.setMinimumWidth(160)
        self.port_edit = QLineEdit(str(DEFAULT_PORT))
        self.port_edit.setMaximumWidth(80)
        tcp_layout.addWidget(self.host_edit)
        tcp_layout.addWidget(self.port_edit)
        tcp_layout.addStretch()
        self.link_stack.addWidget(serial_page)
        self.link_stack.addWidget(tcp_page)
        self.link_stack.setCurrentIndex(1)
        link_layout.addWidget(self.link_stack, 1)

        self.connect_button = QPushButton("连接")
        self.connect_button.setObjectName("connect")
        self.connect_button.clicked.connect(self.toggle_connection)
        link_layout.addWidget(self.connect_button)
        self.firmware_button = QPushButton("固件升级")
        self.firmware_button.clicked.connect(self.start_firmware_upgrade)
        link_layout.addWidget(self.firmware_button)
        self.test_button = QPushButton("TEST")
        self.test_button.clicked.connect(self.request_test_snapshot)
        link_layout.addWidget(self.test_button)
        self.firmware_progress = QProgressBar()
        self.firmware_progress.setRange(0, 100)
        self.firmware_progress.setValue(0)
        self.firmware_progress.setFixedWidth(150)
        self.firmware_progress.hide()
        link_layout.addWidget(self.firmware_progress)
        page.addWidget(link_panel)

        self.main_tabs = QTabWidget()
        control_tab = QWidget()
        control_tab_layout = QVBoxLayout(control_tab)
        control_tab_layout.setContentsMargins(0, 8, 0, 0)

        body = QHBoxLayout()
        body.setSpacing(12)
        instrument_panel = self._panel()
        instrument_layout = QVBoxLayout(instrument_panel)
        instrument_layout.setContentsMargins(14, 12, 14, 12)
        instrument_layout.addWidget(self._section("摇杆输入"))
        scopes = QHBoxLayout()
        self.left_scope = AxisScope("左摇杆", "LX", "LY")
        self.right_scope = AxisScope("右摇杆", "RX", "RY")
        scopes.addWidget(self.left_scope, 1)
        scopes.addWidget(self.right_scope, 1)
        instrument_layout.addLayout(scopes, 1)

        attitude_row = QHBoxLayout()
        attitude_row.addStretch()
        attitude_pad = QGridLayout()
        self.roll_target_label = QLabel()
        self.pitch_target_label = QLabel()
        self.roll_target_label.setObjectName("data")
        self.pitch_target_label.setObjectName("data")
        attitude_pad.addWidget(self.roll_target_label, 0, 0, 1, 3)
        attitude_pad.addWidget(self.pitch_target_label, 1, 0, 1, 3)
        attitude_actions = (
            ("Pitch+", 2, 1, "pitch", 1.0),
            ("Roll-", 3, 0, "roll", -1.0),
            ("复位", 3, 1, "reset", 0.0),
            ("Roll+", 3, 2, "roll", 1.0),
            ("Pitch-", 4, 1, "pitch", -1.0),
        )
        for label, row, column, axis, delta in attitude_actions:
            button = QPushButton(label)
            button.setFixedSize(58, 30)
            if axis == "reset":
                button.clicked.connect(self._reset_attitude_targets)
            else:
                button.setAutoRepeat(True)
                button.setAutoRepeatDelay(500)
                button.setAutoRepeatInterval(150)
                button.clicked.connect(
                    lambda _checked=False, name=axis, value=delta:
                        self._adjust_attitude(name, value))
            attitude_pad.addWidget(button, row, column)
        attitude_row.addLayout(attitude_pad)
        attitude_row.addStretch()
        instrument_layout.addLayout(attitude_row)
        self._update_attitude_target_labels()

        self.gamepad_mapping_page = QWidget()
        mapping_page = QVBoxLayout(self.gamepad_mapping_page)
        mapping_page.setContentsMargins(20, 18, 20, 18)
        mapping_page.addWidget(self._section("手柄轴与按键映射"))
        mapping = QGridLayout()
        mapping.addWidget(self._muted("轴映射"), 0, 0, 1, 3)
        defaults = {"lx": (0, True), "ly": (1, True),
                    "rx": (2, False), "ry": (3, True)}
        for column, (name, (axis_id, inverted)) in enumerate(
                defaults.items()):
            base = column * 3
            mapping.addWidget(QLabel(name.upper()), 1, base)
            spin = QSpinBox()
            spin.setRange(0, 9)
            spin.setValue(axis_id)
            spin.setMaximumWidth(52)
            check = QCheckBox("反向")
            check.setChecked(inverted)
            self.axis_spins[name] = spin
            self.invert_checks[name] = check
            mapping.addWidget(spin, 1, base + 1)
            mapping.addWidget(check, 1, base + 2)
        mapping.setColumnStretch(12, 1)
        mapping_page.addLayout(mapping)

        button_mapping = QGridLayout()
        button_mapping.addWidget(self._muted("按键映射"), 0, 0, 1, 2)
        button_defaults = {
            "start": 7, "back": 6, "lb": 4, "rb": 5,
            "roll_dec": -1, "roll_inc": -1,
            "pitch_dec": -1, "pitch_inc": -1,
            "tilt_reset": 8,
        }
        for index, (name, button_id) in enumerate(button_defaults.items()):
            row = 1 + index // 5
            column = (index % 5) * 2
            button_mapping.addWidget(QLabel(name.upper()), row, column)
            spin = QSpinBox()
            spin.setRange(-1, 31)
            spin.setValue(button_id)
            spin.setMaximumWidth(52)
            spin.setToolTip("-1 disables this button mapping")
            self.button_spins[name] = spin
            button_mapping.addWidget(spin, row, column + 1)
        hat_row = 1 + (len(button_defaults) + 4) // 5
        button_mapping.addWidget(QLabel("ATTITUDE HAT"), hat_row, 0)
        self.hat_spin = QSpinBox()
        self.hat_spin.setRange(-1, 7)
        self.hat_spin.setValue(0)
        self.hat_spin.setMaximumWidth(52)
        self.hat_spin.setToolTip("pygame hat index; -1 disables the D-pad")
        button_mapping.addWidget(self.hat_spin, hat_row, 1)
        mapping_page.addLayout(button_mapping)
        mapping_page.addWidget(self._muted(
            "-1 表示禁用；点 TEST 后按键或方向帽，日志会打印编号"))
        self.raw_axis_label = QLabel("原始轴：未检测到手柄")
        self.raw_axis_label.setObjectName("data")
        mapping_page.addWidget(self.raw_axis_label)
        self.raw_button_label = QLabel(
            "最近按键：按下手柄按键或方向帽即可识别")
        self.raw_button_label.setObjectName("data")
        mapping_page.addWidget(self.raw_button_label)
        mapping_page.addStretch()
        body.addWidget(instrument_panel, 3)

        control_panel = self._panel()
        control_layout = QVBoxLayout(control_panel)
        control_layout.setContentsMargins(14, 12, 14, 12)
        control_layout.addWidget(self._section("运行控制"))
        self.state_label = QLabel("LOCKED")
        self.state_label.setObjectName("state")
        self.state_label.setAlignment(Qt.AlignCenter)
        control_layout.addWidget(self.state_label)
        actions = QGridLayout()
        arm_button = QPushButton("解锁")
        arm_button.setObjectName("arm")
        arm_button.clicked.connect(self.arm)
        disarm_button = QPushButton("锁定")
        disarm_button.clicked.connect(self.disarm)
        estop_button = QPushButton("急停")
        estop_button.setObjectName("estop")
        estop_button.clicked.connect(self.emergency_stop)
        actions.addWidget(arm_button, 0, 0)
        actions.addWidget(disarm_button, 0, 1)
        actions.addWidget(estop_button, 0, 2)
        control_layout.addLayout(actions)

        gear_row = QHBoxLayout()
        gear_row.addWidget(self._muted("挡位"))
        gear_row.addStretch()
        self.gear_group = QButtonGroup(self)
        self.gear_buttons = []
        for gear in range(3):
            button = QRadioButton(str(gear))
            self.gear_group.addButton(button, gear)
            self.gear_buttons.append(button)
            gear_row.addWidget(button)
        self.gear_buttons[2].setChecked(True)
        control_layout.addLayout(gear_row)

        control_layout.addWidget(self._muted("手柄"))
        joystick_row = QHBoxLayout()
        self.joystick_combo = QComboBox()
        self.joystick_combo.currentIndexChanged.connect(self.select_joystick)
        joystick_row.addWidget(self.joystick_combo, 1)
        joystick_refresh = QPushButton("刷新")
        joystick_refresh.clicked.connect(self.refresh_joysticks)
        joystick_row.addWidget(joystick_refresh)
        control_layout.addLayout(joystick_row)

        deadzone_row = QHBoxLayout()
        deadzone_row.addWidget(self._muted("摇杆死区"))
        self.deadzone_spin = QDoubleSpinBox()
        self.deadzone_spin.setRange(0.0, 0.25)
        self.deadzone_spin.setSingleStep(0.01)
        self.deadzone_spin.setValue(0.08)
        deadzone_row.addStretch()
        deadzone_row.addWidget(self.deadzone_spin)
        control_layout.addLayout(deadzone_row)

        control_layout.addStretch()
        control_layout.addWidget(self._muted(
            "Start 解锁 / Back 锁定 / LB-RB 换挡"))
        body.addWidget(control_panel, 2)
        control_tab_layout.addLayout(body, 1)
        self.main_tabs.addTab(control_tab, "运行控制")
        self.main_tabs.addTab(self.gamepad_mapping_page, "手柄映射")
        self.main_tabs.addTab(self._build_pid_page(), "PID 参数")
        self.main_tabs.addTab(self._build_sensor_page(), "传感器")
        self.main_tabs.addTab(self._build_motor_page(), "电机测试")
        page.addWidget(self.main_tabs, 1)

        log_panel = self._panel()
        log_layout = QVBoxLayout(log_panel)
        log_layout.setContentsMargins(14, 10, 14, 10)
        log_header = QHBoxLayout()
        log_header.addWidget(self._section("通信日志"))
        log_header.addStretch()
        self.sequence_label = QLabel("SEQ 0")
        self.sequence_label.setObjectName("data")
        log_header.addWidget(self.sequence_label)
        log_layout.addLayout(log_header)
        self.log_text = QTextEdit()
        self.log_text.setReadOnly(True)
        self.log_text.setMaximumHeight(120)
        log_layout.addWidget(self.log_text)
        page.addWidget(log_panel)

    def _build_pid_page(self) -> QWidget:
        widget = QWidget()
        layout = QVBoxLayout(widget)
        layout.setContentsMargins(0, 8, 0, 0)

        actions = QHBoxLayout()
        query_all = QPushButton("查询全部 9 环")
        query_all.clicked.connect(self.query_all_pid)
        query_selected = QPushButton("查询选中环")
        query_selected.clicked.connect(self.query_selected_pid)
        write_selected = QPushButton("写入选中环")
        write_selected.setObjectName("connect")
        write_selected.clicked.connect(self.write_selected_pid)
        actions.addWidget(query_all)
        actions.addWidget(query_selected)
        actions.addWidget(write_selected)
        actions.addStretch()
        layout.addLayout(actions)

        headers = PID_TABLE_HEADERS
        self.pid_table = QTableWidget(len(PID_LOOP_NAMES), len(headers))
        self.pid_table.setHorizontalHeaderLabels(headers)
        self.pid_table.setSelectionBehavior(QAbstractItemView.SelectRows)
        self.pid_table.setSelectionMode(QAbstractItemView.SingleSelection)
        self.pid_table.setAlternatingRowColors(True)
        self.pid_table.verticalHeader().setVisible(False)
        for row, loop_name in enumerate(PID_LOOP_DISPLAY_NAMES):
            loop_item = QTableWidgetItem(loop_name)
            loop_item.setFlags(loop_item.flags() & ~Qt.ItemIsEditable)
            self.pid_table.setItem(row, 0, loop_item)
            for column in range(1, len(headers)):
                self.pid_table.setItem(row, column, QTableWidgetItem(""))
        self.pid_table.selectRow(0)
        layout.addWidget(self.pid_table, 1)

        self.pid_status = self._muted("尚未读取控制器参数")
        layout.addWidget(self.pid_status)
        QTimer.singleShot(0, self._resize_pid_table)
        return widget

    def _build_motor_page(self) -> QWidget:
        widget = QWidget()
        layout = QVBoxLayout(widget)
        layout.setContentsMargins(0, 8, 0, 0)

        actions = QHBoxLayout()
        apply_button = QPushButton("应用 8 路输出")
        apply_button.setObjectName("connect")
        apply_button.clicked.connect(self.apply_motor_test)
        query_button = QPushButton("查询当前输出")
        query_button.clicked.connect(self.query_motor_test)
        stop_button = QPushButton("全部停止")
        stop_button.setObjectName("estop")
        stop_button.clicked.connect(self.stop_motor_test)
        actions.addWidget(apply_button)
        actions.addWidget(query_button)
        actions.addStretch()
        actions.addWidget(stop_button)
        layout.addLayout(actions)

        motor_names = (
            ("H1", "PA6 / TIM3_CH1"),
            ("H2", "PA7 / TIM3_CH2"),
            ("H3", "PB0 / TIM3_CH3"),
            ("H4", "PB1 / TIM3_CH4"),
            ("V1", "PD12 / TIM4_CH1"),
            ("V2", "PD13 / TIM4_CH2"),
            ("V3", "PD14 / TIM4_CH3"),
            ("V4", "PD15 / TIM4_CH4"),
        )
        self.motor_table = QTableWidget(8, 3)
        self.motor_table.setHorizontalHeaderLabels(
            ("推进器", "PWM 通道", "速度 (-1000...1000)"))
        self.motor_table.setSelectionMode(QAbstractItemView.NoSelection)
        self.motor_table.verticalHeader().setVisible(False)
        self.motor_table.horizontalHeader().setStretchLastSection(True)
        for row, (name, channel) in enumerate(motor_names):
            motor_item = QTableWidgetItem(f"{row + 1} / {name}")
            motor_item.setFlags(motor_item.flags() & ~Qt.ItemIsEditable)
            channel_item = QTableWidgetItem(channel)
            channel_item.setFlags(channel_item.flags() & ~Qt.ItemIsEditable)
            speed_spin = QSpinBox()
            speed_spin.setRange(-1000, 1000)
            speed_spin.setSingleStep(10)
            speed_spin.setValue(0)
            self.motor_table.setItem(row, 0, motor_item)
            self.motor_table.setItem(row, 1, channel_item)
            self.motor_table.setCellWidget(row, 2, speed_spin)
            self.motor_table.setRowHeight(row, 42)
            self.motor_speed_spins.append(speed_spin)
        self.motor_table.setColumnWidth(0, 150)
        self.motor_table.setColumnWidth(1, 240)
        layout.addWidget(self.motor_table, 1)
        self.motor_status = self._muted("全部推进器已停止")
        layout.addWidget(self.motor_status)
        return widget

    def _build_sensor_page(self) -> QWidget:
        widget = QWidget()
        layout = QVBoxLayout(widget)
        layout.setContentsMargins(0, 8, 0, 0)

        actions = QHBoxLayout()
        query_button = QPushButton("查询传感器与控制目标")
        query_button.setObjectName("connect")
        query_button.clicked.connect(self.query_sensor)
        actions.addWidget(query_button)
        actions.addStretch()
        layout.addLayout(actions)

        rows = (
            ("有效状态", "--"),
            ("温度", "--"),
            ("深度", "--"),
            ("横滚角 Roll", "--"),
            ("俯仰角 Pitch", "--"),
            ("偏航角 Yaw", "--"),
        )
        self.sensor_table = QTableWidget(len(rows), 2)
        self.sensor_table.setHorizontalHeaderLabels(("数据项", "当前值"))
        self.sensor_table.setSelectionMode(QAbstractItemView.NoSelection)
        self.sensor_table.verticalHeader().setVisible(False)
        self.sensor_table.horizontalHeader().setStretchLastSection(True)
        self.sensor_value_items = []
        for row, (name, value) in enumerate(rows):
            name_item = QTableWidgetItem(name)
            value_item = QTableWidgetItem(value)
            name_item.setFlags(name_item.flags() & ~Qt.ItemIsEditable)
            value_item.setFlags(value_item.flags() & ~Qt.ItemIsEditable)
            self.sensor_table.setItem(row, 0, name_item)
            self.sensor_table.setItem(row, 1, value_item)
            self.sensor_table.setRowHeight(row, 44)
            self.sensor_value_items.append(value_item)
        self.sensor_table.setColumnWidth(0, 260)
        layout.addWidget(self.sensor_table, 1)
        self.sensor_status = self._muted("尚未查询传感器")
        layout.addWidget(self.sensor_status)
        return widget

    def _resize_pid_table(self) -> None:
        if not hasattr(self, "pid_table"):
            return

        scale = min(self.width() / 1080.0, self.height() / 760.0)
        font_size = max(14, min(20, round(14 * scale)))
        self._pid_table_font_size = font_size
        self.pid_table.setStyleSheet(
            "QTableWidget { font-size: %dpx; }"
            "QHeaderView::section { font-size: %dpx; font-weight: 600; }"
            % (font_size, font_size))

        header = self.pid_table.horizontalHeader()
        header.setMinimumHeight(max(34, round(36 * scale)))

        viewport_width = max(0, self.pid_table.viewport().width())
        unit_width = max(105, viewport_width // 13)
        self.pid_table.setColumnWidth(0, max(220, unit_width * 2))
        for column in range(1, self.pid_table.columnCount()):
            self.pid_table.setColumnWidth(column, unit_width)

        viewport_height = max(0, self.pid_table.viewport().height())
        row_height = max(34, min(62, viewport_height // len(PID_LOOP_NAMES)))
        for row in range(self.pid_table.rowCount()):
            self.pid_table.setRowHeight(row, row_height)

    def resizeEvent(self, event) -> None:
        super().resizeEvent(event)
        QTimer.singleShot(0, self._resize_pid_table)

    def log(self, message: str) -> None:
        self.session_recorder.record("EVENT", message)
        self.log_text.append(f"[{time.strftime('%H:%M:%S')}] {message}")

    def request_test_snapshot(self) -> None:
        if self.transport is None:
            self.log("TEST 启动失败：通信链路未连接")
            return
        if self.firmware_active:
            self.log("TEST 启动失败：正在进行固件升级")
            return
        if self.crash_pending or self.test_pending:
            self.log("TEST 查询失败：上一条查询尚未完成")
            return
        self._set_test_enabled(True)
        self.test_button.setText("TEST")
        self._test_tick(time.monotonic())

    def _set_test_enabled(self, enabled: bool) -> None:
        self.test_enabled = enabled
        self.crash_query_requested = enabled
        self.crash_pending = False
        self.crash_pending_deadline = 0.0
        self.crash_response_lines = []
        self.test_pending = False
        self.test_pending_deadline = 0.0
        self.next_test_query = float("inf") if enabled else 0.0
        self.test_control_snapshot = None
        self.test_i2c_snapshot = None
        self.test_uart_snapshot = None
        self.test_at_snapshot = None
        self.test_button.setText("TEST")
        self.test_status.setText("TEST 等待查询" if enabled else "TEST 关闭")
        self.test_status.setToolTip("")

    def _test_request_failed(self, reason: str) -> None:
        self.test_pending = False
        self.test_pending_deadline = 0.0
        self.test_control_snapshot = None
        self.test_i2c_snapshot = None
        self.test_uart_snapshot = None
        self.test_at_snapshot = None
        self.next_test_query = float("inf")
        self.test_enabled = False
        self.test_status.setText("TEST 失败")
        self.test_status.setToolTip(reason)
        self.log(f"TEST 查询失败：{reason}")

    @staticmethod
    def _describe_control_test(snapshot: TestControlSnapshot) -> str:
        error_names = {
            1: "第二帧头错误",
            2: "控制帧头无效",
            3: "控制帧 CRC 错误",
            4: "控制负载无效",
            5: "控制帧入队失败",
            6: "控制指令超时",
            7: "AT 电机测试仍占用推进器",
            8: "传感器反馈读取失败",
            9: "控制参数错误",
            10: "控制状态错误",
            11: "控制反馈错误",
            12: "控制电机执行错误",
            13: "电机适配层写入失败",
        }
        if snapshot.motor_test_active:
            return "AT 电机测试仍占用推进器"
        if snapshot.error:
            return error_names.get(snapshot.error,
                                   f"控制错误码 {snapshot.error}")
        if snapshot.frame_count == 0:
            return "未收到有效控制帧"
        if not snapshot.link_active:
            return "控制帧已收到，但控制任务判定链路超时"
        if not snapshot.flags & FLAG_ARMED:
            return "控制帧已收到，但 FLAGS 未解锁"
        if snapshot.bits == 0 and snapshot.complete_count > 0:
            return "控制链路完整"
        if snapshot.progress_age_ms < 200:
            return "控制链路正在处理"
        stages = (
            (0, "未识别第一帧头 0xAA"),
            (1, "未识别第二帧头 0x55"),
            (2, "控制帧头校验未通过"),
            (3, "CRC 校验未通过"),
            (4, "未识别为控制消息"),
            (5, "控制负载校验未通过"),
            (6, "控制帧未进入队列"),
            (7, "控制任务未取出控制帧"),
            (8, "控制任务链路未激活"),
            (9, "控制帧未携带解锁标志"),
            (10, "AT 电机测试占用未释放"),
            (11, "未读到传感器反馈"),
            (12, "PID 或混控未完成"),
        )
        for bit, description in stages:
            if not snapshot.bits & (1 << bit):
                return description
        for motor in range(8):
            if not snapshot.bits & (1 << (16 + motor)):
                return f"第 {motor + 1} 路电机写入未完成"
        return f"控制链位图异常 0x{snapshot.bits:08X}"

    @staticmethod
    def _describe_i2c_test(snapshot: TestI2cSnapshot) -> str:
        error_names = {
            1: "I2C 互斥锁获取失败",
            2: "I2C HAL 传输失败",
            3: "I2C DMA 启动失败",
            4: "I2C DMA 等待超时",
            5: "I2C DMA 返回失败",
            6: "I2C 互斥锁释放失败",
        }
        if snapshot.error:
            return error_names.get(snapshot.error,
                                   f"I2C 错误码 {snapshot.error}")
        if snapshot.bits and snapshot.progress_age_ms >= 200:
            stages = (
                (0, "I2C 请求尚未开始"),
                (1, "I2C 卡在互斥锁获取"),
                (2, "I2C 卡在 HAL 传输启动"),
                (3, "I2C 卡在传输完成等待"),
                (4, "I2C 卡在互斥锁释放"),
            )
            for bit, description in stages:
                if not snapshot.bits & (1 << bit):
                    return description
        if snapshot.bits:
            return "I2C 事务正在处理"
        if snapshot.failure_count:
            return (f"I2C 当前空闲，历史失败 {snapshot.failure_count} 次，"
                    f"最近位图 0x{snapshot.failure_bits:02X}")
        return "I2C 链路正常"

    @staticmethod
    def _describe_i2c_hal_error(error_code: int) -> str:
        if error_code == 0:
            return "NONE"
        names = [
            name for bit, name in I2C_HAL_ERROR_NAMES.items()
            if 0 != (error_code & bit)
        ]
        return "|".join(names) if names else "UNKNOWN"

    @staticmethod
    def _describe_at_test(snapshot: TestAtSnapshot) -> str:
        stages = (
            "AT 行已进入参数队列",
            "parameter 线程已取出消息",
            "AT 命令表已匹配",
            "PIDGET 处理函数已进入",
            "PID 整环回包函数已进入",
            "PID 配置读取已返回",
            "PID 回包格式化已完成",
            "UART 文本发送已进入",
            "UART TX 互斥锁已获取",
            "UART TX 已完成",
            "PIDGET 处理已完成",
        )
        if snapshot.bits == 0:
            return "尚未记录普通 AT 命令"
        highest = snapshot.bits.bit_length() - 1
        if highest < len(stages):
            return stages[highest]
        return f"未知阶段 bit {highest}"

    @staticmethod
    def _describe_test_stage(snapshot: TestStageSnapshot) -> str:
        stages = (
            "TEST 处理函数已进入",
            "准备读取控制快照",
            "控制快照读取完成",
            "控制应答格式化完成",
            "控制应答发送完成",
            "I2C 应答格式化完成",
            "I2C 应答发送完成",
            "UART 快照读取完成",
            "UART 应答格式化完成",
            "UART 应答发送完成",
            "AT 应答格式化完成",
            "AT 应答发送完成",
            "TEST 应答完整结束",
        )
        if snapshot.bits == 0:
            return "尚未进入 TEST 处理函数"
        highest = snapshot.bits.bit_length() - 1
        if highest < len(stages):
            return stages[highest]
        return f"未知阶段 bit {highest}"

    @staticmethod
    def _describe_parameter_debug(snapshot: ParameterDebugSnapshot) -> str:
        stages = (
            "正在等待参数队列",
            "参数队列等待已返回",
            "已取到参数消息",
            "参数消息处理已返回",
            "电机测试超时检查已返回",
        )
        states = {
            0: "Inactive",
            1: "Ready",
            2: "Running",
            3: "Blocked/Suspended",
            4: "Terminated",
            0xFFFFFFFF: "Error",
        }
        if snapshot.bits == 0:
            stage = "上一轮已完整结束，尚未开始下一轮"
        else:
            highest = snapshot.bits.bit_length() - 1
            stage = stages[highest] if highest < len(stages) else \
                f"未知阶段 bit {highest}"
        state = states.get(
            snapshot.thread_state,
            f"未知状态 {snapshot.thread_state}")
        return f"{stage}；线程={state}"

    @staticmethod
    def _describe_temp_depth_debug(bits: int) -> str:
        stages = (
            (8, "初始化已返回"),
            (7, "正在初始化"),
            (6, "周期超时，未进入延时"),
            (5, "采样周期完成"),
            (4, "周期延时已返回"),
            (3, "正在周期延时"),
            (2, "数据回调已返回"),
            (1, "传感器采样已返回"),
            (0, "正在读取传感器"),
        )
        if bits == 0:
            return "尚未进入线程"
        for bit, text in stages:
            if bits & (1 << bit):
                return text
        return "未知阶段"

    @staticmethod
    def _describe_imu_debug(bits: int) -> str:
        stages = (
            (9, "恢复延时已返回"),
            (8, "正在恢复传感器"),
            (7, "采样周期完成"),
            (6, "周期延时已返回"),
            (5, "正在周期延时"),
            (4, "数据回调已返回"),
            (3, "传感器采样已返回"),
            (2, "正在读取传感器"),
            (1, "初始化已返回"),
            (0, "正在初始化"),
        )
        if bits == 0:
            return "尚未进入线程"
        for bit, text in stages:
            if bits & (1 << bit):
                return text
        return "未知阶段"

    def _complete_test_request(self) -> None:
        control = self.test_control_snapshot
        i2c = self.test_i2c_snapshot
        uart = self.test_uart_snapshot
        at = self.test_at_snapshot
        if control is None or i2c is None or uart is None or at is None:
            self._test_request_failed("诊断应答不完整")
            return
        control_text = self._describe_control_test(control)
        i2c_text = self._describe_i2c_test(i2c)
        uart_text = ("UART RX 正常" if uart.error_count == 0 else
                     "UART RX 已自动恢复")
        at_text = self._describe_at_test(at)
        if uart.recovery_pending or uart.recovery_failure_count:
            uart_text = "UART RX 恢复异常"
        test_ok = control_text == "控制链路完整" and not i2c.error \
            and not i2c.bits and not uart.recovery_pending \
            and not uart.recovery_failure_count
        self.test_status.setText("TEST 正常" if test_ok else "TEST 查看日志")
        self.test_status.setToolTip(
            f"{control_text}；{i2c_text}；{uart_text}；{at_text}")
        damping_text = (
            f"DAMP={int(control.attitude_damping_active)}，"
            f"DAMP_MS={control.damping_stable_ms}，"
            f"ROLL_T={control.target_roll_deg:.2f}，"
            f"PITCH_T={control.target_pitch_deg:.2f}，"
            f"YAW_T={control.target_yaw_deg:.2f}"
            if control.damping_diagnostic_available
            else "DAMP=UNAVAILABLE（旧固件）"
        )
        self.log(
            f"TEST 控制：{control_text}；BITS=0x{control.bits:08X}，"
            f"FLAGS=0x{control.flags:02X}，AXIS={control.axis}，"
            f"OUT={control.motor_output}，FRAMES={control.frame_count}，"
            f"DONE={control.complete_count}，DROP={control.disconnect_count}，"
            f"DLINK={control.disconnect_link_count}，"
            f"DSTATE={control.disconnect_state_count}，"
            f"DFB={control.disconnect_feedback_count}，"
            f"DMOTOR={control.disconnect_motor_count}，"
            f"DPARAM={control.disconnect_parameter_count}，"
            f"{damping_text}")
        self.log(
            f"TEST I2C：{i2c_text}；BITS=0x{i2c.bits:02X}，"
            f"LAST=0x{i2c.failure_bits:02X}，DONE={i2c.complete_count}，"
            f"FAIL={i2c.failure_count}，RECOVER={i2c.recovery_count}，"
            f"RECOVER_FAIL={i2c.recovery_failure_count}，"
            f"HAL={i2c.hal_status}，HAL_ERR=0x{i2c.hal_error:08X}，"
            f"STATE=0x{i2c.hal_state:08X}，"
            f"SR1=0x{i2c.sr1:04X}，SR2=0x{i2c.sr2:04X}，"
            f"DUR={i2c.failure_duration_ms} ms，"
            f"MUTEX={i2c.mutex_wait_ms} ms，"
            f"PULSES={i2c.recovery_clock_pulses}，"
            f"SCL={i2c.scl}，SDA={i2c.sda}，BUSY={i2c.busy}")
        self.log(
            f"TEST I2C HAL_ERR={i2c.hal_error:08X} "
            f"{self._describe_i2c_hal_error(i2c.hal_error)}")
        self.log(
            f"TEST UART：{uart_text}；ERR=0x{uart.last_error:08X}，"
            f"ERRORS={uart.error_count}，ORE={uart.overrun_count}，"
            f"FE={uart.framing_count}，NE={uart.noise_count}，"
            f"PE={uart.parity_count}，RECOVER={uart.recovery_count}，"
            f"FAIL={uart.recovery_failure_count}，"
            f"PENDING={int(uart.recovery_pending)}")
        self.log(f"TEST AT：{at_text}；BITS=0x{at.bits:08X}")
        self.test_pending = False
        self.test_pending_deadline = 0.0
        self.test_control_snapshot = None
        self.test_i2c_snapshot = None
        self.test_uart_snapshot = None
        self.test_at_snapshot = None
        self.next_test_query = float("inf")
        self.test_enabled = False

    def _start_crash_query(self, now: float) -> None:
        try:
            self.transport.send(build_crash_query_command())
        except Exception as exc:
            self.crash_query_requested = False
            self.next_test_query = now
            self.log(f"复位留痕查询发送失败：{exc}")
            return
        self.crash_query_requested = False
        self.crash_pending = True
        self.crash_pending_deadline = now + CRASH_REQUEST_TIMEOUT_S
        self.crash_response_lines = []
        self.test_status.setText("TEST 读取复位留痕")

    def _finish_crash_query(self, reason=None) -> None:
        if reason is not None:
            self.log(f"复位留痕查询失败：{reason}")
        elif not self.crash_response_lines:
            self.log("复位留痕查询未返回记录")
        self.crash_pending = False
        self.crash_pending_deadline = 0.0
        self.crash_response_lines = []
        if self.test_enabled:
            self.next_test_query = time.monotonic()

    def _handle_crash_at_line(self, line: str) -> bool:
        if not self.crash_pending:
            return False
        if line.startswith(("+CRASH:", "+CRASHTASK:")):
            self.crash_response_lines.append(line)
            self.log(f"复位留痕：{line}")
            return True
        if line == "OK":
            self._finish_crash_query()
            return True
        if line.startswith("ERROR:"):
            self._finish_crash_query(line)
            return True
        return False

    def _handle_test_at_line(self, line: str) -> bool:
        if line.startswith("+PARAMDBG:"):
            try:
                parameter = parse_parameter_debug_line(line)
                description = self._describe_parameter_debug(parameter)
                self.log(
                    f"TEST parameter 主循环：{description}；"
                    f"BITS=0x{parameter.bits:08X}，"
                    f"LOOPS={parameter.loop_count}，"
                    f"STACK_FREE={parameter.stack_free_bytes} 字节，"
                    f"QUEUE={parameter.queue_count}/"
                    f"{parameter.queue_count + parameter.queue_space}，"
                    f"PARSE={parameter.parse_loop_count}，"
                    f"CTRL={parameter.control_loop_count}")
                self.log(
                    "TEST 传感器线程："
                    f"深度={self._describe_temp_depth_debug(parameter.temp_depth_bits)}，"
                    f"BITS=0x{parameter.temp_depth_bits:08X}，"
                    f"LOOPS={parameter.temp_depth_loop_count}；"
                    f"IMU={self._describe_imu_debug(parameter.imu_bits)}，"
                    f"BITS=0x{parameter.imu_bits:08X}，"
                    f"LOOPS={parameter.imu_loop_count}")
            except ValueError as exc:
                self.log(f"TEST parameter 诊断解析失败：{exc}")
            return True
        if line.startswith("+TESTSTAGE:"):
            try:
                stage = parse_test_stage_line(line)
                description = self._describe_test_stage(stage)
                self.log(
                    f"TEST parameter 停止阶段：{description}；"
                    f"BITS=0x{stage.bits:08X}，"
                    f"STACK_FREE={stage.stack_free_bytes} 字节")
            except ValueError as exc:
                self.log(f"TEST 阶段诊断解析失败：{exc}")
            return True
        if not self.test_pending:
            return False
        if line.startswith("+TESTCTRL:"):
            try:
                self.test_control_snapshot = parse_test_control_line(line)
            except ValueError as exc:
                self._test_request_failed(f"{exc}；原始响应：{line}")
            return True
        if line.startswith("+TESTI2C:"):
            try:
                self.test_i2c_snapshot = parse_test_i2c_line(line)
            except ValueError as exc:
                self._test_request_failed(str(exc))
            return True
        if line.startswith("+TESTUART:"):
            try:
                self.test_uart_snapshot = parse_test_uart_line(line)
            except ValueError as exc:
                self._test_request_failed(str(exc))
            return True
        if line.startswith("+TESTAT:"):
            try:
                self.test_at_snapshot = parse_test_at_line(line)
            except ValueError as exc:
                self._test_request_failed(str(exc))
            return True
        if line == "OK":
            self._complete_test_request()
            return True
        if line.startswith("ERROR:"):
            self._test_request_failed(line)
            return True
        return False

    def _test_tick(self, now: float) -> None:
        if self.crash_pending:
            if now >= self.crash_pending_deadline:
                self._finish_crash_query("等待 AT 应答超时")
            return
        if self.test_pending:
            if now >= self.test_pending_deadline:
                self._test_request_failed("等待 AT 应答超时")
            return
        if not self.test_enabled or self.transport is None:
            return
        if (self.firmware_active or
                self.pending_parameter_request is not None or
                self.parameter_requests or self.motor_test_active or
                self.motor_pending_operation is not None or
                self.sensor_pending):
            return
        if self.crash_query_requested:
            self._start_crash_query(now)
            return
        if now < self.next_test_query:
            return
        self.transport.send(build_test_query_command())
        self.test_pending = True
        self.test_pending_deadline = now + TEST_REQUEST_TIMEOUT_S
        self.test_control_snapshot = None
        self.test_i2c_snapshot = None
        self.test_uart_snapshot = None
        self.test_at_snapshot = None
        self.test_status.setText("TEST 查询中")

    def query_sensor(self) -> None:
        if self.transport is None:
            self.log("传感器查询失败：通信链路未连接")
            return
        if self.firmware_active:
            self.log("传感器查询失败：正在进行固件升级")
            return
        if (self.pending_parameter_request is not None or
                self.parameter_requests):
            self.log("传感器查询失败：PID 参数操作尚未完成")
            return
        if (self.motor_test_active or
                self.motor_pending_operation is not None):
            self.log("传感器查询失败：请先停止电机测试")
            return
        if self.sensor_pending:
            self.log("传感器查询失败：上一条查询尚未完成")
            return
        if self.crash_pending or self.test_pending:
            self.log("传感器查询失败：TEST 查询尚未完成")
            return
        try:
            self.transport.send(build_sensor_query_command())
        except Exception as exc:
            self.log(f"传感器查询发送失败：{exc}")
            self.disconnect()
            return
        self.sensor_pending = True
        self.sensor_request_stage = "sensor"
        self.sensor_pending_deadline = (
            time.monotonic() + SENSOR_REQUEST_TIMEOUT_S)
        self.sensor_response_received = False
        self.sensor_status.setText("正在查询传感器...")

    def _handle_sensor_at_line(self, line: str) -> bool:
        if not self.sensor_pending:
            return False
        if self.sensor_request_stage == "sensor" and line.startswith("+SENSOR:"):
            try:
                snapshot = parse_sensor_line(line)
            except ValueError as exc:
                self._sensor_request_failed(str(exc))
                return True
            depth_valid = bool(snapshot.valid_flags & 0x01)
            imu_valid = bool(snapshot.valid_flags & 0x02)
            values = (
                f"深度传感器={'有效' if depth_valid else '无效'}，"
                f"IMU={'有效' if imu_valid else '无效'}",
                (f"{snapshot.temperature_centi_c / 100.0:.2f} °C"
                 if depth_valid else "--"),
                (f"{snapshot.depth_mm / 1000.0:.3f} m / "
                 f"{snapshot.depth_mm} mm"
                 if depth_valid else "--"),
                (f"{snapshot.roll_cdeg / 100.0:.2f}°"
                 if imu_valid else "--"),
                (f"{snapshot.pitch_cdeg / 100.0:.2f}°"
                 if imu_valid else "--"),
                (f"{snapshot.yaw_cdeg / 100.0:.2f}°"
                 if imu_valid else "--"),
            )
            for item, value in zip(self.sensor_value_items, values):
                item.setText(value)
            self.sensor_response_received = True
            return True
        if self.sensor_request_stage == "pid_target" and line.startswith(
                "+PIDTARGET:"):
            try:
                snapshot = parse_pid_target_line(line)
            except ValueError as exc:
                self._sensor_request_failed(str(exc))
                return True
            depth_target_valid = bool(snapshot.valid_flags & 0x01)
            yaw_target_valid = bool(snapshot.valid_flags & 0x02)
            target_values = (
                f"{snapshot.roll_deg:.2f}°",
                f"{snapshot.pitch_deg:.2f}°",
                (f"{snapshot.yaw_deg:.2f}°" if yaw_target_valid else "--"),
                (f"{snapshot.depth_m:.3f} m"
                 if depth_target_valid else "--"),
            )
            # Keep the target visible beside the corresponding live reading.
            for index, target in zip((2, 3, 4, 5),
                                     (target_values[3], target_values[0],
                                      target_values[1], target_values[2])):
                live = self.sensor_value_items[index].text()
                if live != "--" and target != "--":
                    self.sensor_value_items[index].setText(
                        f"{live}（目标：{target}）")
            self.sensor_response_received = True
            return True
        if line == "OK":
            if not self.sensor_response_received:
                self._sensor_request_failed("查询应答不完整")
                return True
            if self.sensor_request_stage == "sensor":
                try:
                    self.transport.send(build_pid_target_query_command())
                except Exception as exc:
                    self._sensor_request_failed(f"控制目标查询发送失败：{exc}")
                    self.disconnect()
                    return True
                self.sensor_request_stage = "pid_target"
                self.sensor_response_received = False
                self.sensor_pending_deadline = (
                    time.monotonic() + SENSOR_REQUEST_TIMEOUT_S)
                self.sensor_status.setText("正在查询 PID 控制目标...")
                return True
            self.sensor_pending = False
            self.sensor_pending_deadline = 0.0
            self.sensor_response_received = False
            self.sensor_request_stage = None
            self.sensor_status.setText("传感器与控制目标查询完成")
            self.log("传感器与控制目标查询完成")
            return True
        if line.startswith("ERROR:"):
            self._sensor_request_failed(line)
            return True
        return False

    def _sensor_request_failed(self, reason: str) -> None:
        self.sensor_pending = False
        self.sensor_pending_deadline = 0.0
        self.sensor_response_received = False
        self.sensor_request_stage = None
        self.sensor_status.setText(f"传感器查询失败：{reason}")
        self.log(f"传感器查询失败：{reason}")

    def _sensor_tick(self, now: float) -> None:
        if self.sensor_pending and now >= self.sensor_pending_deadline:
            self._sensor_request_failed("等待 AT 应答超时")

    def _motor_link_ready(self) -> bool:
        if self.transport is None:
            self.log("电机测试失败：通信链路未连接")
            return False
        if self.firmware_active:
            self.log("电机测试失败：正在进行固件升级")
            return False
        if self.armed:
            self.log("拒绝电机测试：请先锁定控制器")
            return False
        if (self.pending_parameter_request is not None or
                self.parameter_requests):
            self.log("电机测试失败：PID 参数操作尚未完成")
            return False
        if self.motor_pending_operation is not None:
            self.log("电机测试失败：上一条电机指令尚未完成")
            return False
        if self.sensor_pending:
            self.log("电机测试失败：传感器查询尚未完成")
            return False
        if self.crash_pending or self.test_pending:
            self.log("电机测试失败：TEST 查询尚未完成")
            return False
        return True

    def apply_motor_test(self) -> None:
        if not self._motor_link_ready():
            return
        speeds = tuple(spin.value() for spin in self.motor_speed_spins)
        if any(speeds) and not self.motor_test_active:
            answer = QMessageBox.question(
                self,
                "确认电机测试",
                "将直接驱动选定推进器。确认船体已固定且人员远离螺旋桨。",
                QMessageBox.Yes | QMessageBox.No,
                QMessageBox.No,
            )
            if answer != QMessageBox.Yes:
                return
        self.motor_command_speeds = speeds
        self._send_motor_request("set", build_motor_set_command(speeds))

    def query_motor_test(self) -> None:
        if not self._motor_link_ready():
            return
        self._send_motor_request("query", build_motor_query_command())

    def stop_motor_test(self) -> None:
        if self.transport is None:
            self.motor_test_active = False
            self.motor_command_speeds = (0,) * 8
            self.motor_status.setText("全部推进器已停止")
            for spin in self.motor_speed_spins:
                spin.setValue(0)
            return
        self.parameter_requests.clear()
        self.pending_parameter_request = None
        self.pending_parameter_deadline = 0.0
        self.pending_pid_loops_received.clear()
        self.parameter_batch_label = ""
        self.sensor_pending = False
        self.sensor_pending_deadline = 0.0
        self.sensor_response_received = False
        self.sensor_request_stage = None
        self.motor_pending_operation = None
        self.motor_query_received = False
        self.motor_command_speeds = (0,) * 8
        self._send_motor_request("stop", build_motor_stop_command())

    def _send_motor_request(self, operation: str, command: bytes) -> None:
        if self.transport is None:
            return
        try:
            self.transport.send(command)
        except Exception as exc:
            self.log(f"电机指令发送失败：{exc}")
            self.disconnect()
            return
        self.motor_pending_operation = operation
        self.motor_pending_deadline = (
            time.monotonic() + MOTOR_REQUEST_TIMEOUT_S)
        self.motor_query_received = False
        if operation not in ("keepalive", "query"):
            self.motor_status.setText("等待电机应答...")

    def _motor_request_failed(self, reason: str) -> None:
        self.log(f"电机测试失败：{reason}")
        if self.transport is not None:
            try:
                self.transport.send(build_motor_stop_command())
            except Exception:
                pass
        self.motor_pending_operation = None
        self.motor_pending_deadline = 0.0
        self.motor_query_received = False
        self.motor_test_active = False
        self.motor_command_speeds = (0,) * 8
        for spin in self.motor_speed_spins:
            spin.setValue(0)
        self.motor_status.setText(f"电机测试失败：{reason}")

    def _handle_motor_at_line(self, line: str) -> bool:
        operation = self.motor_pending_operation
        if operation is None:
            return False
        if line.startswith("+MOTOR:"):
            if operation != "query":
                self._motor_request_failed("收到意外的电机状态")
                return True
            try:
                speeds = parse_motor_line(line)
            except ValueError as exc:
                self._motor_request_failed(str(exc))
                return True
            self.motor_command_speeds = speeds
            for spin, speed in zip(self.motor_speed_spins, speeds):
                spin.setValue(speed)
            self.motor_query_received = True
            return True
        if line == "OK":
            if operation == "query" and not self.motor_query_received:
                self._motor_request_failed("电机查询应答不完整")
                return True
            if operation == "stop":
                self.motor_command_speeds = (0,) * 8
                for spin in self.motor_speed_spins:
                    spin.setValue(0)
            self.motor_test_active = any(self.motor_command_speeds)
            self.motor_pending_operation = None
            self.motor_pending_deadline = 0.0
            self.motor_query_received = False
            self.next_motor_keepalive = (
                time.monotonic() + MOTOR_KEEPALIVE_PERIOD_S)
            if operation != "keepalive":
                state = "运行中" if self.motor_test_active else "全部已停止"
                self.motor_status.setText(f"电机测试{state}")
                self.log(f"电机测试{state}")
            return True
        if line.startswith("ERROR:"):
            self._motor_request_failed(line)
            return True
        return False

    def _motor_tick(self, now: float) -> None:
        if (self.motor_pending_operation is not None and
                now >= self.motor_pending_deadline):
            self._motor_request_failed("等待 AT 应答超时")
            return
        if (self.motor_test_active and
                self.motor_pending_operation is None and
                self.pending_parameter_request is None and
                not self.parameter_requests and
                not self.sensor_pending and
                not self.crash_pending and
                not self.test_pending and
                now >= self.next_motor_keepalive):
            self._send_motor_request(
                "keepalive",
                build_motor_set_command(self.motor_command_speeds),
            )

    def start_firmware_upgrade(self) -> None:
        if self.firmware_active:
            return
        if not self.tcp_radio.isChecked():
            QMessageBox.warning(self, "固件升级", "固件升级仅支持 TCP 链路")
            return
        if self.armed:
            QMessageBox.warning(self, "固件升级", "请先锁定控制器")
            return
        try:
            host = self.host_edit.text().strip()
            port = int(self.port_edit.text())
            if not host or not 1 <= port <= 65535:
                raise ValueError("TCP 地址或端口无效")
        except ValueError as exc:
            QMessageBox.warning(self, "固件升级", str(exc))
            return

        default_path = str(DEFAULT_FIRMWARE)
        firmware_name, _filter = QFileDialog.getOpenFileName(
            self,
            "选择 APP 固件",
            default_path,
            "STM32 APP 固件 (*.bin)",
        )
        if not firmware_name:
            return
        firmware = Path(firmware_name)
        try:
            image = read_validated_firmware(firmware)
        except (OSError, ValueError) as exc:
            QMessageBox.critical(self, "固件无效", str(exc))
            return

        answer = QMessageBox.question(
            self,
            "确认固件升级",
            f"将通过 Bootloader 下载：\n{firmware.name}\n"
            f"大小：{len(image)} 字节\n\n升级期间不要断电或关闭地面站。",
            QMessageBox.Yes | QMessageBox.No,
            QMessageBox.No,
        )
        if answer != QMessageBox.Yes:
            return

        if self.transport is not None:
            self.disconnect()
        self.firmware_active = True
        self.connect_button.setEnabled(False)
        self.firmware_button.setEnabled(False)
        self.firmware_button.setText("升级中...")
        self.firmware_progress.setValue(0)
        self.firmware_progress.show()
        self.link_status.setText("固件升级中")
        self.log(f"开始固件升级：{firmware.name}")

        threading.Thread(
            target=self._firmware_upgrade_worker,
            args=(host, port, firmware),
            daemon=True,
        ).start()

    def _firmware_upgrade_worker(
        self,
        host: str,
        port: int,
        firmware: Path,
    ) -> None:
        stream = None
        try:
            self.link_signals.firmware_status.emit("正在连接升级链路")
            stream = TcpByteStream(host, port, 5.0)
            self.link_signals.firmware_status.emit("正在请求 Bootloader")
            crc_request_received = prepare_bootloader(stream)
            send_firmware(
                stream,
                firmware,
                progress=lambda sent, total:
                    self.link_signals.firmware_progress.emit(sent, total),
                status=self.link_signals.firmware_status.emit,
                crc_request_received=crc_request_received,
            )
            self.link_signals.firmware_finished.emit(firmware.name)
        except Exception as exc:
            self.link_signals.firmware_failed.emit(str(exc))
        finally:
            if stream is not None:
                stream.close()

    def _firmware_status(self, status: str) -> None:
        self.link_status.setText(status)
        self.log(status)

    def _firmware_progress(self, sent: int, total: int) -> None:
        percent = 0 if total <= 0 else min(100, sent * 100 // total)
        self.firmware_progress.setValue(percent)
        self.link_status.setText(f"固件升级 {percent}%")

    def _finish_firmware_ui(self) -> None:
        self.firmware_active = False
        self.connect_button.setEnabled(True)
        self.firmware_button.setEnabled(True)
        self.firmware_button.setText("固件升级")
        self.link_status.setText("链路断开")

    def _firmware_finished(self, firmware_name: str) -> None:
        self.firmware_progress.setValue(100)
        self.log(f"固件升级完成：{firmware_name}，设备正在复位")
        self._finish_firmware_ui()
        QMessageBox.information(
            self,
            "固件升级完成",
            "固件已发送完成，设备正在复位进入 APP。",
        )

    def _firmware_failed(self, error: str) -> None:
        self.log(f"固件升级失败：{error}")
        self._finish_firmware_ui()
        QMessageBox.critical(self, "固件升级失败", error)

    def query_all_pid(self) -> None:
        if not self._parameter_link_ready():
            return
        self.parameter_requests.append(PidAtRequest(
            "get_all",
            -1,
            -1,
            build_pid_get_all_command(),
        ))
        self.parameter_batch_label = "全部 PID 参数查询"
        self.pid_status.setText("正在查询 9 个 PID 环...")

    def query_selected_pid(self) -> None:
        if not self._parameter_link_ready():
            return
        row = self.pid_table.currentRow()
        if row < 0:
            self.log("请先选择一个 PID 环")
            return
        self.parameter_requests.append(PidAtRequest(
            "get_loop",
            row,
            -1,
            build_pid_get_loop_command(row),
        ))
        self.parameter_batch_label = f"{PID_LOOP_DISPLAY_NAMES[row]} 查询"
        self.pid_status.setText(
            f"正在查询 {PID_LOOP_DISPLAY_NAMES[row]}...")

    def write_selected_pid(self) -> None:
        if not self._parameter_link_ready():
            return
        if self.armed:
            self.log("拒绝写入 PID：请先锁定控制器")
            return
        row = self.pid_table.currentRow()
        if row < 0:
            self.log("请先选择一个 PID 环")
            return
        try:
            config = self._pid_config_from_row(row)
        except ValueError as exc:
            QMessageBox.warning(self, "PID 参数", str(exc))
            return
        for field, field_name in enumerate(PID_FIELD_NAMES):
            value = getattr(config, field_name)
            value_text = (f"0x{value:X}"
                          if field_name == "improvements"
                          else f"{value:.9g}")
            self.parameter_requests.append(PidAtRequest(
                "set",
                row,
                field,
                build_pid_set_command(row, field, value_text),
            ))
        self.parameter_requests.append(PidAtRequest(
            "get_loop",
            row,
            -1,
            build_pid_get_loop_command(row),
        ))
        self.parameter_batch_label = (
            f"{PID_LOOP_DISPLAY_NAMES[row]} 写入并回读")
        self.pid_status.setText(
            f"正在写入 {PID_LOOP_DISPLAY_NAMES[row]}...")

    def _parameter_link_ready(self) -> bool:
        if self.transport is None:
            self.log("参数操作失败：通信链路未连接")
            return False
        if (self.pending_parameter_request is not None or
                self.parameter_requests):
            self.log("参数操作失败：上一批 PID 操作尚未完成")
            return False
        if (self.motor_test_active or
                self.motor_pending_operation is not None):
            self.log("参数操作失败：请先停止电机测试")
            return False
        if self.sensor_pending:
            self.log("参数操作失败：传感器查询尚未完成")
            return False
        if self.crash_pending or self.test_pending:
            self.log("参数操作失败：TEST 查询尚未完成")
            return False
        return True

    def _pid_config_from_row(self, row: int) -> PidConfig:
        values = []
        for index, field_name in enumerate(PID_FIELD_NAMES):
            field_display_name = PID_FIELD_DISPLAY_NAMES[index]
            item = self.pid_table.item(row, index + 1)
            text = item.text().strip() if item is not None else ""
            if not text:
                raise ValueError(
                    f"{PID_LOOP_DISPLAY_NAMES[row]} 的 "
                    f"{field_display_name} 尚未填写")
            try:
                value = int(text, 0) if field_name == "improvements" \
                    else float(text)
            except ValueError as exc:
                raise ValueError(
                    f"{field_display_name} 的数值格式无效") from exc
            if field_name != "improvements" and not math.isfinite(value):
                raise ValueError(f"{field_display_name} 必须是有限数值")
            values.append(value)
        return PidConfig(*values)

    def _update_pid_row(self, loop: int, config: PidConfig) -> None:
        for index, field_name in enumerate(PID_FIELD_NAMES):
            value = getattr(config, field_name)
            text = (f"0x{value:X}"
                    if field_name == "improvements"
                    else f"{value:.7g}")
            self.pid_table.item(loop, index + 1).setText(text)

    def _send_next_parameter_request(self) -> None:
        if self.transport is None:
            return
        if self.pending_parameter_request is not None:
            if time.monotonic() >= self.pending_parameter_deadline:
                self._fail_parameter_batch("等待 AT 应答超时")
            return
        if not self.parameter_requests:
            return
        request = self.parameter_requests.popleft()
        self.transport.send(request.command)
        self.pending_parameter_request = request
        self.pending_parameter_deadline = (
            time.monotonic() + PID_REQUEST_TIMEOUT_S)
        self.pending_pid_loops_received.clear()

    def _complete_parameter_request(self) -> None:
        self.pending_parameter_request = None
        self.pending_parameter_deadline = 0.0
        self.pending_pid_loops_received.clear()
        if not self.parameter_requests:
            label = self.parameter_batch_label or "PID 参数操作"
            self.pid_status.setText(f"{label}完成")
            self.parameter_batch_label = ""

    def _fail_parameter_batch(self, reason: str) -> None:
        label = self.parameter_batch_label or "PID 参数操作"
        self.parameter_requests.clear()
        self.pending_parameter_request = None
        self.pending_parameter_deadline = 0.0
        self.pending_pid_loops_received.clear()
        self.parameter_batch_label = ""
        self.pid_status.setText(f"{label}失败：{reason}")
        self.log(f"{label}失败：{reason}")

    def _receive_worker(self, transport) -> None:
        decoder = MixedStreamDecoder()
        try:
            while (not self._receive_stop_event.is_set() and
                   self.transport is transport):
                data = transport.receive()
                if not data:
                    continue
                for event in decoder.feed(data):
                    self.link_signals.stream_event_received.emit(
                        transport, event)
        except Exception as exc:
            if (not self._receive_stop_event.is_set() and
                    self.transport is transport):
                self.link_signals.receive_failed.emit(transport, str(exc))

    def _stream_event_received(self, transport, event) -> None:
        if self.transport is not transport:
            return
        if isinstance(event, AtLine):
            self.session_recorder.record("PARSED_AT", event.text)
        elif isinstance(event, BinaryFrame):
            self.session_recorder.record(
                "PARSED_FRAME",
                f"TYPE=0x{event.message_type:02X} "
                f"SEQ={event.sequence} PAYLOAD={len(event.payload)}B",
            )
        if not isinstance(event, AtLine):
            return
        self._at_line_received(event.text)

    def _at_line_received(self, line: str) -> None:
        if self._handle_crash_at_line(line):
            return
        if self._handle_test_at_line(line):
            return
        if self._handle_sensor_at_line(line):
            return
        if self._handle_motor_at_line(line):
            return
        request = self.pending_parameter_request
        if request is None:
            return

        if line.startswith("+PIDLOOP:"):
            if request.operation not in ("get_loop", "get_all"):
                self._fail_parameter_batch("写入请求收到意外 PID 数据")
                return
            try:
                loop, config = parse_pid_loop_line(line)
            except ValueError as exc:
                self._fail_parameter_batch(str(exc))
                return
            if ((request.operation == "get_loop" and loop != request.loop) or
                    loop in self.pending_pid_loops_received):
                self._fail_parameter_batch("PID 应答与当前请求不匹配")
                return
            self._update_pid_row(loop, config)
            self.pending_pid_loops_received.add(loop)
            return

        if line == "OK":
            expected_loops = (
                set(range(len(PID_LOOP_NAMES)))
                if request.operation == "get_all"
                else ({request.loop} if request.operation == "get_loop"
                      else set())
            )
            if self.pending_pid_loops_received != expected_loops:
                self._fail_parameter_batch("PID 查询返回的环数量不完整")
                return
            self._complete_parameter_request()
            return

        if line.startswith("ERROR:"):
            self._fail_parameter_batch(line)
            return

        # Other AT output is unrelated to the active PID transaction.
        return

    def _receive_failed(self, transport, error: str) -> None:
        if self.transport is transport:
            self.log(f"接收失败：{error}")
            self.disconnect()

    def _show_link_page(self) -> None:
        self.link_stack.setCurrentIndex(0 if self.serial_radio.isChecked() else 1)

    def refresh_serial_ports(self) -> None:
        selected = self.serial_combo.currentText()
        ports = [item.device for item in list_ports.comports()]
        self.serial_combo.blockSignals(True)
        self.serial_combo.clear()
        self.serial_combo.addItems(ports)
        if selected in ports:
            self.serial_combo.setCurrentText(selected)
        elif DEFAULT_SERIAL_PORT in ports:
            self.serial_combo.setCurrentText(DEFAULT_SERIAL_PORT)
        self.serial_combo.blockSignals(False)

    def refresh_joysticks(self) -> None:
        self.previous_pressed_button_ids.clear()
        if self.joystick is not None:
            self.joystick.quit()
            self.joystick = None
        pygame.joystick.quit()
        pygame.joystick.init()
        self.joystick_combo.blockSignals(True)
        self.joystick_combo.clear()
        for index in range(pygame.joystick.get_count()):
            item = pygame.joystick.Joystick(index)
            self.joystick_combo.addItem(f"{index}: {item.get_name()}", index)
        self.joystick_count = pygame.joystick.get_count()
        self.joystick_combo.blockSignals(False)
        if self.joystick_combo.count():
            self.joystick_combo.setCurrentIndex(0)
            self.select_joystick()
        else:
            self.gamepad_status.setText("手柄未连接")
            self.log("未检测到 USB 手柄")

    def select_joystick(self) -> None:
        if self.joystick_combo.currentIndex() < 0:
            return
        try:
            index = self.joystick_combo.currentData()
            self.joystick = pygame.joystick.Joystick(index)
            self.joystick.init()
            self.previous_pressed_button_ids.clear()
            self.gamepad_status.setText("手柄已连接")
            self.log(f"手柄：{self.joystick.get_name()}")
        except pygame.error as exc:
            self.joystick = None
            self.gamepad_status.setText("手柄异常")
            self.log(f"手柄打开失败：{exc}")

    def toggle_connection(self) -> None:
        self.disconnect() if self.transport is not None else self.connect()

    def connect(self) -> None:
        if self.connecting:
            return
        try:
            if self.serial_radio.isChecked():
                port = self.serial_combo.currentText().strip()
                if not port:
                    raise ValueError("没有可用串口")
                settings = ("serial", port, int(self.baud_edit.text()))
            else:
                host = self.host_edit.text().strip()
                port = int(self.port_edit.text())
                if not host or not 1 <= port <= 65535:
                    raise ValueError("TCP 地址或端口无效")
                settings = ("tcp", host, port)
        except ValueError as exc:
            QMessageBox.warning(self, "连接配置", str(exc))
            return
        self.connecting = True
        self.connect_button.setText("连接中...")
        self.connect_button.setEnabled(False)
        self.link_status.setText("正在连接")

        def worker() -> None:
            try:
                raw_transport = (
                    SerialTransport(settings[1], settings[2])
                    if settings[0] == "serial"
                    else TcpTransport(settings[1], settings[2]))
                transport = RecordingTransport(
                    raw_transport,
                    self.session_recorder,
                )
                self.link_signals.connected.emit(transport, settings)
            except Exception as exc:
                self.link_signals.failed.emit(str(exc))

        threading.Thread(target=worker, daemon=True).start()

    def _connected(self, transport, settings) -> None:
        self.transport = transport
        self._receive_stop_event.clear()
        self.connecting = False
        self.connect_button.setText("断开")
        self.connect_button.setEnabled(True)
        self.link_status.setText("链路已连接")
        self.link_status.setStyleSheet(f"color: {GREEN};")
        separator = " @ " if settings[0] == "serial" else ":"
        self.log(f"通信已连接：{settings[1]}{separator}{settings[2]}")
        receive_thread = threading.Thread(
            target=self._receive_worker,
            args=(transport,),
            daemon=True,
        )
        self._receive_thread = receive_thread
        receive_thread.start()

    def _connect_failed(self, error: str) -> None:
        self.connecting = False
        self.connect_button.setText("连接")
        self.connect_button.setEnabled(True)
        self.link_status.setText("连接失败")
        self.link_status.setStyleSheet(f"color: {RED};")
        self.log(f"连接失败：{error}")
        QMessageBox.critical(self, "连接失败", error)

    def disconnect(self) -> None:
        transport = self.transport
        self.transport = None
        self._receive_stop_event.set()
        receive_thread = self._receive_thread
        self._receive_thread = None
        self._set_test_enabled(False)
        self.parameter_requests.clear()
        self.pending_parameter_request = None
        self.pending_parameter_deadline = 0.0
        self.pending_pid_loops_received.clear()
        self.parameter_batch_label = ""
        self.sensor_pending = False
        self.sensor_pending_deadline = 0.0
        self.sensor_response_received = False
        self.sensor_request_stage = None
        self.motor_pending_operation = None
        self.motor_pending_deadline = 0.0
        self.motor_query_received = False
        self.motor_test_active = False
        self.motor_command_speeds = (0,) * 8
        self.armed = False
        self.estop = False
        if transport is not None:
            try:
                transport.send(build_motor_stop_command())
                for offset in range(3):
                    frame = build_control_frame(
                        ControlCommand(), (self.sequence + offset) & 0xFFFF)
                    transport.send(frame)
            except Exception as exc:
                self.log(f"最终锁定帧发送失败：{exc}")
            finally:
                transport.close()
            if (receive_thread is not None and receive_thread.is_alive() and
                    receive_thread is not threading.current_thread()):
                receive_thread.join(timeout=0.5)
            self.log("通信已断开，控制状态已锁定")
        self.connect_button.setText("连接")
        self.connect_button.setEnabled(True)
        self.link_status.setText("链路断开")
        self.link_status.setStyleSheet("")
        self._update_state()

    def arm(self) -> None:
        if self.transport is None:
            self.log("拒绝解锁：通信链路未连接")
            return
        if self.joystick is None:
            self.log("拒绝解锁：未检测到手柄")
            return
        if (self.motor_test_active or
                self.motor_pending_operation is not None):
            self.log("拒绝解锁：请先停止电机测试")
            return
        self.estop = False
        self.armed = True
        self._update_state()
        self.log("控制已解锁")

    def disarm(self) -> None:
        self.armed = False
        self.estop = False
        self._update_state()
        self.log("控制已锁定")

    def emergency_stop(self) -> None:
        self.armed = False
        self.estop = True
        if self.transport is not None:
            self.parameter_requests.clear()
            self.pending_parameter_request = None
            self.pending_parameter_deadline = 0.0
            self.pending_pid_loops_received.clear()
            self.parameter_batch_label = ""
            self.sensor_pending = False
            self.sensor_pending_deadline = 0.0
            self.sensor_response_received = False
            self.sensor_request_stage = None
            self.motor_pending_operation = None
            self.motor_command_speeds = (0,) * 8
            self._send_motor_request("stop", build_motor_stop_command())
        self._update_state()
        self.log("急停已触发；重新解锁可清除急停")

    def _update_state(self) -> None:
        if self.estop:
            text, color = "ESTOP", RED
        elif self.armed:
            text, color = "ARMED", GREEN
        else:
            text, color = "LOCKED", INK
        self.state_label.setText(text)
        self.state_label.setStyleSheet(f"color: {color};")

    def _gear(self) -> int:
        checked = self.gear_group.checkedId()
        return checked if 0 <= checked <= 2 else 0

    def _read_axes(self) -> tuple[int, int, int, int]:
        if self.joystick is None:
            return 0, 0, 0, 0
        values = []
        for name in ("lx", "ly", "rx", "ry"):
            axis_id = self.axis_spins[name].value()
            raw = (self.joystick.get_axis(axis_id)
                   if axis_id < self.joystick.get_numaxes() else 0.0)
            values.append(scale_axis(raw, self.invert_checks[name].isChecked(),
                                     self.deadzone_spin.value()))
        return tuple(values)

    def _read_buttons(self) -> None:
        if self.joystick is None:
            return
        count = self.joystick.get_numbuttons()

        def pressed(name: str) -> bool:
            index = self.button_spins[name].value()
            return 0 <= index < count and bool(
                self.joystick.get_button(index))

        current = {name: pressed(name) for name in self.previous_buttons}
        hat_index = self.hat_spin.value()
        if 0 <= hat_index < self.joystick.get_numhats():
            hat_value = self.joystick.get_hat(hat_index)
        else:
            hat_value = (0, 0)
        current["roll_dec"] |= hat_value[0] < 0
        current["roll_inc"] |= hat_value[0] > 0
        current["pitch_dec"] |= hat_value[1] < 0
        current["pitch_inc"] |= hat_value[1] > 0
        pressed_button_ids = {
            index for index in range(count)
            if bool(self.joystick.get_button(index))
        }
        new_button_ids = sorted(
            pressed_button_ids - self.previous_pressed_button_ids)
        if new_button_ids:
            button_text = ", ".join(str(index) for index in new_button_ids)
            self.raw_button_label.setText(
                f"最近按键：Button {button_text}")
            if self.test_enabled:
                self.log(f"TEST 手柄按键编号：{button_text}")
        if (hat_value != (0, 0) and
                hat_value != self.previous_hat_value):
            self.raw_button_label.setText(
                f"最近按键：Hat {hat_index} {hat_value}")
            if self.test_enabled:
                self.log(f"TEST 手柄 Hat {hat_index}: {hat_value}")
        if current["start"] and not self.previous_buttons["start"]:
            self._reset_attitude_targets()
            self.arm()
        if current["back"] and not self.previous_buttons["back"]:
            self.disarm()
        if current["lb"] and not self.previous_buttons["lb"]:
            self.gear_buttons[max(0, self._gear() - 1)].setChecked(True)
        if current["rb"] and not self.previous_buttons["rb"]:
            self.gear_buttons[min(2, self._gear() + 1)].setChecked(True)
        now = time.monotonic()
        for name, axis, delta in (
                ("roll_dec", "roll", -1.0),
                ("roll_inc", "roll", 1.0),
                ("pitch_dec", "pitch", -1.0),
                ("pitch_inc", "pitch", 1.0)):
            if current[name] and not self.previous_buttons[name]:
                self._adjust_attitude(axis, delta)
                self.button_repeat_deadlines[name] = (
                    now + ATTITUDE_REPEAT_DELAY_S)
            elif current[name] and now >= self.button_repeat_deadlines.get(
                    name, float("inf")):
                self._adjust_attitude(axis, delta)
                self.button_repeat_deadlines[name] = (
                    now + ATTITUDE_REPEAT_PERIOD_S)
            elif not current[name]:
                self.button_repeat_deadlines.pop(name, None)
        if (current["tilt_reset"] and
                not self.previous_buttons["tilt_reset"]):
            self._reset_attitude_targets()
        self.previous_buttons = current
        self.previous_pressed_button_ids = pressed_button_ids
        self.previous_hat_value = hat_value

    def _update_raw_axis_label(self) -> None:
        if self.joystick is None:
            self.raw_axis_label.setText("原始轴：未检测到手柄")
            return
        count = self.joystick.get_numaxes()
        parts = []
        for index in range(min(count, 6)):
            parts.append(f"A{index}{self.joystick.get_axis(index):+.2f}")
        self.raw_axis_label.setText("原始轴  " + "  ".join(parts))

    def _adjust_attitude(self, axis: str, delta_deg: float) -> None:
        if axis == "roll":
            self.roll_target_deg = (self.roll_target_deg + delta_deg) % 360.0
        elif axis == "pitch":
            self.pitch_target_deg = (
                self.pitch_target_deg + delta_deg) % 360.0
        self._update_attitude_target_labels()

    def _reset_attitude_targets(self) -> None:
        self.roll_target_deg = 3.3
        self.pitch_target_deg = 7.1
        self._update_attitude_target_labels()

    def _update_attitude_target_labels(self) -> None:
        self.roll_target_label.setText(
            f"Roll  {self.roll_target_deg:06.2f} deg")
        self.pitch_target_label.setText(
            f"Pitch {self.pitch_target_deg:06.2f} deg")

    def _control_tick(self) -> None:
        try:
            pygame.event.pump()
            now = time.monotonic()
            if now >= self.next_joystick_poll:
                current_count = pygame.joystick.get_count()
                self.next_joystick_poll = now + 1.0
            else:
                current_count = self.joystick_count
            if current_count != self.joystick_count:
                self.armed = False
                self._update_state()
                self.refresh_joysticks()
            self._read_buttons()
            lx, ly, rx, ry = self._read_axes()
        except pygame.error as exc:
            self.joystick = None
            self.armed = False
            self.gamepad_status.setText("手柄断开")
            self.log(f"手柄断开：{exc}")
            lx = ly = rx = ry = 0
        self.left_scope.set_values(lx, ly)
        self.right_scope.set_values(rx, ry)
        self._update_raw_axis_label()

        if self.transport is not None:
            flags = (FLAG_ARMED if self.armed else 0) | \
                (FLAG_ESTOP if self.estop else 0)
            command = ControlCommand(
                lx=lx, ly=ly, rx=rx, ry=ry,
                flags=flags, gear=self._gear(),
                roll_setpoint=cyclic_degrees_to_cdeg(
                    self.roll_target_deg),
                pitch_setpoint=cyclic_degrees_to_cdeg(
                    self.pitch_target_deg),
            )
            try:
                self.transport.send(build_control_frame(command, self.sequence))
                self.sequence = (self.sequence + 1) & 0xFFFF
                self._send_next_parameter_request()
                self._motor_tick(time.monotonic())
                self._sensor_tick(time.monotonic())
                self._test_tick(time.monotonic())
                self.send_times.append(time.monotonic())
            except Exception as exc:
                self.log(f"发送失败：{exc}")
                self.disconnect()
        now = time.monotonic()
        while self.send_times and now - self.send_times[0] > 1.0:
            self.send_times.popleft()
        self.rate_label.setText(f"TX {len(self.send_times)} Hz")
        self.sequence_label.setText(f"SEQ {self.sequence}")

    def closeEvent(self, event) -> None:
        if self.firmware_active:
            QMessageBox.warning(
                self,
                "固件升级中",
                "固件传输尚未完成，当前不能关闭地面站。",
            )
            event.ignore()
            return
        self.control_timer.stop()
        self.disconnect()
        if self.joystick is not None:
            self.joystick.quit()
        pygame.quit()
        self.session_recorder.record("EVENT", "地面站退出")
        self.session_recorder.close()
        event.accept()


def main() -> int:
    app = QApplication(sys.argv)
    window = AuvStationWindow(smoke_test="--smoke-test" in sys.argv)
    window.show()
    return app.exec_()


if __name__ == "__main__":
    raise SystemExit(main())
