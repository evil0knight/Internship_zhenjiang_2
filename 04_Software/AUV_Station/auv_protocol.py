"""Binary control protocol shared by the AUV firmware and ground station."""

from __future__ import annotations

from dataclasses import dataclass
import struct


SOF = b"\xAA\x55"
PROTOCOL_VERSION = 0x02
MESSAGE_TYPE_CONTROL = 0x01
MESSAGE_TYPE_PARAMETER_REQUEST = 0x20
MESSAGE_TYPE_PARAMETER_RESPONSE = 0x21
CONTROL_PAYLOAD_SIZE = 20
PARAMETER_CONFIG_SIZE = 44
PARAMETER_GET = 0
PARAMETER_SET = 1
PARAMETER_STATUS_OK = 0
PARAMETER_STATUS_NAMES = {
    0: "成功",
    1: "操作类型无效",
    2: "PID 环编号无效",
    3: "参数无效",
    4: "控制器忙或仍处于解锁状态",
}

PID_LOOP_NAMES = (
    "DEPTH_POSITION",
    "DEPTH_VELOCITY",
    "DEPTH_ACCELERATION",
    "ROLL_ANGLE",
    "ROLL_RATE",
    "PITCH_ANGLE",
    "PITCH_RATE",
    "YAW_ANGLE",
    "YAW_RATE",
)
PID_FIELD_NAMES = (
    "kp",
    "ki",
    "kd",
    "max_output",
    "dead_band",
    "improvements",
    "integral_limit",
    "coefficient_a",
    "coefficient_b",
    "output_lpf_rc",
    "derivative_lpf_rc",
)

FLAG_ARMED = 1 << 0
FLAG_ESTOP = 1 << 1
FLAG_DEPTH_TARGET = 1 << 2
FLAG_ATTITUDE = 1 << 3

AXIS_MIN = -1000
AXIS_MAX = 1000
ANGLE_MIN = -4500
ANGLE_MAX = 4500
YAW_MIN = -18000
YAW_MAX = 18000
GEAR_MIN = 0
GEAR_MAX = 2

_HEADER_FORMAT = "<BBHH"
_PAYLOAD_FORMAT = "<hhhhBBhhhi"
_PARAMETER_CONFIG_FORMAT = "<fffffIfffff"
_CRC_FORMAT = "<H"


@dataclass(frozen=True)
class BinaryFrame:
    message_type: int
    sequence: int
    payload: bytes


@dataclass(frozen=True)
class PidConfig:
    kp: float = 0.0
    ki: float = 0.0
    kd: float = 0.0
    max_output: float = 0.0
    dead_band: float = 0.0
    improvements: int = 0
    integral_limit: float = 0.0
    coefficient_a: float = 0.0
    coefficient_b: float = 0.0
    output_lpf_rc: float = 0.0
    derivative_lpf_rc: float = 0.0

    def validate_wire_range(self) -> None:
        if not 0 <= self.improvements <= 0xFFFFFFFF:
            raise ValueError("improvements must be in [0, 0xFFFFFFFF]")


@dataclass(frozen=True)
class ParameterResponse:
    status: int
    operation: int
    loop: int
    config: PidConfig | None


@dataclass(frozen=True)
class ControlCommand:
    lx: int = 0
    ly: int = 0
    rx: int = 0
    ry: int = 0
    flags: int = 0
    gear: int = 0
    roll_setpoint: int = 0
    pitch_setpoint: int = 0
    yaw_setpoint: int = 0
    depth_setpoint: int = 0

    def validate(self) -> None:
        for name in ("lx", "ly", "rx", "ry"):
            value = getattr(self, name)
            if not AXIS_MIN <= value <= AXIS_MAX:
                raise ValueError(f"{name} must be in [{AXIS_MIN}, {AXIS_MAX}]")
        for name in ("roll_setpoint", "pitch_setpoint"):
            value = getattr(self, name)
            if not ANGLE_MIN <= value <= ANGLE_MAX:
                raise ValueError(f"{name} must be in [{ANGLE_MIN}, {ANGLE_MAX}]")
        if not YAW_MIN <= self.yaw_setpoint <= YAW_MAX:
            raise ValueError(f"yaw_setpoint must be in [{YAW_MIN}, {YAW_MAX}]")
        if self.depth_setpoint < 0:
            raise ValueError("depth_setpoint must not be negative")
        if self.flags & ~0x0F:
            raise ValueError("only control flag bits 0 through 3 are valid")
        if not GEAR_MIN <= self.gear <= GEAR_MAX:
            raise ValueError(f"gear must be in [{GEAR_MIN}, {GEAR_MAX}]")


def crc16_ccitt(data: bytes) -> int:
    """Match service_uart_parse.c: init 0xFFFF, polynomial 0x1021."""
    crc = 0xFFFF
    for value in data:
        crc ^= value << 8
        for _ in range(8):
            if crc & 0x8000:
                crc = ((crc << 1) ^ 0x1021) & 0xFFFF
            else:
                crc = (crc << 1) & 0xFFFF
    return crc


def build_frame(message_type: int, sequence: int, payload: bytes) -> bytes:
    if not 0 <= message_type <= 0xFF:
        raise ValueError("message_type must be in [0, 255]")
    if not 0 <= sequence <= 0xFFFF:
        raise ValueError("sequence must be in [0, 65535]")
    if len(payload) > 128:
        raise ValueError("payload exceeds firmware limit")
    header = struct.pack(
        _HEADER_FORMAT,
        PROTOCOL_VERSION,
        message_type,
        sequence,
        len(payload),
    )
    body = header + payload
    return SOF + body + struct.pack(_CRC_FORMAT, crc16_ccitt(body))


def build_control_frame(command: ControlCommand, sequence: int) -> bytes:
    command.validate()
    if not 0 <= sequence <= 0xFFFF:
        raise ValueError("sequence must be in [0, 65535]")

    payload = struct.pack(
        _PAYLOAD_FORMAT,
        command.lx,
        command.ly,
        command.rx,
        command.ry,
        command.flags,
        command.gear,
        command.roll_setpoint,
        command.pitch_setpoint,
        command.yaw_setpoint,
        command.depth_setpoint,
    )
    return build_frame(MESSAGE_TYPE_CONTROL, sequence, payload)


def build_parameter_get_frame(loop: int, sequence: int) -> bytes:
    _validate_pid_loop(loop)
    return build_frame(
        MESSAGE_TYPE_PARAMETER_REQUEST,
        sequence,
        struct.pack("<BB", PARAMETER_GET, loop),
    )


def build_parameter_set_frame(
    loop: int, config: PidConfig, sequence: int
) -> bytes:
    _validate_pid_loop(loop)
    config.validate_wire_range()
    payload = struct.pack("<BB", PARAMETER_SET, loop) + _pack_pid_config(config)
    return build_frame(MESSAGE_TYPE_PARAMETER_REQUEST, sequence, payload)


def _validate_pid_loop(loop: int) -> None:
    if not 0 <= loop < len(PID_LOOP_NAMES):
        raise ValueError("PID loop must be in [0, 8]")


def _pack_pid_config(config: PidConfig) -> bytes:
    return struct.pack(
        _PARAMETER_CONFIG_FORMAT,
        config.kp,
        config.ki,
        config.kd,
        config.max_output,
        config.dead_band,
        config.improvements,
        config.integral_limit,
        config.coefficient_a,
        config.coefficient_b,
        config.output_lpf_rc,
        config.derivative_lpf_rc,
    )


def decode_frame(frame: bytes) -> BinaryFrame:
    minimum_size = 2 + struct.calcsize(_HEADER_FORMAT) + 2
    if len(frame) < minimum_size or frame[:2] != SOF:
        raise ValueError("invalid binary frame")
    header_start = 2
    header_end = header_start + struct.calcsize(_HEADER_FORMAT)
    version, message_type, sequence, payload_size = struct.unpack(
        _HEADER_FORMAT, frame[header_start:header_end]
    )
    if version != PROTOCOL_VERSION or payload_size > 128:
        raise ValueError("unsupported protocol version or payload size")
    if len(frame) != header_end + payload_size + 2:
        raise ValueError("binary frame size mismatch")
    received_crc = struct.unpack(_CRC_FORMAT, frame[-2:])[0]
    if received_crc != crc16_ccitt(frame[header_start:-2]):
        raise ValueError("binary frame CRC mismatch")
    return BinaryFrame(message_type, sequence, frame[header_end:-2])


def decode_parameter_response(frame: BinaryFrame) -> ParameterResponse:
    if frame.message_type != MESSAGE_TYPE_PARAMETER_RESPONSE:
        raise ValueError("not a parameter response")
    if len(frame.payload) not in (3, 3 + PARAMETER_CONFIG_SIZE):
        raise ValueError("invalid parameter response size")
    status, operation, loop = struct.unpack("<BBB", frame.payload[:3])
    config = None
    if status == PARAMETER_STATUS_OK:
        _validate_pid_loop(loop)
        if len(frame.payload) != 3 + PARAMETER_CONFIG_SIZE:
            raise ValueError("successful response has no PID configuration")
        config = PidConfig(*struct.unpack(
            _PARAMETER_CONFIG_FORMAT, frame.payload[3:]
        ))
    elif len(frame.payload) != 3:
        raise ValueError("failed response unexpectedly contains configuration")
    return ParameterResponse(status, operation, loop, config)


class FrameStreamDecoder:
    """Extract CRC-checked binary frames from arbitrary serial/TCP chunks."""

    def __init__(self) -> None:
        self._buffer = bytearray()

    def feed(self, data: bytes) -> list[BinaryFrame]:
        self._buffer.extend(data)
        frames = []
        while True:
            start = self._buffer.find(SOF)
            if start < 0:
                self._buffer[:] = self._buffer[-1:] if self._buffer[-1:] == SOF[:1] else b""
                break
            if start:
                del self._buffer[:start]
            if len(self._buffer) < 8:
                break
            version, _message_type, _sequence, payload_size = struct.unpack(
                _HEADER_FORMAT, self._buffer[2:8]
            )
            if version != PROTOCOL_VERSION or payload_size > 128:
                del self._buffer[0]
                continue
            frame_size = 10 + payload_size
            if len(self._buffer) < frame_size:
                break
            candidate = bytes(self._buffer[:frame_size])
            try:
                frames.append(decode_frame(candidate))
                del self._buffer[:frame_size]
            except ValueError:
                del self._buffer[0]
        return frames


def decode_control_frame(frame: bytes) -> tuple[int, ControlCommand]:
    expected_size = 2 + struct.calcsize(_HEADER_FORMAT) + \
        CONTROL_PAYLOAD_SIZE + struct.calcsize(_CRC_FORMAT)
    if len(frame) != expected_size or frame[:2] != SOF:
        raise ValueError("invalid control frame size or start bytes")

    header_size = struct.calcsize(_HEADER_FORMAT)
    header_start = 2
    header_end = header_start + header_size
    version, message_type, sequence, payload_size = struct.unpack(
        _HEADER_FORMAT, frame[header_start:header_end]
    )
    if version != PROTOCOL_VERSION or message_type != MESSAGE_TYPE_CONTROL:
        raise ValueError("unsupported protocol version or message type")
    if payload_size != CONTROL_PAYLOAD_SIZE:
        raise ValueError("invalid control payload size")

    received_crc = struct.unpack(_CRC_FORMAT, frame[-2:])[0]
    if received_crc != crc16_ccitt(frame[header_start:-2]):
        raise ValueError("control frame CRC mismatch")

    values = struct.unpack(_PAYLOAD_FORMAT, frame[header_end:-2])
    command = ControlCommand(*values)
    command.validate()
    return sequence, command
