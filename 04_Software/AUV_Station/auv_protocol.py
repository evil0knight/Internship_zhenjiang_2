"""Binary control protocol shared by the AUV firmware and ground station."""

from __future__ import annotations

from dataclasses import dataclass
import math
import struct


SOF = b"\xAA\x55"
PROTOCOL_VERSION = 0x02
MESSAGE_TYPE_CONTROL = 0x01
CONTROL_PAYLOAD_SIZE = 20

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
ANGLE_MIN = -18000
ANGLE_MAX = 18000
YAW_MIN = -18000
YAW_MAX = 18000
GEAR_MIN = 0
GEAR_MAX = 2
MOTOR_COUNT = 8
MOTOR_SPEED_MIN = -1000
MOTOR_SPEED_MAX = 1000

_HEADER_FORMAT = "<BBHH"
_PAYLOAD_FORMAT = "<hhhhBBhhhi"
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
class SensorSnapshot:
    valid_flags: int
    temperature_centi_c: int
    depth_mm: int
    roll_cdeg: int
    pitch_cdeg: int
    yaw_cdeg: int


@dataclass(frozen=True)
class PidTargetSnapshot:
    valid_flags: int
    roll_deg: float
    pitch_deg: float
    yaw_deg: float
    depth_m: float


@dataclass(frozen=True)
class TestControlSnapshot:
    bits: int
    error: int
    execute_status: int
    progress_age_ms: int
    sequence: int
    flags: int
    command_age_ms: int
    link_active: bool
    motor_test_active: bool
    axis: tuple[int, int, int, int]
    feedback_valid: bool
    imu_age_ms: int
    depth_age_ms: int
    motor_output: tuple[int, ...]
    frame_count: int
    complete_count: int
    disconnect_count: int
    disconnect_link_count: int
    disconnect_state_count: int
    disconnect_feedback_count: int
    disconnect_motor_count: int
    disconnect_parameter_count: int
    damping_diagnostic_available: bool
    attitude_damping_active: bool
    damping_stable_ms: int
    target_roll_deg: float
    target_pitch_deg: float
    target_yaw_deg: float


@dataclass(frozen=True)
class TestI2cSnapshot:
    bits: int
    failure_bits: int
    error: int
    operation: int
    hal_status: int
    hal_error: int
    hal_state: int
    sr1: int
    sr2: int
    failure_duration_ms: int
    mutex_wait_ms: int
    progress_age_ms: int
    complete_count: int
    failure_count: int
    recovery_count: int
    recovery_failure_count: int
    recovery_clock_pulses: int
    scl: int
    sda: int
    busy: int


@dataclass(frozen=True)
class TestUartSnapshot:
    last_error: int
    error_count: int
    overrun_count: int
    framing_count: int
    noise_count: int
    parity_count: int
    recovery_count: int
    recovery_failure_count: int
    recovery_pending: bool


@dataclass(frozen=True)
class TestAtSnapshot:
    bits: int


@dataclass(frozen=True)
class TestStageSnapshot:
    bits: int
    stack_free_bytes: int


@dataclass(frozen=True)
class ParameterDebugSnapshot:
    bits: int
    loop_count: int
    thread_state: int
    stack_free_bytes: int
    queue_count: int
    queue_space: int
    parse_loop_count: int
    control_loop_count: int
    temp_depth_bits: int
    temp_depth_loop_count: int
    imu_bits: int
    imu_loop_count: int


@dataclass(frozen=True)
class AtLine:
    text: str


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


def cyclic_degrees_to_cdeg(angle_deg: float) -> int:
    """Encode a cyclic 0..360 degree target as signed centidegrees."""
    if not math.isfinite(angle_deg):
        raise ValueError("angle_deg must be finite")
    canonical = (angle_deg + 180.0) % 360.0 - 180.0
    return round(canonical * 100.0)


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


def _validate_pid_loop(loop: int) -> None:
    if not 0 <= loop < len(PID_LOOP_NAMES):
        raise ValueError("PID loop must be in [0, 8]")


def _validate_pid_field(field: int) -> None:
    if not 0 <= field < len(PID_FIELD_NAMES):
        raise ValueError("PID field is out of range")


def build_pid_get_command(loop: int, field: int) -> bytes:
    _validate_pid_loop(loop)
    _validate_pid_field(field)
    return (
        f"AT+PIDGET={PID_LOOP_NAMES[loop]},"
        f"{PID_FIELD_NAMES[field].upper()}\r\n"
    ).encode("ascii")


def build_pid_get_loop_command(loop: int) -> bytes:
    _validate_pid_loop(loop)
    return f"AT+PIDGET={PID_LOOP_NAMES[loop]}\r\n".encode("ascii")


def build_pid_get_all_command() -> bytes:
    return b"AT+PIDGET?\r\n"


def build_pid_set_command(loop: int, field: int, value: str) -> bytes:
    _validate_pid_loop(loop)
    _validate_pid_field(field)
    if not value or any(character in value for character in ",\r\n"):
        raise ValueError("invalid PID value")
    return (
        f"AT+PIDSET={PID_LOOP_NAMES[loop]},"
        f"{PID_FIELD_NAMES[field].upper()},{value}\r\n"
    ).encode("ascii")


def build_motor_set_command(speeds: list[int] | tuple[int, ...]) -> bytes:
    if len(speeds) != MOTOR_COUNT:
        raise ValueError("exactly eight motor speeds are required")
    if any(not MOTOR_SPEED_MIN <= speed <= MOTOR_SPEED_MAX
           for speed in speeds):
        raise ValueError("motor speed must be in [-1000, 1000]")
    updates = ",".join(
        f"{motor + 1},{speed}" for motor, speed in enumerate(speeds)
    )
    return f"AT+MOTOR={updates}\r\n".encode("ascii")


def build_motor_query_command() -> bytes:
    return b"AT+MOTOR?\r\n"


def build_motor_stop_command() -> bytes:
    return b"AT+MSTOP\r\n"


def parse_motor_line(text: str) -> tuple[int, ...]:
    if not text.startswith("+MOTOR:"):
        raise ValueError("not a motor response")
    parts = text[7:].split(",")
    if len(parts) != MOTOR_COUNT:
        raise ValueError("invalid motor response")
    try:
        speeds = tuple(int(value, 10) for value in parts)
    except ValueError as exc:
        raise ValueError("invalid motor speed") from exc
    if any(not MOTOR_SPEED_MIN <= speed <= MOTOR_SPEED_MAX
           for speed in speeds):
        raise ValueError("motor speed is out of range")
    return speeds


def build_sensor_query_command() -> bytes:
    return b"AT+SENSOR?\r\n"


def parse_sensor_line(text: str) -> SensorSnapshot:
    prefix = "+SENSOR:"
    if not text.startswith(prefix):
        raise ValueError("not a sensor response")
    expected_names = ("VALID", "TEMP", "DEPTH", "ROLL", "PITCH", "YAW")
    parts = text[len(prefix):].split(",")
    if len(parts) != len(expected_names):
        raise ValueError("invalid sensor response")
    values = []
    for part, expected_name in zip(parts, expected_names):
        name, separator, value_text = part.partition("=")
        if separator != "=" or name != expected_name:
            raise ValueError("invalid sensor response field")
        try:
            values.append(int(value_text, 10))
        except ValueError as exc:
            raise ValueError("invalid sensor response value") from exc
    if not 0 <= values[0] <= 0x03:
        raise ValueError("invalid sensor validity flags")
    if any(not -32768 <= value <= 32767 for value in values[3:]):
        raise ValueError("sensor attitude is out of range")
    return SensorSnapshot(*values)


def build_pid_target_query_command() -> bytes:
    return b"AT+PIDTARGET?\r\n"


def parse_pid_target_line(text: str) -> PidTargetSnapshot:
    prefix = "+PIDTARGET:"
    if not text.startswith(prefix):
        raise ValueError("not a PID target response")
    expected_names = (
        "VALID", "ROLL_DEG", "PITCH_DEG", "YAW_DEG", "DEPTH_M")
    parts = text[len(prefix):].split(",")
    if len(parts) != len(expected_names):
        raise ValueError("invalid PID target response")

    parsed: list[str] = []
    for part, expected_name in zip(parts, expected_names):
        name, separator, value_text = part.partition("=")
        if separator != "=" or name != expected_name or not value_text:
            raise ValueError("invalid PID target response field")
        parsed.append(value_text)
    try:
        valid_flags = int(parsed[0], 0)
        values = tuple(float(value) for value in parsed[1:])
    except ValueError as exc:
        raise ValueError("invalid PID target response value") from exc
    if not 0 <= valid_flags <= 0x03:
        raise ValueError("invalid PID target validity flags")
    return PidTargetSnapshot(valid_flags, *values)


def build_test_query_command() -> bytes:
    return b"AT+TEST?\r\n"


def build_crash_query_command() -> bytes:
    return b"AT+CRASH?\r\n"


def _parse_test_fields(
        text: str, prefix: str, expected_names: tuple[str, ...]) -> dict[str, str]:
    if not text.startswith(prefix):
        raise ValueError("not a test response")
    parts = text[len(prefix):].split(",")
    if len(parts) != len(expected_names):
        raise ValueError("invalid test response field count")
    fields = {}
    for part, expected_name in zip(parts, expected_names):
        name, separator, value = part.partition("=")
        if separator != "=" or name != expected_name or not value:
            raise ValueError("invalid test response field")
        fields[name] = value
    return fields


def _parse_test_integer(value: str) -> int:
    try:
        return int(value, 16 if value.lower().startswith("0x") else 10)
    except ValueError as exc:
        raise ValueError("invalid test response value") from exc


def _parse_test_float(value: str) -> float:
    try:
        parsed = float(value)
    except ValueError as exc:
        raise ValueError("invalid test response value") from exc
    if not math.isfinite(parsed):
        raise ValueError("invalid test response value")
    return parsed


def _parse_test_vector(value: str, count: int) -> tuple[int, ...]:
    parts = value.split("/")
    if len(parts) != count:
        raise ValueError("invalid test response vector")
    return tuple(_parse_test_integer(part) for part in parts)


def parse_test_control_line(text: str) -> TestControlSnapshot:
    prefix = "+TESTCTRL:"
    base_names = (
        "BITS", "ERR", "EXEC", "AGE", "SEQ", "FLAGS", "CMD_AGE",
        "LINK", "TEST", "AXIS", "FB", "IMU_AGE", "DEPTH_AGE",
        "OUT", "FRAMES", "DONE",
    )
    extended_names = base_names + ("DAMP", "DAMP_MS", "ROLL_T", "PITCH_T")
    latest_names = extended_names + ("DROP",)
    counted_names = latest_names + (
        "DLINK", "DSTATE", "DFB", "DMOTOR", "DPARAM")
    yaw_extended_names = extended_names + ("YAW_T",)
    yaw_latest_names = yaw_extended_names + ("DROP",)
    yaw_counted_names = yaw_latest_names + (
        "DLINK", "DSTATE", "DFB", "DMOTOR", "DPARAM")
    if not text.startswith(prefix):
        raise ValueError("not a test response")
    part_count = len(text[len(prefix):].split(","))
    if "YAW_T=" in text:
        if part_count == len(yaw_extended_names):
            names = yaw_extended_names
        elif part_count == len(yaw_latest_names):
            names = yaw_latest_names
        else:
            names = yaw_counted_names
    elif part_count == len(base_names):
        names = base_names
    elif part_count == len(extended_names):
        names = extended_names
    elif part_count == len(latest_names):
        names = latest_names
    else:
        names = counted_names
    fields = _parse_test_fields(text, prefix, names)
    damping_diagnostic_available = names != base_names
    if not damping_diagnostic_available:
        fields.update({
            "DAMP": "0", "DAMP_MS": "0", "ROLL_T": "0", "PITCH_T": "0"})
        names = extended_names
    if "YAW_T" not in fields:
        fields["YAW_T"] = "0"
    if "DROP" not in fields:
        fields["DROP"] = "0"
    for name in ("DLINK", "DSTATE", "DFB", "DMOTOR", "DPARAM"):
        if name not in fields:
            fields[name] = "0"
    non_integer_fields = {"AXIS", "OUT", "ROLL_T", "PITCH_T", "YAW_T"}
    values = {name: _parse_test_integer(fields[name]) for name in names
              if name not in non_integer_fields}
    if values["LINK"] not in (0, 1) or values["TEST"] not in (0, 1) or \
            values["FB"] not in (0, 1) or values["DAMP"] not in (0, 1):
        raise ValueError("invalid test response boolean")
    if not 0 <= values["FLAGS"] <= 0xFF or not 0 <= values["SEQ"] <= 0xFFFF:
        raise ValueError("invalid test control range")
    return TestControlSnapshot(
        bits=values["BITS"],
        error=values["ERR"],
        execute_status=values["EXEC"],
        progress_age_ms=values["AGE"],
        sequence=values["SEQ"],
        flags=values["FLAGS"],
        command_age_ms=values["CMD_AGE"],
        link_active=bool(values["LINK"]),
        motor_test_active=bool(values["TEST"]),
        axis=_parse_test_vector(fields["AXIS"], 4),
        feedback_valid=bool(values["FB"]),
        imu_age_ms=values["IMU_AGE"],
        depth_age_ms=values["DEPTH_AGE"],
        motor_output=_parse_test_vector(fields["OUT"], MOTOR_COUNT),
        frame_count=values["FRAMES"],
        complete_count=values["DONE"],
        disconnect_count=_parse_test_integer(fields["DROP"]),
        disconnect_link_count=_parse_test_integer(fields["DLINK"]),
        disconnect_state_count=_parse_test_integer(fields["DSTATE"]),
        disconnect_feedback_count=_parse_test_integer(fields["DFB"]),
        disconnect_motor_count=_parse_test_integer(fields["DMOTOR"]),
        disconnect_parameter_count=_parse_test_integer(fields["DPARAM"]),
        damping_diagnostic_available=damping_diagnostic_available,
        attitude_damping_active=bool(values["DAMP"]),
        damping_stable_ms=values["DAMP_MS"],
        target_roll_deg=_parse_test_float(fields["ROLL_T"]),
        target_pitch_deg=_parse_test_float(fields["PITCH_T"]),
        target_yaw_deg=_parse_test_float(fields["YAW_T"]),
    )


def parse_test_i2c_line(text: str) -> TestI2cSnapshot:
    names = (
        "BITS", "LAST_BITS", "ERR", "OP", "HAL", "HAL_ERR", "STATE",
        "SR1", "SR2", "DUR", "MUTEX", "AGE", "DONE", "FAIL", "RECOVER",
        "RECOVER_FAIL", "PULSES", "SCL", "SDA", "BUSY",
    )
    fields = _parse_test_fields(text, "+TESTI2C:", names)
    values = {name: _parse_test_integer(fields[name]) for name in names}
    return TestI2cSnapshot(
        bits=values["BITS"],
        failure_bits=values["LAST_BITS"],
        error=values["ERR"],
        operation=values["OP"],
        hal_status=values["HAL"],
        hal_error=values["HAL_ERR"],
        hal_state=values["STATE"],
        sr1=values["SR1"],
        sr2=values["SR2"],
        failure_duration_ms=values["DUR"],
        mutex_wait_ms=values["MUTEX"],
        progress_age_ms=values["AGE"],
        complete_count=values["DONE"],
        failure_count=values["FAIL"],
        recovery_count=values["RECOVER"],
        recovery_failure_count=values["RECOVER_FAIL"],
        recovery_clock_pulses=values["PULSES"],
        scl=values["SCL"],
        sda=values["SDA"],
        busy=values["BUSY"],
    )


def parse_test_uart_line(text: str) -> TestUartSnapshot:
    names = (
        "ERR", "ERRORS", "ORE", "FE", "NE", "PE", "RECOVER", "FAIL",
        "PENDING",
    )
    fields = _parse_test_fields(text, "+TESTUART:", names)
    values = {name: _parse_test_integer(fields[name]) for name in names}
    if values["PENDING"] not in (0, 1):
        raise ValueError("invalid UART recovery state")
    return TestUartSnapshot(
        last_error=values["ERR"],
        error_count=values["ERRORS"],
        overrun_count=values["ORE"],
        framing_count=values["FE"],
        noise_count=values["NE"],
        parity_count=values["PE"],
        recovery_count=values["RECOVER"],
        recovery_failure_count=values["FAIL"],
        recovery_pending=bool(values["PENDING"]),
    )


def parse_test_at_line(text: str) -> TestAtSnapshot:
    fields = _parse_test_fields(text, "+TESTAT:", ("BITS",))
    bits = _parse_test_integer(fields["BITS"])
    if not 0 <= bits <= 0xFFFFFFFF:
        raise ValueError("invalid AT diagnostic bits")
    return TestAtSnapshot(bits=bits)


def parse_test_stage_line(text: str) -> TestStageSnapshot:
    fields = _parse_test_fields(text, "+TESTSTAGE:", ("BITS", "STACK"))
    bits = _parse_test_integer(fields["BITS"])
    stack_free = _parse_test_integer(fields["STACK"])
    if not 0 <= bits <= 0xFFFFFFFF or not 0 <= stack_free <= 0xFFFFFFFF:
        raise ValueError("invalid TEST handler diagnostic value")
    return TestStageSnapshot(bits=bits, stack_free_bytes=stack_free)


def parse_parameter_debug_line(text: str) -> ParameterDebugSnapshot:
    names = (
        "BITS", "LOOPS", "STATE", "STACK", "QCOUNT", "QSPACE",
        "PARSE", "CTRL", "TEMP", "TLOOPS", "IMU", "ILOOPS",
    )
    fields = _parse_test_fields(text, "+PARAMDBG:", names)
    values = {name: _parse_test_integer(fields[name]) for name in names}
    if any(not 0 <= value <= 0xFFFFFFFF for value in values.values()):
        raise ValueError("invalid parameter diagnostic value")
    return ParameterDebugSnapshot(
        bits=values["BITS"],
        loop_count=values["LOOPS"],
        thread_state=values["STATE"],
        stack_free_bytes=values["STACK"],
        queue_count=values["QCOUNT"],
        queue_space=values["QSPACE"],
        parse_loop_count=values["PARSE"],
        control_loop_count=values["CTRL"],
        temp_depth_bits=values["TEMP"],
        temp_depth_loop_count=values["TLOOPS"],
        imu_bits=values["IMU"],
        imu_loop_count=values["ILOOPS"],
    )


def parse_pid_value_line(text: str) -> tuple[int, int, str]:
    if not text.startswith("+PID:"):
        raise ValueError("not a PID response")
    parts = text[5:].split(",")
    if len(parts) != 3:
        raise ValueError("invalid PID response")
    try:
        loop = PID_LOOP_NAMES.index(parts[0])
        field = tuple(name.upper() for name in PID_FIELD_NAMES).index(parts[1])
    except ValueError as exc:
        raise ValueError("unknown PID loop or field") from exc
    if not parts[2]:
        raise ValueError("missing PID value")
    return loop, field, parts[2]


def parse_pid_loop_line(text: str) -> tuple[int, PidConfig]:
    if not text.startswith("+PIDLOOP:"):
        raise ValueError("not a PID loop response")
    parts = text[9:].split(",")
    if len(parts) != 1 + len(PID_FIELD_NAMES):
        raise ValueError("invalid PID loop response")
    try:
        loop = PID_LOOP_NAMES.index(parts[0])
        values = [float(value) for value in parts[1:6]]
        improvements = int(parts[6], 0)
        values.extend(float(value) for value in parts[7:])
    except ValueError as exc:
        raise ValueError("invalid PID loop value") from exc
    config = PidConfig(
        values[0],
        values[1],
        values[2],
        values[3],
        values[4],
        improvements,
        values[5],
        values[6],
        values[7],
        values[8],
        values[9],
    )
    config.validate_wire_range()
    return loop, config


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


class MixedStreamDecoder:
    """Extract binary frames and CR/LF-terminated AT lines in wire order."""

    def __init__(self) -> None:
        self._buffer = bytearray()

    def feed(self, data: bytes) -> list[BinaryFrame | AtLine]:
        self._buffer.extend(data)
        events: list[BinaryFrame | AtLine] = []
        while self._buffer:
            if self._buffer.startswith(SOF):
                if len(self._buffer) < 8:
                    break
                version, _type, _sequence, payload_size = struct.unpack(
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
                    events.append(decode_frame(candidate))
                    del self._buffer[:frame_size]
                except ValueError:
                    del self._buffer[0]
                continue

            binary_start = self._buffer.find(SOF)
            newline = self._buffer.find(b"\n")
            if newline >= 0 and (binary_start < 0 or newline < binary_start):
                raw_line = bytes(self._buffer[:newline + 1])
                del self._buffer[:newline + 1]
                text = raw_line.rstrip(b"\r\n").decode("ascii", errors="replace")
                if text:
                    events.append(AtLine(text))
                continue
            if binary_start >= 0:
                del self._buffer[:binary_start]
                continue
            if len(self._buffer) > 512:
                del self._buffer[:-512]
            break
        return events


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
