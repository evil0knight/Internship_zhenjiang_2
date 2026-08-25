from pathlib import Path
import tempfile
import unittest

from auv_protocol import (
    FLAG_ARMED,
    AtLine,
    BinaryFrame,
    ControlCommand,
    MixedStreamDecoder,
    ParameterDebugSnapshot,
    PidConfig,
    PidTargetSnapshot,
    SensorSnapshot,
    TestAtSnapshot,
    TestControlSnapshot,
    TestI2cSnapshot,
    TestStageSnapshot,
    build_control_frame,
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
    crc16_ccitt,
    cyclic_degrees_to_cdeg,
    decode_control_frame,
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
from auv_station_gui import RecordingTransport, SessionRecorder, scale_axis


class ProtocolTests(unittest.TestCase):
    def test_session_recorder_records_events_and_raw_bytes(self):
        with tempfile.TemporaryDirectory() as directory:
            recorder = SessionRecorder(Path(directory))
            self.assertIsNotNone(recorder.path)
            recorder.record("EVENT", "connected")
            recorder.record_bytes("RX", b"OK\r\n\xAA")
            path = recorder.path
            recorder.close()

            content = path.read_text(encoding="utf-8")
            self.assertIn("EVENT connected", content)
            self.assertIn(r"RX [5 B] OK\r\n\xaa", content)

    def test_recording_transport_records_send_receive_and_errors(self):
        class FakeTransport:
            def __init__(self):
                self.sent = []
                self.closed = False

            def send(self, data):
                self.sent.append(data)

            def receive(self, _size=512):
                return b"+SENSOR:VALID=3\r\n"

            def close(self):
                self.closed = True

        with tempfile.TemporaryDirectory() as directory:
            recorder = SessionRecorder(Path(directory))
            fake = FakeTransport()
            transport = RecordingTransport(fake, recorder)
            transport.send(b"AT+SENSOR?\r\n")
            self.assertEqual(transport.receive(), b"+SENSOR:VALID=3\r\n")
            transport.close()
            path = recorder.path
            recorder.close()

            self.assertEqual(fake.sent, [b"AT+SENSOR?\r\n"])
            self.assertTrue(fake.closed)
            content = path.read_text(encoding="utf-8")
            self.assertIn(r"TX [12 B] AT+SENSOR?\r\n", content)
            self.assertIn(r"RX [17 B] +SENSOR:VALID=3\r\n", content)

    def test_crc_known_vector(self):
        self.assertEqual(crc16_ccitt(b"123456789"), 0x29B1)

    def test_right_sway_frame_matches_firmware_layout(self):
        command = ControlCommand(rx=300, flags=FLAG_ARMED, gear=0)
        expected = bytes.fromhex(
            "AA 55 02 01 01 00 14 00 00 00 00 00 2C 01 00 00 "
            "01 00 00 00 00 00 00 00 00 00 00 00 D7 6A"
        )
        frame = build_control_frame(command, 1)
        self.assertEqual(frame, expected)
        self.assertEqual(decode_control_frame(frame), (1, command))

    def test_disarm_frame_matches_firmware_layout(self):
        expected = bytes.fromhex(
            "AA 55 02 01 02 00 14 00 00 00 00 00 00 00 00 00 "
            "00 00 00 00 00 00 00 00 00 00 00 00 18 49"
        )
        self.assertEqual(build_control_frame(ControlCommand(), 2), expected)

    def test_invalid_command_is_rejected(self):
        with self.assertRaises(ValueError):
            build_control_frame(ControlCommand(rx=1001), 0)
        with self.assertRaises(ValueError):
            build_control_frame(ControlCommand(gear=3), 0)

    def test_cyclic_attitude_target_encoding(self):
        self.assertEqual(cyclic_degrees_to_cdeg(0.0), 0)
        self.assertEqual(cyclic_degrees_to_cdeg(179.0), 17900)
        self.assertEqual(cyclic_degrees_to_cdeg(180.0), -18000)
        self.assertEqual(cyclic_degrees_to_cdeg(270.0), -9000)
        self.assertEqual(cyclic_degrees_to_cdeg(359.0), -100)
        self.assertEqual(cyclic_degrees_to_cdeg(360.0), 0)
        build_control_frame(ControlCommand(
            roll_setpoint=-18000,
            pitch_setpoint=17999,
        ), 0)
        with self.assertRaises(ValueError):
            build_control_frame(ControlCommand(roll_setpoint=18001), 0)

    def test_pid_batch_query_commands(self):
        self.assertEqual(build_pid_get_all_command(), b"AT+PIDGET?\r\n")
        self.assertEqual(
            build_pid_get_loop_command(8),
            b"AT+PIDGET=YAW_RATE\r\n",
        )
        self.assertEqual(
            build_pid_set_command(4, 0, "1.25"),
            b"AT+PIDSET=ROLL_RATE,KP,1.25\r\n",
        )

    def test_pid_loop_response(self):
        loop, config = parse_pid_loop_line(
            "+PIDLOOP:ROLL_RATE,1.25,0.5,0.125,800,0.2,0x51,"
            "300,4,1,0.02,0.03"
        )
        self.assertEqual(loop, 4)
        self.assertEqual(config.improvements, 0x51)
        self.assertAlmostEqual(config.kp, 1.25)
        self.assertAlmostEqual(config.derivative_lpf_rc, 0.03)

    def test_motor_at_commands_and_response(self):
        speeds = (-1000, -500, 0, 100, 250, 500, 750, 1000)
        self.assertEqual(
            build_motor_set_command(speeds),
            b"AT+MOTOR=1,-1000,2,-500,3,0,4,100,5,250,6,500,"
            b"7,750,8,1000\r\n",
        )
        self.assertEqual(build_motor_query_command(), b"AT+MOTOR?\r\n")
        self.assertEqual(build_motor_stop_command(), b"AT+MSTOP\r\n")
        self.assertEqual(
            parse_motor_line("+MOTOR:-1000,-500,0,100,250,500,750,1000"),
            speeds,
        )
        with self.assertRaises(ValueError):
            build_motor_set_command((0,) * 7)

    def test_sensor_query_and_response(self):
        self.assertEqual(build_sensor_query_command(), b"AT+SENSOR?\r\n")
        self.assertEqual(
            parse_sensor_line(
                "+SENSOR:VALID=3,TEMP=2868,DEPTH=31,"
                "ROLL=-211,PITCH=-438,YAW=-9996"
            ),
            SensorSnapshot(3, 2868, 31, -211, -438, -9996),
        )
        with self.assertRaises(ValueError):
            parse_sensor_line("+SENSOR:VALID=4,TEMP=0,DEPTH=0,ROLL=0,PITCH=0,YAW=0")

    def test_pid_target_query_and_response(self):
        self.assertEqual(
            build_pid_target_query_command(), b"AT+PIDTARGET?\r\n")
        self.assertEqual(
            parse_pid_target_line(
                "+PIDTARGET:VALID=0x03,ROLL_DEG=1.45,PITCH_DEG=4.65,"
                "YAW_DEG=-99.5,DEPTH_M=0.31"
            ),
            PidTargetSnapshot(3, 1.45, 4.65, -99.5, 0.31),
        )
        with self.assertRaises(ValueError):
            parse_pid_target_line(
                "+PIDTARGET:VALID=0x04,ROLL_DEG=0,PITCH_DEG=0,"
                "YAW_DEG=0,DEPTH_M=0"
            )

    def test_diagnostic_query_and_response(self):
        self.assertEqual(build_crash_query_command(), b"AT+CRASH?\r\n")
        self.assertEqual(build_test_query_command(), b"AT+TEST?\r\n")
        control = parse_test_control_line(
            "+TESTCTRL:BITS=0x00001FFF,ERR=0,EXEC=0,AGE=3,SEQ=42,"
            "FLAGS=0x01,CMD_AGE=4,LINK=1,TEST=0,AXIS=1/-2/3/-4,"
            "FB=1,IMU_AGE=5,DEPTH_AGE=6,OUT=1/2/3/4/5/6/7/8,"
            "FRAMES=100,DONE=90,DAMP=1,DAMP_MS=2000,"
            "ROLL_T=3.3,PITCH_T=7.1,YAW_T=12.5,DROP=10,DLINK=1,DSTATE=2,"
            "DFB=3,DMOTOR=4,DPARAM=0"
        )
        self.assertEqual(control.axis, (1, -2, 3, -4))
        self.assertEqual(control.motor_output, (1, 2, 3, 4, 5, 6, 7, 8))
        self.assertTrue(control.link_active)
        self.assertEqual(control.complete_count, 90)
        self.assertEqual(control.disconnect_count, 10)
        self.assertEqual(control.disconnect_link_count, 1)
        self.assertEqual(control.disconnect_state_count, 2)
        self.assertEqual(control.disconnect_feedback_count, 3)
        self.assertEqual(control.disconnect_motor_count, 4)
        self.assertEqual(control.disconnect_parameter_count, 0)
        self.assertTrue(control.damping_diagnostic_available)
        self.assertTrue(control.attitude_damping_active)
        self.assertEqual(control.damping_stable_ms, 2000)
        self.assertEqual(control.target_roll_deg, 3.3)
        self.assertEqual(control.target_pitch_deg, 7.1)
        self.assertEqual(control.target_yaw_deg, 12.5)
        self.assertIsInstance(control, TestControlSnapshot)

        legacy_control = parse_test_control_line(
            "+TESTCTRL:BITS=0,ERR=0,EXEC=0,AGE=0,SEQ=1,FLAGS=0x01,"
            "CMD_AGE=0,LINK=1,TEST=0,AXIS=0/0/0/0,FB=1,IMU_AGE=1,"
            "DEPTH_AGE=1,OUT=0/0/0/0/0/0/0/0,FRAMES=1,DONE=1"
        )
        self.assertFalse(legacy_control.damping_diagnostic_available)
        self.assertFalse(legacy_control.attitude_damping_active)
        self.assertEqual(legacy_control.damping_stable_ms, 0)
        self.assertEqual(legacy_control.disconnect_count, 0)
        self.assertEqual(legacy_control.disconnect_link_count, 0)
        self.assertEqual(legacy_control.target_yaw_deg, 0.0)

        i2c = parse_test_i2c_line(
            "+TESTI2C:BITS=0x00,LAST_BITS=0x07,ERR=3,OP=4,HAL=1,"
            "HAL_ERR=0x00000004,STATE=0x00000020,SR1=0x0400,SR2=0x0002,"
            "DUR=10,MUTEX=1,AGE=12,DONE=300,FAIL=2,RECOVER=3,RECOVER_FAIL=1,"
            "PULSES=9,SCL=1,SDA=1,BUSY=0"
        )
        self.assertEqual(i2c.failure_bits, 0x07)
        self.assertEqual(i2c.failure_count, 2)
        self.assertEqual(i2c.recovery_count, 3)
        self.assertEqual(i2c.recovery_failure_count, 1)
        self.assertEqual(i2c.recovery_clock_pulses, 9)
        self.assertEqual(i2c.hal_error, 0x04)
        self.assertEqual(i2c.hal_state, 0x20)
        self.assertEqual((i2c.sr1, i2c.sr2), (0x0400, 0x0002))
        self.assertEqual((i2c.failure_duration_ms, i2c.mutex_wait_ms), (10, 1))
        self.assertEqual((i2c.scl, i2c.sda, i2c.busy), (1, 1, 0))
        self.assertIsInstance(i2c, TestI2cSnapshot)

        uart = parse_test_uart_line(
            "+TESTUART:ERR=0x00000008,ERRORS=2,ORE=1,FE=1,NE=0,PE=0,"
            "RECOVER=2,FAIL=0,PENDING=0"
        )
        self.assertEqual(uart.last_error, 0x08)
        self.assertEqual(uart.error_count, 2)
        self.assertEqual(uart.recovery_count, 2)
        self.assertFalse(uart.recovery_pending)

        at = parse_test_at_line("+TESTAT:BITS=0x000003FF")
        self.assertEqual(at.bits, 0x000003FF)
        self.assertIsInstance(at, TestAtSnapshot)

        stage = parse_test_stage_line(
            "+TESTSTAGE:BITS=0x0000001F,STACK=0x00000420"
        )
        self.assertEqual(stage.bits, 0x1F)
        self.assertEqual(stage.stack_free_bytes, 0x420)
        self.assertIsInstance(stage, TestStageSnapshot)

        parameter = parse_parameter_debug_line(
            "+PARAMDBG:BITS=0x00000001,LOOPS=0x0000002A,"
            "STATE=0x00000003,STACK=0x0000029C,QCOUNT=0x00000004,"
            "QSPACE=0x00000000,PARSE=0x00000064,CTRL=0x000003E8,"
            "TEMP=0x0000003F,TLOOPS=0x00000019,"
            "IMU=0x000000FF,ILOOPS=0x000000C8"
        )
        self.assertEqual(parameter.bits, 1)
        self.assertEqual(parameter.loop_count, 42)
        self.assertEqual(parameter.thread_state, 3)
        self.assertEqual(parameter.stack_free_bytes, 668)
        self.assertEqual((parameter.queue_count, parameter.queue_space), (4, 0))
        self.assertEqual(parameter.parse_loop_count, 100)
        self.assertEqual(parameter.control_loop_count, 1000)
        self.assertEqual(parameter.temp_depth_bits, 0x3F)
        self.assertEqual(parameter.temp_depth_loop_count, 25)
        self.assertEqual(parameter.imu_bits, 0xFF)
        self.assertEqual(parameter.imu_loop_count, 200)
        self.assertIsInstance(parameter, ParameterDebugSnapshot)

    def test_malformed_diagnostic_response_is_rejected(self):
        with self.assertRaises(ValueError):
            parse_test_control_line(
                "+TESTCTRL:BITS=broken,ERR=0,EXEC=0,AGE=0,SEQ=0,"
                "FLAGS=0, CMD_AGE=0,LINK=1,TEST=0,AXIS=0/0/0/0,"
                "FB=1,IMU_AGE=0,DEPTH_AGE=0,OUT=0/0/0/0/0/0/0/0,"
                "FRAMES=0,DONE=0"
            )
        with self.assertRaises(ValueError):
            parse_test_i2c_line(
                "+TESTI2C:BITS=0,LAST_BITS=0,ERR=0,OP=0,HAL=0,"
                "HAL_ERR=0,STATE=0,SR1=0,SR2=0,DUR=0,MUTEX=0,AGE=0,DONE=0"
            )
        with self.assertRaises(ValueError):
            parse_test_at_line("+TESTAT:BITS=broken")
        with self.assertRaises(ValueError):
            parse_test_at_line("+TESTAT:BITS=0x100000000")
        with self.assertRaises(ValueError):
            parse_test_stage_line("+TESTSTAGE:BITS=broken,STACK=0x100")
        with self.assertRaises(ValueError):
            parse_parameter_debug_line(
                "+PARAMDBG:BITS=0,LOOPS=0,STATE=0,STACK=0,QCOUNT=0"
            )

    def test_mixed_stream_decoder_preserves_binary_and_at_order(self):
        frame = build_control_frame(ControlCommand(rx=300), 9)
        decoder = MixedStreamDecoder()
        self.assertEqual(decoder.feed(b"OK\r"), [])
        first = decoder.feed(b"\n" + frame[:5])
        self.assertEqual(first, [AtLine("OK")])
        second = decoder.feed(frame[5:] + b"+PIDLOOP:YAW_RATE,1,2")
        self.assertEqual(len(second), 1)
        self.assertIsInstance(second[0], BinaryFrame)
        self.assertEqual(second[0].sequence, 9)
        third = decoder.feed(b",3,4,5,0x6,7,8,9,10,11\r\nOK\r\n")
        self.assertEqual(
            third,
            [
                AtLine("+PIDLOOP:YAW_RATE,1,2,3,4,5,0x6,7,8,9,10,11"),
                AtLine("OK"),
            ],
        )

    def test_axis_deadzone_and_inversion(self):
        self.assertEqual(scale_axis(0.05, False, 0.08), 0)
        self.assertEqual(scale_axis(1.0, False, 0.08), 1000)
        self.assertEqual(scale_axis(1.0, True, 0.08), -1000)

if __name__ == "__main__":
    unittest.main()
