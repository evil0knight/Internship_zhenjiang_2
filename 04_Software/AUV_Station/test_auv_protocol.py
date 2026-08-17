import unittest

from auv_protocol import (
    FLAG_ARMED,
    AtLine,
    BinaryFrame,
    ControlCommand,
    MixedStreamDecoder,
    PidConfig,
    SensorSnapshot,
    TestControlSnapshot,
    TestI2cSnapshot,
    build_control_frame,
    build_motor_query_command,
    build_motor_set_command,
    build_motor_stop_command,
    build_pid_get_all_command,
    build_pid_get_loop_command,
    build_pid_set_command,
    build_sensor_query_command,
    build_test_query_command,
    crc16_ccitt,
    decode_control_frame,
    parse_pid_loop_line,
    parse_motor_line,
    parse_sensor_line,
    parse_test_control_line,
    parse_test_i2c_line,
)
from auv_station_gui import scale_axis


class ProtocolTests(unittest.TestCase):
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

    def test_diagnostic_query_and_response(self):
        self.assertEqual(build_test_query_command(), b"AT+TEST?\r\n")
        control = parse_test_control_line(
            "+TESTCTRL:BITS=0x00001FFF,ERR=0,EXEC=0,AGE=3,SEQ=42,"
            "FLAGS=0x01,CMD_AGE=4,LINK=1,TEST=0,AXIS=1/-2/3/-4,"
            "FB=1,IMU_AGE=5,DEPTH_AGE=6,OUT=1/2/3/4/5/6/7/8,"
            "FRAMES=100,DONE=90"
        )
        self.assertEqual(control.axis, (1, -2, 3, -4))
        self.assertEqual(control.motor_output, (1, 2, 3, 4, 5, 6, 7, 8))
        self.assertTrue(control.link_active)
        self.assertEqual(control.complete_count, 90)
        self.assertIsInstance(control, TestControlSnapshot)

        i2c = parse_test_i2c_line(
            "+TESTI2C:BITS=0x00,LAST_BITS=0x07,ERR=3,OP=4,HAL=1,"
            "AGE=12,DONE=300,FAIL=2"
        )
        self.assertEqual(i2c.failure_bits, 0x07)
        self.assertEqual(i2c.failure_count, 2)
        self.assertIsInstance(i2c, TestI2cSnapshot)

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
                "+TESTI2C:BITS=0,LAST_BITS=0,ERR=0,OP=0,HAL=0,AGE=0,DONE=0"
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
