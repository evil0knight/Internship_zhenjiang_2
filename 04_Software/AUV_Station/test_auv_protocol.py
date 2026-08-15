import unittest

from auv_protocol import (
    FLAG_ARMED,
    AtLine,
    BinaryFrame,
    ControlCommand,
    MixedStreamDecoder,
    PidConfig,
    SensorSnapshot,
    build_control_frame,
    build_motor_query_command,
    build_motor_set_command,
    build_motor_stop_command,
    build_pid_get_all_command,
    build_pid_get_loop_command,
    build_pid_set_command,
    build_sensor_query_command,
    crc16_ccitt,
    decode_control_frame,
    parse_pid_loop_line,
    parse_motor_line,
    parse_sensor_line,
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
