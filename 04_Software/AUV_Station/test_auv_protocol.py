import unittest

from auv_protocol import (
    FLAG_ARMED,
    MESSAGE_TYPE_PARAMETER_REQUEST,
    MESSAGE_TYPE_PARAMETER_RESPONSE,
    PARAMETER_GET,
    PARAMETER_SET,
    PARAMETER_STATUS_OK,
    ControlCommand,
    FrameStreamDecoder,
    PidConfig,
    build_control_frame,
    build_frame,
    build_parameter_get_frame,
    build_parameter_set_frame,
    crc16_ccitt,
    decode_control_frame,
    decode_parameter_response,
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

    def test_parameter_get_frame(self):
        frame = build_parameter_get_frame(8, 0x1234)
        decoded = FrameStreamDecoder().feed(frame)
        self.assertEqual(len(decoded), 1)
        self.assertEqual(decoded[0].message_type,
                         MESSAGE_TYPE_PARAMETER_REQUEST)
        self.assertEqual(decoded[0].sequence, 0x1234)
        self.assertEqual(decoded[0].payload, bytes((PARAMETER_GET, 8)))

    def test_parameter_set_and_success_response(self):
        config = PidConfig(
            kp=1.25,
            ki=0.5,
            kd=0.125,
            max_output=800.0,
            dead_band=0.2,
            improvements=0x51,
            integral_limit=300.0,
            coefficient_a=4.0,
            coefficient_b=1.0,
            output_lpf_rc=0.02,
            derivative_lpf_rc=0.03,
        )
        request = FrameStreamDecoder().feed(
            build_parameter_set_frame(4, config, 7)
        )[0]
        self.assertEqual(request.payload[:2], bytes((PARAMETER_SET, 4)))
        self.assertEqual(len(request.payload), 46)

        response_frame = build_frame(
            MESSAGE_TYPE_PARAMETER_RESPONSE,
            7,
            bytes((PARAMETER_STATUS_OK, PARAMETER_SET, 4)) +
            request.payload[2:],
        )
        response_binary = FrameStreamDecoder().feed(response_frame)[0]
        response = decode_parameter_response(response_binary)
        self.assertEqual(response.loop, 4)
        self.assertEqual(response.operation, PARAMETER_SET)
        self.assertEqual(response.config.improvements, config.improvements)
        for field in ("kp", "ki", "kd", "max_output", "dead_band",
                      "integral_limit", "coefficient_a", "coefficient_b",
                      "output_lpf_rc", "derivative_lpf_rc"):
            self.assertAlmostEqual(
                getattr(response.config, field), getattr(config, field), places=6)

    def test_stream_decoder_handles_noise_and_split_frames(self):
        frame = build_parameter_get_frame(2, 9)
        decoder = FrameStreamDecoder()
        self.assertEqual(decoder.feed(b"OK\r\n" + frame[:5]), [])
        decoded = decoder.feed(frame[5:])
        self.assertEqual(len(decoded), 1)
        self.assertEqual(decoded[0].sequence, 9)

    def test_axis_deadzone_and_inversion(self):
        self.assertEqual(scale_axis(0.05, False, 0.08), 0)
        self.assertEqual(scale_axis(1.0, False, 0.08), 1000)
        self.assertEqual(scale_axis(1.0, True, 0.08), -1000)

if __name__ == "__main__":
    unittest.main()
