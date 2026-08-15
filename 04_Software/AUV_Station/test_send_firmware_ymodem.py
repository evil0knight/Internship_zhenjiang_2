import tempfile
import unittest
from pathlib import Path
from unittest.mock import patch

from send_firmware_ymodem import (
    APP_START_ADDRESS,
    ACK,
    CRC_REQUEST,
    NAK,
    PACKET_128,
    TCP_UART_CHUNK,
    TcpByteStream,
    SOH,
    crc16,
    make_packet,
    read_validated_firmware,
    prepare_bootloader,
    send_firmware,
    send_with_retry,
    trigger_bootloader,
    write_uart_command,
)


class FakeStream:
    def __init__(self, responses):
        self.responses = list(responses)
        self.writes = []
        self.waited = []

    def write(self, data):
        self.writes.append(data)

    def read_byte(self, _deadline):
        if not self.responses:
            raise TimeoutError("response timeout")
        return self.responses.pop(0)

    def wait_for(self, expected, _timeout):
        self.waited.append(expected)
        value = self.read_byte(0)
        if value != expected:
            raise AssertionError(f"expected {expected:#x}, got {value:#x}")


class YmodemPacketTests(unittest.TestCase):
    def test_firmware_vector_validation(self):
        valid = (0x20001000).to_bytes(4, "little") + \
            (APP_START_ADDRESS + 0x101).to_bytes(4, "little") + b"app"
        with tempfile.TemporaryDirectory() as directory:
            firmware = Path(directory) / "app.bin"
            firmware.write_bytes(valid)
            self.assertEqual(read_validated_firmware(firmware), valid)

            firmware.write_bytes(b"not app")
            with self.assertRaisesRegex(ValueError, "vector table"):
                read_validated_firmware(firmware)

    def test_tcp_write_is_paced_for_uart_fifo(self):
        class FakeSocket:
            def __init__(self):
                self.chunks = []

            def sendall(self, data):
                self.chunks.append(data)

        stream = TcpByteStream.__new__(TcpByteStream)
        stream.socket = FakeSocket()
        payload = bytes(range(256)) + b"tail"
        with patch("send_firmware_ymodem.time.sleep") as sleep:
            stream.write(payload)
        self.assertEqual(b"".join(stream.socket.chunks), payload)
        self.assertTrue(all(
            len(chunk) <= TCP_UART_CHUNK for chunk in stream.socket.chunks))
        self.assertEqual(sleep.call_count, len(stream.socket.chunks))

    def test_crc16_known_vector(self):
        self.assertEqual(crc16(b"123456789"), 0x31C3)

    def test_header_packet_layout(self):
        packet = make_packet(0, b"app.bin\x00123\x00", PACKET_128)
        self.assertEqual(packet[0], SOH)
        self.assertEqual(packet[1:3], b"\x00\xff")
        self.assertEqual(len(packet), 133)
        self.assertEqual(int.from_bytes(packet[-2:], "big"), crc16(packet[3:-2]))

    def test_trigger_accepts_bootloader_crc_request(self):
        stream = FakeStream([CRC_REQUEST] * 3)
        with patch("send_firmware_ymodem.time.sleep"):
            self.assertTrue(trigger_bootloader(stream))
        self.assertEqual(
            b"".join(stream.writes), b"\r\nAT+FWUPDATE\r\n")

    def test_prepare_resynchronizes_running_bootloader(self):
        stream = FakeStream([CRC_REQUEST] * 3)
        with patch("send_firmware_ymodem.time.sleep"):
            self.assertTrue(prepare_bootloader(stream))
        self.assertEqual(
            b"".join(stream.writes), b"\r\nAT+FWUPDATE\r\n")

    def test_packet_retry_ignores_queued_crc_requests(self):
        stream = FakeStream([CRC_REQUEST] * 12 + [ACK])
        with patch("send_firmware_ymodem.time.monotonic", return_value=0):
            send_with_retry(stream, b"packet")
        self.assertEqual(stream.writes, [b"packet"])

    def test_trigger_accepts_application_ready_response(self):
        stream = FakeStream(b"+FWUPDATE:READY\r\n")
        with patch("send_firmware_ymodem.time.sleep"):
            self.assertFalse(trigger_bootloader(stream))

    def test_trigger_ignores_c_in_diagnostic_log(self):
        stream = FakeStream(
            b"[I2C] found(2): 0x50 0x76\r\n+FWUPDATE:READY\r\n")
        with patch("send_firmware_ymodem.time.sleep"):
            self.assertFalse(trigger_bootloader(stream))

    def test_trigger_reports_the_failed_handshake_stage(self):
        stream = FakeStream([])
        with patch("send_firmware_ymodem.time.sleep"):
            with self.assertRaisesRegex(TimeoutError, "FWUPDATE:READY"):
                trigger_bootloader(stream)
        self.assertEqual(
            b"".join(stream.writes).count(b"AT+FWUPDATE\r\n"), 10)

    def test_uart_command_is_written_one_byte_at_a_time(self):
        stream = FakeStream([])
        with patch("send_firmware_ymodem.time.sleep") as sleep:
            write_uart_command(stream, b"AT\r\n")
        self.assertEqual(stream.writes, [b"A", b"T", b"\r", b"\n"])
        self.assertEqual(sleep.call_count, 4)

    def test_send_uses_consumed_initial_crc_request(self):
        responses = [ACK, CRC_REQUEST, ACK, NAK, ACK, CRC_REQUEST, ACK]
        stream = FakeStream(responses)
        with tempfile.TemporaryDirectory() as directory:
            firmware = Path(directory) / "app.bin"
            firmware.write_bytes(
                (0x20001000).to_bytes(4, "little") +
                (APP_START_ADDRESS + 0x101).to_bytes(4, "little") +
                b"test"
            )
            with patch("send_firmware_ymodem.time.monotonic", return_value=0):
                send_firmware(stream, firmware, crc_request_received=True)
        self.assertEqual(stream.waited[0], CRC_REQUEST)
        self.assertEqual(stream.waited.count(CRC_REQUEST), 2)


if __name__ == "__main__":
    unittest.main()
