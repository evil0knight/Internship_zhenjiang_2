"""Send the AUV application binary through TCP-to-UART Ymodem."""

from __future__ import annotations

import argparse
from pathlib import Path
import socket
import sys
import time
from collections.abc import Callable

SOH = 0x01
STX = 0x02
EOT = 0x04
ACK = 0x06
NAK = 0x15
CAN = 0x18
CRC_REQUEST = 0x43
PACKET_128 = 128
PACKET_1K = 1024
UART_BAUD = 230400
TCP_UART_CHUNK = 64
UART_BITS_PER_BYTE = 10
COMMAND_RESYNC_DELAY_S = 1.2
BOOTLOADER_C_CONFIRMATIONS = 3
BOOTLOADER_TRIGGER_ATTEMPTS = 10
BOOTLOADER_TRIGGER_RESPONSE_S = 1.5
UART_COMMAND_BYTE_DELAY_S = 0.005
DEFAULT_HOST = "192.168.3.7"
DEFAULT_PORT = 8887
APP_START_ADDRESS = 0x08008000
APP_END_ADDRESS = 0x08020000
SRAM_START_ADDRESS = 0x20000000
SRAM_END_ADDRESS = 0x20020000

DEFAULT_FIRMWARE = (
    Path(__file__).resolve().parents[2]
    / "03_Firmware"
    / "FangZhou_AUV_V1.0.0"
    / "MDK-ARM"
    / "FangZhou_AUV_V1.0.0"
    / "FangZhou_AUV_V1_0_0.bin"
)


def crc16(data: bytes) -> int:
    value = 0
    for byte in data:
        value ^= byte << 8
        for _ in range(8):
            value = ((value << 1) ^ 0x1021) & 0xFFFF \
                if value & 0x8000 else (value << 1) & 0xFFFF
    return value


def make_packet(sequence: int, payload: bytes, packet_size: int) -> bytes:
    if len(payload) > packet_size:
        raise ValueError("payload does not fit in Ymodem packet")
    padded = payload.ljust(packet_size, b"\x00" if sequence == 0 else b"\x1a")
    packet_crc = crc16(padded)
    start = SOH if packet_size == PACKET_128 else STX
    return bytes((start, sequence & 0xFF, 0xFF - (sequence & 0xFF))) + \
        padded + packet_crc.to_bytes(2, "big")


def read_validated_firmware(firmware: Path) -> bytes:
    """Read one APP image and validate its vector table and partition size."""
    try:
        firmware.name.encode("ascii")
    except UnicodeEncodeError as exc:
        raise ValueError("firmware filename must contain ASCII only") from exc
    image = firmware.read_bytes()
    if len(image) < 8:
        raise ValueError("firmware does not contain an APP vector table")
    if len(image) > APP_END_ADDRESS - APP_START_ADDRESS:
        raise ValueError("firmware exceeds the 96 KiB APP partition")

    initial_msp = int.from_bytes(image[0:4], "little")
    reset_vector = int.from_bytes(image[4:8], "little")
    reset_address = reset_vector & ~1
    if not SRAM_START_ADDRESS <= initial_msp <= SRAM_END_ADDRESS:
        raise ValueError("firmware initial MSP is outside STM32 SRAM")
    if ((reset_vector & 1) == 0 or
            not APP_START_ADDRESS <= reset_address < APP_END_ADDRESS):
        raise ValueError("firmware reset vector is outside the APP partition")
    return image


class TcpByteStream:
    def __init__(self, host: str, port: int, timeout: float) -> None:
        self.socket = socket.create_connection((host, port), timeout=timeout)
        self.socket.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
        self.socket.settimeout(0.2)

    def close(self) -> None:
        self.socket.close()

    def write(self, data: bytes) -> None:
        for offset in range(0, len(data), TCP_UART_CHUNK):
            chunk = data[offset:offset + TCP_UART_CHUNK]
            self.socket.sendall(chunk)
            # Keep the TCP-to-UART module's serial FIFO from seeing a burst
            # faster than UART4 can drain it.
            time.sleep(len(chunk) * UART_BITS_PER_BYTE / UART_BAUD)

    def read_byte(self, deadline: float) -> int:
        while time.monotonic() < deadline:
            try:
                data = self.socket.recv(1)
            except socket.timeout:
                continue
            if not data:
                raise ConnectionError("TCP connection closed")
            return data[0]
        raise TimeoutError("response timeout")

    def wait_for(self, expected: int, timeout: float) -> None:
        deadline = time.monotonic() + timeout
        while True:
            value = self.read_byte(deadline)
            if value == expected:
                return
            if value == CAN:
                raise RuntimeError("receiver cancelled transfer")


def send_with_retry(
    stream: TcpByteStream,
    packet: bytes,
    retries: int = 10,
    stage: str = "数据包",
) -> None:
    for attempt in range(1, retries + 1):
        stream.write(packet)
        deadline = time.monotonic() + 5.0
        while True:
            try:
                response = stream.read_byte(deadline)
            except TimeoutError:
                break
            if response == ACK:
                return
            if response == CAN:
                raise RuntimeError(f"{stage}：Bootloader 取消传输")
            if response == NAK:
                break
            # A queued CRC request or diagnostic text is not a packet reject.
        if attempt == retries:
            raise TimeoutError(f"{stage}：重试 {retries} 次仍未收到 ACK")


def write_uart_command(stream: TcpByteStream, data: bytes) -> None:
    """Send command bytes slowly enough for a one-byte interrupt receiver."""
    for value in data:
        stream.write(bytes((value,)))
        time.sleep(UART_COMMAND_BYTE_DELAY_S)


def trigger_bootloader(stream: TcpByteStream) -> bool:
    """Request an update and return True if the first CRC request was read."""
    expected = b"+FWUPDATE:READY\r\n"
    received = bytearray()
    consecutive_crc_requests = 0

    for _attempt in range(BOOTLOADER_TRIGGER_ATTEMPTS):
        # Clear a partial binary control frame and wait until the diagnostic
        # main loop has consumed it before sending the command itself.
        write_uart_command(stream, b"\r\n")
        time.sleep(COMMAND_RESYNC_DELAY_S)
        write_uart_command(stream, b"AT+FWUPDATE\r\n")
        deadline = time.monotonic() + BOOTLOADER_TRIGGER_RESPONSE_S
        while time.monotonic() < deadline:
            try:
                value = stream.read_byte(deadline)
            except TimeoutError:
                break
            if value == CRC_REQUEST:
                consecutive_crc_requests += 1
                if consecutive_crc_requests >= BOOTLOADER_C_CONFIRMATIONS:
                    return True
            else:
                consecutive_crc_requests = 0
            received.append(value)
            if received.endswith(expected):
                return False
            if len(received) > 512:
                del received[:-256]

    if received:
        tail = bytes(received[-160:])
        readable = tail.decode("ascii", errors="backslashreplace")
        detail = readable.replace("\r", "\\r").replace("\n", "\\n")
    else:
        detail = "<未收到任何字节>"
    raise TimeoutError(
        "未收到 APP 的 +FWUPDATE:READY，也未确认 Bootloader；"
        f"握手末尾={detail}")


def prepare_bootloader(stream: TcpByteStream) -> bool:
    """Resynchronize the application parser or an existing Bootloader."""
    return trigger_bootloader(stream)


def send_firmware(
    stream: TcpByteStream,
    firmware: Path,
    progress: Callable[[int, int], None] | None = None,
    status: Callable[[str], None] | None = None,
    crc_request_received: bool = False,
) -> None:
    image = read_validated_firmware(firmware)

    if status is not None:
        status("等待 Bootloader 请求 Ymodem CRC")
    else:
        print("等待 Bootloader 请求 Ymodem CRC...")
    if not crc_request_received:
        stream.wait_for(CRC_REQUEST, 15.0)
    header = firmware.name.encode("ascii") + b"\x00" + \
        str(len(image)).encode("ascii") + b"\x00"
    send_with_retry(
        stream,
        make_packet(0, header, PACKET_128),
        stage="Ymodem 文件头",
    )
    stream.wait_for(CRC_REQUEST, 5.0)

    sequence = 1
    sent = 0
    while sent < len(image):
        chunk = image[sent:sent + PACKET_1K]
        send_with_retry(
            stream,
            make_packet(sequence, chunk, PACKET_1K),
            stage=f"Ymodem 数据包 #{sequence}",
        )
        sent += len(chunk)
        sequence = (sequence + 1) & 0xFF
        if progress is not None:
            progress(sent, len(image))
        else:
            print(
                f"\r发送 {sent}/{len(image)} bytes "
                f"({sent * 100 // len(image)}%)",
                end="",
                flush=True,
            )
    if progress is None:
        print()

    stream.write(bytes((EOT,)))
    stream.wait_for(NAK, 5.0)
    stream.write(bytes((EOT,)))
    stream.wait_for(ACK, 5.0)
    stream.wait_for(CRC_REQUEST, 5.0)
    send_with_retry(
        stream,
        make_packet(0, b"", PACKET_128),
        stage="Ymodem 结束包",
    )


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("firmware", nargs="?", type=Path,
                        default=DEFAULT_FIRMWARE)
    parser.add_argument("--host", default=DEFAULT_HOST)
    parser.add_argument("--port", type=int, default=DEFAULT_PORT)
    parser.add_argument("--skip-trigger", action="store_true",
                        help="board is already waiting in Bootloader")
    return parser.parse_args()


def main() -> int:
    args = parse_args()
    firmware = args.firmware.resolve()
    if not firmware.is_file():
        print(f"找不到固件: {firmware}", file=sys.stderr)
        return 2
    try:
        read_validated_firmware(firmware)
    except (OSError, ValueError) as exc:
        print(f"固件无效: {exc}", file=sys.stderr)
        return 2

    print(f"固件: {firmware}")
    print(f"连接: {args.host}:{args.port}")
    stream = TcpByteStream(args.host, args.port, 5.0)
    try:
        crc_request_received = False
        if not args.skip_trigger:
            crc_request_received = prepare_bootloader(stream)
        send_firmware(
            stream,
            firmware,
            crc_request_received=crc_request_received,
        )
    finally:
        stream.close()
    print("Ymodem 发送完成，等待 STM32 复位进入 APP。")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
