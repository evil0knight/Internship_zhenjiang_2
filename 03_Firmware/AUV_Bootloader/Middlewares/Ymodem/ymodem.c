#include "ymodem.h"
#include "boot_config.h"
#include "common.h"
#include "flash_if.h"

#include <string.h>

#define SOH 0x01U
#define STX 0x02U
#define EOT 0x04U
#define ACK 0x06U
#define NAK 0x15U
#define CAN 0x18U
#define CRC_REQUEST 0x43U
#define PACKET_128 128U
#define PACKET_1K 1024U
#define PACKET_OVERHEAD 5U
#define BYTE_TIMEOUT 0x180000U
#define MAX_ERRORS 10U

static uint8_t packet[PACKET_1K + PACKET_OVERHEAD];

static int receive_packet(uint32_t *length)
{
    uint8_t first;
    uint32_t data_size;
    uint32_t i;
    uint16_t received_crc;
    if (Receive_Byte(&first, BYTE_TIMEOUT) != 0)
    {
        return -1;
    }
    if (first == EOT)
    {
        *length = 0U;
        return 0;
    }
    if (first == CAN)
    {
        uint8_t second;
        return ((Receive_Byte(&second, BYTE_TIMEOUT) == 0) &&
                (second == CAN)) ? -2 : -1;
    }
    data_size = (first == SOH) ? PACKET_128 : ((first == STX) ? PACKET_1K : 0U);
    if (data_size == 0U)
    {
        return -1;
    }
    packet[0] = first;
    for (i = 1U; i < data_size + PACKET_OVERHEAD; i++)
    {
        if (Receive_Byte(&packet[i], BYTE_TIMEOUT) != 0)
        {
            return -1;
        }
    }
    if ((uint8_t)(packet[1] + packet[2]) != 0xFFU)
    {
        return -1;
    }
    received_crc = ((uint16_t)packet[data_size + 3U] << 8U) |
                   packet[data_size + 4U];
    if (received_crc != Cal_CRC16(&packet[3], data_size))
    {
        return -1;
    }
    *length = data_size;
    return 0;
}

static uint32_t parse_file_size(const uint8_t *header)
{
    uint32_t i = 0U;
    while ((i < PACKET_128) && (header[i] != 0U))
    {
        i++;
    }
    if (i >= PACKET_128)
    {
        return 0U;
    }
    i++;
    return Str2Int(&header[i]);
}

int32_t ymodem_receive(void)
{
    uint32_t packet_length;
    uint32_t file_size = 0U;
    uint32_t written = 0U;
    uint32_t address = APP_RUN_START_ADDRESS;
    uint32_t errors = 0U;
    uint8_t expected = 0U;

    for (;;)
    {
        Send_Byte(CRC_REQUEST);
        if (receive_packet(&packet_length) == 0 && packet_length != 0U && packet[1] == 0U)
        {
            file_size = parse_file_size(&packet[3]);
            if ((file_size == 0U) || (file_size > APP_RUN_SIZE) ||
                (boot_flash_erase_app(file_size) != 0U))
            {
                Send_Byte(CAN);
                Send_Byte(CAN);
                return -1;
            }
            Send_Byte(ACK);
            Send_Byte(CRC_REQUEST);
            expected = 1U;
            break;
        }
    }

    while (written < file_size)
    {
        int result = receive_packet(&packet_length);
        if ((result == 0) && (packet_length != 0U) && (packet[1] == expected))
        {
            uint32_t offset;
            uint32_t copy_size = packet_length;
            if (copy_size > (file_size - written))
            {
                copy_size = file_size - written;
            }
            for (offset = 0U; offset < copy_size; offset += 4U)
            {
                uint32_t word = 0xFFFFFFFFU;
                uint32_t remaining = copy_size - offset;
                (void)memcpy(&word, &packet[3U + offset],
                             (remaining >= 4U) ? 4U : remaining);
                if (boot_flash_write_word(address, word) != 0U)
                {
                    Send_Byte(CAN);
                    Send_Byte(CAN);
                    return -2;
                }
                address += 4U;
            }
            written += copy_size;
            expected++;
            errors = 0U;
            Send_Byte(ACK);
        }
        else if (result == -2)
        {
            return -3;
        }
        else
        {
            Send_Byte(NAK);
            if (++errors >= MAX_ERRORS)
            {
                return 0;
            }
        }
    }

    for (;;)
    {
        if ((receive_packet(&packet_length) == 0) && (packet_length == 0U))
        {
            Send_Byte(NAK);
            if ((receive_packet(&packet_length) == 0) && (packet_length == 0U))
            {
                Send_Byte(ACK);
                Send_Byte(CRC_REQUEST);
                if ((receive_packet(&packet_length) == 0) &&
                    (packet_length != 0U) && (packet[1] == 0U))
                {
                    Send_Byte(ACK);
                    return (int32_t)file_size;
                }
            }
        }
    }
}
