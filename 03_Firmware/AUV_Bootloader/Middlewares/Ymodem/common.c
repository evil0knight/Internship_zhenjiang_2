#include "common.h"
#include "uart4.h"

uint32_t SerialKeyPressed(uint8_t *key)
{
    return boot_uart4_byte_available(key);
}

void SerialPutChar(uint8_t c)
{
    boot_uart4_put_byte(c);
}

int32_t Receive_Byte(uint8_t *c, uint32_t timeout)
{
    while (timeout-- != 0U)
    {
        if (SerialKeyPressed(c) != 0U)
        {
            return 0;
        }
    }
    return -1;
}

void Send_Byte(uint8_t c)
{
    SerialPutChar(c);
}

uint16_t Cal_CRC16(const uint8_t *data, uint32_t size)
{
    uint16_t crc = 0U;
    uint32_t index;
    uint8_t bit;

    for (index = 0U; index < size; index++)
    {
        crc ^= (uint16_t)data[index] << 8U;
        for (bit = 0U; bit < 8U; bit++)
        {
            crc = (crc & 0x8000U) ?
                (uint16_t)((crc << 1U) ^ 0x1021U) :
                (uint16_t)(crc << 1U);
        }
    }
    return crc;
}

uint32_t Str2Int(const uint8_t *text)
{
    uint32_t value = 0U;
    if (text == 0)
    {
        return 0U;
    }
    while ((*text >= '0') && (*text <= '9'))
    {
        value = value * 10U + (uint32_t)(*text - '0');
        text++;
    }
    return value;
}
