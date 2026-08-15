#ifndef BOOT_YMODEM_COMMON_H
#define BOOT_YMODEM_COMMON_H

#include <stdint.h>

#define PAGE_SIZE 0x800U

uint32_t SerialKeyPressed(uint8_t *key);
void SerialPutChar(uint8_t c);
int32_t Receive_Byte(uint8_t *c, uint32_t timeout);
void Send_Byte(uint8_t c);
uint16_t Cal_CRC16(const uint8_t *data, uint32_t size);
uint32_t Str2Int(const uint8_t *text);

#endif
