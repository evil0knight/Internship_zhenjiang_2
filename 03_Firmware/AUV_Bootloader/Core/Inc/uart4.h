#ifndef BOOT_UART4_H
#define BOOT_UART4_H

#include "stm32f4xx.h"

void boot_uart4_init(void);
void boot_uart4_deinit(void);
uint32_t boot_uart4_byte_available(uint8_t *p_byte);
void boot_uart4_put_byte(uint8_t byte);
void boot_uart4_put_string(const char *p_text);

#endif
