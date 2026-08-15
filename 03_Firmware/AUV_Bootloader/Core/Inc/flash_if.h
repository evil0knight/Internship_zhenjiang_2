#ifndef BOOT_FLASH_IF_H
#define BOOT_FLASH_IF_H

#include "stm32f4xx.h"

uint8_t boot_flash_erase_app(uint32_t image_size);
uint8_t boot_flash_write_word(uint32_t address, uint32_t data);
uint8_t boot_flag_is_set(void);
uint8_t boot_flag_clear(void);

#endif
