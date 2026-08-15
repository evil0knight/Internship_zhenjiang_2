#ifndef BOOT_MANAGER_H
#define BOOT_MANAGER_H

#include "stm32f4xx.h"

uint8_t boot_app_is_valid(void);
void boot_jump_to_app(void);

#endif
