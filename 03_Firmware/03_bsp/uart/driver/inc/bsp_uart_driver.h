/******************************************************************************
 * Copyright (C) 2026 Fangzhou Technology, Inc. or its affiliates.
 *
 * All Rights Reserved.
 *
 * @file bsp_uart_driver.h
 *
 * @author YA
 *
 * @brief Declares UART4 receive DMA and serialized transmit services.
 *
 * @version V1.0
 *
 * @note 1 tab == 4 spaces. Keep each line within 80 columns.
 *
 *****************************************************************************/

#ifndef BSP_UART_DRIVER_H
#define BSP_UART_DRIVER_H

//******************************** Includes *********************************//

#include "mid_circular_buffer.h"

#include "cmsis_os2.h"

#include <stdbool.h>
#include <stdint.h>

//******************************** Includes *********************************//

//******************************** Defines **********************************//

#define BSP_UART_PARSE_NOTIFY_VALUE        0xB1B2B3B4UL

//******************************** Defines **********************************//

//******************************** Declaring ********************************//

bool bsp_uart_driver_init(osMessageQueueId_t parse_mailbox);
void bsp_uart_driver_deinit(void);
circular_buffer_t *bsp_uart_driver_get_circular_buffer(void);
bool bsp_uart_driver_transmit(const uint8_t *p_data, uint16_t data_size);

void dma_half_irq_callback(uint32_t number_of_data);
void dma_comp_irq_callback(uint32_t number_of_data);
void uart_idle_irq_callback(uint32_t number_of_data);

//******************************** Declaring ********************************//

#endif
