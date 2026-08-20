/******************************************************************************
 * Copyright (C) 2026 Fangzhou Technology, Inc. or its affiliates.
 *
 * All Rights Reserved.
 *
 * @file temp_dept_handler.h
 *
 * @brief Declares the continuous temperature and depth handler.
 *
 *****************************************************************************/

#ifndef TEMP_DEPT_HANDLER_H
#define TEMP_DEPT_HANDLER_H

#include "MS5837_driver.h"

#include <stdint.h>

typedef enum
{
    TEMP_DEPT_HANDLER_OK = 0,
    TEMP_DEPT_HANDLER_PARAMENTERS,
    TEMP_DEPT_HANDLER_TIMEOUT,
    TEMP_DEPT_HANDLER_RESOURCE,
    TEMP_DEPT_HANDLER_NOMEMORY,
    TEMP_DEPT_HANDLER_ISR,
    TEMP_DEPT_HANDLER_RESERVED = 0x7FFFFFFF
} temp_dept_status_t;

typedef enum
{
    TEMP_DEPTH_THREAD_BIT_CYCLE_ENTERED = (1UL << 0),
    TEMP_DEPTH_THREAD_BIT_SAMPLE_RETURNED = (1UL << 1),
    TEMP_DEPTH_THREAD_BIT_CALLBACK_RETURNED = (1UL << 2),
    TEMP_DEPTH_THREAD_BIT_DELAY_ENTERED = (1UL << 3),
    TEMP_DEPTH_THREAD_BIT_DELAY_RETURNED = (1UL << 4),
    TEMP_DEPTH_THREAD_BIT_CYCLE_COMPLETE = (1UL << 5),
    TEMP_DEPTH_THREAD_BIT_PERIOD_OVERRUN = (1UL << 6),
    TEMP_DEPTH_THREAD_BIT_INIT_ENTERED = (1UL << 7),
    TEMP_DEPTH_THREAD_BIT_INIT_RETURNED = (1UL << 8)
} temp_depth_thread_diagnostic_bit_t;

extern volatile uint32_t g_temp_depth_thread_debug_bits;
extern volatile uint32_t g_temp_depth_thread_debug_loop_count;

typedef void (*temp_dept_data_callback_t)(
    temp_dept_status_t status,
    int32_t temperature,
    int32_t depth,
    uint32_t timestamp_ms);

typedef struct
{
    ms5837_timebase_driver_t *p_timebase_driver_interface;
    ms5837_iic_interface_t *p_iic_driver_interface;
    temp_dept_data_callback_t pf_data_update;
} temp_dept_handler_all_input_arg_t;

typedef struct
{
    ms5837_timebase_driver_t *p_timebase_interface;
    ms5837_iic_interface_t *p_iic_driver_interface;
    ms5837_driver_t *p_temp_dept_instance;
    temp_dept_data_callback_t pf_data_update;
} temp_dept_handler_t;

temp_dept_status_t temp_dept_handler_inst(
    temp_dept_handler_t * const p_handler_instance,
    temp_dept_handler_all_input_arg_t * const p_input_arg);

void temp_depth_thread(void *p_argument);

#endif
