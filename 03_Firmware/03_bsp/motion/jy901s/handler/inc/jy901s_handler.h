/******************************************************************************
 * Copyright (C) 2026 Fangzhou Technology, Inc. or its affiliates.
 *
 * All Rights Reserved.
 *
 * @file jy901s_handler.h
 *
 * @brief Declares the continuous JY901S sampling handler.
 *
 *****************************************************************************/

#ifndef JY901S_HANDLER_H
#define JY901S_HANDLER_H

#include "jy901s_driver.h"

#include <stdint.h>

typedef enum
{
    JY901S_HANDLER_OK = 0,
    JY901S_HANDLER_ERROR_PARAMETERS,
    JY901S_HANDLER_ERROR_RESOURCE,
    JY901S_HANDLER_ERROR_TIMEOUT,
    JY901S_HANDLER_RESERVED = 0x7FFFFFFF
} jy901s_handler_status_t;

typedef enum
{
    JY901S_THREAD_BIT_INIT_ENTERED = (1UL << 0),
    JY901S_THREAD_BIT_INIT_RETURNED = (1UL << 1),
    JY901S_THREAD_BIT_SAMPLE_ENTERED = (1UL << 2),
    JY901S_THREAD_BIT_SAMPLE_RETURNED = (1UL << 3),
    JY901S_THREAD_BIT_CALLBACK_RETURNED = (1UL << 4),
    JY901S_THREAD_BIT_DELAY_ENTERED = (1UL << 5),
    JY901S_THREAD_BIT_DELAY_RETURNED = (1UL << 6),
    JY901S_THREAD_BIT_SAMPLE_COMPLETE = (1UL << 7),
    JY901S_THREAD_BIT_RECOVERY_ENTERED = (1UL << 8),
    JY901S_THREAD_BIT_RECOVERY_RETURNED = (1UL << 9)
} jy901s_thread_diagnostic_bit_t;

extern volatile uint32_t g_jy901s_thread_debug_bits;
extern volatile uint32_t g_jy901s_thread_debug_loop_count;

typedef void (*jy901s_data_callback_t)(
    jy901s_handler_status_t status,
    const jy901s_sample_t *p_sample,
    uint32_t timestamp_ms);

typedef struct
{
    uint32_t (*pf_get_tick_ms)(void);
    void (*pf_delay_ms)(uint32_t delay_ms);
    void (*pf_delay_until_ms)(uint32_t deadline_ms);
} jy901s_timebase_interface_t;

typedef struct
{
    jy901s_driver_interface_t *p_driver_interface;
    jy901s_timebase_interface_t *p_timebase_interface;
    jy901s_data_callback_t pf_data_update;
} jy901s_handler_input_arg_t;

typedef struct
{
    jy901s_driver_interface_t *p_driver_interface;
    jy901s_timebase_interface_t *p_timebase_interface;
    jy901s_driver_t *p_driver_instance;
    jy901s_data_callback_t pf_data_update;
} jy901s_handler_t;

jy901s_handler_status_t jy901s_handler_inst(
    jy901s_handler_t *p_handler_instance,
    jy901s_handler_input_arg_t *p_input_arg);

void jy901s_handler_thread(void *p_argument);

#endif
