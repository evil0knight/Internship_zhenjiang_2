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
