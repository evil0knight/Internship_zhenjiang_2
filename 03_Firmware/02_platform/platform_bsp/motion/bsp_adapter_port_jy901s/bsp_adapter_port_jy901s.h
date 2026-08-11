/******************************************************************************
 * Copyright (C) 2026 Fangzhou Technology, Inc. or its affiliates.
 *
 * All Rights Reserved.
 *
 * @file bsp_adapter_port_jy901s.h
 *
 * @brief Declares the JY901S platform adapter.
 *
 *****************************************************************************/

#ifndef BSP_ADAPTER_PORT_JY901S_H
#define BSP_ADAPTER_PORT_JY901S_H

#include "jy901s_handler.h"

extern jy901s_handler_input_arg_t g_jy901s_handler_input_arg;

void bsp_jy901s_adapter_init(void);

void bsp_jy901s_register_data_callback(
    jy901s_data_callback_t pf_callback);

#endif
