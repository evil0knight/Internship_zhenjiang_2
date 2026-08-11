/******************************************************************************
 * Copyright (C) 2026 Fangzhou Technology, Inc. or its affiliates.
 *
 * All Rights Reserved.
 *
 * @file bsp_adapter_port_temp_dept.h
 *
 * @brief Declares the MS5837 platform adapter.
 *
 *****************************************************************************/

#ifndef BSP_ADAPTER_PORT_TEMP_DEPT_H
#define BSP_ADAPTER_PORT_TEMP_DEPT_H

#include "temp_dept_handler.h"

extern temp_dept_handler_all_input_arg_t
    g_temp_dept_handler_input_arg;

void bsp_temp_dept_adapter_init(void);

void bsp_temp_dept_register_data_callback(
    temp_dept_data_callback_t pf_callback);

ms5837_iic_interface_t *bsp_temp_dept_get_iic_interface(void);

#endif
