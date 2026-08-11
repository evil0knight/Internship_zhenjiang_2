/******************************************************************************
 * Copyright (C) 2026 Fangzhou Technology, Inc. or its affiliates.
 *
 * All Rights Reserved.
 *
 * @file user_periph_setup.c
 *
 * @author YA
 *
 * @brief Initializes application peripheral adapters.
 *
 * @version V1.0
 *
 * @note 1 tab == 4 spaces. Keep each line within 80 columns.
 *
 *****************************************************************************/

//******************************** Includes *********************************//

#include "user_periph_setup.h"

#include "bsp_adapter_port_motor.h"
#include "bsp_adapter_port_temp_dept.h"
#include "bsp_adapter_port_jy901s.h"

//******************************** Includes *********************************//

//******************************** Functions ********************************//

/**
 * @brief Initializes application peripheral adapters.
 * @param[in] None.
 * @return None.
 */
void app_periph_init(void)
{
    drv_adapter_motor_register();
    bsp_temp_dept_adapter_init();
    bsp_jy901s_adapter_init();
}

//******************************** Functions ********************************//
