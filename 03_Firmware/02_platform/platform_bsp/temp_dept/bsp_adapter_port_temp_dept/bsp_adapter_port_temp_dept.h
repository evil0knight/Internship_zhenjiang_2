/******************************************************************************
 * Copyright (C) 2026 Fangzhou Technology, Inc. or its affiliates.
 *
 * All Rights Reserved.
 *
 * @file bsp_adapter_port_temp_dept.h
 *
 * @author YA
 *
 * @brief Declares the MS5837 platform BSP adapter interfaces.
 *
 * @version V1.0
 *
 * @note 1 tab == 4 spaces. Keep each line within 80 columns.
 *
 *****************************************************************************/

#ifndef BSP_ADAPTER_PORT_TEMP_DEPT_H
#define BSP_ADAPTER_PORT_TEMP_DEPT_H

//******************************** Includes *********************************//

#include "MS5837_driver.h"

//******************************** Includes *********************************//

//******************************** Declaring ********************************//

/**
 * @brief Returns the MS5837 I2C interface mounted by the BSP adapter.
 * @param[in] None.
 * @return Pointer to the mounted MS5837 I2C interface.
 */
ms5837_iic_interface_t *bsp_temp_dept_get_iic_interface(void);

//******************************** Declaring ********************************//

#endif
