/******************************************************************************
 * Copyright (C) 2026 Fangzhou Technology, Inc. or its affiliates.
 *
 * All Rights Reserved.
 *
 * @file bsp_adapter_port_motor.h
 *
 * @author YA | R&D Dept. | Fangzhou Technology
 *
 * @brief Declare the motor adapter registration and control interfaces.
 *
 * @version V1.0 2026-07-21
 *
 *****************************************************************************/

#ifndef __BSP_ADAPTER_PORT_MOTOR_H__
#define __BSP_ADAPTER_PORT_MOTOR_H__

//******************************** Includes *********************************//

#include "bsp_motor_handler.h"

//******************************** Includes *********************************//

//******************************** Declaring ********************************//

/**
 * @brief Instantiate and register all eight motor PWM channels.
 * @param[in] None.
 * @param[out] None.
 * @return MOTOR_OK on success, otherwise an error code.
 */
motor_status_t drv_adapter_motor_register(void);

/**
 * @brief Set one registered motor speed.
 * @param[in] motor_index Registered motor index.
 * @param[in] speed Normalized motor speed from -1000 to 1000.
 * @param[out] None.
 * @return MOTOR_OK on success, otherwise an error code.
 */
motor_status_t drv_adapter_motor_set_speed(
    motor_index_t motor_index,
    int16_t speed);

/**
 * @brief Stop one registered motor.
 * @param[in] motor_index Registered motor index.
 * @param[out] None.
 * @return MOTOR_OK on success, otherwise an error code.
 */
motor_status_t drv_adapter_motor_stop(
    motor_index_t motor_index);

/**
 * @brief Stop all registered motors.
 * @param[in] None.
 * @param[out] None.
 * @return MOTOR_OK on success, otherwise an error code.
 */
motor_status_t drv_adapter_motor_stop_all(void);

//******************************** Declaring ********************************//

#endif /* __BSP_ADAPTER_PORT_MOTOR_H__ */
