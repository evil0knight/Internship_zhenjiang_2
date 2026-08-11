/******************************************************************************
 * Copyright (C) 2026 Fangzhou Technology, Inc. or its affiliates.
 *
 * All Rights Reserved.
 *
 * @file bsp_motor_handler.h
 *
 * @author YA | R&D Dept. | Fangzhou Technology
 *
 * @brief Declare the motor BSP handler interfaces.
 *
 * @version V1.0 2026-07-21
 *
 *****************************************************************************/

#ifndef __BSP_MOTOR_HANDLER_H__
#define __BSP_MOTOR_HANDLER_H__

//******************************** Includes *********************************//

#include "bsp_motor_driver.h"

#include <stdbool.h>
#include <stdint.h>

//******************************** Includes *********************************//

//******************************** Typedef **********************************//

typedef enum
{
    MOTOR_1 = 0,
    MOTOR_2,
    MOTOR_3,
    MOTOR_4,
    MOTOR_5,
    MOTOR_6,
    MOTOR_7,
    MOTOR_8,
    MOTOR_INSTANCE_MAX,
    MOTOR_INDEX_INVALID = 0xFF
} motor_index_t;

typedef struct
{
    bool is_inited;
    uint32_t instance_num;
    bsp_motor_driver_t *p_driver_group[MOTOR_INSTANCE_MAX];
} bsp_motor_handler_t;

//******************************** Typedef **********************************//

//******************************** Declaring ********************************//

/**
 * @brief Instantiate an empty motor handler.
 * @param[in,out] p_handler Motor handler instance.
 * @param[out] None.
 * @return MOTOR_OK on success, otherwise an error code.
 */
motor_status_t motor_handler_inst(
    bsp_motor_handler_t *p_handler);

/**
 * @brief Register one initialized motor driver with the handler.
 * @param[in,out] p_handler Motor handler instance.
 * @param[in] p_driver Initialized motor driver instance.
 * @param[out] p_motor_index Assigned motor index.
 * @return MOTOR_OK on success, otherwise an error code.
 */
motor_status_t motor_handler_register(
    bsp_motor_handler_t *p_handler,
    bsp_motor_driver_t *p_driver,
    motor_index_t *p_motor_index);

/**
 * @brief Set the speed of one registered motor.
 * @param[in] p_handler Motor handler instance.
 * @param[in] motor_index Registered motor index.
 * @param[in] speed Normalized motor speed from -1000 to 1000.
 * @param[out] None.
 * @return MOTOR_OK on success, otherwise an error code.
 */
motor_status_t motor_handler_control(
    bsp_motor_handler_t *p_handler,
    motor_index_t motor_index,
    int16_t speed);

/**
 * @brief Stop one registered motor.
 * @param[in] p_handler Motor handler instance.
 * @param[in] motor_index Registered motor index.
 * @param[out] None.
 * @return MOTOR_OK on success, otherwise an error code.
 */
motor_status_t motor_handler_stop(
    bsp_motor_handler_t *p_handler,
    motor_index_t motor_index);

/**
 * @brief Stop every motor registered with the handler.
 * @param[in] p_handler Motor handler instance.
 * @param[out] None.
 * @return MOTOR_OK when every registered motor stops successfully.
 */
motor_status_t motor_handler_stop_all(
    bsp_motor_handler_t *p_handler);

//******************************** Declaring ********************************//

#endif /* __BSP_MOTOR_HANDLER_H__ */
