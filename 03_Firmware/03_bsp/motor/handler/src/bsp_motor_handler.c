/******************************************************************************
 * Copyright (C) 2026 Fangzhou Technology, Inc. or its affiliates.
 *
 * All Rights Reserved.
 *
 * @file bsp_motor_handler.c
 *
 * @author YA | R&D Dept. | Fangzhou Technology
 *
 * @brief Implement the motor BSP handler.
 *
 * @version V1.0 2026-07-21
 *
 *****************************************************************************/

//******************************** Includes *********************************//

#include "bsp_motor_handler.h"

#include <stddef.h>

//******************************** Includes *********************************//

//******************************** Functions ********************************//

/**
 * @brief Validate a motor handler and motor index.
 * @param[in] p_handler Motor handler instance.
 * @param[in] motor_index Registered motor index.
 * @param[out] None.
 * @return MOTOR_OK when the indexed motor is available.
 */
static motor_status_t motor_handler_validate_index(
    const bsp_motor_handler_t *p_handler,
    motor_index_t motor_index)
{
    if ((p_handler == NULL) || (!p_handler->is_inited))
    {
        return MOTOR_ERROR_RESOURCE;
    }

    if (((uint32_t)motor_index >= p_handler->instance_num) ||
        (motor_index >= MOTOR_INSTANCE_MAX) ||
        (p_handler->p_driver_group[motor_index] == NULL))
    {
        return MOTOR_ERROR_PARAMETER;
    }

    return MOTOR_OK;
}

/**
 * @brief Instantiate an empty motor handler.初始化handler,但是不挂载
 * @param[in,out] p_handler Motor handler instance.
 * @param[out] None.
 * @return MOTOR_OK on success, otherwise an error code.
 */
motor_status_t motor_handler_inst(
    bsp_motor_handler_t *p_handler)
{
    uint32_t index = 0U;

    if (p_handler == NULL)
    {
        return MOTOR_ERROR_PARAMETER;
    }

    if (p_handler->is_inited)
    {
        return MOTOR_ERROR_RESOURCE;
    }

    p_handler->instance_num = 0U;
    for (index = 0U; index < MOTOR_INSTANCE_MAX; index++)
    {
        p_handler->p_driver_group[index] = NULL;
    }

    p_handler->is_inited = true;
    return MOTOR_OK;
}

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
    motor_index_t *p_motor_index)
{
    uint32_t index = 0U;

    if ((p_handler == NULL) ||
        (!p_handler->is_inited) ||
        (p_driver == NULL) ||
        (!p_driver->is_inited) ||
        (p_motor_index == NULL))
    {
        return MOTOR_ERROR_PARAMETER;
    }

    if (p_handler->instance_num >= MOTOR_INSTANCE_MAX)
    {
        return MOTOR_ERROR_RESOURCE;
    }

    for (index = 0U; index < p_handler->instance_num; index++)
    {
        if (p_handler->p_driver_group[index] == p_driver)
        {
            return MOTOR_ERROR_RESOURCE;
        }
    }

    index = p_handler->instance_num;
    p_handler->p_driver_group[index] = p_driver;
    p_handler->instance_num++;
    *p_motor_index = (motor_index_t)index;

    return MOTOR_OK;
}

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
    int16_t speed)
{
    motor_status_t ret = MOTOR_OK;
    bsp_motor_driver_t *p_driver = NULL;

    ret = motor_handler_validate_index(p_handler, motor_index);
    if (ret != MOTOR_OK)
    {
        return ret;
    }
//----------------------------check paramenter-------------------------------//
    p_driver = p_handler->p_driver_group[motor_index];//取得driver
    if (p_driver->pf_set_speed == NULL)
    {
        return MOTOR_ERROR_RESOURCE;
    }

    return p_driver->pf_set_speed(p_driver, speed);//调用driver的函数指针驱动电机
}

/**
 * @brief Stop one registered motor.
 * @param[in] p_handler Motor handler instance.
 * @param[in] motor_index Registered motor index.
 * @param[out] None.
 * @return MOTOR_OK on success, otherwise an error code.
 */
motor_status_t motor_handler_stop(
    bsp_motor_handler_t *p_handler,
    motor_index_t motor_index)
{
    motor_status_t ret = MOTOR_OK;
    bsp_motor_driver_t *p_driver = NULL;

    ret = motor_handler_validate_index(p_handler, motor_index);
    if (ret != MOTOR_OK)
    {
        return ret;
    }

    p_driver = p_handler->p_driver_group[motor_index];
    if (p_driver->pf_stop == NULL)
    {
        return MOTOR_ERROR_RESOURCE;
    }

    return p_driver->pf_stop(p_driver);
}

/**
 * @brief Stop every motor registered with the handler.
 * @param[in] p_handler Motor handler instance.
 * @param[out] None.
 * @return MOTOR_OK when every registered motor stops successfully.
 */
motor_status_t motor_handler_stop_all(
    bsp_motor_handler_t *p_handler)
{
    uint32_t index = 0U;
    motor_status_t ret = MOTOR_OK;
    motor_status_t final_ret = MOTOR_OK;

    if ((p_handler == NULL) || (!p_handler->is_inited))
    {
        return MOTOR_ERROR_RESOURCE;
    }

    for (index = 0U; index < p_handler->instance_num; index++)
    {
        ret = motor_handler_stop(
            p_handler,
            (motor_index_t)index);
        if (ret != MOTOR_OK)
        {
            final_ret = ret;
        }
    }

    return final_ret;
}

//******************************** Functions ********************************//
