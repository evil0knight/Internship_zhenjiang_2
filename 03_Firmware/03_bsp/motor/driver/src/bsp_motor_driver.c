/******************************************************************************
 * Copyright (C) 2026 Fangzhou Technology, Inc. or its affiliates.
 *
 * All Rights Reserved.
 *
 * @file bsp_motor_driver.c
 *
 * @author YA | R&D Dept. | Fangzhou Technology
 *
 * @brief Implement the motor BSP driver.
 *
 * @version V1.0 2026-07-21
 *
 *****************************************************************************/

//******************************** Includes *********************************//

#include "bsp_motor_driver.h"

#include <stddef.h>

//******************************** Includes *********************************//

//******************************** Functions ********************************//

/**
 * @brief 将运行状态下的控制量补偿到电机有效输出区间
 * @param[in] speed 归一化控制量，范围 -1000 至 1000
 * @return 补偿死区后的归一化电机速度
 */
static int16_t motor_driver_compensate_dead_band(const int16_t speed)
{
    int32_t magnitude = (0 > speed) ? -(int32_t)speed : (int32_t)speed;
    if (magnitude < MOTOR_SPEED_DEAD_BAND)
    {
        magnitude = MOTOR_SPEED_DEAD_BAND;
    }

    return (0 > speed) ? (int16_t)-magnitude : (int16_t)magnitude;
}

/**
 * @brief 根据启停滞环和换向阈值计算下一输出方向
 */
static int8_t motor_driver_next_direction(
    const int16_t speed,
    const int8_t current_direction)
{
    const int32_t magnitude =
        (0 > speed) ? -(int32_t)speed : (int32_t)speed;
    const int8_t requested_direction = (0 > speed) ? -1 : 1;

    if (magnitude < MOTOR_SPEED_STOP_THRESHOLD)
    {
        return 0;
    }
    if (requested_direction == current_direction)
    {
        return current_direction;
    }
    if (magnitude > MOTOR_SPEED_START_THRESHOLD)
    {
        return requested_direction;
    }
    return 0;
}

/**
 * @brief Convert normalized motor speed to an ESC pulse width.
 * @param[in] speed Normalized motor speed from -1000 to 1000.
 * @param[out] p_compare Converted pulse width in microseconds.
 * @return MOTOR_OK on success, otherwise an error code.
 */
static motor_status_t motor_driver_speed_to_compare(
    int16_t speed,
    int8_t current_direction,
    int8_t *p_next_direction,
    uint16_t *p_compare)
{
    int32_t compare = 0;
    int16_t compensated_speed = 0;

    if ((p_compare == NULL) ||
        (p_next_direction == NULL) ||
        (current_direction < -1) ||
        (current_direction > 1) ||
        (speed < MOTOR_SPEED_MIN) ||
        (speed > MOTOR_SPEED_MAX))
    {
        return MOTOR_ERROR_PARAMETER;
    }

    *p_next_direction = motor_driver_next_direction(
        speed, current_direction);
    if (0 == *p_next_direction)
    {
        *p_compare = MOTOR_PWM_NEUTRAL_US;
        return MOTOR_OK;
    }

    compensated_speed = motor_driver_compensate_dead_band(speed);
    compare = (int32_t)MOTOR_PWM_NEUTRAL_US +
        ((int32_t)compensated_speed / 2);
    if ((compare < (int32_t)MOTOR_PWM_MIN_US) ||
        (compare > (int32_t)MOTOR_PWM_MAX_US))
    {
        return MOTOR_ERROR_PARAMETER;
    }

    *p_compare = (uint16_t)compare;
    return MOTOR_OK;
}

/**
 * @brief Set one motor speed through the injected PWM interface.
 * @param[in,out] p_driver Motor driver instance.
 * @param[in] speed Normalized motor speed from -1000 to 1000.
 * @param[out] None.
 * @return MOTOR_OK on success, otherwise an error code.
 */
motor_status_t motor_driver_set_speed(
    bsp_motor_driver_t *p_driver,
    int16_t speed)
{
    uint16_t compare = 0U;
    int8_t next_direction = 0;
    motor_status_t ret = MOTOR_OK;

    if ((p_driver == NULL) ||
        (!p_driver->is_inited) ||
        (p_driver->p_pwm_interface == NULL) ||
        (p_driver->p_pwm_interface->pf_pwm_set_compare == NULL))
    {
        return MOTOR_ERROR_RESOURCE;
    }

    ret = motor_driver_speed_to_compare(
        speed,
        p_driver->output_direction,
        &next_direction,
        &compare);
    if (ret != MOTOR_OK)
    {
        return ret;
    }

    ret = p_driver->p_pwm_interface->pf_pwm_set_compare(
        p_driver->p_pwm_handle,
        p_driver->pwm_channel,
        compare);
    if (ret == MOTOR_OK)
    {
        p_driver->output_direction = next_direction;
    }
    return ret;
}

/**
 * @brief Stop one motor by restoring the neutral ESC pulse width.
 * @param[in,out] p_driver Motor driver instance.
 * @param[out] None.
 * @return MOTOR_OK on success, otherwise an error code.
 */
motor_status_t motor_driver_stop(
    bsp_motor_driver_t *p_driver)
{
    motor_status_t ret = MOTOR_OK;

    if ((p_driver == NULL) ||
        (!p_driver->is_inited) ||
        (p_driver->p_pwm_interface == NULL) ||
        (p_driver->p_pwm_interface->pf_pwm_set_compare == NULL))
    {
        return MOTOR_ERROR_RESOURCE;
    }

    ret = p_driver->p_pwm_interface->pf_pwm_set_compare(
        p_driver->p_pwm_handle,
        p_driver->pwm_channel,
        MOTOR_PWM_NEUTRAL_US);
    if (ret == MOTOR_OK)
    {
        p_driver->output_direction = 0;
    }
    return ret;
}

/**
 * @brief Instantiate one motor driver and mount its PWM resource.
 *        实例化单个电机驱动，并挂载对应的 PWM 资源。
 * @param[in,out] p_driver Motor driver instance.
 *                         电机驱动实例。
 * @param[in] p_pwm_handle Platform PWM peripheral handle.
 *                         Platform 层提供的 PWM 外设句柄。
 * @param[in] pwm_channel Platform PWM channel identifier.
 *                        Platform 层提供的 PWM 通道标识。
 * @param[in] p_pwm_interface Injected platform PWM operations.
 *                            Platform 层注入的 PWM 操作接口。
 * @param[out] None.
 * @return MOTOR_OK on success, otherwise an error code.
 *         成功时返回 MOTOR_OK，否则返回对应错误码。
 */
motor_status_t motor_driver_inst(
    bsp_motor_driver_t *p_driver,
    void *p_pwm_handle,
    uint32_t pwm_channel,
    motor_pwm_interface_t *p_pwm_interface)
{
    /* Validate the instance, PWM resource, and injected operations. */
    /* 检查驱动实例、PWM 资源和注入的操作接口。 */
    if ((p_driver == NULL) ||
        (p_pwm_handle == NULL) ||
        (p_pwm_interface == NULL) ||
        (p_pwm_interface->pf_pwm_start == NULL) ||
        (p_pwm_interface->pf_pwm_stop == NULL) ||
        (p_pwm_interface->pf_pwm_set_compare == NULL))
    {
        return MOTOR_ERROR_PARAMETER;
    }

    /* Reject repeated mounting of the same driver instance. */
    /* 拒绝对同一个驱动实例重复挂载资源。 */
    if (p_driver->is_inited ||
        (p_driver->p_pwm_handle != NULL) ||
        (p_driver->p_pwm_interface != NULL))
    {
        return MOTOR_ERROR_RESOURCE;
    }

    /* Mount the platform PWM resource and public driver operations. */
    /* 挂载 Platform 层 PWM 资源和驱动对外操作函数。 */
    p_driver->p_pwm_handle = p_pwm_handle;
    p_driver->pwm_channel = pwm_channel;
    p_driver->output_direction = 0;
    p_driver->p_pwm_interface = p_pwm_interface;
    p_driver->pf_set_speed = motor_driver_set_speed;
    p_driver->pf_stop = motor_driver_stop;

    return MOTOR_OK;
}

/**
 * @brief Initialize one mounted motor driver with a neutral PWM output.
 *        初始化已挂载的电机驱动，并输出中位 PWM。
 * @param[in,out] p_driver Mounted motor driver instance.
 *                         已挂载的电机驱动实例。
 * @param[out] None.
 * @return MOTOR_OK on success, otherwise an error code.
 *         成功时返回 MOTOR_OK，否则返回对应错误码。
 */
motor_status_t motor_driver_init(
    bsp_motor_driver_t *p_driver)
{
    motor_status_t ret = MOTOR_OK;

    /* Validate the mounted PWM resource and its operations. */
    /* 检查已挂载的 PWM 资源及其操作接口。 */
    if ((p_driver == NULL) ||
        (p_driver->p_pwm_handle == NULL) ||
        (p_driver->p_pwm_interface == NULL) ||
        (p_driver->p_pwm_interface->pf_pwm_start == NULL) ||
        (p_driver->p_pwm_interface->pf_pwm_stop == NULL) ||
        (p_driver->p_pwm_interface->pf_pwm_set_compare == NULL))
    {
        return MOTOR_ERROR_PARAMETER;
    }

    /* Reject repeated initialization of the same driver instance. */
    /* 拒绝对同一个驱动实例进行重复初始化。 */
    if (p_driver->is_inited)
    {
        return MOTOR_ERROR_RESOURCE;
    }

    /* Start the mounted hardware PWM channel. */
    /* 启动已挂载的硬件 PWM 通道。 */
    ret = p_driver->p_pwm_interface->pf_pwm_start(
        p_driver->p_pwm_handle,
        p_driver->pwm_channel);
    if (ret != MOTOR_OK)
    {
        return ret;
    }

    /* Output neutral immediately so the ESC cannot receive stale throttle. */
    /* 立即输出中位脉宽，避免电调接收残留油门值。 */
    ret = p_driver->p_pwm_interface->pf_pwm_set_compare(
        p_driver->p_pwm_handle,
        p_driver->pwm_channel,
        MOTOR_PWM_NEUTRAL_US);
    if (ret != MOTOR_OK)
    {
        /* Stop PWM when the initial neutral output cannot be applied. */
        /* 如果初始中位输出失败，则停止该 PWM 通道。 */
        (void)p_driver->p_pwm_interface->pf_pwm_stop(
            p_driver->p_pwm_handle,
            p_driver->pwm_channel);
        return ret;
    }

    /* Mark the instance ready only after PWM and neutral output succeed. */
    /* 仅在 PWM 启动且中位输出成功后，才标记实例就绪。 */
    p_driver->output_direction = 0;
    p_driver->is_inited = true;
    return MOTOR_OK;
}

//******************************** Functions ********************************//
