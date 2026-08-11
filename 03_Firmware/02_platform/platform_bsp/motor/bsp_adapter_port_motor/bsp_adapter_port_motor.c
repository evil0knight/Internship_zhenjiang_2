/******************************************************************************
 * Copyright (C) 2026 Fangzhou Technology, Inc. or its affiliates.
 *
 * All Rights Reserved.
 *
 * @file bsp_adapter_port_motor.c
 *
 * @author YA | R&D Dept. | Fangzhou Technology
 *
 * @brief Mount the motor BSP driver to STM32 PWM resources.
 *
 * @version V1.0 2026-07-21
 *
 *****************************************************************************/

//******************************** Includes *********************************//

#include "bsp_adapter_port_motor.h"

#include "tim.h"

#include <stddef.h>

//******************************** Includes *********************************//

//******************************** Defines **********************************//

#define MOTOR_ESC_ARM_DELAY_MS          3000U

//******************************** Defines **********************************//

//******************************** Typedef **********************************//

typedef struct
{
    TIM_HandleTypeDef *p_timer;
    uint32_t channel;
} motor_pwm_resource_t;

//******************************** Typedef **********************************//

//******************************** Functions ********************************//

static motor_status_t motor_pwm_start(
    void *p_pwm_handle,
    uint32_t channel);

static motor_status_t motor_pwm_stop(
    void *p_pwm_handle,
    uint32_t channel);

static motor_status_t motor_pwm_set_compare(
    void *p_pwm_handle,
    uint32_t channel,
    uint16_t compare);

//******************************** Functions ********************************//

//******************************** Variables ********************************//

static motor_pwm_interface_t g_motor_pwm_interface =
{
    .pf_pwm_start = motor_pwm_start,
    .pf_pwm_stop = motor_pwm_stop,
    .pf_pwm_set_compare = motor_pwm_set_compare
};

static motor_pwm_resource_t g_motor_pwm_resource[MOTOR_INSTANCE_MAX] =
{
    {&htim3, TIM_CHANNEL_1},//motor_1-->TIM3 CH1-->H1 PA6
    {&htim3, TIM_CHANNEL_2},//motor_2-->TIM3 CH2-->H2 PA7
    {&htim3, TIM_CHANNEL_3},//motor_3-->TIM3 CH3-->H3 PB0
    {&htim3, TIM_CHANNEL_4},//motor_4-->TIM3 CH4-->H4 PB1
    {&htim4, TIM_CHANNEL_1},//motor_5-->TIM4 CH1-->V1 PD12
    {&htim4, TIM_CHANNEL_2},//motor_6-->TIM4 CH2-->V2 PD13
    {&htim4, TIM_CHANNEL_3},//motor_7-->TIM4 CH3-->V3 PD14
    {&htim4, TIM_CHANNEL_4} //motor_8-->TIM4 CH4-->V4 PD15
};

static bsp_motor_driver_t g_motor_driver[MOTOR_INSTANCE_MAX] = {0};
static bsp_motor_handler_t g_motor_handler = {0};
static bool g_motor_adapter_is_registered = false;

//******************************** Variables ********************************//

//******************************** Functions ********************************//

/**
 * @brief Start one STM32 PWM channel.
 * @param[in] p_pwm_handle Pointer to a TIM handle.
 * @param[in] channel HAL timer channel identifier.
 * @param[out] None.
 * @return MOTOR_OK on success, otherwise MOTOR_ERROR_RESOURCE.
 */
static motor_status_t motor_pwm_start(
    void *p_pwm_handle,
    uint32_t channel)
{
    HAL_StatusTypeDef hal_ret = HAL_ERROR;

    if (p_pwm_handle == NULL)
    {
        return MOTOR_ERROR_PARAMETER;
    }

    hal_ret = HAL_TIM_PWM_Start(
        (TIM_HandleTypeDef *)p_pwm_handle,
        channel);

    return (hal_ret == HAL_OK) ? MOTOR_OK : MOTOR_ERROR_RESOURCE;
}

/**
 * @brief Stop one STM32 PWM channel.
 * @param[in] p_pwm_handle Pointer to a TIM handle.
 * @param[in] channel HAL timer channel identifier.
 * @param[out] None.
 * @return MOTOR_OK on success, otherwise MOTOR_ERROR_RESOURCE.
 */
static motor_status_t motor_pwm_stop(
    void *p_pwm_handle,
    uint32_t channel)
{
    HAL_StatusTypeDef hal_ret = HAL_ERROR;

    if (p_pwm_handle == NULL)
    {
        return MOTOR_ERROR_PARAMETER;
    }

    hal_ret = HAL_TIM_PWM_Stop(
        (TIM_HandleTypeDef *)p_pwm_handle,
        channel);

    return (hal_ret == HAL_OK) ? MOTOR_OK : MOTOR_ERROR_RESOURCE;
}

/**
 * @brief Set one STM32 PWM compare value.
 * @param[in] p_pwm_handle Pointer to a TIM handle.
 * @param[in] channel HAL timer channel identifier.
 * @param[in] compare PWM compare value in microseconds.
 * @param[out] None.
 * @return MOTOR_OK on success, otherwise an error code.
 */
static motor_status_t motor_pwm_set_compare(
    void *p_pwm_handle,
    uint32_t channel,
    uint16_t compare)
{
    TIM_HandleTypeDef *p_timer = NULL;

    if ((p_pwm_handle == NULL) ||
        (compare < MOTOR_PWM_MIN_US) ||
        (compare > MOTOR_PWM_MAX_US))
    {
        return MOTOR_ERROR_PARAMETER;
    }

    p_timer = (TIM_HandleTypeDef *)p_pwm_handle;
    __HAL_TIM_SET_COMPARE(p_timer, channel, compare);

    return MOTOR_OK;
}

/**
 * @brief Instantiate and register all eight motor PWM channels.
 *        实例化并注册所有 8 个电机 PWM 通道。
 *
 * @param[in]  None / 无。
 * @param[out] None / 无。
 *
 * @return MOTOR_OK on success, otherwise an error code.
 *         成功时返回 MOTOR_OK，否则返回对应的错误码。
 */
motor_status_t drv_adapter_motor_register(void)
{
    uint32_t index = 0U;
    motor_index_t motor_index = MOTOR_INDEX_INVALID;
    motor_status_t ret = MOTOR_OK;

    /* Reject repeated registration to protect the mounted instances. */
    /* 拒绝重复注册，以保护已挂载的电机实例。 */
    if (g_motor_adapter_is_registered)
    {
        return MOTOR_ERROR_RESOURCE;
    }

    /* Initialize the manager before mounting any motor driver. */
    /* 在挂载任何电机驱动之前，先初始化电机管理器。 */
    ret = motor_handler_inst(&g_motor_handler);//初始化handler,不挂载电机
    if (ret != MOTOR_OK)
    {
        return ret;
    }

    /* Bind each logical motor to its timer channel and register it. */
    /* 将每个逻辑电机绑定到其对应的定时器通道并进行注册。 */
    for (index = 0U; index < MOTOR_INSTANCE_MAX; index++)
    {
        ret = motor_driver_inst(
            &g_motor_driver[index],
            g_motor_pwm_resource[index].p_timer,
            g_motor_pwm_resource[index].channel,
            &g_motor_pwm_interface);
        if (ret != MOTOR_OK)
        {
            /* Keep previously registered motors at the neutral pulse. */
            /* 发生错误时，确保之前已注册的电机保持在中立脉宽状态（安全停机）。 */
            (void)motor_handler_stop_all(&g_motor_handler);
            return ret;
        }

        /* Initialize PWM and apply neutral before handler registration. */
        /* 在注册到 Handler 之前，启动 PWM 并输出中位。 */
        ret = motor_driver_init(&g_motor_driver[index]);
        if (ret != MOTOR_OK)
        {
            (void)motor_handler_stop_all(&g_motor_handler);
            return ret;
        }

        ret = motor_handler_register(
            &g_motor_handler,
            &g_motor_driver[index],
            &motor_index);

        /* Registration order must match the public motor index. */
        /* 注册顺序必须与公用的电机索引一致（即注册返回的索引应等于循环变量 index）。 */
        if ((ret != MOTOR_OK) ||
            ((uint32_t)motor_index != index))
        {
            (void)motor_handler_stop_all(&g_motor_handler);
            return MOTOR_ERROR_RESOURCE;
        }
    }

    /* Hold all ESCs at neutral before starting the arming delay. */
    /* 开始解锁等待前，确保所有电调持续接收中位信号。 */
    ret = motor_handler_stop_all(&g_motor_handler);
    if (ret != MOTOR_OK)
    {
        return ret;
    }

    /* Registration runs before the RTOS starts, so use the HAL time base. */
    /* 注册发生在 RTOS 启动前，因此使用 HAL 时基延时。 */
    HAL_Delay(MOTOR_ESC_ARM_DELAY_MS);

    /* Publish readiness only after all ESCs finish the arming delay. */
    /* 仅在所有电调完成解锁等待后，才发布就绪状态。 */
    g_motor_adapter_is_registered = true;
    return MOTOR_OK;
}

/**
 * @brief Set one registered motor speed.
 * @param[in] motor_index Registered motor index.
 * @param[in] speed Normalized motor speed from -1000 to 1000.
 * @param[out] None.
 * @return MOTOR_OK on success, otherwise an error code.
 */
motor_status_t drv_adapter_motor_set_speed(
    motor_index_t motor_index,
    int16_t speed)
{
    if (!g_motor_adapter_is_registered)
    {
        return MOTOR_ERROR_RESOURCE;
    }
//-----------------------check paramenter-----------------------------------//
    return motor_handler_control(//转发handler
        &g_motor_handler,
        motor_index,
        speed);
}

/**
 * @brief Stop one registered motor.
 * @param[in] motor_index Registered motor index.
 * @param[out] None.
 * @return MOTOR_OK on success, otherwise an error code.
 */
motor_status_t drv_adapter_motor_stop(
    motor_index_t motor_index)
{
    if (!g_motor_adapter_is_registered)
    {
        return MOTOR_ERROR_RESOURCE;
    }

    return motor_handler_stop(&g_motor_handler, motor_index);
}

/**
 * @brief Stop all registered motors.
 * @param[in] None.
 * @param[out] None.
 * @return MOTOR_OK on success, otherwise an error code.
 */
motor_status_t drv_adapter_motor_stop_all(void)
{
    if (!g_motor_adapter_is_registered)
    {
        return MOTOR_ERROR_RESOURCE;
    }

    return motor_handler_stop_all(&g_motor_handler);
}

//******************************** Functions ********************************//
