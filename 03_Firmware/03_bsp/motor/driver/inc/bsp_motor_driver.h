/******************************************************************************
 * Copyright (C) 2026 Fangzhou Technology, Inc. or its affiliates.
 *
 * All Rights Reserved.
 *
 * @file bsp_motor_driver.h
 *
 * @author YA | R&D Dept. | Fangzhou Technology
 *
 * @brief Declare the motor BSP driver interfaces.
 *
 * @version V1.0 2026-07-21
 *
 *****************************************************************************/

#ifndef __BSP_MOTOR_DRIVER_H__
#define __BSP_MOTOR_DRIVER_H__

//******************************** Includes *********************************//

#include <stdbool.h>
#include <stdint.h>

//******************************** Includes *********************************//

//******************************** Defines **********************************//

#define MOTOR_SPEED_MIN                (-1000)
#define MOTOR_SPEED_MAX                1000
#define MOTOR_SPEED_STOP_THRESHOLD      20
#define MOTOR_SPEED_START_THRESHOLD     55
#define MOTOR_SPEED_DEAD_BAND           65
#define MOTOR_PWM_MIN_US               1000U
#define MOTOR_PWM_NEUTRAL_US           1500U
#define MOTOR_PWM_MAX_US               2000U

//******************************** Defines **********************************//

//******************************** Typedef **********************************//

typedef enum
{
    MOTOR_OK = 0,
    MOTOR_ERROR,
    MOTOR_ERROR_TIMEOUT,
    MOTOR_ERROR_RESOURCE,
    MOTOR_ERROR_PARAMETER,
    MOTOR_RESERVED = 0x7FFFFFFF
} motor_status_t;

typedef struct
{
    motor_status_t (*pf_pwm_start)(void *p_pwm_handle,
                                   uint32_t channel);
    motor_status_t (*pf_pwm_stop)(void *p_pwm_handle,
                                  uint32_t channel);
    motor_status_t (*pf_pwm_set_compare)(void *p_pwm_handle,
                                         uint32_t channel,
                                         uint16_t compare);
} motor_pwm_interface_t;

/**
 * @brief Describe one motor driver instance and its mounted PWM resource.
 *        描述单个电机驱动实例及其挂载的 PWM 资源。
 */
typedef struct bsp_motor_driver
{
    bool is_inited; /* Init state. / 初始化状态。 */
    void *p_pwm_handle; /* Timer handle. / 定时器句柄。 */
    uint32_t pwm_channel; /* Timer channel. / 定时器通道。 */
    int8_t output_direction; /* -1 reverse, 0 stopped, 1 forward. */
    motor_pwm_interface_t *p_pwm_interface; /* PWM ops. / PWM 操作接口。 */
    motor_status_t (*pf_set_speed)(struct bsp_motor_driver *p_driver,
                                   int16_t speed); /* Speed. / 调速接口。 */
    motor_status_t (*pf_stop)(
        struct bsp_motor_driver *p_driver); /* Stop. / 停止接口。 */
} bsp_motor_driver_t;

//******************************** Typedef **********************************//

//******************************** Declaring ********************************//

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
    motor_pwm_interface_t *p_pwm_interface);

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
    bsp_motor_driver_t *p_driver);

/**
 * @brief Set one motor speed through the injected PWM interface.
 * @param[in,out] p_driver Motor driver instance.
 * @param[in] speed Normalized motor speed from -1000 to 1000.
 * @param[out] None.
 * @return MOTOR_OK on success, otherwise an error code.
 */
motor_status_t motor_driver_set_speed(
    bsp_motor_driver_t *p_driver,
    int16_t speed);

/**
 * @brief Stop one motor by restoring the neutral ESC pulse width.
 * @param[in,out] p_driver Motor driver instance.
 * @param[out] None.
 * @return MOTOR_OK on success, otherwise an error code.
 */
motor_status_t motor_driver_stop(
    bsp_motor_driver_t *p_driver);

//******************************** Declaring ********************************//

#endif /* __BSP_MOTOR_DRIVER_H__ */
