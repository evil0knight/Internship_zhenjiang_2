/******************************************************************************
 * Copyright (C) 2026 Fangzhou Technology, Inc. or its affiliates.
 *
 * All Rights Reserved.
 *
 * @file pid_controller.h
 *
 * @brief Declares the reusable position-form PID controller.
 *        声明可复用的单环位置式 PID 控制器
 *
 *****************************************************************************/

#ifndef PID_CONTROLLER_H
#define PID_CONTROLLER_H

#include "pid_auv_control_config.h"

#include <stdbool.h>
#include <stdint.h>

//******************************** Defines **********************************//

#define PID_CONTROLLER_BLOCKED_COUNT_LIMIT \
    PID_AUV_CONTROL_PID_BLOCKED_COUNT_LIMIT // 兼容原有堵转计数宏

//******************************** Defines **********************************//

//******************************** Typedefs *********************************//

typedef enum
{
    PID_CONTROLLER_IMPROVE_NONE = 0U,                        // 无改进功能
    PID_CONTROLLER_INTEGRAL_LIMIT = (1U << 0),               // 积分限幅
    PID_CONTROLLER_DERIVATIVE_ON_MEASUREMENT = (1U << 1),    // 微分先行
    PID_CONTROLLER_TRAPEZOID_INTEGRAL = (1U << 2),           // 梯形积分
    PID_CONTROLLER_PROPORTIONAL_ON_MEASUREMENT = (1U << 3),  // 比例先行
    PID_CONTROLLER_OUTPUT_FILTER = (1U << 4),                // 输出滤波
    PID_CONTROLLER_CHANGING_INTEGRATION_RATE = (1U << 5),    // 变速积分
    PID_CONTROLLER_DERIVATIVE_FILTER = (1U << 6),            // 微分滤波
    PID_CONTROLLER_ERROR_HANDLE = (1U << 7)                  // 堵转检测
} pid_controller_improvement_t; // 单个 PID 环的改进功能位

typedef enum
{
    PID_CONTROLLER_ERROR_NONE = 0,                  // 无异常
    PID_CONTROLLER_ERROR_BLOCKED,                   // 堵转异常
    PID_CONTROLLER_ERROR_RESERVED = 0x7FFFFFFF      // 枚举占位值
} pid_controller_error_t; // 单个 PID 环的异常类型

typedef struct
{
    // 包含关系：由 pid_controller_t 包含
    uint32_t count;              // 异常持续计数
    pid_controller_error_t type; // 当前异常类型
} pid_controller_error_handler_t; // 单个 PID 环的异常检测状态

typedef struct
{
    // 包含关系：由 pid_auv_control_pid_config_t 包含
    float kp;                // 比例系数
    float ki;                // 积分系数
    float kd;                // 微分系数
    float max_output;        // 输出限幅
    float dead_band;         // 误差死区
    uint32_t improvements;   // 改进功能掩码
    float integral_limit;    // 积分限幅
    float coefficient_a;     // 变速积分过渡宽度
    float coefficient_b;     // 全积分误差阈值
    float output_lpf_rc;     // 输出滤波常数，s
    float derivative_lpf_rc; // 微分滤波常数，s
} pid_controller_config_t; // 单个 PID 控制环的参数

typedef struct
{
    // 包含关系：由 pid_auv_control_pid_group_t 包含
    float measurement;                             // 当前测量值
    float previous_measurement;                    // 上次测量值
    float error;                                   // 当前误差
    float previous_error;                          // 上次误差
    float previous_integral_term;                  // 上次积分输入
    float proportional_output;                     // 比例项输出
    float integral_output;                         // 积分项输出
    float derivative_output;                       // 微分项输出
    float integral_term;                           // 当前积分输入
    float output;                                  // 当前输出
    float previous_output;                         // 上次输出
    float previous_derivative_output;              // 上次微分输出
    float setpoint;                                // 当前目标值
    float dt_s;                                    // 控制周期，s
    pid_controller_error_handler_t error_handler;  // 异常检测状态
    bool initialized;                              // 初始化标志
} pid_controller_t; // 单个 PID 控制环的运行中间变量

//******************************** Typedefs *********************************//

//******************************** Declaring ********************************//

/**
 * @brief 检查单环 PID 配置是否合法
 * @param[in] p_config 待检查的 PID 配置
 * @return 配置合法返回 true，否则返回 false
 */
bool pid_controller_config_is_valid(
    const pid_controller_config_t *p_config);

/**
 * @brief 初始化单个 PID 控制环的运行状态
 * @param[out] p_pid 待初始化的 PID 实例
 */
void pid_controller_init(pid_controller_t *p_pid);

/**
 * @brief 复位单个 PID 控制环的运行状态
 * @param[in,out] p_pid PID 实例
 */
void pid_controller_reset(pid_controller_t *p_pid);

/**
 * @brief 计算单个 PID 控制环的本周期输出
 * @param[in,out] p_pid PID 实例
 * @param[in] p_config 当前单环 PID 参数
 * @param[in] measurement 当前测量值
 * @param[in] setpoint 当前目标值
 * @param[in] dt_s 控制周期，单位 s
 * @return PID 控制输出
 */
float pid_controller_calculate(
    pid_controller_t *p_pid,
    const pid_controller_config_t *p_config,
    float measurement,
    float setpoint,
    float dt_s);

/**
 * @brief 根据执行器饱和反馈撤销本周期同向积分
 * @param[in,out] p_pid PID 实例
 * @param[in] output_scale 执行器实际输出缩放比例，范围 [0, 1]
 */
void pid_controller_apply_saturation_feedback(
    pid_controller_t *p_pid,
    float output_scale);

//******************************** Declaring ********************************//

#endif /* PID_CONTROLLER_H */
