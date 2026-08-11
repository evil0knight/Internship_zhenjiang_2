/******************************************************************************
 * Copyright (C) 2026 Fangzhou Technology, Inc. or its affiliates.
 *
 * All Rights Reserved.
 *
 * @file depth_estimator.h
 *
 * @brief Declares the AUV depth and vertical velocity Kalman filter.
 *        声明 AUV 深度和垂向速度卡尔曼估算器
 *
 *****************************************************************************/

#ifndef DEPTH_ESTIMATOR_H
#define DEPTH_ESTIMATOR_H

#include <stdbool.h>
#include <stdint.h>

//******************************** Typedefs *********************************//

typedef struct
{
    // 包含关系：由 pid_auv_control_config_t 包含
    float gravity_mps2;       // 重力加速度，m/s^2
    float acceleration_noise; // 加速度过程噪声
    float depth_noise;        // 深度测量噪声
} depth_estimator_config_t; // 整个系统的深度估算参数

typedef struct
{
    // 包含关系：不被其他结构体包含，作为估算器临时输入
    float acc_x_mps2;            // 机体 X 轴加速度，m/s^2
    float acc_y_mps2;            // 机体 Y 轴加速度，m/s^2
    float acc_z_mps2;            // 机体 Z 轴加速度，m/s^2
    float roll_deg;              // 横滚角，deg
    float pitch_deg;             // 俯仰角，deg
    float depth_m;               // 压力深度，m
    uint32_t depth_timestamp_ms; // 深度时间戳，ms
} depth_estimator_input_t; // 整个系统的深度估算输入

typedef struct
{
    // 包含关系：由 pid_auv_control_t 包含
    float depth_m;                // 估算深度，m
    float velocity_mps;           // 垂向速度，m/s
    float acceleration_mps2;      // 垂向加速度，m/s^2
    float acceleration_bias_mps2; // 加速度零偏，m/s^2
    float covariance_00;          // 深度协方差
    float covariance_01;          // 深度速度互协方差
    float covariance_10;          // 速度深度互协方差
    float covariance_11;          // 速度协方差
    uint32_t depth_timestamp_ms;  // 深度时间戳，ms
    bool initialized;             // 初始化标志
} depth_estimator_t; // 整个系统的深度估算状态

//******************************** Typedefs *********************************//

//******************************** Declaring ********************************//

/**
 * @brief 检查整个系统的深度估算配置是否合法
 * @param[in] p_config 待检查的深度估算配置
 * @return 配置合法返回 true，否则返回 false
 */
bool depth_estimator_config_is_valid(
    const depth_estimator_config_t *p_config);

/**
 * @brief 复位整个系统的深度估算状态
 * @param[out] p_estimator 深度估算器状态
 */
void depth_estimator_reset(depth_estimator_t *p_estimator);

/**
 * @brief 融合 IMU 和压力深度，更新整个系统的深度状态
 * @param[in,out] p_estimator 深度估算器状态
 * @param[in] p_input 本周期传感器输入
 * @param[in] p_config 深度估算配置
 * @param[in] dt_s 估算周期，单位 s
 * @return 更新成功返回 true，否则返回 false
 */
bool depth_estimator_update(
    depth_estimator_t *p_estimator,
    const depth_estimator_input_t *p_input,
    const depth_estimator_config_t *p_config,
    float dt_s);

//******************************** Declaring ********************************//

#endif /* DEPTH_ESTIMATOR_H */
