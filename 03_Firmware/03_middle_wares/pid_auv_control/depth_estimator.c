/******************************************************************************
 * Copyright (C) 2026 Fangzhou Technology, Inc. or its affiliates.
 *
 * All Rights Reserved.
 *
 * @file depth_estimator.c
 *
 * @brief Implements the AUV depth and vertical velocity Kalman filter.
 *        实现 AUV 深度和垂向速度卡尔曼估算器
 *
 *****************************************************************************/

#include "depth_estimator.h"

#include "pid_auv_control_config.h"

#include <math.h>
#include <stddef.h>
#include <string.h>

//******************************** Defines **********************************//

//******************************** Defines **********************************//

//******************************** Functions ********************************//

/**
 * @brief 检查深度估算配置是否合法
 * @param[in] p_config 待检查的深度估算配置
 * @return 配置合法返回 true，否则返回 false
 */
bool depth_estimator_config_is_valid(
    const depth_estimator_config_t * const p_config)
{
    if (NULL == p_config)
    {
        return false;
    }

    return ((p_config->gravity_mps2 == p_config->gravity_mps2) &&
            (0.0F < p_config->gravity_mps2) &&
            (p_config->acceleration_noise ==
             p_config->acceleration_noise) &&
            (0.0F <= p_config->acceleration_noise) &&
            (p_config->depth_noise == p_config->depth_noise) &&
            (0.0F < p_config->depth_noise));
}

/**
 * @brief 复位深度估算器状态，清零所有卡尔曼滤波中间变量
 * @param[out] p_estimator 深度估算器状态
 */
void depth_estimator_reset(depth_estimator_t * const p_estimator)
{
    if (NULL != p_estimator)
    {
        // memset: 清零深度估算器所有状态（深度、速度、协方差、零偏）
        (void)memset(p_estimator, 0, sizeof(*p_estimator));
    }
}

/**
 * @brief 执行一次深度卡尔曼滤波更新：融合 IMU 加速度和压力深度
 *
 * 算法流程：
 * 1. 将机体三轴加速度通过姿态角旋转到世界 Z 轴
 * 2. 若首次运行，用压力计深度初始化状态
 * 3. 用匀加速运动学模型做先验预测（IMU 积分递推）
 * 4. 若本次有新压力计数据到达，用卡尔曼增益做后验校正
 *
 * @param[in,out] p_estimator 深度估算器状态
 * @param[in] p_input 本周期 IMU 和压力计输入
 * @param[in] p_config 深度估算配置
 * @param[in] dt_s 估算周期，单位 s
 * @return 更新成功返回 true，否则返回 false
 */
bool depth_estimator_update(
    depth_estimator_t * const p_estimator,
    const depth_estimator_input_t * const p_input,
    const depth_estimator_config_t * const p_config,
    const float dt_s)
{
    float roll_rad = 0.0F;
    float pitch_rad = 0.0F;
    float specific_force_z = 0.0F;
    float predicted_00 = 0.0F;
    float predicted_01 = 0.0F;
    float predicted_10 = 0.0F;
    float predicted_11 = 0.0F;

    // depth_estimator_config_is_valid: 校验重力/噪声参数合法性
    if ((NULL == p_estimator) || (NULL == p_input) ||
        !depth_estimator_config_is_valid(p_config) ||
        (dt_s != dt_s) || (0.0F >= dt_s))
    {
        return false;
    }

        roll_rad = p_input->roll_deg * PID_AUV_CONTROL_DEG_TO_RAD;   // deg→rad
        pitch_rad = p_input->pitch_deg * PID_AUV_CONTROL_DEG_TO_RAD; // deg→rad
    // sinf/cosf: 旋转矩阵第三行——将机体加速度投影到世界Z轴
    specific_force_z =
        (-sinf(pitch_rad) * p_input->acc_x_mps2) +
        (sinf(roll_rad) * cosf(pitch_rad) *
         p_input->acc_y_mps2) +
        (cosf(roll_rad) * cosf(pitch_rad) *
         p_input->acc_z_mps2);

    if (!p_estimator->initialized)
    {
        p_estimator->depth_m = p_input->depth_m;
        p_estimator->acceleration_bias_mps2 =
            specific_force_z + p_config->gravity_mps2;
        p_estimator->covariance_00 = PID_AUV_CONTROL_INITIAL_COVARIANCE;
        p_estimator->covariance_11 = PID_AUV_CONTROL_INITIAL_COVARIANCE;
        p_estimator->depth_timestamp_ms =
            p_input->depth_timestamp_ms;
        p_estimator->initialized = true;
        return true;
    }

    p_estimator->acceleration_mps2 =
        specific_force_z + p_config->gravity_mps2 -
        p_estimator->acceleration_bias_mps2;
    p_estimator->depth_m += p_estimator->velocity_mps * dt_s +
        0.5F * p_estimator->acceleration_mps2 * dt_s * dt_s;
    p_estimator->velocity_mps +=
        p_estimator->acceleration_mps2 * dt_s;

    predicted_00 = p_estimator->covariance_00 +
        dt_s * (p_estimator->covariance_10 +
                p_estimator->covariance_01) +
        dt_s * dt_s * p_estimator->covariance_11 +
        p_config->acceleration_noise * dt_s * dt_s;
    predicted_01 = p_estimator->covariance_01 +
        dt_s * p_estimator->covariance_11;
    predicted_10 = p_estimator->covariance_10 +
        dt_s * p_estimator->covariance_11;
    predicted_11 = p_estimator->covariance_11 +
        p_config->acceleration_noise * dt_s;

    p_estimator->covariance_00 = predicted_00;
    p_estimator->covariance_01 = predicted_01;
    p_estimator->covariance_10 = predicted_10;
    p_estimator->covariance_11 = predicted_11;

    if (p_estimator->depth_timestamp_ms !=
        p_input->depth_timestamp_ms)
    {
        float innovation = p_input->depth_m - p_estimator->depth_m;
        float denominator = predicted_00 + p_config->depth_noise;
        float gain_0 = 0.0F;
        float gain_1 = 0.0F;

        if (0.0F >= denominator)
        {
            return false;
        }

        gain_0 = predicted_00 / denominator;
        gain_1 = predicted_10 / denominator;
        p_estimator->depth_m += gain_0 * innovation;
        p_estimator->velocity_mps += gain_1 * innovation;
        p_estimator->covariance_00 =
            (1.0F - gain_0) * predicted_00;
        p_estimator->covariance_01 =
            (1.0F - gain_0) * predicted_01;
        p_estimator->covariance_10 = predicted_10 -
            gain_1 * predicted_00;
        p_estimator->covariance_11 = predicted_11 -
            gain_1 * predicted_01;
        p_estimator->depth_timestamp_ms =
            p_input->depth_timestamp_ms;
    }

    return true;
}

//******************************** Functions ********************************//
