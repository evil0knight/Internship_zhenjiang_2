/******************************************************************************
 * Copyright (C) 2026 Fangzhou Technology, Inc. or its affiliates.
 *
 * All Rights Reserved.
 *
 * @file thruster_mixer.c
 *
 * @brief Implements the configurable eight-thruster mixer.
 *        实现可配置的 AUV 八推进器混控器
 *
 *****************************************************************************/

#include "thruster_mixer.h"

#include "pid_auv_control_config.h"

#include <stddef.h>
#include <string.h>

//******************************** Functions ********************************//

/**
 * @brief 计算单个混控量的绝对值
 * @param[in] value 输入值
 * @return 输入值的绝对值
 */
static float thruster_mixer_abs(const float value)
{
    return (0.0F > value) ? -value : value;
}

/**
 * @brief 对一组推进器输出进行同比例降饱和
 *
 * 在保持组内各推进器相对比例不变的前提下，将最大绝对值缩放到 limit 以内。
 * 水平组（1-4号）和垂直组（5-8号）分别独立限幅，保证两组互不干扰。
 *
 * @param[in,out] p_output 八推进器浮点输出数组
 * @param[in] first 推进器组起始索引
 * @param[in] count 推进器组数量
 * @param[in] limit 最大输出绝对值
 * @return 实际缩放比例，未饱和时返回 1
 */
static float thruster_mixer_desaturate(
    float * const p_output,
    const uint32_t first,
    const uint32_t count,
    const float limit)
{
    float maximum = 0.0F;
    float scale = 1.0F;
    uint32_t index = 0U;

    // 遍历组内推进器，找到最大绝对值
    for (index = first; index < (first + count); index++)
    {
        // thruster_mixer_abs: 取单个推进器输出的绝对值
        float magnitude = thruster_mixer_abs(p_output[index]);
        if (maximum < magnitude)
        {
            maximum = magnitude;
        }
    }

    if (limit < maximum)
    {
        scale = limit / maximum;
        for (index = first; index < (first + count); index++)
        {
            p_output[index] *= scale;
        }
    }
    return scale;
}

/**
 * @brief 获取八推进器混控的默认配置
 *
 * 从 pid_auv_control_config.h 中加载默认混控系数矩阵和方向系数，
 * 系数矩阵每行对应六个自由度（前后、左右、升沉、横滚、俯仰、偏航）的分配权重。
 *
 * @param[out] p_config 混控配置输出，为 NULL 时直接返回
 */
void thruster_mixer_get_default_config(
    thruster_mixer_config_t * const p_config)
{
    static const float default_coefficient
        [THRUSTER_MIXER_MOTOR_COUNT][THRUSTER_MIXER_AXIS_COUNT] =
    {
        PID_AUV_CONTROL_MIXER_MOTOR_1,
        PID_AUV_CONTROL_MIXER_MOTOR_2,
        PID_AUV_CONTROL_MIXER_MOTOR_3,
        PID_AUV_CONTROL_MIXER_MOTOR_4,
        PID_AUV_CONTROL_MIXER_MOTOR_5,
        PID_AUV_CONTROL_MIXER_MOTOR_6,
        PID_AUV_CONTROL_MIXER_MOTOR_7,
        PID_AUV_CONTROL_MIXER_MOTOR_8
    };
    static const float default_direction[THRUSTER_MIXER_MOTOR_COUNT] =
    {
        PID_AUV_CONTROL_MIXER_DIRECTION_1,
        PID_AUV_CONTROL_MIXER_DIRECTION_2,
        PID_AUV_CONTROL_MIXER_DIRECTION_3,
        PID_AUV_CONTROL_MIXER_DIRECTION_4,
        PID_AUV_CONTROL_MIXER_DIRECTION_5,
        PID_AUV_CONTROL_MIXER_DIRECTION_6,
        PID_AUV_CONTROL_MIXER_DIRECTION_7,
        PID_AUV_CONTROL_MIXER_DIRECTION_8
    };

    if (NULL == p_config)
    {
        return;
    }

    (void)memset(p_config, 0, sizeof(*p_config));
    (void)memcpy(
        p_config->coefficient,
        default_coefficient,
        sizeof(default_coefficient));
    (void)memcpy(
        p_config->direction,
        default_direction,
        sizeof(default_direction));
    p_config->output_limit = PID_AUV_CONTROL_MIXER_OUTPUT_LIMIT;
    p_config->roll_pitch_limit = PID_AUV_CONTROL_ROLL_PITCH_LIMIT;
    p_config->yaw_limit = PID_AUV_CONTROL_YAW_LIMIT;
    p_config->yaw_minimum_output =
        PID_AUV_CONTROL_YAW_MINIMUM_OUTPUT;
}

/**
 * @brief 检查混控配置是否合法
 *
 * 校验项：输出限幅为正、方向系数为 1 或 -1、混控系数绝对值不超过 1。
 *
 * @param[in] p_config 待检查的混控配置
 * @return 配置合法返回 true，否则返回 false
 */
bool thruster_mixer_config_is_valid(
    const thruster_mixer_config_t * const p_config)
{
    uint32_t motor = 0U;
    uint32_t axis = 0U;

    if ((NULL == p_config) ||
        (p_config->output_limit != p_config->output_limit) ||
        (0.0F >= p_config->output_limit) ||
        (p_config->roll_pitch_limit != p_config->roll_pitch_limit) ||
        (0.0F >= p_config->roll_pitch_limit) ||
        (p_config->output_limit < p_config->roll_pitch_limit) ||
        (p_config->yaw_limit != p_config->yaw_limit) ||
        (0.0F >= p_config->yaw_limit) ||
        (p_config->output_limit < p_config->yaw_limit) ||
        (p_config->yaw_minimum_output !=
            p_config->yaw_minimum_output) ||
        (0.0F >= p_config->yaw_minimum_output) ||
        (p_config->yaw_limit < p_config->yaw_minimum_output))
    {
        return false;
    }

    for (motor = 0U; motor < THRUSTER_MIXER_MOTOR_COUNT; motor++)
    {
        if ((1.0F != p_config->direction[motor]) &&
            (-1.0F != p_config->direction[motor]))
        {
            return false;
        }
        for (axis = 0U; axis < THRUSTER_MIXER_AXIS_COUNT; axis++)
        {
            float coefficient = p_config->coefficient[motor][axis];
            // thruster_mixer_abs: 混控系数绝对值不应超过1
            if ((coefficient != coefficient) ||
                (1.0F < thruster_mixer_abs(coefficient)))
            {
                return false;
            }
        }
    }
    return true;
}

/**
 * @brief 对单个控制量应用摇杆死区，死区内输出归零，死区外线性映射到 [0, 1]
 * @param[in] value 原始控制量，范围 [-1, 1]
 * @param[in] deadband 死区绝对值，范围 [0, 1)
 * @return 死区处理后的控制量
 */
float thruster_mixer_apply_deadband(
    const float value,
    const float deadband)
{
    // thruster_mixer_abs: 取控制量绝对值，与死区阈值比较
    float magnitude = thruster_mixer_abs(value);

    if ((0.0F > deadband) || (1.0F <= deadband))
    {
        return 0.0F;
    }
    if (magnitude <= deadband)
    {
        return 0.0F;
    }
    magnitude = (magnitude - deadband) / (1.0F - deadband);
    return (0.0F > value) ? -magnitude : magnitude;
}

/**
 * @brief 将六自由度控制量通过系数矩阵分配到八个推进器，并分水平/垂直组降饱和
 *
 * 算法：
 * output[motor] = Σ(coefficient[motor][axis] × input[axis])
 * 然后对水平组（1-4号）和垂直组（5-8号）分别做同比例降饱和。
 *
 * @param[in] p_config 混控配置（系数矩阵、方向、限幅）
 * @param[in] p_input 六自由度控制量（前后/左右/升沉/横滚/俯仰/偏航）
 * @param[out] p_motor_output 八推进器整数输出数组
 * @param[out] p_feedback 水平组和垂直组饱和反馈
 * @return 计算成功返回 true，否则返回 false
 */
bool thruster_mixer_calculate_with_feedback(
    const thruster_mixer_config_t * const p_config,
    const thruster_mixer_input_t * const p_input,
    int16_t * const p_motor_output,
    thruster_mixer_feedback_t * const p_feedback)
{
    float translation[THRUSTER_MIXER_MOTOR_COUNT] = {0};
    float roll_pitch[THRUSTER_MIXER_MOTOR_COUNT] = {0};
    float yaw[THRUSTER_MIXER_MOTOR_COUNT] = {0};
    float output[THRUSTER_MIXER_MOTOR_COUNT] = {0};
    float yaw_input = 0.0F;
    uint32_t motor = 0U;

    // thruster_mixer_config_is_valid: 校验混控系数、方向和限幅合法性
    if (!thruster_mixer_config_is_valid(p_config) ||
        (NULL == p_input) || (NULL == p_motor_output) ||
        (NULL == p_feedback))
    {
        return false;
    }
    yaw_input = p_input->yaw;

    if (p_input->yaw_motor_mask_valid &&
        (0U != p_input->yaw_motor_mask) &&
        (thruster_mixer_abs(yaw_input) <
            p_config->yaw_minimum_output))
    {
        yaw_input = (0.0F > yaw_input) ?
            -p_config->yaw_minimum_output :
            p_config->yaw_minimum_output;
    }

    for (motor = 0U; motor < THRUSTER_MIXER_MOTOR_COUNT; motor++)
    {
        translation[motor] =
            p_config->coefficient[motor][THRUSTER_MIXER_AXIS_SURGE] *
                p_input->surge +
            p_config->coefficient[motor][THRUSTER_MIXER_AXIS_SWAY] *
                p_input->sway +
            p_config->coefficient[motor][THRUSTER_MIXER_AXIS_HEAVE] *
                p_input->heave;
        roll_pitch[motor] =
            p_config->coefficient[motor][THRUSTER_MIXER_AXIS_ROLL] *
                p_input->roll +
            p_config->coefficient[motor][THRUSTER_MIXER_AXIS_PITCH] *
                p_input->pitch;
        if (!p_input->yaw_motor_mask_valid ||
            ((motor < THRUSTER_MIXER_HORIZONTAL_COUNT) &&
             (0U != (p_input->yaw_motor_mask & (1U << motor)))))
        {
            yaw[motor] =
                p_config->coefficient[motor][THRUSTER_MIXER_AXIS_YAW] *
                    yaw_input;
        }
    }

    p_feedback->roll_pitch_scale = thruster_mixer_desaturate(
        roll_pitch,
        0U,
        THRUSTER_MIXER_MOTOR_COUNT,
        p_config->roll_pitch_limit);
    p_feedback->yaw_scale = thruster_mixer_desaturate(
        yaw,
        0U,
        THRUSTER_MIXER_MOTOR_COUNT,
        p_config->yaw_limit);

    for (motor = 0U; motor < THRUSTER_MIXER_MOTOR_COUNT; motor++)
    {
        output[motor] =
            translation[motor] + roll_pitch[motor] + yaw[motor];
    }

    // thruster_mixer_desaturate: 水平组(1-4号)同比例降饱和
    p_feedback->horizontal_scale = thruster_mixer_desaturate(
        output,
        0U,
        THRUSTER_MIXER_HORIZONTAL_COUNT,
        p_config->output_limit);
    // thruster_mixer_desaturate: 垂直组(5-8号)同比例降饱和
    p_feedback->vertical_scale = thruster_mixer_desaturate(
        output,
        THRUSTER_MIXER_HORIZONTAL_COUNT,
        THRUSTER_MIXER_VERTICAL_COUNT,
        p_config->output_limit);

    for (motor = 0U; motor < THRUSTER_MIXER_MOTOR_COUNT; motor++)
    {
        float directed = output[motor] * p_config->direction[motor];
        directed += (0.0F <= directed) ? 0.5F : -0.5F;
        p_motor_output[motor] = (int16_t)directed;
    }
    return true;
}

/**
 * @brief 将六自由度控制量分配到八个推进器
 * @param[in] p_config 混控配置
 * @param[in] p_input 六自由度控制量
 * @param[out] p_motor_output 八推进器输出数组
 * @return 计算成功返回 true，否则返回 false
 */
bool thruster_mixer_calculate(
    const thruster_mixer_config_t * const p_config,
    const thruster_mixer_input_t * const p_input,
    int16_t * const p_motor_output)
{
    thruster_mixer_feedback_t feedback = {0};

    return thruster_mixer_calculate_with_feedback(
        p_config,
        p_input,
        p_motor_output,
        &feedback);
}

//******************************** Functions ********************************//
