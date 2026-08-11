/******************************************************************************
 * Copyright (C) 2026 Fangzhou Technology, Inc. or its affiliates.
 *
 * All Rights Reserved.
 *
 * @file thruster_mixer.h
 *
 * @brief Declares the configurable eight-thruster mixer.
 *        声明可配置的 AUV 八推进器混控器
 *
 *****************************************************************************/

#ifndef THRUSTER_MIXER_H
#define THRUSTER_MIXER_H

#include <stdbool.h>
#include <stdint.h>

//******************************** Defines **********************************//

#define THRUSTER_MIXER_MOTOR_COUNT    8U
#define THRUSTER_MIXER_AXIS_COUNT     6U
#define THRUSTER_MIXER_HORIZONTAL_COUNT 4U
#define THRUSTER_MIXER_VERTICAL_COUNT 4U

//******************************** Defines **********************************//

//******************************** Typedefs *********************************//

typedef enum
{
    THRUSTER_MIXER_AXIS_SURGE = 0,
    THRUSTER_MIXER_AXIS_SWAY,
    THRUSTER_MIXER_AXIS_HEAVE,
    THRUSTER_MIXER_AXIS_ROLL,
    THRUSTER_MIXER_AXIS_PITCH,
    THRUSTER_MIXER_AXIS_YAW,
    THRUSTER_MIXER_AXIS_MAX
} thruster_mixer_axis_t;

typedef struct
{
    // 包含关系：由 pid_auv_control_config_t 包含
    float coefficient[THRUSTER_MIXER_MOTOR_COUNT]
                     [THRUSTER_MIXER_AXIS_COUNT]; // 八推进器六轴系数
    float direction[THRUSTER_MIXER_MOTOR_COUNT];  // 推进器方向系数
    float output_limit;                           // 推进器输出限幅
    float roll_pitch_limit;                       // 横滚俯仰总修正限幅
    float yaw_limit;                              // 偏航修正限幅
} thruster_mixer_config_t; // 整个系统的八推进器混控参数

typedef struct
{
    // 包含关系：由 pid_auv_control_calculation_t 包含
    float surge; // 前后控制量
    float sway;  // 左右控制量
    float heave; // 升沉控制量
    float roll;  // 横滚控制量
    float pitch; // 俯仰控制量
    float yaw;   // 偏航控制量
} thruster_mixer_input_t; // 整个系统的六自由度控制量

typedef struct
{
    // 包含关系：由 pid_auv_control_calculation_t 包含
    float horizontal_scale; // 水平推进器组实际缩放比例
    float vertical_scale;   // 垂直推进器组实际缩放比例
    float roll_pitch_scale; // 横滚俯仰预算实际缩放比例
    float yaw_scale;        // 偏航预算实际缩放比例
} thruster_mixer_feedback_t; // 混控饱和反馈

//******************************** Typedefs *********************************//

//******************************** Declaring ********************************//

/**
 * @brief 获取整个系统的默认八推进器混控配置
 * @param[out] p_config 混控配置输出
 */
void thruster_mixer_get_default_config(
    thruster_mixer_config_t *p_config);

/**
 * @brief 检查整个系统的推进器混控配置是否合法
 * @param[in] p_config 待检查的混控配置
 * @return 配置合法返回 true，否则返回 false
 */
bool thruster_mixer_config_is_valid(
    const thruster_mixer_config_t *p_config);

/**
 * @brief 对单个控制量应用输入死区
 * @param[in] value 原始控制量
 * @param[in] deadband 死区绝对值
 * @return 处理后的控制量
 */
float thruster_mixer_apply_deadband(float value, float deadband);

/**
 * @brief 对单个控制量应用变化率限制
 * @param[in] target 目标控制量
 * @param[in] previous 上周期控制量
 * @param[in] rate_per_second 每秒最大变化量
 * @param[in] dt_s 控制周期，单位 s
 * @return 限速后的控制量
 */
float thruster_mixer_slew(
    float target,
    float previous,
    float rate_per_second,
    float dt_s);

/**
 * @brief 将六自由度控制量分配到整个系统的八个推进器
 * @param[in] p_config 混控配置
 * @param[in] p_input 六自由度控制量
 * @param[out] p_motor_output 八推进器输出数组
 * @return 计算成功返回 true，否则返回 false
 */
bool thruster_mixer_calculate(
    const thruster_mixer_config_t *p_config,
    const thruster_mixer_input_t *p_input,
    int16_t *p_motor_output);

/**
 * @brief 将六自由度控制量分配到推进器并返回饱和缩放比例
 * @param[in] p_config 混控配置
 * @param[in] p_input 六自由度控制量
 * @param[out] p_motor_output 八推进器输出数组
 * @param[out] p_feedback 水平组和垂直组饱和反馈
 * @return 计算成功返回 true，否则返回 false
 */
bool thruster_mixer_calculate_with_feedback(
    const thruster_mixer_config_t *p_config,
    const thruster_mixer_input_t *p_input,
    int16_t *p_motor_output,
    thruster_mixer_feedback_t *p_feedback);

//******************************** Declaring ********************************//

#endif /* THRUSTER_MIXER_H */
