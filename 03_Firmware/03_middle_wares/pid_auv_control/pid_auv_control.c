/******************************************************************************
 * Copyright (C) 2026 Fangzhou Technology, Inc. or its affiliates.
 *
 * All Rights Reserved.
 *
 * @file pid_auv_control.c
 *
 * @brief Implements the reusable AUV cascade PID control algorithm.
 *        实现可复用的 AUV 串级 PID 控制系统
 *
 *****************************************************************************/

#include "pid_auv_control.h"

#include "attitude_math.h"
#include "pid_auv_control_config.h"

#include <stddef.h>
#include <string.h>

//******************************** Prototypes *******************************//

static float pid_auv_control_abs(float value);
static float pid_auv_control_calculate_thrust_efficiency(
    const pid_auv_control_config_t *p_config,
    float estimated_depth_m,
    float *p_propeller_depth_m);
static float pid_auv_control_wrap_angle(float angle_deg);
static float pid_auv_control_slew(
    float target,
    float previous,
    float rate_limit,
    float dt_s);
static void pid_auv_control_update_yaw_staging(
    pid_auv_control_t *p_instance,
    float yaw_output);
static bool pid_auv_control_float_is_valid(float value);
static bool pid_auv_control_feedback_is_valid(
    const pid_auv_control_feedback_t *p_feedback);
static bool pid_auv_control_feedback_is_fresh(
    const pid_auv_control_feedback_t *p_feedback,
    const pid_auv_control_config_t *p_config,
    uint32_t now_ms);
static bool pid_auv_control_feedback_cache_apply(
    pid_auv_control_t *p_instance,
    const pid_auv_control_feedback_t *p_feedback,
    uint32_t now_ms,
    pid_auv_control_feedback_t *p_effective_feedback);
static bool pid_auv_control_calculate_manual(
    pid_auv_control_t *p_instance,
    const pid_auv_control_command_t *p_command,
    int16_t *p_motor_output);
static bool pid_auv_control_command_is_valid(
    const pid_auv_control_command_t *p_command);
static bool pid_auv_control_config_is_valid(
    const pid_auv_control_config_t *p_config);
static pid_controller_t *pid_auv_control_pid_get(
    pid_auv_control_pid_group_t *p_group,
    pid_auv_control_pid_loop_t loop);
static pid_controller_config_t *pid_auv_control_pid_config_get(
    pid_auv_control_pid_config_t *p_group,
    pid_auv_control_pid_loop_t loop);
static const pid_controller_config_t *
    pid_auv_control_pid_config_get_const(
        const pid_auv_control_pid_config_t *p_group,
        pid_auv_control_pid_loop_t loop);
static void pid_auv_control_fill_pid_config(
    pid_controller_config_t *p_config,
    float kp,
    float ki,
    float kd,
    float dead_band,
    float max_output,
    float integral_limit,
    uint32_t improvements);
static void pid_auv_control_set_pid_defaults(
    pid_auv_control_pid_config_t *p_config);
static void pid_auv_control_init_pid_group(
    pid_auv_control_pid_group_t *p_group);
static void pid_auv_control_reset_pid_group(
    pid_auv_control_pid_group_t *p_group);
static void pid_auv_control_reset_preserve_target(
    pid_auv_control_t *p_instance);
static void pid_auv_control_stop_preserve_target(
    pid_auv_control_t *p_instance);
static pid_auv_control_status_t pid_auv_control_write_motors(
    pid_auv_control_t *p_instance,
    const int16_t *p_output);

//******************************** Prototypes *******************************//

//******************************** Functions ********************************//

/**
 * @brief 计算单个浮点数的绝对值
 * @param[in] value 输入值
 * @return 输入值的绝对值
 */
static float pid_auv_control_abs(const float value)
{
    return (0.0F > value) ? -value : value;
}

/**
 * @brief 根据螺旋桨中心入水深度计算浅水推力效率
 * @param[in] p_config 控制系统配置
 * @param[in] estimated_depth_m 当前估算深度，m
 * @param[out] p_propeller_depth_m 螺旋桨中心入水深度，m
 * @return 推力效率，范围 [minimum_thrust_efficiency, 1]
 */
static float pid_auv_control_calculate_thrust_efficiency(
    const pid_auv_control_config_t * const p_config,
    const float estimated_depth_m,
    float * const p_propeller_depth_m)
{
    const float critical_depth_m = p_config->propeller_diameter_m *
        p_config->surface_effect_critical_depth_ratio;
    float propeller_depth_m = estimated_depth_m +
        p_config->propeller_depth_offset_m;
    float ratio = 0.0F;

    if (0.0F > propeller_depth_m)
    {
        propeller_depth_m = 0.0F;
    }
    *p_propeller_depth_m = propeller_depth_m;

    if (propeller_depth_m >= critical_depth_m)
    {
        return 1.0F;
    }

    ratio = propeller_depth_m / critical_depth_m;
    return p_config->minimum_thrust_efficiency +
        (1.0F - p_config->minimum_thrust_efficiency) * ratio * ratio;
}

/**
 * @brief 将单个角度归一化到正负 180 度
 * @param[in] angle_deg 原始角度，单位 deg
 * @return 归一化后的角度，单位 deg
 */
static float pid_auv_control_wrap_angle(float angle_deg)
{
    while (180.0F < angle_deg)
    {
        angle_deg -= 360.0F;
    }
    while (-180.0F > angle_deg)
    {
        angle_deg += 360.0F;
    }
    return angle_deg;
}

/**
 * @brief 限制单个目标值每秒允许的最大变化量
 * @param[in] target 本周期原始目标值
 * @param[in] previous 上周期限制后目标值
 * @param[in] rate_limit 每秒最大变化量
 * @param[in] dt_s 控制周期，单位 s
 * @return 变化率限制后的目标值
 */
static float pid_auv_control_slew(
    const float target,
    const float previous,
    const float rate_limit,
    const float dt_s)
{
    const float maximum_change = rate_limit * dt_s;
    const float change = target - previous;

    if (change > maximum_change)
    {
        return previous + maximum_change;
    }
    if (change < -maximum_change)
    {
        return previous - maximum_change;
    }
    return target;
}

/**
 * @brief 按偏航 PID 输出分级启用水平推进器，并在每轮启动时轮换首电机
 */
static void pid_auv_control_update_yaw_staging(
    pid_auv_control_t * const p_instance,
    const float yaw_output)
{
    const float magnitude = pid_auv_control_abs(yaw_output);
    uint8_t stage = p_instance->history.yaw_stage;
    uint8_t motor_offset = 0U;

    while ((stage < THRUSTER_MIXER_HORIZONTAL_COUNT) &&
           (magnitude >=
            (((stage + 1U) == THRUSTER_MIXER_HORIZONTAL_COUNT) ?
             PID_AUV_CONTROL_YAW_MINIMUM_OUTPUT :
             (PID_AUV_CONTROL_YAW_STAGE_STEP * (float)(stage + 1U)))))
    {
        stage++;
    }
    while ((stage > 0U) &&
           (magnitude <
            (((stage == THRUSTER_MIXER_HORIZONTAL_COUNT) ?
              PID_AUV_CONTROL_YAW_MINIMUM_OUTPUT :
              (PID_AUV_CONTROL_YAW_STAGE_STEP * (float)stage)) -
             PID_AUV_CONTROL_YAW_STAGE_HYSTERESIS)))
    {
        stage--;
    }

    if ((0U == p_instance->history.yaw_stage) && (0U != stage))
    {
        p_instance->history.yaw_episode_start_motor =
            p_instance->history.yaw_next_start_motor;
        p_instance->history.yaw_next_start_motor =
            (uint8_t)((p_instance->history.yaw_next_start_motor + 1U) %
                      THRUSTER_MIXER_HORIZONTAL_COUNT);
    }
    p_instance->history.yaw_stage = stage;
    p_instance->calculation.mixer.yaw_motor_mask_valid = true;
    p_instance->calculation.mixer.yaw_motor_mask = 0U;
    for (motor_offset = 0U; motor_offset < stage; motor_offset++)
    {
        const uint8_t motor = (uint8_t)(
            (p_instance->history.yaw_episode_start_motor + motor_offset) %
            THRUSTER_MIXER_HORIZONTAL_COUNT);
        p_instance->calculation.mixer.yaw_motor_mask |=
            (uint8_t)(1U << motor);
    }
}

/**
 * @brief 检查单个浮点数是否有效
 * @param[in] value 待检查的浮点数
 * @return 数据有效返回 true，否则返回 false
 */
static bool pid_auv_control_float_is_valid(const float value)
{
    return ((value == value) &&
            (1000000.0F > pid_auv_control_abs(value)));
}

/**
 * @brief 检查整个系统的传感器反馈是否合法
 * @param[in] p_feedback 待检查的传感器反馈
 * @return 反馈合法返回 true，否则返回 false
 */
static bool pid_auv_control_feedback_is_valid(
    const pid_auv_control_feedback_t * const p_feedback)
{
    if ((NULL == p_feedback) || !p_feedback->imu_valid ||
        !p_feedback->depth_valid || (0 > p_feedback->depth_mm))
    {
        return false;
    }

    if (p_feedback->estimator_valid &&
        (!pid_auv_control_float_is_valid(p_feedback->estimated_depth_m) ||
         !pid_auv_control_float_is_valid(
             p_feedback->vertical_velocity_mps) ||
         !pid_auv_control_float_is_valid(
             p_feedback->vertical_acceleration_mps2)))
    {
        return false;
    }

    return (pid_auv_control_float_is_valid(p_feedback->acc_x_mps2) &&
            pid_auv_control_float_is_valid(p_feedback->acc_y_mps2) &&
            pid_auv_control_float_is_valid(p_feedback->acc_z_mps2) &&
            pid_auv_control_float_is_valid(p_feedback->gyro_x_dps) &&
            pid_auv_control_float_is_valid(p_feedback->gyro_y_dps) &&
            pid_auv_control_float_is_valid(p_feedback->gyro_z_dps) &&
            pid_auv_control_float_is_valid(p_feedback->roll_deg) &&
            pid_auv_control_float_is_valid(p_feedback->pitch_deg) &&
            pid_auv_control_float_is_valid(p_feedback->yaw_deg));
}

/**
 * @brief 检查整个系统的传感器反馈是否超时
 * @param[in] p_feedback 传感器反馈
 * @param[in] p_config 整个控制系统配置
 * @param[in] now_ms 当前系统时间，单位 ms
 * @return 反馈未超时返回 true，否则返回 false
 */
static bool pid_auv_control_feedback_is_fresh(
    const pid_auv_control_feedback_t * const p_feedback,
    const pid_auv_control_config_t * const p_config,
    const uint32_t now_ms)
{
    if (!pid_auv_control_feedback_is_valid(p_feedback) ||
        (NULL == p_config))
    {
        return false;
    }

    return (((now_ms - p_feedback->imu_timestamp_ms) <=
             p_config->imu_timeout_ms) &&
            ((now_ms - p_feedback->depth_timestamp_ms) <=
             p_config->depth_timeout_ms));
}

/**
 * @brief Uses the last complete feedback sample during a bounded I2C outage.
 *        Fresh complete feedback replaces the cache immediately.
 */
static bool pid_auv_control_feedback_cache_apply(
    pid_auv_control_t * const p_instance,
    const pid_auv_control_feedback_t * const p_feedback,
    const uint32_t now_ms,
    pid_auv_control_feedback_t * const p_effective_feedback)
{
    const pid_auv_control_feedback_t *p_last_feedback = NULL;

    if ((NULL == p_instance) || (NULL == p_feedback) ||
        (NULL == p_effective_feedback))
    {
        return false;
    }

    if (pid_auv_control_feedback_is_fresh(
            p_feedback, &p_instance->config, now_ms))
    {
        if (p_instance->history.sensor_loss_active)
        {
            p_instance->history.sensor_loss_recovery_pending = true;
        }
        p_instance->history.last_valid_feedback = *p_feedback;
        p_instance->history.last_valid_feedback_available = true;
        p_instance->history.sensor_loss_active = false;
        *p_effective_feedback = *p_feedback;
        return true;
    }

    if (!p_instance->history.last_valid_feedback_available)
    {
        return false;
    }
    if (!p_instance->history.sensor_loss_active)
    {
        p_instance->history.sensor_loss_start_ms = now_ms;
        p_instance->history.sensor_loss_active = true;
    }
    if ((now_ms - p_instance->history.sensor_loss_start_ms) >=
        PID_AUV_CONTROL_SENSOR_LOSS_GRACE_MS)
    {
        return false;
    }

    p_last_feedback = &p_instance->history.last_valid_feedback;
    *p_effective_feedback = *p_last_feedback;
    p_effective_feedback->imu_timestamp_ms = now_ms;
    p_effective_feedback->depth_timestamp_ms = now_ms;
    return true;
}

/**
 * @brief Bypass all closed loops and mix the four stick axes directly.
 */
static bool pid_auv_control_calculate_manual(
    pid_auv_control_t * const p_instance,
    const pid_auv_control_command_t * const p_command,
    int16_t * const p_motor_output)
{
    const float lx = thruster_mixer_apply_deadband(
        (float)p_command->lx * PID_AUV_CONTROL_STICK_SCALE,
        p_instance->config.stick_deadband);
    const float ly = thruster_mixer_apply_deadband(
        (float)p_command->ly * PID_AUV_CONTROL_STICK_SCALE,
        p_instance->config.stick_deadband);
    const float rx = thruster_mixer_apply_deadband(
        (float)p_command->rx * PID_AUV_CONTROL_STICK_SCALE,
        p_instance->config.stick_deadband);
    const float ry = thruster_mixer_apply_deadband(
        (float)p_command->ry * PID_AUV_CONTROL_STICK_SCALE,
        p_instance->config.stick_deadband);
    const float gear_scale = p_instance->config.gear_scale[p_command->gear];

    pid_auv_control_reset_pid_group(&p_instance->pid);
    (void)memset(
        &p_instance->calculation.mixer,
        0,
        sizeof(p_instance->calculation.mixer));
    p_instance->calculation.mixer.heave = ly *
        p_instance->config.heave_stick_direction *
        p_instance->config.manual_heave_output_limit * gear_scale;
    p_instance->calculation.mixer.yaw = lx *
        p_instance->config.yaw_stick_direction *
        p_instance->config.horizontal_output_limit * gear_scale;
    p_instance->calculation.mixer.sway = rx *
        p_instance->config.horizontal_output_limit * gear_scale;
    p_instance->calculation.mixer.surge = ry *
        p_instance->config.horizontal_output_limit * gear_scale;
    p_instance->history.surge_output =
        p_instance->calculation.mixer.surge;
    p_instance->history.sway_output =
        p_instance->calculation.mixer.sway;
    p_instance->history.previous_lx = lx;
    p_instance->history.previous_ly = ly;

    return thruster_mixer_calculate_with_feedback(
        &p_instance->config.mixer,
        &p_instance->calculation.mixer,
        p_motor_output,
        &p_instance->calculation.mixer_feedback);
}

/**
 * @brief 检查整个系统的控制指令是否合法
 * @param[in] p_command 待检查的控制指令
 * @return 指令合法返回 true，否则返回 false
 */
static bool pid_auv_control_command_is_valid(
    const pid_auv_control_command_t * const p_command)
{
    const uint8_t valid_flags = PID_AUV_CONTROL_FLAG_ARMED |
        PID_AUV_CONTROL_FLAG_ESTOP |
        PID_AUV_CONTROL_FLAG_DEPTH_TARGET |
        PID_AUV_CONTROL_FLAG_ATTITUDE;

    if ((NULL == p_command) ||
        (PID_AUV_CONTROL_GEAR_COUNT <= p_command->gear) ||
        (0U != (p_command->flags & (uint8_t)(~valid_flags))))
    {
        return false;
    }

    if ((-1000 > p_command->lx) || (1000 < p_command->lx) ||
        (-1000 > p_command->ly) || (1000 < p_command->ly) ||
        (-1000 > p_command->rx) || (1000 < p_command->rx) ||
        (-1000 > p_command->ry) || (1000 < p_command->ry))
    {
        return false;
    }

    if ((-18000 > p_command->roll_setpoint) ||
        (18000 < p_command->roll_setpoint) ||
        (-18000 > p_command->pitch_setpoint) ||
        (18000 < p_command->pitch_setpoint))
    {
        return false;
    }

    return ((0U == (p_command->flags &
                    PID_AUV_CONTROL_FLAG_DEPTH_TARGET)) ||
            (0 <= p_command->depth_setpoint));
}

/**
 * @brief 获取整个系统中指定单个 PID 环的可写状态
 * @param[in,out] p_group 整个系统的 PID 状态组
 * @param[in] loop 指定的 PID 控制环
 * @return 对应单环状态指针，参数错误时返回 NULL
 */
static pid_controller_t *pid_auv_control_pid_get(
    pid_auv_control_pid_group_t * const p_group,
    const pid_auv_control_pid_loop_t loop)
{
    if (NULL == p_group)
    {
        return NULL;
    }

    switch (loop)
    {
        case PID_AUV_LOOP_DEPTH_POSITION:
            return &p_group->depth_position;
        case PID_AUV_LOOP_DEPTH_VELOCITY:
            return &p_group->depth_velocity;
        case PID_AUV_LOOP_DEPTH_ACCELERATION:
            return &p_group->depth_acceleration;
        case PID_AUV_LOOP_ROLL_ANGLE:
            return &p_group->roll_angle;
        case PID_AUV_LOOP_ROLL_RATE:
            return &p_group->roll_rate;
        case PID_AUV_LOOP_PITCH_ANGLE:
            return &p_group->pitch_angle;
        case PID_AUV_LOOP_PITCH_RATE:
            return &p_group->pitch_rate;
        case PID_AUV_LOOP_YAW_ANGLE:
            return &p_group->yaw_angle;
        case PID_AUV_LOOP_YAW_RATE:
            return &p_group->yaw_rate;
        default:
            return NULL;
    }
}

/**
 * @brief 获取整个系统中指定单个 PID 环的可写参数
 * @param[in,out] p_group 整个系统的 PID 参数组
 * @param[in] loop 指定的 PID 控制环
 * @return 对应单环参数指针，参数错误时返回 NULL
 */
static pid_controller_config_t *pid_auv_control_pid_config_get(
    pid_auv_control_pid_config_t * const p_group,
    const pid_auv_control_pid_loop_t loop)
{
    if (NULL == p_group)
    {
        return NULL;
    }

    switch (loop)
    {//这些都是单个环的参数配置指针
        case PID_AUV_LOOP_DEPTH_POSITION:
            return &p_group->depth_position;
        case PID_AUV_LOOP_DEPTH_VELOCITY:
            return &p_group->depth_velocity;
        case PID_AUV_LOOP_DEPTH_ACCELERATION:
            return &p_group->depth_acceleration;
        case PID_AUV_LOOP_ROLL_ANGLE:
            return &p_group->roll_angle;
        case PID_AUV_LOOP_ROLL_RATE:
            return &p_group->roll_rate;
        case PID_AUV_LOOP_PITCH_ANGLE:
            return &p_group->pitch_angle;
        case PID_AUV_LOOP_PITCH_RATE:
            return &p_group->pitch_rate;
        case PID_AUV_LOOP_YAW_ANGLE:
            return &p_group->yaw_angle;
        case PID_AUV_LOOP_YAW_RATE:
            return &p_group->yaw_rate;
        default:
            return NULL;
    }
}

/**
 * @brief 获取整个系统中指定单个 PID 环的只读参数
 * @param[in] p_group 整个系统的 PID 参数组
 * @param[in] loop 指定的 PID 控制环
 * @return 对应单环只读参数指针，参数错误时返回 NULL
 */
static const pid_controller_config_t *
    pid_auv_control_pid_config_get_const(
        const pid_auv_control_pid_config_t * const p_group,
        const pid_auv_control_pid_loop_t loop)
{
    return pid_auv_control_pid_config_get(
        (pid_auv_control_pid_config_t *)p_group,
        loop);
}

/**
 * @brief 检查整个 AUV 控制系统的配置
 * @param[in] p_config 待检查的控制系统配置
 * @return 配置合法返回 true，否则返回 false
 */
static bool pid_auv_control_config_is_valid(
    const pid_auv_control_config_t * const p_config)
{
    uint32_t index = 0U;

    if ((NULL == p_config) ||
        !depth_estimator_config_is_valid(&p_config->estimator) ||
        !thruster_mixer_config_is_valid(&p_config->mixer))
    {
        return false;
    }//参数校验

    for (index = 0U; index < (uint32_t)PID_AUV_LOOP_COUNT; index++)
    {//9个环的参数校验
        if (!pid_controller_config_is_valid(
                pid_auv_control_pid_config_get_const(
                    &p_config->pid,
                    (pid_auv_control_pid_loop_t)index)))
        {
            return false;
        }
    }

    for (index = 0U; index < PID_AUV_CONTROL_GEAR_COUNT; index++)
    {//档位在0到1
        if (!pid_auv_control_float_is_valid(
                p_config->gear_scale[index]) ||
            (0.0F >= p_config->gear_scale[index]) ||
            (1.0F < p_config->gear_scale[index]))
        {
            return false;
        }
    }

    return (pid_auv_control_float_is_valid(//遥感死区检查
                p_config->stick_deadband) &&
            (0.0F <= p_config->stick_deadband) &&
            (1.0F > p_config->stick_deadband) &&
            pid_auv_control_float_is_valid(//水平输出检查
                p_config->horizontal_output_limit) &&
            (0.0F < p_config->horizontal_output_limit) &&
            pid_auv_control_float_is_valid(
                p_config->manual_heave_output_limit) &&
            (0.0F < p_config->manual_heave_output_limit) &&
            pid_auv_control_float_is_valid(//垂直速度总限幅检查
                p_config->vertical_velocity_limit_mps) &&
            (0.0F < p_config->vertical_velocity_limit_mps) &&
            pid_auv_control_float_is_valid(
                p_config->propeller_diameter_m) &&
            (0.0F < p_config->propeller_diameter_m) &&
            pid_auv_control_float_is_valid(
                p_config->surface_effect_critical_depth_ratio) &&
            (0.0F < p_config->surface_effect_critical_depth_ratio) &&
            pid_auv_control_float_is_valid(
                p_config->minimum_thrust_efficiency) &&
            (0.0F < p_config->minimum_thrust_efficiency) &&
            (1.0F >= p_config->minimum_thrust_efficiency) &&
            pid_auv_control_float_is_valid(
                p_config->propeller_depth_offset_m) &&
            pid_auv_control_float_is_valid(
                p_config->yaw_rate_limit_dps) &&//偏航速度限幅检查
            (0.0F < p_config->yaw_rate_limit_dps) &&
            pid_auv_control_float_is_valid(
                p_config->roll_acceleration_limit_dps2) &&
            (0.0F < p_config->roll_acceleration_limit_dps2) &&
            pid_auv_control_float_is_valid(
                p_config->pitch_acceleration_limit_dps2) &&
            (0.0F < p_config->pitch_acceleration_limit_dps2) &&
            pid_auv_control_float_is_valid(
                p_config->yaw_acceleration_limit_dps2) &&
            (0.0F < p_config->yaw_acceleration_limit_dps2) &&
            pid_auv_control_float_is_valid(
                p_config->yaw_brake_rate_threshold_dps) &&
            (0.0F < p_config->yaw_brake_rate_threshold_dps) &&
            (p_config->yaw_rate_limit_dps >=
             p_config->yaw_brake_rate_threshold_dps) &&
            ((1.0F == p_config->yaw_stick_direction) ||
             (-1.0F == p_config->yaw_stick_direction)) &&//偏航方向检查
            ((1.0F == p_config->heave_stick_direction) ||
             (-1.0F == p_config->heave_stick_direction)) &&
            (0U < p_config->yaw_brake_stable_count) &&
            (0U < p_config->imu_timeout_ms) &&//imu超时检查
            (0U < p_config->depth_timeout_ms) &&//深度超时检查
            (0U < p_config->command_timeout_ms));//指令超时
}

/**
 * @brief 填充单个 PID 控制环的默认参数
 * @param[out] p_config 单环 PID 参数输出
 * @param[in] kp 比例系数
 * @param[in] ki 积分系数
 * @param[in] kd 微分系数
 * @param[in] dead_band 误差死区
 * @param[in] max_output 最大输出绝对值
 * @param[in] integral_limit 积分输出限幅
 * @param[in] improvements PID 改进功能掩码
 */
static void pid_auv_control_fill_pid_config(
    pid_controller_config_t * const p_config,
    const float kp,
    const float ki,
    const float kd,
    const float dead_band,
    const float max_output,
    const float integral_limit,
    const uint32_t improvements)
{
    p_config->kp = kp;
    p_config->ki = ki;
    p_config->kd = kd;
    p_config->max_output = max_output;
    p_config->dead_band = dead_band;
    p_config->improvements = improvements;
    p_config->integral_limit = integral_limit;
    p_config->coefficient_a = PID_AUV_CONTROL_PID_COEFFICIENT_A;
    p_config->coefficient_b = PID_AUV_CONTROL_PID_COEFFICIENT_B;
    p_config->output_lpf_rc = PID_AUV_CONTROL_PID_OUTPUT_LPF_RC;
    p_config->derivative_lpf_rc =
        PID_AUV_CONTROL_PID_DERIVATIVE_LPF_RC;
}

/**
 * @brief 设置整个系统各 PID 控制环的默认参数
 * @param[out] p_config 整个系统的 PID 参数组
 */
static void pid_auv_control_set_pid_defaults(
    pid_auv_control_pid_config_t * const p_config)
{
    pid_auv_control_fill_pid_config(
        &p_config->depth_position,
        PID_AUV_CONTROL_DEPTH_POSITION_KP,
        PID_AUV_CONTROL_DEPTH_POSITION_KI,
        PID_AUV_CONTROL_DEPTH_POSITION_KD,
        PID_AUV_CONTROL_PID_DEAD_BAND,
        PID_AUV_CONTROL_DEPTH_POSITION_MAX_OUTPUT,
        PID_AUV_CONTROL_DEPTH_POSITION_INT_LIMIT,
        PID_AUV_CONTROL_DEPTH_POSITION_IMPROVEMENTS);
    pid_auv_control_fill_pid_config(
        &p_config->depth_velocity,
        PID_AUV_CONTROL_DEPTH_VELOCITY_KP,
        PID_AUV_CONTROL_DEPTH_VELOCITY_KI,
        PID_AUV_CONTROL_DEPTH_VELOCITY_KD,
        PID_AUV_CONTROL_PID_DEAD_BAND,
        PID_AUV_CONTROL_DEPTH_VELOCITY_MAX_OUTPUT,
        PID_AUV_CONTROL_DEPTH_VELOCITY_INT_LIMIT,
        PID_AUV_CONTROL_DEPTH_VELOCITY_IMPROVEMENTS);
    pid_auv_control_fill_pid_config(
        &p_config->depth_acceleration,
        PID_AUV_CONTROL_DEPTH_ACCELERATION_KP,
        PID_AUV_CONTROL_DEPTH_ACCELERATION_KI,
        PID_AUV_CONTROL_DEPTH_ACCELERATION_KD,
        PID_AUV_CONTROL_PID_DEAD_BAND,
        PID_AUV_CONTROL_DEPTH_ACCELERATION_MAX_OUTPUT,
        PID_AUV_CONTROL_DEPTH_ACCELERATION_INT_LIMIT,
        PID_AUV_CONTROL_DEPTH_ACCELERATION_IMPROVEMENTS);
    pid_auv_control_fill_pid_config(
        &p_config->roll_angle,
        PID_AUV_CONTROL_ROLL_ANGLE_KP,
        PID_AUV_CONTROL_ROLL_ANGLE_KI,
        PID_AUV_CONTROL_ROLL_ANGLE_KD,
        PID_AUV_CONTROL_ROLL_ANGLE_DEAD_BAND,
        PID_AUV_CONTROL_ROLL_ANGLE_MAX_OUTPUT,
        PID_AUV_CONTROL_ROLL_ANGLE_INT_LIMIT,
        PID_AUV_CONTROL_ROLL_ANGLE_IMPROVEMENTS);
    pid_auv_control_fill_pid_config(
        &p_config->roll_rate,
        PID_AUV_CONTROL_ROLL_RATE_KP,
        PID_AUV_CONTROL_ROLL_RATE_KI,
        PID_AUV_CONTROL_ROLL_RATE_KD,
        PID_AUV_CONTROL_PID_DEAD_BAND,
        PID_AUV_CONTROL_ROLL_RATE_MAX_OUTPUT,
        PID_AUV_CONTROL_ROLL_RATE_INT_LIMIT,
        PID_AUV_CONTROL_ROLL_RATE_IMPROVEMENTS);
    pid_auv_control_fill_pid_config(
        &p_config->pitch_angle,
        PID_AUV_CONTROL_PITCH_ANGLE_KP,
        PID_AUV_CONTROL_PITCH_ANGLE_KI,
        PID_AUV_CONTROL_PITCH_ANGLE_KD,
        PID_AUV_CONTROL_PITCH_ANGLE_DEAD_BAND,
        PID_AUV_CONTROL_PITCH_ANGLE_MAX_OUTPUT,
        PID_AUV_CONTROL_PITCH_ANGLE_INT_LIMIT,
        PID_AUV_CONTROL_PITCH_ANGLE_IMPROVEMENTS);
    pid_auv_control_fill_pid_config(
        &p_config->pitch_rate,
        PID_AUV_CONTROL_PITCH_RATE_KP,
        PID_AUV_CONTROL_PITCH_RATE_KI,
        PID_AUV_CONTROL_PITCH_RATE_KD,
        PID_AUV_CONTROL_PID_DEAD_BAND,
        PID_AUV_CONTROL_PITCH_RATE_MAX_OUTPUT,
        PID_AUV_CONTROL_PITCH_RATE_INT_LIMIT,
        PID_AUV_CONTROL_PITCH_RATE_IMPROVEMENTS);
    pid_auv_control_fill_pid_config(
        &p_config->yaw_angle,
        PID_AUV_CONTROL_YAW_ANGLE_KP,
        PID_AUV_CONTROL_YAW_ANGLE_KI,
        PID_AUV_CONTROL_YAW_ANGLE_KD,
        PID_AUV_CONTROL_YAW_ANGLE_DEAD_BAND,
        PID_AUV_CONTROL_YAW_ANGLE_MAX_OUTPUT,
        PID_AUV_CONTROL_YAW_ANGLE_INT_LIMIT,
        PID_AUV_CONTROL_YAW_ANGLE_IMPROVEMENTS);
    pid_auv_control_fill_pid_config(
        &p_config->yaw_rate,
        PID_AUV_CONTROL_YAW_RATE_KP,
        PID_AUV_CONTROL_YAW_RATE_KI,
        PID_AUV_CONTROL_YAW_RATE_KD,
        PID_AUV_CONTROL_PID_DEAD_BAND,
        PID_AUV_CONTROL_YAW_RATE_MAX_OUTPUT,
        PID_AUV_CONTROL_YAW_RATE_INT_LIMIT,
        PID_AUV_CONTROL_YAW_RATE_IMPROVEMENTS);
}

/**
 * @brief 初始化整个系统中的全部 PID 控制环
 * @param[out] p_group 整个系统的 PID 状态组
 */
static void pid_auv_control_init_pid_group(
    pid_auv_control_pid_group_t * const p_group)
{
    uint32_t index = 0U;

    for (index = 0U; index < (uint32_t)PID_AUV_LOOP_COUNT; index++)
    {
        pid_controller_init(pid_auv_control_pid_get(
            p_group,
            (pid_auv_control_pid_loop_t)index));
    }
}

/**
 * @brief 复位整个系统中的全部 PID 控制环
 * @param[out] p_group 整个系统的 PID 状态组
 */
static void pid_auv_control_reset_pid_group(
    pid_auv_control_pid_group_t * const p_group)
{
    uint32_t index = 0U;

    for (index = 0U; index < (uint32_t)PID_AUV_LOOP_COUNT; index++)
    {
        pid_controller_reset(pid_auv_control_pid_get(
            p_group,
            (pid_auv_control_pid_loop_t)index));
    }
}

/**
 * @brief 获取整个 AUV PID 控制系统的默认配置
 *
 * 包括 9 环 PID 参数、深度估算器参数、混控矩阵、档位比例、
 * 摇杆死区、输出限幅、超时参数等全部配置项的默认值。
 *
 * @param[out] p_config 控制系统配置输出，为 NULL 时直接返回
 */
void pid_auv_control_get_default_config(
    pid_auv_control_config_t * const p_config)
{
    if (NULL == p_config)
    {
        return;
    }

    (void)memset(p_config, 0, sizeof(*p_config));
    pid_auv_control_set_pid_defaults(&p_config->pid);
    p_config->estimator.gravity_mps2 = PID_AUV_CONTROL_GRAVITY_MPS2;
    p_config->estimator.acceleration_noise =
        PID_AUV_CONTROL_ACCELERATION_NOISE;
    p_config->estimator.depth_noise = PID_AUV_CONTROL_DEPTH_NOISE;
    thruster_mixer_get_default_config(&p_config->mixer);
    p_config->gear_scale[0] = PID_AUV_CONTROL_GEAR_SCALE_1;
    p_config->gear_scale[1] = PID_AUV_CONTROL_GEAR_SCALE_2;
    p_config->gear_scale[2] = PID_AUV_CONTROL_GEAR_SCALE_3;
    p_config->stick_deadband = PID_AUV_CONTROL_STICK_DEAD_BAND;
    p_config->horizontal_output_limit =
        PID_AUV_CONTROL_HORIZONTAL_OUTPUT_LIMIT;
    p_config->manual_heave_output_limit =
        PID_AUV_CONTROL_MANUAL_HEAVE_OUTPUT_LIMIT;
    p_config->vertical_velocity_limit_mps =
        PID_AUV_CONTROL_VERTICAL_VELOCITY_LIMIT;
    p_config->propeller_diameter_m =
        PID_AUV_CONTROL_PROPELLER_DIAMETER_M;
    p_config->surface_effect_critical_depth_ratio =
        PID_AUV_CONTROL_SURFACE_EFFECT_CRITICAL_DEPTH_RATIO;
    p_config->minimum_thrust_efficiency =
        PID_AUV_CONTROL_MINIMUM_THRUST_EFFICIENCY;
    p_config->propeller_depth_offset_m =
        PID_AUV_CONTROL_PROPELLER_DEPTH_OFFSET_M;
    p_config->yaw_rate_limit_dps = PID_AUV_CONTROL_YAW_RATE_LIMIT;
    p_config->roll_acceleration_limit_dps2 =
        PID_AUV_CONTROL_ROLL_ACCELERATION_LIMIT;
    p_config->pitch_acceleration_limit_dps2 =
        PID_AUV_CONTROL_PITCH_ACCELERATION_LIMIT;
    p_config->yaw_acceleration_limit_dps2 =
        PID_AUV_CONTROL_YAW_ACCELERATION_LIMIT;
    p_config->yaw_brake_rate_threshold_dps =
        PID_AUV_CONTROL_YAW_BRAKE_RATE_THRESHOLD;
    p_config->yaw_stick_direction =
        PID_AUV_CONTROL_YAW_STICK_DIRECTION;
    p_config->heave_stick_direction =
        PID_AUV_CONTROL_HEAVE_STICK_DIRECTION;
    p_config->yaw_brake_stable_count =
        PID_AUV_CONTROL_YAW_BRAKE_STABLE_COUNT;
    p_config->imu_timeout_ms = PID_AUV_CONTROL_IMU_TIMEOUT_MS;
    p_config->depth_timeout_ms = PID_AUV_CONTROL_DEPTH_TIMEOUT_MS;
    p_config->command_timeout_ms = PID_AUV_CONTROL_COMMAND_TIMEOUT_MS;
}

/**
 * @brief 初始化不依赖硬件回调的整个 AUV 控制系统
 *
 * 传入配置为 NULL 时自动加载默认配置。已注册的实例不可重复初始化。
 * 初始化后内部所有 PID 环状态归零、深度估算器复位。
 *
 * @param[out] p_instance AUV 控制系统实例
 * @param[in] p_config 控制系统配置，可为 NULL（使用默认值）
 * @return PID_AUV_CONTROL_OK 成功，ERROR_PARAMETER 参数非法或已注册
 */
pid_auv_control_status_t pid_auv_control_init(
    pid_auv_control_t * const p_instance,
    const pid_auv_control_config_t * const p_config)
{
    pid_auv_control_config_t default_config = {0};
    const pid_auv_control_config_t *p_selected_config = p_config;

    if ((NULL == p_instance) || p_instance->registered)
    {
        return PID_AUV_CONTROL_ERROR_PARAMETER;
    }
    if (NULL == p_selected_config)
    {
        pid_auv_control_get_default_config(&default_config);
        p_selected_config = &default_config;
    }
    if (!pid_auv_control_config_is_valid(p_selected_config))
    {
        return PID_AUV_CONTROL_ERROR_PARAMETER;
    }

    (void)memset(p_instance, 0, sizeof(*p_instance));
    p_instance->config = *p_selected_config;
    pid_auv_control_init_pid_group(&p_instance->pid);
    p_instance->initialized = true;
    return PID_AUV_CONTROL_OK;
}

/**
 * @brief 复位整个 AUV 控制系统的运行状态
 *
 * 清零 9 环 PID、深度估算器、控制目标、中间计算量、历史数据，
 * 并清除解锁标志。不改变配置和外部接口注册。
 *
 * @param[in,out] p_instance AUV 控制系统实例
 */
void pid_auv_control_reset(pid_auv_control_t * const p_instance)
{
    uint8_t next_yaw_start_motor = 0U;

    if ((NULL == p_instance) || !p_instance->initialized)
    {
        return;
    }

    next_yaw_start_motor = p_instance->history.yaw_next_start_motor;
    pid_auv_control_reset_pid_group(&p_instance->pid);
    depth_estimator_reset(&p_instance->estimator);
    (void)memset(&p_instance->target, 0, sizeof(p_instance->target));
    (void)memset(
        &p_instance->calculation,
        0,
        sizeof(p_instance->calculation));
    (void)memset(&p_instance->history, 0, sizeof(p_instance->history));
    p_instance->history.yaw_next_start_motor =
        (uint8_t)(next_yaw_start_motor % THRUSTER_MIXER_HORIZONTAL_COUNT);
    p_instance->armed = false;
}

/**
 * @brief Reset runtime feedback state without losing a latched target.
 *        传感器暂时失效时复位运行状态，但保留已经锁存的控制目标。
 */
static void pid_auv_control_reset_preserve_target(
    pid_auv_control_t * const p_instance)
{
    pid_auv_control_target_t target = {0};
    pid_auv_control_history_t history = {0};

    if ((NULL == p_instance) || !p_instance->initialized)
    {
        return;
    }

    target = p_instance->target;
    history = p_instance->history;
    pid_auv_control_reset(p_instance);
    p_instance->target = target;
    p_instance->history.yaw_episode_start_motor =
        history.yaw_episode_start_motor;
    p_instance->history.yaw_next_start_motor =
        history.yaw_next_start_motor;
}

static void pid_auv_control_stop_preserve_target(
    pid_auv_control_t * const p_instance)
{
    if ((NULL == p_instance) || !p_instance->initialized)
    {
        return;
    }
    if (p_instance->registered &&
        (NULL != p_instance->interface.pf_motor_stop_all))
    {
        p_instance->interface.pf_motor_stop_all(
            p_instance->interface.p_context);
    }
    pid_auv_control_reset_preserve_target(p_instance);
}

/**
 * @brief 根据传感器反馈和控制指令，计算八个推进器的输出值
 *
 * 串级 PID 架构（深度 3 环 + 姿态 3×2 环 = 9 环）:
 *
 * 深度回路（外→内）:
 *   depth_position → depth_velocity → depth_acceleration → 混控升沉
 * 姿态回路（外→内）:
 *   roll_angle → roll_rate → 混控横滚
 *   pitch_angle → pitch_rate → 混控俯仰
 *   yaw_angle → yaw_rate → 混控偏航
 * 开环运动:
 *   rx → 混控前后(surge) / ry → 混控左右(sway)
 *
 * 条件处理:
 * - 有深度指令 → 位置环闭环；LY 摇杆操作 → 速度开环；都不动 → 位置锁定
 * - 有偏航指令 → 角度环闭环；LX 摇杆操作 → 速度开环+刹车；都不动 → 航向锁定
 *
 * @param[in,out] p_instance AUV 控制系统实例
 * @param[in] p_feedback 本周期传感器反馈
 * @param[in] p_command 本周期控制指令
 * @param[in] dt_s 控制周期，单位 s
 * @param[out] p_motor_output 八推进器输出数组
 * @return PID_AUV_CONTROL_OK 正常，其他为对应错误状态
 */
pid_auv_control_status_t pid_auv_control_calculate(
    pid_auv_control_t * const p_instance,
    const pid_auv_control_feedback_t * const p_feedback,
    const pid_auv_control_command_t * const p_command,
    const float dt_s,
    int16_t * const p_motor_output)
{
    depth_estimator_input_t estimator_input = {0};
    float estimated_depth_m = 0.0F;
    float vertical_velocity_mps = 0.0F;
    float vertical_acceleration_mps2 = 0.0F;
    float lx = 0.0F;
    float ly = 0.0F;
    float rx = 0.0F;
    float ry = 0.0F;
    float gear_scale = 0.0F;
    bool depth_control_active = false;
    bool yaw_angle_control = false;
    bool manual_yaw_control = false;
    attitude_math_rate_t euler_rate_target = {0};
    attitude_math_rate_t body_rate_target = {0};

    // pid_auv_control_command_is_valid: 校验指令结构、FLAG、摇杆范围、深度目标合法性
    // pid_auv_control_float_is_valid: 校验浮点数非NaN且绝对值<1e6
    if ((NULL == p_instance) || !p_instance->initialized ||
        (NULL == p_motor_output) ||
        !pid_auv_control_command_is_valid(p_command) ||
        !pid_auv_control_float_is_valid(dt_s) || (0.0F >= dt_s))
    {
        return PID_AUV_CONTROL_ERROR_PARAMETER;
    }
    // memset: 将电机输出数组清零
    (void)memset(
        p_motor_output,
        0,
        sizeof(int16_t) * PID_AUV_CONTROL_MOTOR_COUNT);

    // 未解锁或急停 → 复位所有PID环并返回错误
    if ((0U == (p_command->flags & PID_AUV_CONTROL_FLAG_ARMED)) ||
        (0U != (p_command->flags & PID_AUV_CONTROL_FLAG_ESTOP)))
    {
        pid_auv_control_reset_preserve_target(p_instance);
        return PID_AUV_CONTROL_ERROR_STATE;
    }
    // pid_auv_control_feedback_is_valid: 校验IMU和深度数据有效性
    if (!pid_auv_control_feedback_is_valid(p_feedback))
    {
        pid_auv_control_reset_preserve_target(p_instance);
        return PID_AUV_CONTROL_ERROR_FEEDBACK;
    }

    /* Pressure is authoritative for depth control. Feed a zero-acceleration
     * model to the local filter so velocity comes only from pressure samples
     * and a diverged inertial acceleration cannot drive the depth loops. */
    estimator_input.acc_z_mps2 = -p_instance->config.estimator.gravity_mps2;
    estimator_input.depth_m = (float)p_feedback->depth_mm *
        PID_AUV_CONTROL_DEPTH_MM_TO_M;
    estimator_input.depth_timestamp_ms = p_feedback->depth_timestamp_ms;
    if (!depth_estimator_update(
            &p_instance->estimator,
            &estimator_input,
            &p_instance->config.estimator,
            dt_s))
    {
        pid_auv_control_reset_preserve_target(p_instance);
        return PID_AUV_CONTROL_ERROR_FEEDBACK;
    }
    estimated_depth_m = estimator_input.depth_m;
    vertical_velocity_mps = p_instance->estimator.velocity_mps;
    vertical_acceleration_mps2 = 0.0F;

    p_instance->calculation.thrust_efficiency =
        pid_auv_control_calculate_thrust_efficiency(
            &p_instance->config,
            estimated_depth_m,
            &p_instance->calculation.propeller_depth_m);
    p_instance->calculation.thrust_compensation_gain =
        1.0F / p_instance->calculation.thrust_efficiency;

    // thruster_mixer_apply_deadband: 死区内归零，死区外线性映射到[0,1]
    lx = thruster_mixer_apply_deadband(
        (float)p_command->lx * PID_AUV_CONTROL_STICK_SCALE,
        p_instance->config.stick_deadband);
    ly = thruster_mixer_apply_deadband(
        (float)p_command->ly * PID_AUV_CONTROL_STICK_SCALE,
        p_instance->config.stick_deadband);
    rx = thruster_mixer_apply_deadband(
        (float)p_command->rx * PID_AUV_CONTROL_STICK_SCALE,
        p_instance->config.stick_deadband);
    ry = thruster_mixer_apply_deadband(
        (float)p_command->ry * PID_AUV_CONTROL_STICK_SCALE,
        p_instance->config.stick_deadband);
    gear_scale = p_instance->config.gear_scale[p_command->gear];

    p_instance->target.roll_deg = (float)p_command->roll_setpoint *
        PID_AUV_CONTROL_ANGLE_SCALE;
    p_instance->target.pitch_deg = (float)p_command->pitch_setpoint *
        PID_AUV_CONTROL_ANGLE_SCALE;

    if (0U != (p_command->flags & PID_AUV_CONTROL_FLAG_DEPTH_TARGET))
    {
        p_instance->target.depth_m =
            (float)p_command->depth_setpoint *
            PID_AUV_CONTROL_DEPTH_MM_TO_M;
        p_instance->target.depth_valid = true;
        // pid_controller_calculate: 深度位置环 → 输出期望垂向速度
        p_instance->calculation.target_depth_velocity_mps =
            pid_controller_calculate(
                &p_instance->pid.depth_position,
                &p_instance->config.pid.depth_position,
                estimated_depth_m,
                p_instance->target.depth_m,
                dt_s);
    }
    else if (0.0F != ly)
    {
        // LY摇杆操作 → 直接映射升沉量，不运行深度三级PID
        p_instance->calculation.target_depth_velocity_mps = 0.0F;
        p_instance->calculation.target_depth_acceleration_mps2 = 0.0F;
        p_instance->calculation.mixer.heave =
            ly * p_instance->config.heave_stick_direction *
            p_instance->config.manual_heave_output_limit * gear_scale;
        p_instance->target.depth_valid = false;
        // 清空定深状态，回中后从当前深度无扰切入三级PID
        pid_controller_reset(&p_instance->pid.depth_position);
        pid_controller_reset(&p_instance->pid.depth_velocity);
        pid_controller_reset(&p_instance->pid.depth_acceleration);
    }
    else
    {
        // 无指令、无摇杆 → 深度位置锁定
        if (!p_instance->target.depth_valid ||
            (0.0F != p_instance->history.previous_ly))
        {
            p_instance->target.depth_m =
                estimated_depth_m; // 用当前深度作为新目标锁定位置
            p_instance->target.depth_valid = true;
            pid_controller_reset(&p_instance->pid.depth_position);
            pid_controller_reset(&p_instance->pid.depth_velocity);
            pid_controller_reset(&p_instance->pid.depth_acceleration);
        }
        // pid_controller_calculate: 深度位置环 → 输出期望垂向速度
        p_instance->calculation.target_depth_velocity_mps =
            pid_controller_calculate(
                &p_instance->pid.depth_position,
                &p_instance->config.pid.depth_position,
                estimated_depth_m,
                p_instance->target.depth_m,
                dt_s);
    }

    depth_control_active = (0.0F == ly) ||
        (0U != (p_command->flags & PID_AUV_CONTROL_FLAG_DEPTH_TARGET));
    if (depth_control_active)
    {
        // 定深模式运行速度环和加速度环；手动升沉时保持旁路
        p_instance->calculation.target_depth_acceleration_mps2 =
            pid_controller_calculate(
                &p_instance->pid.depth_velocity,
                &p_instance->config.pid.depth_velocity,
                vertical_velocity_mps,
                p_instance->calculation.target_depth_velocity_mps,
                dt_s);
        p_instance->calculation.mixer.heave = pid_controller_calculate(
            &p_instance->pid.depth_acceleration,
            &p_instance->config.pid.depth_acceleration,
            vertical_acceleration_mps2,
            p_instance->calculation.target_depth_acceleration_mps2,
            dt_s);
        p_instance->calculation.mixer.heave *=
            p_instance->calculation.thrust_compensation_gain;
    }

    // Roll angle outer loop -> desired roll rate.
    p_instance->calculation.target_roll_rate_dps =
        pid_controller_calculate(
            &p_instance->pid.roll_angle,
            &p_instance->config.pid.roll_angle,
            p_feedback->roll_deg,
            p_instance->target.roll_deg,
            dt_s);
    // Pitch angle outer loop -> desired pitch rate.
    p_instance->calculation.target_pitch_rate_dps =
        pid_controller_calculate(
            &p_instance->pid.pitch_angle,
            &p_instance->config.pid.pitch_angle,
            p_feedback->pitch_deg,
            p_instance->target.pitch_deg,
            dt_s);

    if (0U != (p_command->flags & PID_AUV_CONTROL_FLAG_ATTITUDE))
    {
        p_instance->target.yaw_deg =
            (float)p_command->yaw_setpoint *
            PID_AUV_CONTROL_ANGLE_SCALE;
        p_instance->target.yaw_valid = true;
        p_instance->history.yaw_braking = false;
        p_instance->history.yaw_brake_count = 0U;
        yaw_angle_control = true;
    }
    else if (0.0F != lx)
    {
        // LX摇杆操作：直接控制偏航混控，旁路偏航角度环和角速度环
        manual_yaw_control = true;
        p_instance->calculation.target_yaw_rate_dps = 0.0F;
        p_instance->target.yaw_valid = false;
        p_instance->history.yaw_braking = false;
        p_instance->history.yaw_brake_count = 0U;
        pid_controller_reset(&p_instance->pid.yaw_angle);
        pid_controller_reset(&p_instance->pid.yaw_rate);
    }
    else
    {
        if (!p_instance->armed && !p_instance->target.yaw_valid)
        {
            // 每次有效解锁沿锁存当时航向；反馈恢复时保留原锁存值
            p_instance->target.yaw_deg = p_feedback->yaw_deg;
            p_instance->target.yaw_valid = true;
            pid_controller_reset(&p_instance->pid.yaw_angle);
        }
        if (0.0F != p_instance->history.previous_lx)
        {
            // 摇杆刚松开，先进入角速度制动，不立即锁定航向
            p_instance->history.yaw_braking = true;
            p_instance->history.yaw_brake_count = 0U;
            p_instance->target.yaw_valid = false;
            pid_controller_reset(&p_instance->pid.yaw_angle);
        }

        if (p_instance->history.yaw_braking)
        {
            p_instance->calculation.target_yaw_rate_dps = 0.0F;
            if ((pid_auv_control_abs(p_feedback->gyro_z_dps) <=
                 p_instance->config.yaw_brake_rate_threshold_dps) &&
                (pid_auv_control_abs(
                    p_instance->history.yaw_rate_target_dps) <=
                 p_instance->config.yaw_brake_rate_threshold_dps))
            {
                p_instance->history.yaw_brake_count++;
            }
            else
            {
                p_instance->history.yaw_brake_count = 0U;
            }

            if (p_instance->history.yaw_brake_count >=
                p_instance->config.yaw_brake_stable_count)
            {
                p_instance->history.yaw_braking = false;
                p_instance->history.yaw_brake_count = 0U;
                p_instance->target.yaw_deg = p_feedback->yaw_deg;
                p_instance->target.yaw_valid = true;
                pid_controller_reset(&p_instance->pid.yaw_angle);
                yaw_angle_control = true;
            }
        }
        else
        {
            if (!p_instance->target.yaw_valid)
            {
                p_instance->target.yaw_deg = p_feedback->yaw_deg;
                p_instance->target.yaw_valid = true;
                pid_controller_reset(&p_instance->pid.yaw_angle);
            }
            yaw_angle_control = true;
        }
    }

    if (yaw_angle_control)
    {
        // 航向误差归一化到 [-180, 180]，防止跨零度误判
        const float yaw_error = pid_auv_control_wrap_angle(
            p_instance->target.yaw_deg - p_feedback->yaw_deg);

        p_instance->calculation.target_yaw_rate_dps =
            pid_controller_calculate(
                &p_instance->pid.yaw_angle,
                &p_instance->config.pid.yaw_angle,
                0.0F,
                yaw_error,
                dt_s);
    }

    // 限制欧拉目标角速度变化，避免姿态内环目标瞬间跳变
    p_instance->calculation.target_roll_rate_dps =
        pid_auv_control_slew(
            p_instance->calculation.target_roll_rate_dps,
            p_instance->history.roll_rate_target_dps,
            p_instance->config.roll_acceleration_limit_dps2,
            dt_s);
    p_instance->calculation.target_pitch_rate_dps =
        pid_auv_control_slew(
            p_instance->calculation.target_pitch_rate_dps,
            p_instance->history.pitch_rate_target_dps,
            p_instance->config.pitch_acceleration_limit_dps2,
            dt_s);
    p_instance->calculation.target_yaw_rate_dps =
        pid_auv_control_slew(
            p_instance->calculation.target_yaw_rate_dps,
            p_instance->history.yaw_rate_target_dps,
            p_instance->config.yaw_acceleration_limit_dps2,
            dt_s);
    p_instance->history.roll_rate_target_dps =
        p_instance->calculation.target_roll_rate_dps;
    p_instance->history.pitch_rate_target_dps =
        p_instance->calculation.target_pitch_rate_dps;
    p_instance->history.yaw_rate_target_dps =
        p_instance->calculation.target_yaw_rate_dps;

    // 欧拉角导数必须先转换为 FRD 机体系 p/q/r，再与陀螺比较
    euler_rate_target.x_dps =
        p_instance->calculation.target_roll_rate_dps;
    euler_rate_target.y_dps =
        p_instance->calculation.target_pitch_rate_dps;
    euler_rate_target.z_dps =
        p_instance->calculation.target_yaw_rate_dps;
    if (!attitude_math_euler_rate_to_body_rate(
            p_feedback->roll_deg,
            p_feedback->pitch_deg,
            &euler_rate_target,
            &body_rate_target))
    {
        pid_auv_control_reset_preserve_target(p_instance);
        return PID_AUV_CONTROL_ERROR_PARAMETER;
    }
    p_instance->calculation.target_body_p_dps = body_rate_target.x_dps;
    p_instance->calculation.target_body_q_dps = body_rate_target.y_dps;
    p_instance->calculation.target_body_r_dps = body_rate_target.z_dps;

    // pid_controller_calculate: 横滚角速度环 → 输出混控横滚分量
    p_instance->calculation.mixer.roll = pid_controller_calculate(
        &p_instance->pid.roll_rate,
        &p_instance->config.pid.roll_rate,
        p_feedback->gyro_x_dps,
        p_instance->calculation.target_body_p_dps,
        dt_s);
    // pid_controller_calculate: 俯仰角速度环 → 输出混控俯仰分量
    p_instance->calculation.mixer.pitch = pid_controller_calculate(
        &p_instance->pid.pitch_rate,
        &p_instance->config.pid.pitch_rate,
        p_feedback->gyro_y_dps,
        p_instance->calculation.target_body_q_dps,
        dt_s);
    // pid_controller_calculate: 偏航角速度环 → 输出混控偏航分量
    if (manual_yaw_control)
    {
        p_instance->calculation.mixer.yaw =
            lx * p_instance->config.yaw_stick_direction *
            p_instance->config.mixer.yaw_limit * gear_scale;
    }
    else
    {
        p_instance->calculation.mixer.yaw = pid_controller_calculate(
            &p_instance->pid.yaw_rate,
            &p_instance->config.pid.yaw_rate,
            p_feedback->gyro_z_dps,
            p_instance->calculation.target_body_r_dps,
            dt_s);
    }
    pid_auv_control_update_yaw_staging(
        p_instance,
        p_instance->calculation.mixer.yaw);

    // 水平控制量直接跟随摇杆目标，松杆进入死区时当周期归零
    p_instance->history.surge_output =
        ry * p_instance->config.horizontal_output_limit * gear_scale;
    p_instance->history.sway_output =
        rx * p_instance->config.horizontal_output_limit * gear_scale;
    p_instance->calculation.mixer.surge =
        p_instance->history.surge_output;
    p_instance->calculation.mixer.sway =
        p_instance->history.sway_output;

    // thruster_mixer_calculate: 六自由度→八推进器混控矩阵计算，水平/垂直组独立降饱和
    if (!thruster_mixer_calculate_with_feedback(
            &p_instance->config.mixer,
            &p_instance->calculation.mixer,
            p_motor_output,
            &p_instance->calculation.mixer_feedback))
    {
        pid_auv_control_reset_preserve_target(p_instance);
        return PID_AUV_CONTROL_ERROR_PARAMETER;
    }

    // 垂直组饱和反馈传播到三级深度环，防止级联控制器继续同向积分
    if (depth_control_active)
    {
        pid_controller_apply_saturation_feedback(
            &p_instance->pid.depth_position,
            p_instance->calculation.mixer_feedback.vertical_scale);
        pid_controller_apply_saturation_feedback(
            &p_instance->pid.depth_velocity,
            p_instance->calculation.mixer_feedback.vertical_scale);
        pid_controller_apply_saturation_feedback(
            &p_instance->pid.depth_acceleration,
            p_instance->calculation.mixer_feedback.vertical_scale);
    }
    pid_controller_apply_saturation_feedback(
        &p_instance->pid.roll_rate,
        p_instance->calculation.mixer_feedback.vertical_scale *
        p_instance->calculation.mixer_feedback.roll_pitch_scale);
    pid_controller_apply_saturation_feedback(
        &p_instance->pid.pitch_rate,
        p_instance->calculation.mixer_feedback.vertical_scale *
        p_instance->calculation.mixer_feedback.roll_pitch_scale);
    pid_controller_apply_saturation_feedback(
        &p_instance->pid.yaw_rate,
        p_instance->calculation.mixer_feedback.horizontal_scale *
        p_instance->calculation.mixer_feedback.yaw_scale);

    p_instance->history.previous_lx = lx;
    p_instance->history.previous_ly = ly;
    p_instance->armed = true;
    return PID_AUV_CONTROL_OK;
}

/**
 * @brief 为整个 AUV 控制系统注册外部资源接口（反馈读取、电机写入、全停、时基）
 *
 * 注册时会调用 init 初始化内部状态。已注册的实例不可重复注册。
 *
 * @param[out] p_instance AUV 控制系统实例
 * @param[in] p_interface 外部资源接口（四个回调函数 + 上下文指针）
 * @param[in] p_config 控制系统配置，可为 NULL（使用默认值）
 * @return PID_AUV_CONTROL_OK 成功，ERROR_PARAMETER 接口缺失，ERROR_STATE 已注册
 */
pid_auv_control_status_t pid_auv_control_register(
    pid_auv_control_t * const p_instance,
    const pid_auv_control_interface_t * const p_interface,
    const pid_auv_control_config_t * const p_config)
{
    pid_auv_control_status_t status = PID_AUV_CONTROL_OK;

    if ((NULL == p_instance) || (NULL == p_interface) ||
        (NULL == p_interface->pf_feedback_read) ||
        (NULL == p_interface->pf_motor_write) ||
        (NULL == p_interface->pf_motor_stop_all) ||
        (NULL == p_interface->pf_tick_get_ms))
    {
        return PID_AUV_CONTROL_ERROR_PARAMETER;
    }
    if (p_instance->registered)
    {
        return PID_AUV_CONTROL_ERROR_STATE;
    }

    status = pid_auv_control_init(p_instance, p_config);
    if (PID_AUV_CONTROL_OK != status)
    {
        return status;
    }
    p_instance->interface = *p_interface;
    p_instance->registered = true;
    return PID_AUV_CONTROL_OK;
}

/**
 * @brief 停止整个 AUV 控制系统：调用全停回调并复位运行状态，保留控制目标
 * @param[in,out] p_instance AUV 控制系统实例
 */
void pid_auv_control_stop(pid_auv_control_t * const p_instance)
{
    if ((NULL == p_instance) || !p_instance->initialized)
    {
        return;
    }
    if (p_instance->registered &&
        (NULL != p_instance->interface.pf_motor_stop_all))
    {
        p_instance->interface.pf_motor_stop_all(
            p_instance->interface.p_context);
    }
    pid_auv_control_reset_preserve_target(p_instance);
}

/**
 * @brief 注销整个 AUV 控制系统：先停止推进器，再清零全部实例数据
 * @param[in,out] p_instance AUV 控制系统实例
 */
void pid_auv_control_unregister(pid_auv_control_t * const p_instance)
{
    if (NULL == p_instance)
    {
        return;
    }
    if (p_instance->registered)
    {
        pid_auv_control_stop(p_instance);
    }
    (void)memset(p_instance, 0, sizeof(*p_instance));
}

/**
 * @brief 查询整个 AUV 控制系统是否已注册外部接口
 * @param[in] p_instance AUV 控制系统实例
 * @return 已注册返回 true，否则返回 false
 */
bool pid_auv_control_is_registered(
    const pid_auv_control_t * const p_instance)
{
    return ((NULL != p_instance) && p_instance->registered);
}

/**
 * @brief 将整个系统的八推进器输出写入硬件接口
 * @param[in,out] p_instance AUV 控制系统实例
 * @param[in] p_output 八推进器输出数组
 * @return 推进器写入结果
 */
static pid_auv_control_status_t pid_auv_control_write_motors(
    pid_auv_control_t * const p_instance,
    const int16_t * const p_output)
{
    uint32_t index = 0U;

    for (index = 0U; index < PID_AUV_CONTROL_MOTOR_COUNT; index++)
    {
        if (!p_instance->interface.pf_motor_write(
                p_instance->interface.p_context,
                (uint8_t)index,
                p_output[index]))
        {
            pid_auv_control_stop_preserve_target(p_instance);
            return PID_AUV_CONTROL_ERROR_MOTOR;
        }
    }
    return PID_AUV_CONTROL_OK;
}

/**
 * @brief 执行一次完整的 AUV 控制周期：读取反馈 → 计算 → 写入推进器
 *
 * 安全检查包括：未解锁/急停/指令超时/反馈超时 → 停止推进器。
 * 控制周期 dt_s 由两次 execute 之间的时间差自动计算，当差距异常时
 * 回退到固定周期 PID_AUV_CONTROL_PERIOD_S。
 *
 * @param[in,out] p_instance AUV 控制系统实例
 * @param[in] p_command 当前控制指令
 * @param[in] link_active 通信链路有效标志，无效时停止推进器
 * @return PID_AUV_CONTROL_OK 正常，ERROR_STATE 未解锁/急停/超时，
 *         ERROR_FEEDBACK 传感器异常，ERROR_MOTOR 推进器写入失败
 */
pid_auv_control_status_t pid_auv_control_execute(
    pid_auv_control_t * const p_instance,
    const pid_auv_control_command_t * const p_command,
    const bool link_active)
{
    pid_auv_control_feedback_t feedback = {0};
    pid_auv_control_command_t effective_command = {0};
    int16_t motor_output[PID_AUV_CONTROL_MOTOR_COUNT] = {0};
    pid_auv_control_status_t status = PID_AUV_CONTROL_OK;
    float dt_s = PID_AUV_CONTROL_PERIOD_S;
    uint32_t now_ms = 0U;

    // pid_auv_control_command_is_valid: 校验指令结构、摇杆范围、FLAG合法性
    if ((NULL == p_instance) || !p_instance->registered ||
        !pid_auv_control_command_is_valid(p_command))
    {
        return PID_AUV_CONTROL_ERROR_PARAMETER;
    }

    // pf_tick_get_ms: 获取系统毫秒级时间戳
    now_ms = p_instance->interface.pf_tick_get_ms(
        p_instance->interface.p_context);
    // 安全检查：链路断开/未解锁/急停/指令超时 → 停止全部推进器
    if (!link_active ||
        (0U == (p_command->flags & PID_AUV_CONTROL_FLAG_ARMED)) ||
        (0U != (p_command->flags & PID_AUV_CONTROL_FLAG_ESTOP)) ||
        ((now_ms - p_command->timestamp_ms) >
         p_instance->config.command_timeout_ms))
    {
        pid_auv_control_stop_preserve_target(p_instance);
        return PID_AUV_CONTROL_ERROR_STATE;
    }

    // Read live sensor feedback, then use the last complete sample during
    // the bounded I2C sensor-loss window.
    (void)p_instance->interface.pf_feedback_read(
        p_instance->interface.p_context,
        &feedback);
    if (!pid_auv_control_feedback_cache_apply(
            p_instance, &feedback, now_ms, &feedback))
    {
        pid_auv_control_stop_preserve_target(p_instance);
        return PID_AUV_CONTROL_ERROR_FEEDBACK;
    }

    effective_command = *p_command;
    if (p_instance->history.sensor_loss_active)
    {
        if (!pid_auv_control_calculate_manual(
                p_instance, &effective_command, motor_output))
        {
            pid_auv_control_stop_preserve_target(p_instance);
            return PID_AUV_CONTROL_ERROR_PARAMETER;
        }
        return pid_auv_control_write_motors(p_instance, motor_output);
    }
    if (p_instance->history.sensor_loss_recovery_pending)
    {
        p_instance->target.depth_m = (float)feedback.depth_mm *
            PID_AUV_CONTROL_DEPTH_MM_TO_M;
        p_instance->target.depth_valid = true;
        p_instance->target.yaw_deg = feedback.yaw_deg;
        p_instance->target.yaw_valid = true;
        pid_auv_control_reset_pid_group(&p_instance->pid);
        effective_command.lx = 0;
        effective_command.ly = 0;
        effective_command.rx = 0;
        effective_command.ry = 0;
        effective_command.flags &= (uint8_t)~(
            PID_AUV_CONTROL_FLAG_DEPTH_TARGET |
            PID_AUV_CONTROL_FLAG_ATTITUDE);
        p_instance->history.previous_lx = 0.0F;
        p_instance->history.previous_ly = 0.0F;
        p_instance->history.sensor_loss_recovery_pending = false;
    }

    // 根据两次execute的时间差计算实际控制周期，异常时回退到固定周期
    if (0U != p_instance->history.previous_execute_ms)
    {
        dt_s = (float)(now_ms -
            p_instance->history.previous_execute_ms) * 0.001F;
        if ((PID_AUV_CONTROL_MIN_DT_S > dt_s) ||
            (PID_AUV_CONTROL_MAX_DT_S < dt_s))
        {
            dt_s = PID_AUV_CONTROL_PERIOD_S; // 时间差异常，使用默认周期
        }
    }
    p_instance->history.previous_execute_ms = now_ms;

    // pid_auv_control_calculate: 9环串级PID+深度估算+混控 → 8推进器输出
    status = pid_auv_control_calculate(
        p_instance,
        &feedback,
        &effective_command,
        dt_s,
        motor_output);
    if (PID_AUV_CONTROL_OK != status)
    {
        if (PID_AUV_CONTROL_ERROR_FEEDBACK == status)
        {
            pid_auv_control_stop_preserve_target(p_instance);
        }
        else
        {
            pid_auv_control_stop_preserve_target(p_instance);
        }
        return status;
    }
    // pid_auv_control_write_motors: 遍历8个推进器通过回调写入硬件
    return pid_auv_control_write_motors(p_instance, motor_output);
}

/**
 * @brief 修改指定 PID 环的参数，仅在未解锁时允许操作，修改后自动复位该环状态
 * @param[in,out] p_instance AUV 控制系统实例
 * @param[in] loop 待修改的 PID 控制环
 * @param[in] p_config 新的单环 PID 参数
 * @return PID_AUV_CONTROL_OK 成功，ERROR_PARAMETER 参数非法，ERROR_STATE 已解锁禁止修改
 */
pid_auv_control_status_t pid_auv_control_set_pid_config(
    pid_auv_control_t * const p_instance,
    const pid_auv_control_pid_loop_t loop,
    const pid_controller_config_t * const p_config)
{
    pid_controller_t *p_pid = NULL;
    pid_controller_config_t *p_stored_config = NULL;

    if ((NULL == p_instance) || !p_instance->initialized ||
        !pid_controller_config_is_valid(p_config))
    {
        return PID_AUV_CONTROL_ERROR_PARAMETER;
    }
    if (p_instance->armed)
    {
        return PID_AUV_CONTROL_ERROR_STATE;
    }

    p_pid = pid_auv_control_pid_get(&p_instance->pid, loop);
    p_stored_config = pid_auv_control_pid_config_get(
        &p_instance->config.pid,
        loop);
    if ((NULL == p_pid) || (NULL == p_stored_config))
    {
        return PID_AUV_CONTROL_ERROR_PARAMETER;
    }

    *p_stored_config = *p_config;
    pid_controller_reset(p_pid);
    return PID_AUV_CONTROL_OK;
}

/**
 * @brief 读取指定 PID 环的当前参数
 * @param[in] p_instance AUV 控制系统实例
 * @param[in] loop 待读取的 PID 控制环
 * @param[out] p_config 单环 PID 参数输出
 * @return PID_AUV_CONTROL_OK 成功，ERROR_PARAMETER 参数非法
 */
pid_auv_control_status_t pid_auv_control_get_pid_config(
    const pid_auv_control_t * const p_instance,
    const pid_auv_control_pid_loop_t loop,
    pid_controller_config_t * const p_config)
{
    const pid_controller_config_t *p_stored_config = NULL;

    if ((NULL == p_instance) || !p_instance->initialized ||
        (NULL == p_config))
    {
        return PID_AUV_CONTROL_ERROR_PARAMETER;
    }
    p_stored_config = pid_auv_control_pid_config_get_const(
        &p_instance->config.pid,
        loop);
    if (NULL == p_stored_config)
    {
        return PID_AUV_CONTROL_ERROR_PARAMETER;
    }

    *p_config = *p_stored_config;
    return PID_AUV_CONTROL_OK;
}

/**
 * @brief 复位指定 PID 环的运行状态，仅在未解锁时允许操作
 * @param[in,out] p_instance AUV 控制系统实例
 * @param[in] loop 待复位的 PID 控制环
 * @return PID_AUV_CONTROL_OK 成功，ERROR_PARAMETER 参数非法，ERROR_STATE 已解锁禁止操作
 */
pid_auv_control_status_t pid_auv_control_reset_pid(
    pid_auv_control_t * const p_instance,
    const pid_auv_control_pid_loop_t loop)
{
    pid_controller_t *p_pid = NULL;

    if ((NULL == p_instance) || !p_instance->initialized)
    {
        return PID_AUV_CONTROL_ERROR_PARAMETER;
    }
    if (p_instance->armed)
    {
        return PID_AUV_CONTROL_ERROR_STATE;
    }
    p_pid = pid_auv_control_pid_get(&p_instance->pid, loop);
    if (NULL == p_pid)
    {
        return PID_AUV_CONTROL_ERROR_PARAMETER;
    }

    pid_controller_reset(p_pid);
    return PID_AUV_CONTROL_OK;
}

//******************************** Functions ********************************//
