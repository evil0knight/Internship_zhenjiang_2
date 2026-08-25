/******************************************************************************
 * Copyright (C) 2026 Fangzhou Technology, Inc. or its affiliates.
 *
 * All Rights Reserved.
 *
 * @file test_pid_auv_control.c
 *
 * @brief Verifies the host-independent AUV control middleware.
 *        验证与硬件无关的 AUV 控制中间件
 *
 *****************************************************************************/

#include "depth_estimator.h"
#include "attitude_math.h"
#include "pid_auv_control.h"
#include "pid_auv_control_config.h"
#include "pid_controller.h"
#include "thruster_mixer.h"

#include <assert.h>
#include <stddef.h>
#include <stdio.h>
#include <string.h>

//******************************** Typedefs *********************************//

typedef struct
{
    // 包含关系：测试顶层上下文，不被其他结构体包含
    pid_auv_control_feedback_t feedback;                 // 模拟反馈
    int16_t motor_output[PID_AUV_CONTROL_MOTOR_COUNT];   // 模拟输出
    uint32_t tick_ms;                                    // 模拟时基
    uint32_t write_count;                                // 写入次数
    uint32_t stop_count;                                 // 停止次数
    int32_t failed_motor;                                // 故障电机
    bool feedback_result;                                // 反馈结果
} test_context_t; // 整个控制系统的测试上下文

//******************************** Typedefs *********************************//

//******************************** Functions ********************************//

/**
 * @brief 计算测试浮点数的绝对值
 * @param[in] value 输入值
 * @return 输入值的绝对值
 */
static float test_abs(const float value)
{
    return (0.0F > value) ? -value : value;
}

/**
 * @brief 检查两个测试浮点数是否近似相等
 * @param[in] actual 实际值
 * @param[in] expected 期望值
 * @param[in] tolerance 允许误差
 * @return 两值近似相等返回 true，否则返回 false
 */
static bool test_float_near(
    const float actual,
    const float expected,
    const float tolerance)
{
    return (tolerance >= test_abs(actual - expected));
}

/** @brief Verify 3-2-1 Euler-rate to FRD body-rate conversion. */
static void test_attitude_euler_rate_to_body_rate(void)
{
    attitude_math_rate_t euler_rate = {10.0F, 20.0F, 30.0F};
    attitude_math_rate_t body_rate = {0};

    assert(!attitude_math_euler_rate_to_body_rate(
        0.0F, 0.0F, NULL, &body_rate));
    assert(!attitude_math_euler_rate_to_body_rate(
        0.0F, 0.0F, &euler_rate, NULL));
    assert(attitude_math_euler_rate_to_body_rate(
        0.0F, 0.0F, &euler_rate, &body_rate));
    assert(test_float_near(body_rate.x_dps, 10.0F, 0.0001F));
    assert(test_float_near(body_rate.y_dps, 20.0F, 0.0001F));
    assert(test_float_near(body_rate.z_dps, 30.0F, 0.0001F));

    euler_rate.x_dps = 0.0F;
    euler_rate.y_dps = 0.0F;
    euler_rate.z_dps = 10.0F;
    assert(attitude_math_euler_rate_to_body_rate(
        0.0F, 30.0F, &euler_rate, &body_rate));
    assert(test_float_near(body_rate.x_dps, -5.0F, 0.0001F));
    assert(test_float_near(body_rate.y_dps, 0.0F, 0.0001F));
    assert(test_float_near(body_rate.z_dps, 8.660254F, 0.0001F));

    euler_rate.y_dps = 10.0F;
    euler_rate.z_dps = 0.0F;
    assert(attitude_math_euler_rate_to_body_rate(
        30.0F, 0.0F, &euler_rate, &body_rate));
    assert(test_float_near(body_rate.x_dps, 0.0F, 0.0001F));
    assert(test_float_near(body_rate.y_dps, 8.660254F, 0.0001F));
    assert(test_float_near(body_rate.z_dps, -5.0F, 0.0001F));
}

/**
 * @brief 获取单个 PID 控制环的测试参数
 * @return 单环 PID 测试参数
 */
static pid_controller_config_t test_pid_config(void)
{
    pid_controller_config_t config = {0};

    config.kp = 1.0F;
    config.ki = 0.0F;
    config.kd = 0.0F;
    config.max_output = 100.0F;
    return config;
}

/** @brief 验证单个 PID 环的基本比例计算 */
static void test_pid_basic_calculation(void)
{
    pid_controller_config_t config = test_pid_config();
    pid_controller_t pid = {0};

    config.kp = 2.0F;
    config.ki = 1.0F;
    pid_controller_init(&pid);
    assert(test_float_near(
        pid_controller_calculate(&pid, &config, 1.0F, 3.0F, 0.1F),
        4.2F,
        0.0001F));
    assert(test_float_near(
        pid_controller_calculate(&pid, &config, 1.0F, 3.0F, 0.1F),
        4.4F,
        0.0001F));
    assert(test_float_near(pid.proportional_output, 4.0F, 0.0001F));
    assert(test_float_near(pid.integral_output, 0.4F, 0.0001F));

    config.kp = 0.0F;
    config.ki = 10.0F;
    config.max_output = 1.0F;
    pid_controller_init(&pid);
    (void)pid_controller_calculate(&pid, &config, 0.0F, 10.0F, 1.0F);
    assert(test_float_near(pid.integral_output, 100.0F, 0.0001F));
    assert(test_float_near(pid.output, 1.0F, 0.0001F));
}

/** @brief 验证单个 PID 环的梯形积分 */
static void test_pid_trapezoid_integral(void)
{
    pid_controller_config_t config = test_pid_config();
    pid_controller_t pid = {0};

    config.kp = 0.0F;
    config.ki = 1.0F;
    config.improvements = PID_CONTROLLER_TRAPEZOID_INTEGRAL;
    pid_controller_init(&pid);
    (void)pid_controller_calculate(&pid, &config, 0.0F, 2.0F, 0.1F);
    assert(test_float_near(pid.integral_term, 0.2F, 0.0001F));
    (void)pid_controller_calculate(&pid, &config, 1.0F, 2.0F, 0.1F);
    assert(test_float_near(pid.integral_term, 0.15F, 0.0001F));
}

/** @brief 验证单个 PID 环的变速积分 */
static void test_pid_changing_integration_rate(void)
{
    pid_controller_config_t config = test_pid_config();
    pid_controller_t pid = {0};

    config.kp = 0.0F;
    config.ki = 1.0F;
    config.coefficient_a = 2.0F;
    config.coefficient_b = 1.0F;
    config.improvements = PID_CONTROLLER_CHANGING_INTEGRATION_RATE;
    pid_controller_init(&pid);
    pid.integral_output = 1.0F;

    (void)pid_controller_calculate(&pid, &config, 0.0F, 0.5F, 0.1F);
    assert(test_float_near(pid.integral_term, 0.05F, 0.0001F));
    (void)pid_controller_calculate(&pid, &config, 0.0F, 2.0F, 0.1F);
    assert(test_float_near(pid.integral_term, 0.1F, 0.0001F));
    (void)pid_controller_calculate(&pid, &config, 0.0F, 4.0F, 0.1F);
    assert(test_float_near(pid.integral_term, 0.0F, 0.0001F));
}

/** @brief 验证单个 PID 环的积分和输出限幅 */
static void test_pid_integral_and_output_limits(void)
{
    pid_controller_config_t config = test_pid_config();
    pid_controller_t pid = {0};

    config.kp = 0.0F;
    config.ki = 10.0F;
    config.max_output = 5.0F;
    config.integral_limit = 1.0F;
    config.improvements = PID_CONTROLLER_INTEGRAL_LIMIT;
    pid_controller_init(&pid);
    (void)pid_controller_calculate(&pid, &config, 0.0F, 10.0F, 1.0F);
    assert(test_float_near(pid.integral_output, 1.0F, 0.0001F));
    assert(test_float_near(pid.output, 1.0F, 0.0001F));

    config.kp = 10.0F;
    config.ki = 0.0F;
    config.improvements = PID_CONTROLLER_IMPROVE_NONE;
    pid_controller_init(&pid);
    assert(test_float_near(
        pid_controller_calculate(&pid, &config, 0.0F, 10.0F, 0.1F),
        5.0F,
        0.0001F));
}

/** @brief 验证单个 PID 环的微分和滤波 */
static void test_pid_derivative_and_filters(void)
{
    pid_controller_config_t config = test_pid_config();
    pid_controller_t pid = {0};

    config.kp = 0.0F;
    config.kd = 1.0F;
    config.improvements = PID_CONTROLLER_DERIVATIVE_ON_MEASUREMENT;
    pid_controller_init(&pid);
    (void)pid_controller_calculate(&pid, &config, 0.0F, 10.0F, 0.1F);
    assert(test_float_near(pid.derivative_output, 0.0F, 0.0001F));
    (void)pid_controller_calculate(&pid, &config, 2.0F, 10.0F, 0.1F);
    assert(test_float_near(pid.derivative_output, -20.0F, 0.0001F));

    config.derivative_lpf_rc = 0.1F;
    config.improvements = PID_CONTROLLER_DERIVATIVE_ON_MEASUREMENT |
        PID_CONTROLLER_DERIVATIVE_FILTER;
    pid_controller_init(&pid);
    (void)pid_controller_calculate(&pid, &config, 0.0F, 10.0F, 0.1F);
    (void)pid_controller_calculate(&pid, &config, 2.0F, 10.0F, 0.1F);
    assert(test_float_near(pid.derivative_output, -10.0F, 0.0001F));

    config.kp = 1.0F;
    config.kd = 0.0F;
    config.output_lpf_rc = 0.1F;
    config.improvements = PID_CONTROLLER_OUTPUT_FILTER;
    pid_controller_init(&pid);
    assert(test_float_near(
        pid_controller_calculate(&pid, &config, 0.0F, 10.0F, 0.1F),
        5.0F,
        0.0001F));
}

/** @brief 验证单个 PID 环的死区、复位和异常检测 */
static void test_pid_deadband_reset_and_error_handle(void)
{
    pid_controller_config_t config = test_pid_config();
    pid_controller_t pid = {0};
    uint32_t index = 0U;

    config.dead_band = 0.5F;
    config.max_output = 1.0F;
    config.improvements = PID_CONTROLLER_ERROR_HANDLE;
    pid_controller_init(&pid);
    assert(test_float_near(
        pid_controller_calculate(&pid, &config, 0.0F, 0.25F, 0.1F),
        0.0F,
        0.0001F));

    for (index = 0U;
         index <= PID_CONTROLLER_BLOCKED_COUNT_LIMIT;
         index++)
    {
        (void)pid_controller_calculate(&pid, &config, 0.0F, 100.0F, 0.1F);
    }
    assert(PID_CONTROLLER_ERROR_BLOCKED == pid.error_handler.type);

    pid_controller_reset(&pid);
    assert(PID_CONTROLLER_ERROR_NONE == pid.error_handler.type);
    assert(!pid.initialized);
    assert(pid_controller_config_is_valid(&config));
}

/** Verify that zero max output safely disables one PID loop. */
static void test_pid_zero_max_output(void)
{
    pid_controller_config_t config = test_pid_config();
    pid_controller_t pid = {0};
    uint32_t index = 0U;

    config.max_output = 0.0F;
    config.improvements = PID_CONTROLLER_ERROR_HANDLE;
    assert(pid_controller_config_is_valid(&config));
    pid_controller_init(&pid);
    for (index = 0U;
         index <= PID_CONTROLLER_BLOCKED_COUNT_LIMIT;
         index++)
    {
        assert(0.0F == pid_controller_calculate(
            &pid, &config, 0.0F, 100.0F, 0.1F));
    }
    assert(PID_CONTROLLER_ERROR_NONE == pid.error_handler.type);

    config.max_output = -0.1F;
    assert(!pid_controller_config_is_valid(&config));
}

/** @brief 验证执行器饱和反馈对 PID 积分的处理 */
static void test_pid_saturation_feedback(void)
{
    pid_controller_config_t config = test_pid_config();
    pid_controller_t pid = {0};

    config.kp = 1.0F;
    config.ki = 1.0F;
    pid_controller_init(&pid);
    (void)pid_controller_calculate(&pid, &config, 0.0F, 10.0F, 0.1F);
    assert(test_float_near(pid.integral_output, 1.0F, 0.0001F));
    pid_controller_apply_saturation_feedback(&pid, 0.5F);
    assert(test_float_near(pid.integral_output, 0.0F, 0.0001F));
    assert(test_float_near(pid.integral_term, 0.0F, 0.0001F));

    (void)pid_controller_calculate(&pid, &config, 0.0F, 10.0F, 0.1F);
    pid_controller_apply_saturation_feedback(&pid, 1.0F);
    assert(test_float_near(pid.integral_output, 1.0F, 0.0001F));

    config.kp = 0.0F;
    pid.integral_output = 10.0F;
    (void)pid_controller_calculate(&pid, &config, 0.0F, -1.0F, 1.0F);
    pid_controller_apply_saturation_feedback(&pid, 0.5F);
    assert(test_float_near(pid.integral_output, 9.0F, 0.0001F));
}

/**
 * @brief 检查单个 PID 环的默认参数映射
 * @param[in] p_config 单环 PID 参数
 * @param[in] kp 期望比例系数
 * @param[in] ki 期望积分系数
 * @param[in] kd 期望微分系数
 * @param[in] dead_band 期望误差死区
 * @param[in] max_output 期望输出限幅
 * @param[in] integral_limit 期望积分限幅
 * @param[in] improvements 期望改进功能
 */
static void test_pid_default_config_matches(
    const pid_controller_config_t * const p_config,
    const float kp,
    const float ki,
    const float kd,
    const float dead_band,
    const float max_output,
    const float integral_limit,
    const uint32_t improvements)
{
    assert(kp == p_config->kp);
    assert(ki == p_config->ki);
    assert(kd == p_config->kd);
    assert(max_output == p_config->max_output);
    assert(dead_band == p_config->dead_band);
    assert(improvements == p_config->improvements);
    assert(integral_limit == p_config->integral_limit);
    assert(PID_AUV_CONTROL_PID_COEFFICIENT_A ==
           p_config->coefficient_a);
    assert(PID_AUV_CONTROL_PID_COEFFICIENT_B ==
           p_config->coefficient_b);
    assert(PID_AUV_CONTROL_PID_OUTPUT_LPF_RC ==
           p_config->output_lpf_rc);
    assert(PID_AUV_CONTROL_PID_DERIVATIVE_LPF_RC ==
           p_config->derivative_lpf_rc);
    assert(pid_controller_config_is_valid(p_config));
}

/** @brief 验证整个控制系统的集中默认参数映射 */
static void test_control_default_config(void)
{
    static const float expected_direction[THRUSTER_MIXER_MOTOR_COUNT] =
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
    pid_auv_control_config_t config = {0};
    pid_auv_control_t control = {0};
    uint32_t index = 0U;

    pid_auv_control_get_default_config(&config);
    test_pid_default_config_matches(
        &config.pid.depth_position,
        PID_AUV_CONTROL_DEPTH_POSITION_KP,
        PID_AUV_CONTROL_DEPTH_POSITION_KI,
        PID_AUV_CONTROL_DEPTH_POSITION_KD,
        PID_AUV_CONTROL_PID_DEAD_BAND,
        PID_AUV_CONTROL_DEPTH_POSITION_MAX_OUTPUT,
        PID_AUV_CONTROL_DEPTH_POSITION_INT_LIMIT,
        PID_AUV_CONTROL_DEPTH_POSITION_IMPROVEMENTS);
    test_pid_default_config_matches(
        &config.pid.depth_velocity,
        PID_AUV_CONTROL_DEPTH_VELOCITY_KP,
        PID_AUV_CONTROL_DEPTH_VELOCITY_KI,
        PID_AUV_CONTROL_DEPTH_VELOCITY_KD,
        PID_AUV_CONTROL_PID_DEAD_BAND,
        PID_AUV_CONTROL_DEPTH_VELOCITY_MAX_OUTPUT,
        PID_AUV_CONTROL_DEPTH_VELOCITY_INT_LIMIT,
        PID_AUV_CONTROL_DEPTH_VELOCITY_IMPROVEMENTS);
    test_pid_default_config_matches(
        &config.pid.depth_acceleration,
        PID_AUV_CONTROL_DEPTH_ACCELERATION_KP,
        PID_AUV_CONTROL_DEPTH_ACCELERATION_KI,
        PID_AUV_CONTROL_DEPTH_ACCELERATION_KD,
        PID_AUV_CONTROL_PID_DEAD_BAND,
        PID_AUV_CONTROL_DEPTH_ACCELERATION_MAX_OUTPUT,
        PID_AUV_CONTROL_DEPTH_ACCELERATION_INT_LIMIT,
        PID_AUV_CONTROL_DEPTH_ACCELERATION_IMPROVEMENTS);
    test_pid_default_config_matches(
        &config.pid.roll_angle,
        PID_AUV_CONTROL_ROLL_ANGLE_KP,
        PID_AUV_CONTROL_ROLL_ANGLE_KI,
        PID_AUV_CONTROL_ROLL_ANGLE_KD,
        PID_AUV_CONTROL_ROLL_ANGLE_DEAD_BAND,
        PID_AUV_CONTROL_ROLL_ANGLE_MAX_OUTPUT,
        PID_AUV_CONTROL_ROLL_ANGLE_INT_LIMIT,
        PID_AUV_CONTROL_ROLL_ANGLE_IMPROVEMENTS);
    test_pid_default_config_matches(
        &config.pid.roll_rate,
        PID_AUV_CONTROL_ROLL_RATE_KP,
        PID_AUV_CONTROL_ROLL_RATE_KI,
        PID_AUV_CONTROL_ROLL_RATE_KD,
        PID_AUV_CONTROL_PID_DEAD_BAND,
        PID_AUV_CONTROL_ROLL_RATE_MAX_OUTPUT,
        PID_AUV_CONTROL_ROLL_RATE_INT_LIMIT,
        PID_AUV_CONTROL_ROLL_RATE_IMPROVEMENTS);
    test_pid_default_config_matches(
        &config.pid.pitch_angle,
        PID_AUV_CONTROL_PITCH_ANGLE_KP,
        PID_AUV_CONTROL_PITCH_ANGLE_KI,
        PID_AUV_CONTROL_PITCH_ANGLE_KD,
        PID_AUV_CONTROL_PITCH_ANGLE_DEAD_BAND,
        PID_AUV_CONTROL_PITCH_ANGLE_MAX_OUTPUT,
        PID_AUV_CONTROL_PITCH_ANGLE_INT_LIMIT,
        PID_AUV_CONTROL_PITCH_ANGLE_IMPROVEMENTS);
    test_pid_default_config_matches(
        &config.pid.pitch_rate,
        PID_AUV_CONTROL_PITCH_RATE_KP,
        PID_AUV_CONTROL_PITCH_RATE_KI,
        PID_AUV_CONTROL_PITCH_RATE_KD,
        PID_AUV_CONTROL_PID_DEAD_BAND,
        PID_AUV_CONTROL_PITCH_RATE_MAX_OUTPUT,
        PID_AUV_CONTROL_PITCH_RATE_INT_LIMIT,
        PID_AUV_CONTROL_PITCH_RATE_IMPROVEMENTS);
    test_pid_default_config_matches(
        &config.pid.yaw_angle,
        PID_AUV_CONTROL_YAW_ANGLE_KP,
        PID_AUV_CONTROL_YAW_ANGLE_KI,
        PID_AUV_CONTROL_YAW_ANGLE_KD,
        PID_AUV_CONTROL_YAW_ANGLE_DEAD_BAND,
        PID_AUV_CONTROL_YAW_ANGLE_MAX_OUTPUT,
        PID_AUV_CONTROL_YAW_ANGLE_INT_LIMIT,
        PID_AUV_CONTROL_YAW_ANGLE_IMPROVEMENTS);
    test_pid_default_config_matches(
        &config.pid.yaw_rate,
        PID_AUV_CONTROL_YAW_RATE_KP,
        PID_AUV_CONTROL_YAW_RATE_KI,
        PID_AUV_CONTROL_YAW_RATE_KD,
        PID_AUV_CONTROL_PID_DEAD_BAND,
        PID_AUV_CONTROL_YAW_RATE_MAX_OUTPUT,
        PID_AUV_CONTROL_YAW_RATE_INT_LIMIT,
        PID_AUV_CONTROL_YAW_RATE_IMPROVEMENTS);

    assert(PID_AUV_CONTROL_GRAVITY_MPS2 ==
           config.estimator.gravity_mps2);
    assert(PID_AUV_CONTROL_ACCELERATION_NOISE ==
           config.estimator.acceleration_noise);
    assert(PID_AUV_CONTROL_DEPTH_NOISE == config.estimator.depth_noise);
    assert(PID_AUV_CONTROL_MIXER_OUTPUT_LIMIT ==
           config.mixer.output_limit);
    assert(PID_AUV_CONTROL_ROLL_PITCH_LIMIT ==
           config.mixer.roll_pitch_limit);
    assert(PID_AUV_CONTROL_YAW_LIMIT == config.mixer.yaw_limit);
    assert(thruster_mixer_config_is_valid(&config.mixer));
    for (index = 0U; index < THRUSTER_MIXER_MOTOR_COUNT; index++)
    {
        assert(expected_direction[index] == config.mixer.direction[index]);
    }
    assert(PID_AUV_CONTROL_GEAR_SCALE_1 == config.gear_scale[0]);
    assert(PID_AUV_CONTROL_GEAR_SCALE_2 == config.gear_scale[1]);
    assert(PID_AUV_CONTROL_GEAR_SCALE_3 == config.gear_scale[2]);
    assert(PID_AUV_CONTROL_STICK_DEAD_BAND == config.stick_deadband);
    assert(PID_AUV_CONTROL_HORIZONTAL_OUTPUT_LIMIT ==
           config.horizontal_output_limit);
    assert(PID_AUV_CONTROL_MANUAL_HEAVE_OUTPUT_LIMIT ==
           config.manual_heave_output_limit);
    assert(PID_AUV_CONTROL_VERTICAL_VELOCITY_LIMIT ==
           config.vertical_velocity_limit_mps);
    assert(PID_AUV_CONTROL_PROPELLER_DIAMETER_M ==
           config.propeller_diameter_m);
    assert(PID_AUV_CONTROL_SURFACE_EFFECT_CRITICAL_DEPTH_RATIO ==
           config.surface_effect_critical_depth_ratio);
    assert(PID_AUV_CONTROL_MINIMUM_THRUST_EFFICIENCY ==
           config.minimum_thrust_efficiency);
    assert(PID_AUV_CONTROL_PROPELLER_DEPTH_OFFSET_M ==
           config.propeller_depth_offset_m);
    assert(PID_AUV_CONTROL_YAW_RATE_LIMIT == config.yaw_rate_limit_dps);
    assert(PID_AUV_CONTROL_ROLL_ACCELERATION_LIMIT ==
           config.roll_acceleration_limit_dps2);
    assert(PID_AUV_CONTROL_PITCH_ACCELERATION_LIMIT ==
           config.pitch_acceleration_limit_dps2);
    assert(PID_AUV_CONTROL_YAW_ACCELERATION_LIMIT ==
           config.yaw_acceleration_limit_dps2);
    assert(PID_AUV_CONTROL_YAW_BRAKE_RATE_THRESHOLD ==
           config.yaw_brake_rate_threshold_dps);
    assert(PID_AUV_CONTROL_YAW_BRAKE_STABLE_COUNT ==
           config.yaw_brake_stable_count);
    assert(PID_AUV_CONTROL_YAW_STICK_DIRECTION ==
           config.yaw_stick_direction);
    assert(PID_AUV_CONTROL_HEAVE_STICK_DIRECTION ==
           config.heave_stick_direction);
    assert(PID_AUV_CONTROL_IMU_TIMEOUT_MS == config.imu_timeout_ms);
    assert(PID_AUV_CONTROL_DEPTH_TIMEOUT_MS == config.depth_timeout_ms);
    assert(PID_AUV_CONTROL_COMMAND_TIMEOUT_MS ==
           config.command_timeout_ms);
    assert(PID_AUV_CONTROL_OK == pid_auv_control_init(&control, &config));

    config.propeller_diameter_m = 0.0F;
    assert(PID_AUV_CONTROL_ERROR_PARAMETER ==
           pid_auv_control_init(&control, &config));
    pid_auv_control_get_default_config(&config);
    config.surface_effect_critical_depth_ratio = 0.0F;
    assert(PID_AUV_CONTROL_ERROR_PARAMETER ==
           pid_auv_control_init(&control, &config));
    pid_auv_control_get_default_config(&config);
    config.minimum_thrust_efficiency = 0.0F;
    assert(PID_AUV_CONTROL_ERROR_PARAMETER ==
           pid_auv_control_init(&control, &config));
    config.minimum_thrust_efficiency = 1.01F;
    assert(PID_AUV_CONTROL_ERROR_PARAMETER ==
           pid_auv_control_init(&control, &config));
}

/** @brief 验证整个系统仅融合新的深度采样 */
static void test_depth_estimator_new_sample_gate(void)
{
    depth_estimator_config_t config = {9.80665F, 0.01F, 0.0004F};
    depth_estimator_input_t input = {0};
    depth_estimator_t estimator = {0};

    input.acc_z_mps2 = -config.gravity_mps2;
    input.depth_m = 1.0F;
    input.depth_timestamp_ms = 10U;
    assert(depth_estimator_update(
        &estimator, &input, &config, PID_AUV_CONTROL_PERIOD_S));
    assert(test_float_near(estimator.depth_m, 1.0F, 0.0001F));
    assert(test_float_near(
        estimator.acceleration_mps2, 0.0F, 0.0001F));

    input.depth_m = 5.0F;
    assert(depth_estimator_update(
        &estimator, &input, &config, PID_AUV_CONTROL_PERIOD_S));
    assert(test_float_near(estimator.depth_m, 1.0F, 0.0001F));

    input.depth_timestamp_ms = 11U;
    assert(depth_estimator_update(
        &estimator, &input, &config, PID_AUV_CONTROL_PERIOD_S));
    assert(1.0F < estimator.depth_m);
    assert(11U == estimator.depth_timestamp_ms);
}

/** @brief 验证整个系统的六轴混控和降饱和 */
static void test_thruster_mixer_axes_and_desaturation(void)
{
    thruster_mixer_config_t config = {0};
    thruster_mixer_input_t input = {0};
    thruster_mixer_feedback_t feedback = {0};
    int16_t output[THRUSTER_MIXER_MOTOR_COUNT] = {0};

    thruster_mixer_get_default_config(&config);
    input.surge = 100.0F;
    assert(thruster_mixer_calculate(&config, &input, output));
    assert((100 == output[0]) && (100 == output[1]) &&
           (-100 == output[2]) && (100 == output[3]));
    assert((0 == output[4]) && (0 == output[7]));

    (void)memset(&input, 0, sizeof(input));
    input.sway = 100.0F;
    assert(thruster_mixer_calculate(&config, &input, output));
    assert((-100 == output[0]) && (100 == output[1]) &&
           (100 == output[2]) && (100 == output[3]));

    (void)memset(&input, 0, sizeof(input));
    input.yaw = 100.0F;
    assert(thruster_mixer_calculate(&config, &input, output));
    assert((-100 == output[0]) && (100 == output[1]) &&
           (-100 == output[2]) && (-100 == output[3]));

    (void)memset(&input, 0, sizeof(input));
    input.heave = 100.0F;
    assert(thruster_mixer_calculate(&config, &input, output));
    assert((100 == output[4]) && (100 == output[5]) &&
           (100 == output[6]) && (-100 == output[7]));

    (void)memset(&input, 0, sizeof(input));
    input.roll = 100.0F;
    assert(thruster_mixer_calculate(&config, &input, output));
    assert((-100 == output[4]) && (-100 == output[5]) &&
           (100 == output[6]) && (-100 == output[7]));

    (void)memset(&input, 0, sizeof(input));
    input.pitch = 100.0F;
    assert(thruster_mixer_calculate(&config, &input, output));
    assert((-100 == output[4]) && (100 == output[5]) &&
           (-100 == output[6]) && (-100 == output[7]));

    (void)memset(&input, 0, sizeof(input));
    input.surge = 1000.0F;
    input.sway = 1000.0F;
    assert(thruster_mixer_calculate_with_feedback(
        &config, &input, output, &feedback));
    assert((0 == output[0]) && (1000 == output[1]) &&
           (0 == output[2]) && (1000 == output[3]));
    assert(test_float_near(feedback.horizontal_scale, 0.5F, 0.0001F));
    assert(test_float_near(feedback.vertical_scale, 1.0F, 0.0001F));
    assert(test_float_near(feedback.roll_pitch_scale, 1.0F, 0.0001F));
    assert(test_float_near(feedback.yaw_scale, 1.0F, 0.0001F));

    (void)memset(&input, 0, sizeof(input));
    input.heave = 1000.0F;
    input.roll = 1000.0F;
    assert(thruster_mixer_calculate_with_feedback(
        &config, &input, output, &feedback));
    assert(test_float_near(feedback.horizontal_scale, 1.0F, 0.0001F));
    assert(test_float_near(feedback.vertical_scale, 0.625F, 0.0001F));
    assert(test_float_near(feedback.roll_pitch_scale, 0.6F, 0.0001F));
    assert(test_float_near(feedback.yaw_scale, 1.0F, 0.0001F));
    assert((250 == output[4]) && (250 == output[5]) &&
           (1000 == output[6]) && (-1000 == output[7]));

    (void)memset(&input, 0, sizeof(input));
    input.surge = 1000.0F;
    assert(thruster_mixer_calculate_with_feedback(
        &config, &input, output, &feedback));
    assert((1000 == output[0]) && (1000 == output[1]) &&
           (-1000 == output[2]) && (1000 == output[3]));
    assert(test_float_near(feedback.horizontal_scale, 1.0F, 0.0001F));

    (void)memset(&input, 0, sizeof(input));
    input.roll = 600.0F;
    assert(thruster_mixer_calculate_with_feedback(
        &config, &input, output, &feedback));
    assert((-600 == output[4]) && (-600 == output[5]) &&
           (600 == output[6]) && (-600 == output[7]));
    assert(test_float_near(feedback.roll_pitch_scale, 1.0F, 0.0001F));

    input.pitch = 600.0F;
    assert(thruster_mixer_calculate_with_feedback(
        &config, &input, output, &feedback));
    assert((-600 == output[4]) && (0 == output[5]) &&
           (0 == output[6]) && (-600 == output[7]));
    assert(test_float_near(feedback.roll_pitch_scale, 0.5F, 0.0001F));

    (void)memset(&input, 0, sizeof(input));
    input.yaw = 600.0F;
    assert(thruster_mixer_calculate_with_feedback(
        &config, &input, output, &feedback));
    assert((-600 == output[0]) && (600 == output[1]) &&
           (-600 == output[2]) && (-600 == output[3]));
    assert(test_float_near(feedback.yaw_scale, 1.0F, 0.0001F));

    input.surge = 1000.0F;
    assert(thruster_mixer_calculate_with_feedback(
        &config, &input, output, &feedback));
    assert((250 == output[0]) && (1000 == output[1]) &&
           (-1000 == output[2]) && (250 == output[3]));
    assert(test_float_near(feedback.horizontal_scale, 0.625F, 0.0001F));
    assert(test_float_near(feedback.yaw_scale, 1.0F, 0.0001F));

    input.surge = 400.0F;
    input.yaw = -400.0F;
    assert(thruster_mixer_calculate_with_feedback(
        &config, &input, output, &feedback));
    assert((800 == output[0]) && (0 == output[1]) &&
           (0 == output[2]) && (800 == output[3]));
    assert(test_float_near(feedback.horizontal_scale, 1.0F, 0.0001F));

    (void)memset(&input, 0, sizeof(input));
    input.surge = 1000.0F;
    input.sway = 0.0F;
    config.direction[0] = -1.0F;
    assert(thruster_mixer_calculate(&config, &input, output));
    assert(-1000 == output[0]);
}

/**
 * @brief 初始化纯算法控制测试夹具
 * @param[out] p_feedback 模拟传感器反馈
 * @param[out] p_command 模拟控制指令
 */
static void test_control_fixture(
    pid_auv_control_feedback_t * const p_feedback,
    pid_auv_control_command_t * const p_command)
{
    (void)memset(p_feedback, 0, sizeof(*p_feedback));
    (void)memset(p_command, 0, sizeof(*p_command));
    p_feedback->acc_z_mps2 = -9.80665F;
    p_feedback->roll_deg = PID_AUV_CONTROL_LEVEL_ROLL_DEG;
    p_feedback->pitch_deg = PID_AUV_CONTROL_LEVEL_PITCH_DEG;
    p_feedback->yaw_deg = 42.0F;
    p_feedback->depth_mm = 1234;
    p_feedback->imu_timestamp_ms = 100U;
    p_feedback->depth_timestamp_ms = 100U;
    p_feedback->imu_valid = true;
    p_feedback->depth_valid = true;
    p_command->flags = PID_AUV_CONTROL_FLAG_ARMED;
    p_command->gear = 1U;
    p_command->roll_setpoint = 330;
    p_command->pitch_setpoint = 710;
    p_command->timestamp_ms = 100U;
}

/**
 * @brief 获取不限制姿态目标变化率的测试配置
 * @param[out] p_config 测试配置
 */
static void test_control_config_without_attitude_slew(
    pid_auv_control_config_t * const p_config)
{
    pid_auv_control_get_default_config(p_config);
    p_config->roll_acceleration_limit_dps2 = 100000.0F;
    p_config->pitch_acceleration_limit_dps2 = 100000.0F;
    p_config->yaw_acceleration_limit_dps2 = 100000.0F;
}

/** @brief 验证浅水推力补偿曲线以及手动升沉旁路 */
static void test_depth_thrust_compensation_and_manual_bypass(void)
{
    pid_auv_control_feedback_t feedback = {0};
    pid_auv_control_command_t command = {0};
    pid_auv_control_t surface_control = {0};
    pid_auv_control_t half_depth_control = {0};
    pid_auv_control_t critical_depth_control = {0};
    pid_auv_control_t negative_depth_control = {0};
    pid_auv_control_t manual_control = {0};
    int16_t output[PID_AUV_CONTROL_MOTOR_COUNT] = {0};
    const float critical_depth_m =
        PID_AUV_CONTROL_PROPELLER_DIAMETER_M *
        PID_AUV_CONTROL_SURFACE_EFFECT_CRITICAL_DEPTH_RATIO;
    const float half_critical_depth_m = critical_depth_m * 0.5F;
    float deep_heave = 0.0F;

    test_control_fixture(&feedback, &command);
    feedback.estimator_valid = true;
    command.flags |= PID_AUV_CONTROL_FLAG_DEPTH_TARGET;

    feedback.estimated_depth_m = 0.0F;
    feedback.depth_mm = 0;
    command.depth_setpoint = 1000;
    assert(PID_AUV_CONTROL_OK ==
           pid_auv_control_init(&surface_control, NULL));
    assert(PID_AUV_CONTROL_OK == pid_auv_control_calculate(
        &surface_control, &feedback, &command,
        PID_AUV_CONTROL_PERIOD_S, output));
    assert(test_float_near(
        surface_control.calculation.propeller_depth_m,
        0.0F,
        0.0001F));
    assert(test_float_near(
        surface_control.calculation.thrust_efficiency,
        0.20F,
        0.0001F));
    assert(test_float_near(
        surface_control.calculation.thrust_compensation_gain,
        5.0F,
        0.0001F));

    feedback.estimated_depth_m = half_critical_depth_m;
    feedback.depth_mm = (int32_t)(half_critical_depth_m * 1000.0F + 0.5F);
    command.depth_setpoint = (int32_t)(
        (1.0F + half_critical_depth_m) * 1000.0F + 0.5F);
    assert(PID_AUV_CONTROL_OK ==
           pid_auv_control_init(&half_depth_control, NULL));
    assert(PID_AUV_CONTROL_OK == pid_auv_control_calculate(
        &half_depth_control, &feedback, &command,
        PID_AUV_CONTROL_PERIOD_S, output));
    assert(test_float_near(
        half_depth_control.calculation.thrust_efficiency,
        0.40F,
        0.005F));
    assert(test_float_near(
        half_depth_control.calculation.thrust_compensation_gain,
        1.0F / half_depth_control.calculation.thrust_efficiency,
        0.0001F));

    feedback.estimated_depth_m = critical_depth_m;
    feedback.depth_mm =
        (int32_t)(critical_depth_m * 1000.0F) + 1;
    command.depth_setpoint = (int32_t)(
        (1.0F + critical_depth_m) * 1000.0F + 0.5F);
    assert(PID_AUV_CONTROL_OK ==
           pid_auv_control_init(&critical_depth_control, NULL));
    assert(PID_AUV_CONTROL_OK == pid_auv_control_calculate(
        &critical_depth_control, &feedback, &command,
        PID_AUV_CONTROL_PERIOD_S, output));
    assert(test_float_near(
        critical_depth_control.calculation.thrust_efficiency,
        1.0F,
        0.0001F));
    assert(test_float_near(
        critical_depth_control.calculation.thrust_compensation_gain,
        1.0F,
        0.0001F));
    deep_heave = critical_depth_control.calculation.mixer.heave;
    assert(test_float_near(
        surface_control.calculation.mixer.heave,
        deep_heave * 5.0F,
        0.001F));
    assert(test_float_near(
        half_depth_control.calculation.mixer.heave,
        deep_heave /
            half_depth_control.calculation.thrust_efficiency,
        0.01F));

    feedback.estimated_depth_m = -0.01F;
    feedback.depth_mm = 0;
    command.depth_setpoint = 1000;
    assert(PID_AUV_CONTROL_OK ==
           pid_auv_control_init(&negative_depth_control, NULL));
    assert(PID_AUV_CONTROL_OK == pid_auv_control_calculate(
        &negative_depth_control, &feedback, &command,
        PID_AUV_CONTROL_PERIOD_S, output));
    assert(0.0F == negative_depth_control.calculation.propeller_depth_m);
    assert(test_float_near(
        negative_depth_control.calculation.thrust_compensation_gain,
        5.0F,
        0.0001F));

    command.flags = PID_AUV_CONTROL_FLAG_ARMED;
    command.ly = -1000;
    command.gear = 2U;
    feedback.estimated_depth_m = 0.0F;
    feedback.depth_mm = 0;
    assert(PID_AUV_CONTROL_OK ==
           pid_auv_control_init(&manual_control, NULL));
    assert(PID_AUV_CONTROL_OK == pid_auv_control_calculate(
        &manual_control, &feedback, &command,
        PID_AUV_CONTROL_PERIOD_S, output));
    assert(test_float_near(
        manual_control.calculation.mixer.heave,
        manual_control.config.manual_heave_output_limit,
        0.0001F));
    assert(test_float_near(
        manual_control.calculation.thrust_compensation_gain,
        5.0F,
        0.0001F));
}

/** @brief 验证垂直推进器饱和反馈会撤销三级深度环同向积分 */
static void test_depth_cascade_saturation_feedback(void)
{
    pid_auv_control_feedback_t feedback = {0};
    pid_auv_control_command_t command = {0};
    pid_auv_control_config_t config = {0};
    pid_auv_control_t control = {0};
    int16_t output[PID_AUV_CONTROL_MOTOR_COUNT] = {0};

    test_control_fixture(&feedback, &command);
    feedback.estimator_valid = true;
    feedback.estimated_depth_m = 0.0F;
    feedback.depth_mm = 0;
    command.flags |= PID_AUV_CONTROL_FLAG_DEPTH_TARGET;
    command.depth_setpoint = 10000;
    pid_auv_control_get_default_config(&config);

    config.pid.depth_position.kp = 0.01F;
    config.pid.depth_position.ki = 1.0F;
    config.pid.depth_position.max_output = 10.0F;
    config.pid.depth_position.integral_limit = 5.0F;
    config.pid.depth_velocity.kp = 1.0F;
    config.pid.depth_velocity.ki = 1.0F;
    config.pid.depth_velocity.max_output = 10.0F;
    config.pid.depth_velocity.integral_limit = 5.0F;
    config.pid.depth_acceleration.kp = 5000.0F;
    config.pid.depth_acceleration.ki = 1.0F;
    config.pid.depth_acceleration.max_output = 2000.0F;
    config.pid.depth_acceleration.integral_limit = 1000.0F;

    assert(PID_AUV_CONTROL_OK == pid_auv_control_init(&control, &config));
    assert(PID_AUV_CONTROL_OK == pid_auv_control_calculate(
        &control, &feedback, &command,
        PID_AUV_CONTROL_PERIOD_S, output));
    assert(1.0F > control.calculation.mixer_feedback.vertical_scale);
    assert(0.0F == control.pid.depth_position.integral_output);
    assert(0.0F == control.pid.depth_velocity.integral_output);
    assert(0.0F == control.pid.depth_acceleration.integral_output);
}

/** @brief 验证偏航低输出分级只改变选中水平推进器 */
static void test_yaw_motor_staging_mixer(void)
{
    thruster_mixer_config_t config = {0};
    thruster_mixer_input_t input = {0};
    thruster_mixer_feedback_t feedback = {0};
    int16_t output[THRUSTER_MIXER_MOTOR_COUNT] = {0};

    thruster_mixer_get_default_config(&config);
    input.surge = 100.0F;
    input.yaw = 10.0F;
    input.yaw_motor_mask_valid = true;
    input.yaw_motor_mask = (uint8_t)(1U << 0U);
    assert(thruster_mixer_calculate_with_feedback(
        &config, &input, output, &feedback));
    assert(35 == output[0]);
    assert(100 == output[1]);
    assert(-100 == output[2]);
    assert(100 == output[3]);

    input.yaw = -10.0F;
    assert(thruster_mixer_calculate_with_feedback(
        &config, &input, output, &feedback));
    assert(165 == output[0]);
    assert(100 == output[1]);
    assert(-100 == output[2]);
    assert(100 == output[3]);

    input.yaw = 70.0F;
    input.yaw_motor_mask = 0x0FU;
    assert(thruster_mixer_calculate_with_feedback(
        &config, &input, output, &feedback));
    assert(30 == output[0]);
    assert(170 == output[1]);
    assert(-170 == output[2]);
    assert(30 == output[3]);
}

/** @brief 验证整个系统的目标捕获和偏航角环绕 */
static void test_pure_control_target_capture_and_yaw_wrap(void)
{
    pid_auv_control_feedback_t feedback = {0};
    pid_auv_control_command_t command = {0};
    pid_auv_control_config_t config = {0};
    pid_auv_control_t control = {0};
    int16_t output[PID_AUV_CONTROL_MOTOR_COUNT] = {0};

    test_control_fixture(&feedback, &command);
    feedback.estimator_valid = true;
    feedback.estimated_depth_m = 744.557F;
    feedback.vertical_velocity_mps = 25.0F;
    feedback.vertical_acceleration_mps2 = 1000.0F;
    test_control_config_without_attitude_slew(&config);
    assert(PID_AUV_CONTROL_OK == pid_auv_control_init(&control, &config));
    assert(PID_AUV_CONTROL_OK == pid_auv_control_calculate(
        &control,
        &feedback,
        &command,
        PID_AUV_CONTROL_PERIOD_S,
        output));
    assert(control.target.depth_valid);
    assert(control.target.yaw_valid);
    assert(test_float_near(
        control.target.roll_deg,
        PID_AUV_CONTROL_LEVEL_ROLL_DEG,
        0.0001F));
    assert(test_float_near(
        control.target.pitch_deg,
        PID_AUV_CONTROL_LEVEL_PITCH_DEG,
        0.0001F));
    assert(test_float_near(control.target.depth_m, 1.234F, 0.0001F));
    assert(test_float_near(control.target.yaw_deg, 42.0F, 0.0001F));

    command.flags |= PID_AUV_CONTROL_FLAG_ATTITUDE;
    command.roll_setpoint = -12000;
    command.pitch_setpoint = 13500;
    command.yaw_setpoint = -17800;
    feedback.yaw_deg = 179.0F;
    feedback.depth_timestamp_ms++;
    assert(PID_AUV_CONTROL_OK == pid_auv_control_calculate(
        &control,
        &feedback,
        &command,
        PID_AUV_CONTROL_PERIOD_S,
        output));
    assert(test_float_near(control.target.roll_deg, -120.0F, 0.0001F));
    assert(test_float_near(control.target.pitch_deg, 135.0F, 0.0001F));
    assert(test_float_near(
        control.calculation.target_yaw_rate_dps,
        3.0F * config.pid.yaw_angle.kp,
        0.001F));
}

/** @brief 验证横滚、俯仰和偏航角度误差死区 */
static void test_attitude_angle_deadband(void)
{
    pid_auv_control_feedback_t feedback = {0};
    pid_auv_control_command_t command = {0};
    pid_auv_control_config_t config = {0};
    pid_auv_control_t control = {0};
    int16_t output[PID_AUV_CONTROL_MOTOR_COUNT] = {0};

    test_control_fixture(&feedback, &command);
    feedback.roll_deg = 0.0F;
    feedback.pitch_deg = 0.0F;
    command.flags |= PID_AUV_CONTROL_FLAG_ATTITUDE;
    command.roll_setpoint = 100;
    command.pitch_setpoint = -100;
    command.yaw_setpoint = 4250;
    test_control_config_without_attitude_slew(&config);
    config.pid.pitch_angle.kd = 0.0F;
    assert(PID_AUV_CONTROL_OK == pid_auv_control_init(&control, &config));
    assert(PID_AUV_CONTROL_OK == pid_auv_control_calculate(
        &control,
        &feedback,
        &command,
        PID_AUV_CONTROL_PERIOD_S,
        output));
    assert(0.0F == control.calculation.target_roll_rate_dps);
    assert(0.0F == control.calculation.target_pitch_rate_dps);
    assert(0.0F == control.calculation.target_yaw_rate_dps);

    command.roll_setpoint = 101;
    command.pitch_setpoint = -101;
    command.yaw_setpoint = 4251;
    assert(PID_AUV_CONTROL_OK == pid_auv_control_calculate(
        &control,
        &feedback,
        &command,
        PID_AUV_CONTROL_PERIOD_S,
        output));
    assert(0.0F < control.calculation.target_roll_rate_dps);
    assert(0.0F > control.calculation.target_pitch_rate_dps);
    assert(test_float_near(
        control.calculation.target_yaw_rate_dps,
        0.51F * config.pid.yaw_angle.kp,
        0.001F));
}

/** @brief 验证姿态目标角速度变化率限制及复位 */
/** Verify centered sticks never bypass the roll/pitch angle loops. */
static void test_attitude_angle_loops_remain_active(void)
{
    pid_auv_control_feedback_t feedback = {0};
    pid_auv_control_command_t command = {0};
    pid_auv_control_config_t config = {0};
    pid_auv_control_t control = {0};
    int16_t output[PID_AUV_CONTROL_MOTOR_COUNT] = {0};

    test_control_fixture(&feedback, &command);
    feedback.roll_deg = PID_AUV_CONTROL_LEVEL_ROLL_DEG + 3.0F;
    feedback.pitch_deg = PID_AUV_CONTROL_LEVEL_PITCH_DEG - 4.0F;
    test_control_config_without_attitude_slew(&config);
    config.pid.pitch_angle.kd = 0.0F;

    assert(PID_AUV_CONTROL_OK == pid_auv_control_init(&control, &config));
    assert(PID_AUV_CONTROL_OK == pid_auv_control_calculate(
        &control, &feedback, &command, PID_AUV_CONTROL_PERIOD_S, output));
    assert(0.0F > control.calculation.target_roll_rate_dps);
    assert(0.0F < control.calculation.target_pitch_rate_dps);

    assert(PID_AUV_CONTROL_OK == pid_auv_control_calculate(
        &control, &feedback, &command, PID_AUV_CONTROL_PERIOD_S, output));
    assert(0.0F > control.calculation.target_roll_rate_dps);
    assert(0.0F < control.calculation.target_pitch_rate_dps);
}

static void test_attitude_rate_target_slew(void)
{
    pid_auv_control_feedback_t feedback = {0};
    pid_auv_control_command_t command = {0};
    pid_auv_control_t control = {0};
    int16_t output[PID_AUV_CONTROL_MOTOR_COUNT] = {0};

    test_control_fixture(&feedback, &command);
    feedback.roll_deg = PID_AUV_CONTROL_LEVEL_ROLL_DEG;
    feedback.pitch_deg = PID_AUV_CONTROL_LEVEL_PITCH_DEG;
    command.flags |= PID_AUV_CONTROL_FLAG_ATTITUDE;
    command.roll_setpoint = 1000;
    command.pitch_setpoint = -1000;
    command.yaw_setpoint = 5200;
    assert(PID_AUV_CONTROL_OK == pid_auv_control_init(&control, NULL));
    assert(PID_AUV_CONTROL_OK == pid_auv_control_calculate(
        &control,
        &feedback,
        &command,
        PID_AUV_CONTROL_PERIOD_S,
        output));
    assert(0.0F < control.calculation.target_roll_rate_dps);
    assert(0.0F > control.calculation.target_pitch_rate_dps);
    assert(test_float_near(
        control.calculation.target_yaw_rate_dps,
        control.config.yaw_acceleration_limit_dps2 *
            PID_AUV_CONTROL_PERIOD_S,
        0.001F));

    assert(PID_AUV_CONTROL_OK == pid_auv_control_calculate(
        &control,
        &feedback,
        &command,
        PID_AUV_CONTROL_PERIOD_S,
        output));
    assert(0.0F < control.calculation.target_roll_rate_dps);
    assert(0.0F > control.calculation.target_pitch_rate_dps);
    assert(test_float_near(
        control.calculation.target_yaw_rate_dps,
        2.0F * control.config.yaw_acceleration_limit_dps2 *
            PID_AUV_CONTROL_PERIOD_S,
        0.001F));

    pid_auv_control_reset(&control);
    assert(0.0F == control.history.roll_rate_target_dps);
    assert(0.0F == control.history.pitch_rate_target_dps);
    assert(0.0F == control.history.yaw_rate_target_dps);
    command.roll_setpoint = -1000;
    command.pitch_setpoint = 1000;
    command.yaw_setpoint = 3200;
    assert(PID_AUV_CONTROL_OK == pid_auv_control_calculate(
        &control,
        &feedback,
        &command,
        PID_AUV_CONTROL_PERIOD_S,
        output));
    assert(0.0F > control.calculation.target_roll_rate_dps);
    assert(0.0F < control.calculation.target_pitch_rate_dps);
    assert(test_float_near(
        control.calculation.target_yaw_rate_dps,
        -control.config.yaw_acceleration_limit_dps2 *
            PID_AUV_CONTROL_PERIOD_S,
        0.001F));
}

/** @brief 验证偏航摇杆松开后的制动和航向捕获 */
static void test_yaw_release_brake_and_hold(void)
{
    pid_auv_control_feedback_t feedback = {0};
    pid_auv_control_command_t command = {0};
    pid_auv_control_config_t config = {0};
    pid_auv_control_t control = {0};
    int16_t output[PID_AUV_CONTROL_MOTOR_COUNT] = {0};
    uint32_t index = 0U;

    test_control_fixture(&feedback, &command);
    pid_auv_control_get_default_config(&config);
    config.yaw_acceleration_limit_dps2 = 100000.0F;
    command.lx = 500;
    assert(PID_AUV_CONTROL_OK == pid_auv_control_init(
        &control, &config));
    assert(PID_AUV_CONTROL_OK == pid_auv_control_calculate(
        &control,
        &feedback,
        &command,
        PID_AUV_CONTROL_PERIOD_S,
        output));
    assert(!control.target.yaw_valid);
    assert(!control.history.yaw_braking);
    assert(0.0F == control.calculation.target_yaw_rate_dps);
    assert(!control.pid.yaw_angle.initialized);
    assert(!control.pid.yaw_rate.initialized);
    assert(test_float_near(
        control.calculation.mixer.yaw,
        thruster_mixer_apply_deadband(
            0.5F, config.stick_deadband) *
            config.yaw_stick_direction * config.mixer.yaw_limit *
            config.gear_scale[command.gear],
        0.001F));

    command.lx = 0;
    feedback.gyro_z_dps = -8.0F;
    feedback.yaw_deg = 44.0F;
    assert(PID_AUV_CONTROL_OK == pid_auv_control_calculate(
        &control,
        &feedback,
        &command,
        PID_AUV_CONTROL_PERIOD_S,
        output));
    assert(control.history.yaw_braking);
    assert(!control.target.yaw_valid);
    assert(0U == control.history.yaw_brake_count);
    assert(0.0F == control.calculation.target_yaw_rate_dps);

    feedback.gyro_z_dps = 0.0F;
    for (index = 1U; index < config.yaw_brake_stable_count; index++)
    {
        feedback.yaw_deg += 0.1F;
        assert(PID_AUV_CONTROL_OK == pid_auv_control_calculate(
            &control,
            &feedback,
            &command,
            PID_AUV_CONTROL_PERIOD_S,
            output));
        assert(control.history.yaw_braking);
        assert(!control.target.yaw_valid);
    }

    feedback.yaw_deg = 46.0F;
    assert(PID_AUV_CONTROL_OK == pid_auv_control_calculate(
        &control,
        &feedback,
        &command,
        PID_AUV_CONTROL_PERIOD_S,
        output));
    assert(!control.history.yaw_braking);
    assert(control.target.yaw_valid);
    assert(0U == control.history.yaw_brake_count);
    assert(test_float_near(control.target.yaw_deg, 46.0F, 0.0001F));
}

/** @brief 验证整个系统的手动控制和停止状态 */
static void test_pure_control_manual_and_stop_states(void)
{
    pid_auv_control_feedback_t feedback = {0};
    pid_auv_control_command_t command = {0};
    pid_auv_control_t control = {0};
    int16_t output[PID_AUV_CONTROL_MOTOR_COUNT] = {0};
    uint32_t motor = 0U;

    test_control_fixture(&feedback, &command);
    command.lx = 500;
    command.ly = -500;
    command.ry = 1000;
    assert(PID_AUV_CONTROL_OK == pid_auv_control_init(&control, NULL));
    assert(PID_AUV_CONTROL_OK == pid_auv_control_calculate(
        &control,
        &feedback,
        &command,
        PID_AUV_CONTROL_PERIOD_S,
        output));
    assert(!control.target.depth_valid);
    assert(!control.target.yaw_valid);
    assert(test_float_near(
        control.calculation.mixer.heave,
        165.78947F,
        0.001F));
    assert(!control.pid.depth_position.initialized);
    assert(!control.pid.depth_velocity.initialized);
    assert(!control.pid.depth_acceleration.initialized);
    assert(0.0F == control.calculation.target_yaw_rate_dps);
    assert(0.0F != control.calculation.mixer.yaw);
    assert(!control.pid.yaw_angle.initialized);
    assert(!control.pid.yaw_rate.initialized);
    assert(0.0F != control.history.surge_output);

    command.lx = 0;
    command.ly = -1000;
    command.ry = 0;
    command.gear = 2U;
    assert(PID_AUV_CONTROL_OK == pid_auv_control_calculate(
        &control,
        &feedback,
        &command,
        PID_AUV_CONTROL_PERIOD_S,
        output));
    assert(test_float_near(
        control.calculation.mixer.heave,
        control.config.manual_heave_output_limit,
        0.001F));
    for (motor = 4U; motor < PID_AUV_CONTROL_MOTOR_COUNT; motor++)
    {
        assert((500 == output[motor]) || (-500 == output[motor]));
    }

    command.ly = 0;
    feedback.depth_timestamp_ms++;
    assert(PID_AUV_CONTROL_OK == pid_auv_control_calculate(
        &control,
        &feedback,
        &command,
        PID_AUV_CONTROL_PERIOD_S,
        output));
    assert(control.target.depth_valid);
    assert(test_float_near(
        control.target.depth_m,
        control.estimator.depth_m,
        0.0001F));
    assert(control.pid.depth_position.initialized);
    assert(control.pid.depth_velocity.initialized);
    assert(control.pid.depth_acceleration.initialized);

    command.flags = 0U;
    assert(PID_AUV_CONTROL_ERROR_STATE == pid_auv_control_calculate(
        &control,
        &feedback,
        &command,
        PID_AUV_CONTROL_PERIOD_S,
        output));
    assert(!control.armed);
}

/** @brief 验证水平推进器在摇杆回中时立即停转 */
static void test_horizontal_output_stops_without_slew(void)
{
    pid_auv_control_feedback_t feedback = {0};
    pid_auv_control_command_t command = {0};
    pid_auv_control_t control = {0};
    int16_t output[PID_AUV_CONTROL_MOTOR_COUNT] = {0};
    uint32_t motor = 0U;

    test_control_fixture(&feedback, &command);
    command.rx = 1000;
    command.ry = 1000;
    assert(PID_AUV_CONTROL_OK == pid_auv_control_init(&control, NULL));
    assert(PID_AUV_CONTROL_OK == pid_auv_control_calculate(
        &control,
        &feedback,
        &command,
        PID_AUV_CONTROL_PERIOD_S,
        output));
    assert(test_float_near(
        control.history.surge_output,
        control.config.horizontal_output_limit *
            control.config.gear_scale[command.gear],
        0.0001F));
    assert(test_float_near(
        control.history.sway_output,
        control.config.horizontal_output_limit *
            control.config.gear_scale[command.gear],
        0.0001F));

    command.rx = 0;
    command.ry = 0;
    assert(PID_AUV_CONTROL_OK == pid_auv_control_calculate(
        &control,
        &feedback,
        &command,
        PID_AUV_CONTROL_PERIOD_S,
        output));
    assert(0.0F == control.history.surge_output);
    assert(0.0F == control.history.sway_output);
    for (motor = 0U; motor < 4U; motor++)
    {
        assert(0 == output[motor]);
    }
}

/**
 * @brief 模拟读取整个系统的传感器反馈
 * @param[in] p_context 测试上下文
 * @param[out] p_feedback 模拟反馈输出
 * @return 读取成功返回 true，否则返回 false
 */
static bool test_feedback_read(
    void *p_context,
    pid_auv_control_feedback_t *p_feedback)
{
    test_context_t *p_test = (test_context_t *)p_context;

    if (!p_test->feedback_result)
    {
        return false;
    }
    *p_feedback = p_test->feedback;
    return true;
}

/**
 * @brief 模拟写入单个推进器输出
 * @param[in] p_context 测试上下文
 * @param[in] motor_index 推进器索引
 * @param[in] output 推进器输出
 * @return 写入成功返回 true，否则返回 false
 */
static bool test_motor_write(
    void *p_context,
    const uint8_t motor_index,
    const int16_t output)
{
    test_context_t *p_test = (test_context_t *)p_context;

    p_test->write_count++;
    if ((int32_t)motor_index == p_test->failed_motor)
    {
        return false;
    }
    p_test->motor_output[motor_index] = output;
    return true;
}

/**
 * @brief 模拟停止整个系统的全部推进器
 * @param[in,out] p_context 测试上下文
 */
static void test_motor_stop_all(void *p_context)
{
    test_context_t *p_test = (test_context_t *)p_context;

    p_test->stop_count++;
    (void)memset(p_test->motor_output, 0, sizeof(p_test->motor_output));
}

/**
 * @brief 模拟读取整个系统的毫秒时基
 * @param[in] p_context 测试上下文
 * @return 模拟系统时间，单位 ms
 */
static uint32_t test_tick_get_ms(void *p_context)
{
    return ((test_context_t *)p_context)->tick_ms;
}

/**
 * @brief 初始化带外部接口的控制测试夹具
 * @param[out] p_context 测试上下文
 * @param[out] p_interface 模拟外部资源接口
 * @param[out] p_command 模拟控制指令
 */
static void test_registered_fixture(
    test_context_t * const p_context,
    pid_auv_control_interface_t * const p_interface,
    pid_auv_control_command_t * const p_command)
{
    test_control_fixture(&p_context->feedback, p_command);
    p_context->tick_ms = 100U;
    p_context->failed_motor = -1;
    p_context->feedback_result = true;
    p_interface->pf_feedback_read = test_feedback_read;
    p_interface->pf_motor_write = test_motor_write;
    p_interface->pf_motor_stop_all = test_motor_stop_all;
    p_interface->pf_tick_get_ms = test_tick_get_ms;
    p_interface->p_context = p_context;
}

/** @brief 验证注册执行和推进器写入失败处理 */
static void test_registered_execution_and_motor_failure(void)
{
    test_context_t context = {0};
    pid_auv_control_interface_t interface = {0};
    pid_auv_control_command_t command = {0};
    pid_auv_control_t control = {0};

    test_registered_fixture(&context, &interface, &command);
    assert(PID_AUV_CONTROL_OK == pid_auv_control_register(
        &control, &interface, NULL));
    assert(PID_AUV_CONTROL_OK == pid_auv_control_execute(
        &control, &command, true));
    assert(PID_AUV_CONTROL_MOTOR_COUNT == context.write_count);

    pid_auv_control_stop(&control);
    context.failed_motor = 3;
    context.write_count = 0U;
    context.stop_count = 0U;
    assert(PID_AUV_CONTROL_ERROR_MOTOR == pid_auv_control_execute(
        &control, &command, true));
    assert(4U == context.write_count);
    assert(1U == context.stop_count);
    assert(!control.armed);
}

/** @brief 验证整个系统的反馈和指令超时处理 */
static void test_registered_timeouts(void)
{
    test_context_t context = {0};
    pid_auv_control_interface_t interface = {0};
    pid_auv_control_command_t command = {0};
    pid_auv_control_t control = {0};

    test_registered_fixture(&context, &interface, &command);
    assert(PID_AUV_CONTROL_OK == pid_auv_control_register(
        &control, &interface, NULL));
    assert(PID_AUV_CONTROL_OK == pid_auv_control_execute(
        &control, &command, true));
    assert(control.target.depth_valid);
    assert(control.target.yaw_valid);
    context.tick_ms =
        command.timestamp_ms + PID_AUV_CONTROL_COMMAND_TIMEOUT_MS + 1U;
    assert(PID_AUV_CONTROL_ERROR_STATE == pid_auv_control_execute(
        &control, &command, true));
    assert(1U == context.stop_count);
    assert(control.target.depth_valid);
    assert(control.target.yaw_valid);

    context.tick_ms = 100U;
    command.timestamp_ms = 100U;
    context.feedback.imu_timestamp_ms = 0U;
    assert(PID_AUV_CONTROL_ERROR_FEEDBACK == pid_auv_control_execute(
        &control, &command, true));
    assert(2U == context.stop_count);
    assert(control.target.depth_valid);
    assert(control.target.yaw_valid);
}

/** @brief 验证 I2C 传感器失效窗口内使用完整反馈缓存 */
static void test_sensor_loss_grace_period(void)
{
    test_context_t context = {0};
    pid_auv_control_interface_t interface = {0};
    pid_auv_control_command_t command = {0};
    pid_auv_control_t control = {0};

    test_registered_fixture(&context, &interface, &command);
    assert(PID_AUV_CONTROL_OK == pid_auv_control_register(
        &control, &interface, NULL));
    command.lx = 600;
    command.ly = -600;
    command.rx = 600;
    command.ry = -600;
    assert(PID_AUV_CONTROL_OK == pid_auv_control_execute(
        &control, &command, true));
    control.pid.yaw_rate.integral_output = 1.0F;

    context.feedback.imu_valid = false;
    context.tick_ms++;
    context.feedback.depth_timestamp_ms = context.tick_ms;
    command.timestamp_ms = context.tick_ms;
    command.lx = 500;
    command.ly = -500;
    command.rx = 500;
    command.ry = 500;
    command.flags |= PID_AUV_CONTROL_FLAG_DEPTH_TARGET |
        PID_AUV_CONTROL_FLAG_ATTITUDE;
    command.depth_setpoint = 2345;
    command.yaw_setpoint = 900;
    assert(PID_AUV_CONTROL_OK == pid_auv_control_execute(
        &control, &command, true));
    assert(0U == context.stop_count);
    assert(!control.target.depth_valid);
    assert(!control.target.yaw_valid);
    assert(0.0F == control.pid.yaw_rate.integral_output);
    assert(0.0F != control.history.surge_output);
    assert(0.0F != control.history.sway_output);

    context.feedback.depth_valid = false;
    context.tick_ms += PID_AUV_CONTROL_SENSOR_LOSS_GRACE_MS - 1U;
    command.timestamp_ms = context.tick_ms;
    assert(PID_AUV_CONTROL_OK == pid_auv_control_execute(
        &control, &command, true));
    assert(0U == context.stop_count);
    assert(!control.target.depth_valid);

    context.feedback.imu_valid = true;
    context.feedback.depth_valid = true;
    context.feedback.depth_mm = 2222;
    context.feedback.yaw_deg = 57.0F;
    context.feedback.imu_timestamp_ms = context.tick_ms;
    context.feedback.depth_timestamp_ms = context.tick_ms;
    assert(PID_AUV_CONTROL_OK == pid_auv_control_execute(
        &control, &command, true));
    assert(control.history.last_valid_feedback_available);
    assert(!control.history.sensor_loss_active);
    assert(test_float_near(control.target.depth_m, 2.222F, 0.0001F));
    assert(test_float_near(control.target.yaw_deg, 57.0F, 0.0001F));
    assert(0.0F == control.history.surge_output);
    assert(0.0F == control.history.sway_output);

    context.tick_ms++;
    context.feedback.imu_timestamp_ms = context.tick_ms;
    context.feedback.depth_timestamp_ms = context.tick_ms;
    command.timestamp_ms = context.tick_ms;
    assert(PID_AUV_CONTROL_OK == pid_auv_control_execute(
        &control, &command, true));
    assert(test_float_near(control.target.depth_m, 2.345F, 0.0001F));
    assert(test_float_near(control.target.yaw_deg, 9.0F, 0.0001F));
    assert(0.0F != control.history.surge_output);
    assert(0.0F != control.history.sway_output);

    context.feedback.imu_valid = false;
    context.tick_ms++;
    command.timestamp_ms = context.tick_ms;
    assert(PID_AUV_CONTROL_OK == pid_auv_control_execute(
        &control, &command, true));

    context.tick_ms += PID_AUV_CONTROL_SENSOR_LOSS_GRACE_MS;
    command.timestamp_ms = context.tick_ms;
    assert(PID_AUV_CONTROL_ERROR_FEEDBACK == pid_auv_control_execute(
        &control, &command, true));
    assert(1U == context.stop_count);
}

/** @brief Verify a feedback-read failure uses the same bounded cache. */
static void test_feedback_read_failure_uses_cache(void)
{
    test_context_t context = {0};
    pid_auv_control_interface_t interface = {0};
    pid_auv_control_command_t command = {0};
    pid_auv_control_t control = {0};

    test_registered_fixture(&context, &interface, &command);
    assert(PID_AUV_CONTROL_OK == pid_auv_control_register(
        &control, &interface, NULL));
    assert(PID_AUV_CONTROL_OK == pid_auv_control_execute(
        &control, &command, true));

    context.feedback_result = false;
    context.tick_ms++;
    command.timestamp_ms = context.tick_ms;
    assert(PID_AUV_CONTROL_OK == pid_auv_control_execute(
        &control, &command, true));
    assert(0U == context.stop_count);
    assert(control.target.depth_valid);
}

/** @brief Verify failed feedback without a complete cached sample stops. */
static void test_sensor_loss_without_cached_feedback_stops(void)
{
    test_context_t context = {0};
    pid_auv_control_interface_t interface = {0};
    pid_auv_control_command_t command = {0};
    pid_auv_control_t control = {0};

    test_registered_fixture(&context, &interface, &command);
    context.feedback.imu_valid = false;
    assert(PID_AUV_CONTROL_OK == pid_auv_control_register(
        &control, &interface, NULL));
    assert(PID_AUV_CONTROL_ERROR_FEEDBACK == pid_auv_control_execute(
        &control, &command, true));
    assert(1U == context.stop_count);
}

/** @brief 验证指定单个 PID 环的运行时配置接口 */
static void test_pid_runtime_configuration(void)
{
    pid_auv_control_t control = {0};
    pid_controller_config_t config = {0};
    pid_controller_config_t readback = {0};

    assert(PID_AUV_CONTROL_OK == pid_auv_control_init(&control, NULL));
    assert(PID_AUV_CONTROL_OK == pid_auv_control_get_pid_config(
        &control, PID_AUV_LOOP_YAW_RATE, &config));
    config.kp = 3.25F;
    assert(PID_AUV_CONTROL_OK == pid_auv_control_set_pid_config(
        &control, PID_AUV_LOOP_YAW_RATE, &config));
    assert(PID_AUV_CONTROL_OK == pid_auv_control_get_pid_config(
        &control, PID_AUV_LOOP_YAW_RATE, &readback));
    assert(test_float_near(readback.kp, 3.25F, 0.0001F));
    config.max_output = 0.0F;
    assert(PID_AUV_CONTROL_OK == pid_auv_control_set_pid_config(
        &control, PID_AUV_LOOP_YAW_RATE, &config));
    assert(PID_AUV_CONTROL_OK == pid_auv_control_get_pid_config(
        &control, PID_AUV_LOOP_YAW_RATE, &readback));
    assert(0.0F == readback.max_output);
    control.pid.yaw_rate.integral_output = 10.0F;
    assert(PID_AUV_CONTROL_OK == pid_auv_control_reset_pid(
        &control, PID_AUV_LOOP_YAW_RATE));
    assert(test_float_near(
        control.pid.yaw_rate.integral_output,
        0.0F,
        0.0001F));
}

/**
 * @brief 运行 AUV 控制中间件的全部单元测试
 * @return 全部测试通过返回 0
 */
int main(void)
{
    test_attitude_euler_rate_to_body_rate();
    test_pid_basic_calculation();
    test_pid_trapezoid_integral();
    test_pid_changing_integration_rate();
    test_pid_integral_and_output_limits();
    test_pid_derivative_and_filters();
    test_pid_deadband_reset_and_error_handle();
    test_pid_zero_max_output();
    test_pid_saturation_feedback();
    test_control_default_config();
    test_depth_estimator_new_sample_gate();
    test_thruster_mixer_axes_and_desaturation();
    test_depth_thrust_compensation_and_manual_bypass();
    test_depth_cascade_saturation_feedback();
    test_yaw_motor_staging_mixer();
    test_pure_control_target_capture_and_yaw_wrap();
    test_attitude_angle_deadband();
    test_attitude_angle_loops_remain_active();
    test_attitude_rate_target_slew();
    test_yaw_release_brake_and_hold();
    test_pure_control_manual_and_stop_states();
    test_horizontal_output_stops_without_slew();
    test_registered_execution_and_motor_failure();
    test_registered_timeouts();
    test_sensor_loss_grace_period();
    test_feedback_read_failure_uses_cache();
    test_sensor_loss_without_cached_feedback_stops();
    test_pid_runtime_configuration();
    (void)puts("pid_auv_control tests passed");
    return 0;
}

//******************************** Functions ********************************//
