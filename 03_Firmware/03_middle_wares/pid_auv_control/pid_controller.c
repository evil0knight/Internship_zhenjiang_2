/******************************************************************************
 * Copyright (C) 2026 Fangzhou Technology, Inc. or its affiliates.
 *
 * All Rights Reserved.
 *
 * @file pid_controller.c
 *
 * @brief Implements the RM-style position-form PID controller.
 *        实现参考 RM 风格的单环位置式 PID 控制器
 *
 *****************************************************************************/

#include "pid_controller.h"

#include "pid_auv_control_config.h"

#include <stddef.h>
#include <string.h>

//******************************** Prototypes *******************************//

static float pid_controller_abs(float value);
static float pid_controller_limit(float value, float limit);
static bool pid_controller_float_is_valid(float value);
static void pid_controller_changing_integration_rate(
    pid_controller_t *p_pid,
    const pid_controller_config_t *p_config);
static void pid_controller_integral_limit(
    pid_controller_t *p_pid,
    const pid_controller_config_t *p_config);
static void pid_controller_error_handle(
    pid_controller_t *p_pid,
    const pid_controller_config_t *p_config);

//******************************** Prototypes *******************************//

//******************************** Functions ********************************//

/**
 * @brief 计算单个浮点数的绝对值
 * @param[in] value 输入值
 * @return 输入值的绝对值
 */
static float pid_controller_abs(const float value)
{
    return (0.0F > value) ? -value : value;
}

/**
 * @brief 将单个控制量限制在指定绝对值范围内
 * @param[in] value 待限制的控制量
 * @param[in] limit 最大绝对值
 * @return 限制后的控制量
 */
static float pid_controller_limit(const float value, const float limit)
{
    if (value > limit)
    {
        return limit;
    }
    if (value < -limit)
    {
        return -limit;
    }
    return value;
}

/**
 * @brief 检查浮点数是否合法
 * @param[in] value 待检查的浮点数
 * @return 数据合法返回 true，否则返回 false
 */
static bool pid_controller_float_is_valid(const float value)
{
    return ((value == value) &&
            (1000000.0F > pid_controller_abs(value)));
}

/**
 * @brief 计算单个 PID 环的变速积分输入
 * @param[in,out] p_pid 单环 PID 运行状态
 * @param[in] p_config 单环 PID 参数
 */
static void pid_controller_changing_integration_rate(
    pid_controller_t * const p_pid,
    const pid_controller_config_t * const p_config)
{
    // pid_controller_abs: 取误差绝对值，用于判断误差大小等级
    float absolute_error = pid_controller_abs(p_pid->error);

    if ((p_pid->error * p_pid->integral_output) <= 0.0F)
    {//如果当前积分和已经累计的积分反向,肯定不会超幅度,保留积分
        return;
    }
    if (absolute_error <= p_config->coefficient_b)
    {//误差很小,则说明需要积分去修正一下,保留积分
        return;
    }
    if (absolute_error <=
        (p_config->coefficient_a + p_config->coefficient_b))
    {//误差在 (B, A+B] 之间，对积分项做线性衰减
        p_pid->integral_term *=
            (p_config->coefficient_a - absolute_error +
             p_config->coefficient_b) /
            p_config->coefficient_a;
    }
    else
    {//误差太大,积分直接清零
        p_pid->integral_term = 0.0F;
    }
}

/**
 * @brief 限制单个 PID 环的积分输出
 * @param[in,out] p_pid 单环 PID 运行状态
 * @param[in] p_config 单环 PID 参数
 */
static void pid_controller_integral_limit(
    pid_controller_t * const p_pid,
    const pid_controller_config_t * const p_config)
{
    float candidate_integral =
        p_pid->integral_output + p_pid->integral_term;    //历史积分
    float candidate_output = p_pid->proportional_output +
        p_pid->integral_output + p_pid->derivative_output;//本次pid输出

    // pid_controller_abs: 取候选输出的绝对值，判断是否超过最大输出限幅
    // 输出超限且积分同向累计时抑制积分（积分抗饱和）
    if ((pid_controller_abs(candidate_output) >
         p_config->max_output) &&
        ((p_pid->error * p_pid->integral_output) > 0.0F))
    {
        p_pid->integral_term = 0.0F;                     //那本次的积分就清零
        candidate_integral = p_pid->integral_output;
    }

    // 对候选积分进行普通限幅
    if (candidate_integral > p_config->integral_limit)
    {
        p_pid->integral_output = p_config->integral_limit;
        p_pid->integral_term = 0.0F;
    }
    else if (candidate_integral < -p_config->integral_limit)
    {
        p_pid->integral_output = -p_config->integral_limit;
        p_pid->integral_term = 0.0F;
    }
}

/**
 * @brief 检测单个 PID 环的堵转异常
 * @note 指定距离下潜时可能误判，需后续确认
 * @param[in,out] p_pid 单环 PID 运行状态
 * @param[in] p_config 单环 PID 参数
 */
static void pid_controller_error_handle(
    pid_controller_t * const p_pid,
    const pid_controller_config_t * const p_config)
{
    if (0.0F == p_config->max_output)
    {
        p_pid->error_handler.count = 0U;
        p_pid->error_handler.type = PID_CONTROLLER_ERROR_NONE;
        return;
    }

    // pid_controller_abs: 取输出和目标值的绝对值
    // 不检测堵转的场景: 输出几乎为零(系统静止), 目标值本身接近零
    if ((pid_controller_abs(p_pid->output) <
         (p_config->max_output *
          PID_AUV_CONTROL_PID_BLOCKED_OUTPUT_RATIO)) ||
        (pid_controller_abs(p_pid->setpoint) <
         PID_AUV_CONTROL_PID_BLOCKED_TARGET_LIMIT))
    {
        p_pid->error_handler.count = 0U;
        p_pid->error_handler.type = PID_CONTROLLER_ERROR_NONE;
        return;
    }

    // pid_controller_abs: 计算相对误差比例，超过95%则判定为堵转
    if ((pid_controller_abs(p_pid->setpoint - p_pid->measurement) /
         pid_controller_abs(p_pid->setpoint)) >
        PID_AUV_CONTROL_PID_BLOCKED_ERROR_RATIO)
    {//实际测量值距离目标值差了 95% 以上
        p_pid->error_handler.count++;//计次判断
    }
    else
    {
        p_pid->error_handler.count = 0U;
        p_pid->error_handler.type = PID_CONTROLLER_ERROR_NONE;
    }

    if (p_pid->error_handler.count >
        PID_AUV_CONTROL_PID_BLOCKED_COUNT_LIMIT)
    {
        p_pid->error_handler.type = PID_CONTROLLER_ERROR_BLOCKED;
    }
}

/**
 * @brief 检查单环 PID 配置是否合法
 *
 * 校验项：所有浮点参数有效、Kp/Ki/Kd 和 max_output 非负、
 * improvements 掩码仅含有效位、启用积分限幅时 integral_limit 必须为正、
 * 启用变速积分时 coefficient_a 必须为正。
 *
 * @param[in] p_config 待检查的 PID 配置
 * @return 配置合法返回 true，否则返回 false
 */
bool pid_controller_config_is_valid(
    const pid_controller_config_t * const p_config)
{
    const uint32_t valid_improvements =
        PID_CONTROLLER_INTEGRAL_LIMIT |
        PID_CONTROLLER_DERIVATIVE_ON_MEASUREMENT |
        PID_CONTROLLER_TRAPEZOID_INTEGRAL |
        PID_CONTROLLER_PROPORTIONAL_ON_MEASUREMENT |
        PID_CONTROLLER_OUTPUT_FILTER |
        PID_CONTROLLER_CHANGING_INTEGRATION_RATE |
        PID_CONTROLLER_DERIVATIVE_FILTER |
        PID_CONTROLLER_ERROR_HANDLE;

    if (NULL == p_config)
    {
        return false;
    }

    // pid_controller_float_is_valid: 校验各项参数非NaN且范围合理
    if (!pid_controller_float_is_valid(p_config->kp) ||
        !pid_controller_float_is_valid(p_config->ki) ||
        !pid_controller_float_is_valid(p_config->kd) ||
        !pid_controller_float_is_valid(p_config->max_output) ||
        !pid_controller_float_is_valid(p_config->dead_band) ||
        !pid_controller_float_is_valid(p_config->integral_limit) ||
        !pid_controller_float_is_valid(p_config->coefficient_a) ||
        !pid_controller_float_is_valid(p_config->coefficient_b) ||
        !pid_controller_float_is_valid(p_config->output_lpf_rc) ||
        !pid_controller_float_is_valid(p_config->derivative_lpf_rc))
    {
        return false;
    }

    if ((0.0F > p_config->kp) || (0.0F > p_config->ki) ||
        (0.0F > p_config->kd) || (0.0F > p_config->max_output) ||
        (0.0F > p_config->dead_band) ||
        (0.0F > p_config->integral_limit) ||
        (0.0F > p_config->coefficient_a) ||
        (0.0F > p_config->coefficient_b) ||
        (0.0F > p_config->output_lpf_rc) ||
        (0.0F > p_config->derivative_lpf_rc) ||
        (0U != (p_config->improvements & ~valid_improvements)))
    {
        return false;
    }

    if ((0U != (p_config->improvements &
                PID_CONTROLLER_INTEGRAL_LIMIT)) &&
        (0.0F >= p_config->integral_limit))
    {
        return false;
    }

    return ((0U == (p_config->improvements &
                    PID_CONTROLLER_CHANGING_INTEGRATION_RATE)) ||
            (0.0F < p_config->coefficient_a));
}

/**
 * @brief 初始化单个 PID 控制环的运行状态，将全部中间变量清零
 * @param[out] p_pid 待初始化的 PID 实例，为 NULL 时直接返回
 */
void pid_controller_init(pid_controller_t * const p_pid)
{
    if (NULL == p_pid)
    {
        return;
    }

    (void)memset(p_pid, 0, sizeof(*p_pid));//清零单环运行状态
}

/**
 * @brief 复位单个 PID 控制环的运行状态，与 init 行为相同
 * @param[in,out] p_pid PID 实例
 */
void pid_controller_reset(pid_controller_t * const p_pid)
{
    pid_controller_init(p_pid);
}

/**
 * @brief 计算单个位置式 PID 控制环的本周期输出
 *
 * 算法流程：
 * 1. 输入校验，首次调用时初始化历史值（防积分跳变）
 * 2. 死区判断：误差在死区内输出清零，死区外计算 P/I/D 三项
 * 3. 按 improvements 掩码依次应用改进功能：梯形积分、变速积分、
 *    微分先行、微分滤波、积分限幅、输出滤波
 * 4. 输出限幅后，可选执行堵转检测
 * 5. 保存历史值供下一周期使用
 *
 * @param[in,out] p_pid PID 实例
 * @param[in] p_config 当前单环 PID 参数
 * @param[in] measurement 当前测量值
 * @param[in] setpoint 当前目标值
 * @param[in] dt_s 控制周期，单位 s
 * @return PID 控制输出，输入非法时返回 0
 */
float pid_controller_calculate(
    pid_controller_t * const p_pid,
    const pid_controller_config_t * const p_config,
    const float measurement,
    const float setpoint,
    const float dt_s)
{
    // pid_controller_config_is_valid: 校验9项PID参数全部合法
    // pid_controller_float_is_valid: 校验浮点数非NaN且绝对值<1e6
    if ((NULL == p_pid) || !pid_controller_config_is_valid(p_config) ||
        !pid_controller_float_is_valid(measurement) ||
        !pid_controller_float_is_valid(setpoint) ||
        !pid_controller_float_is_valid(dt_s) || (0.0F >= dt_s))
    {
        return 0.0F;
    }

    p_pid->measurement = measurement;
    p_pid->setpoint = setpoint;
    p_pid->error = setpoint - measurement;
    p_pid->dt_s = dt_s;                         //记录输入

    if (!p_pid->initialized)
    {//首次积分防跳变
        p_pid->previous_measurement = measurement;
        p_pid->previous_error = p_pid->error;
        p_pid->initialized = true;
    }

    // pid_controller_abs: 取误差绝对值，与死区比较，死区内输出清零
    if (pid_controller_abs(p_pid->error) > p_config->dead_band)
    {//死区判断,死区内输出清零,死区外计算输出
        p_pid->proportional_output =
            p_config->kp * p_pid->error;                        //P输出
        p_pid->integral_term =
            p_config->ki * p_pid->error * dt_s;                 //I输出
        p_pid->derivative_output = p_config->kd *               //D输出
            (p_pid->error - p_pid->previous_error) / dt_s;

        //↓↓↓↓改进功能↓↓↓↓
        if (0U != (p_config->improvements &                 //梯形积分
                   PID_CONTROLLER_TRAPEZOID_INTEGRAL))//
        {
            p_pid->integral_term = p_config->ki *//理解为每次积分滤波
                (p_pid->error + p_pid->previous_error) * 0.5F * dt_s;
        }
        if (0U != (p_config->improvements &                 //变速积分
                   PID_CONTROLLER_CHANGING_INTEGRATION_RATE))
        {                                     // 根据误差大小衰减积分项，防止超调
            pid_controller_changing_integration_rate(p_pid, p_config);
        }
        if (0U != (p_config->improvements &                 //微分先行
                   PID_CONTROLLER_DERIVATIVE_ON_MEASUREMENT))
        {                                     //消灭设定值突变造成的 D 项尖峰
            p_pid->derivative_output = p_config->kd *//只对测量数微分
                (p_pid->previous_measurement - measurement) / dt_s;
        }
        if ((0U != (p_config->improvements &                //微分滤波
                    PID_CONTROLLER_DERIVATIVE_FILTER)) &&
            (0.0F < p_config->derivative_lpf_rc))//用来抑制高频
        {
            p_pid->derivative_output =
                (p_pid->derivative_output * dt_s +
                 p_pid->previous_derivative_output *
                 p_config->derivative_lpf_rc) /
                (p_config->derivative_lpf_rc + dt_s);
        }
        if (0U != (p_config->improvements &                 // 积分限幅
                   PID_CONTROLLER_INTEGRAL_LIMIT))
        {
            // 积分抗饱和：输出超限且积分同向时抑制积分，并对积分绝对值限幅
            pid_controller_integral_limit(p_pid, p_config);
        }

        p_pid->integral_output += p_pid->integral_term;
        p_pid->output = p_pid->proportional_output +
            p_pid->integral_output + p_pid->derivative_output;

        if ((0U != (p_config->improvements &                // 输出滤波
                    PID_CONTROLLER_OUTPUT_FILTER)) &&
            (0.0F < p_config->output_lpf_rc))
        {
            p_pid->output = (p_pid->output * dt_s +
                p_pid->previous_output * p_config->output_lpf_rc) /
                (p_config->output_lpf_rc + dt_s);
        }
        // pid_controller_limit: 将输出钳位到 [-max_output, max_output]
        p_pid->output = pid_controller_limit(
            p_pid->output,
            p_config->max_output);
    }
    else
    {
        p_pid->proportional_output = 0.0F;
        p_pid->derivative_output = 0.0F;
        p_pid->integral_term = 0.0F;
        p_pid->output = 0.0F;
    }

    if (0U != (p_config->improvements &
               PID_CONTROLLER_ERROR_HANDLE))
    {                                                       // 堵转检测
        // pid_controller_error_handle: 检测输出满幅但测量不跟踪的堵转异常
        pid_controller_error_handle(p_pid, p_config);
    }

    p_pid->previous_measurement = p_pid->measurement;
    p_pid->previous_error = p_pid->error;
    p_pid->previous_integral_term = p_pid->integral_term;
    p_pid->previous_output = p_pid->output;
    p_pid->previous_derivative_output = p_pid->derivative_output;

    return p_pid->output;
}

/**
 * @brief 根据执行器饱和反馈撤销本周期同向积分
 *
 * 当混控缩小了执行器输出，且 PID 输出与误差方向相同时，继续积分只会
 * 进一步加重饱和。此时撤销本周期积分；误差反向时保留积分以帮助退出饱和。
 *
 * @param[in,out] p_pid PID 实例
 * @param[in] output_scale 执行器实际输出缩放比例，范围 [0, 1]
 */
void pid_controller_apply_saturation_feedback(
    pid_controller_t * const p_pid,
    const float output_scale)
{
    if ((NULL == p_pid) || !p_pid->initialized ||
        !pid_controller_float_is_valid(output_scale) ||
        (0.0F > output_scale) || (1.0F <= output_scale))
    {
        return;
    }

    if (((p_pid->error * p_pid->output) > 0.0F) &&
        ((p_pid->integral_term * p_pid->output) > 0.0F))
    {
        p_pid->integral_output -= p_pid->integral_term;
        p_pid->integral_term = 0.0F;
        p_pid->previous_integral_term = 0.0F;
    }
}

//******************************** Functions ********************************//
