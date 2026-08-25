/******************************************************************************
 * Copyright (C) 2026 Fangzhou Technology, Inc. or its affiliates.
 *
 * All Rights Reserved.
 *
 * @file pid_auv_control.h
 *
 * @brief Declares the reusable AUV cascade PID control algorithm.
 *        声明可复用的 AUV 串级 PID 控制系统
 *
 *****************************************************************************/

#ifndef PID_AUV_CONTROL_H
#define PID_AUV_CONTROL_H

//******************************** Includes *********************************//

#include "depth_estimator.h"
#include "pid_controller.h"
#include "thruster_mixer.h"

#include <stdbool.h>
#include <stdint.h>

//******************************** Includes *********************************//

//******************************** Defines **********************************//

#define PID_AUV_CONTROL_MOTOR_COUNT        THRUSTER_MIXER_MOTOR_COUNT
#define PID_AUV_CONTROL_GEAR_COUNT         3U
#define PID_AUV_CONTROL_PERIOD_S           0.005F

#define PID_AUV_CONTROL_FLAG_ARMED         (1U << 0)
#define PID_AUV_CONTROL_FLAG_ESTOP         (1U << 1)
#define PID_AUV_CONTROL_FLAG_DEPTH_TARGET  (1U << 2)
#define PID_AUV_CONTROL_FLAG_ATTITUDE      (1U << 3)

//******************************** Defines **********************************//

//******************************** Typedefs *********************************//

typedef enum
{
    PID_AUV_CONTROL_OK = 0,
    PID_AUV_CONTROL_ERROR_PARAMETER,
    PID_AUV_CONTROL_ERROR_STATE,
    PID_AUV_CONTROL_ERROR_FEEDBACK,
    PID_AUV_CONTROL_ERROR_MOTOR,
    PID_AUV_CONTROL_RESERVED = 0x7FFFFFFF
} pid_auv_control_status_t;

typedef enum
{
    PID_AUV_LOOP_DEPTH_POSITION = 0,
    PID_AUV_LOOP_DEPTH_VELOCITY,
    PID_AUV_LOOP_DEPTH_ACCELERATION,
    PID_AUV_LOOP_ROLL_ANGLE,
    PID_AUV_LOOP_ROLL_RATE,
    PID_AUV_LOOP_PITCH_ANGLE,
    PID_AUV_LOOP_PITCH_RATE,
    PID_AUV_LOOP_YAW_ANGLE,
    PID_AUV_LOOP_YAW_RATE,
    PID_AUV_LOOP_COUNT
} pid_auv_control_pid_loop_t;//pid的9个环

typedef struct
{
    // 包含关系：由 pid_auv_control_config_t 包含
    pid_controller_config_t depth_position;     // 深度位置环参数
    pid_controller_config_t depth_velocity;     // 深度速度环参数
    pid_controller_config_t depth_acceleration; // 深度加速度环参数
    pid_controller_config_t roll_angle;         // 横滚角度环参数
    pid_controller_config_t roll_rate;          // 横滚角速度环参数
    pid_controller_config_t pitch_angle;        // 俯仰角度环参数
    pid_controller_config_t pitch_rate;         // 俯仰角速度环参数
    pid_controller_config_t yaw_angle;          // 偏航角度环参数
    pid_controller_config_t yaw_rate;           // 偏航角速度环参数
} pid_auv_control_pid_config_t; // 整个系统各 PID 控制环的参数组

typedef struct
{
    // 包含关系：由 pid_auv_control_t 包含
    pid_controller_t depth_position;     // 深度位置环
    pid_controller_t depth_velocity;     // 深度速度环
    pid_controller_t depth_acceleration; // 深度加速度环
    pid_controller_t roll_angle;         // 横滚角度环
    pid_controller_t roll_rate;          // 横滚角速度环
    pid_controller_t pitch_angle;        // 俯仰角度环
    pid_controller_t pitch_rate;         // 俯仰角速度环
    pid_controller_t yaw_angle;          // 偏航角度环
    pid_controller_t yaw_rate;           // 偏航角速度环
} pid_auv_control_pid_group_t; // 9个 PID 控制环的运行中间变量

typedef struct
{
    // 包含关系：不被其他结构体包含，由反馈接口填充
    float acc_x_mps2;            // X 轴加速度，m/s^2
    float acc_y_mps2;            // Y 轴加速度，m/s^2
    float acc_z_mps2;            // Z 轴加速度，m/s^2
    float gyro_x_dps;            // X 轴角速度，deg/s
    float gyro_y_dps;            // Y 轴角速度，deg/s
    float gyro_z_dps;            // Z 轴角速度，deg/s
    float roll_deg;              // 横滚角，deg
    float pitch_deg;             // 俯仰角，deg
    float yaw_deg;               // 偏航角，deg
    float estimated_depth_m;     // 状态估计深度，m
    float vertical_velocity_mps; // 状态估计垂向速度，m/s
    float vertical_acceleration_mps2; // 状态估计垂向加速度，m/s^2
    int32_t depth_mm;            // 压力深度，mm
    uint32_t imu_timestamp_ms;   // IMU 时间戳，ms
    uint32_t depth_timestamp_ms; // 深度时间戳，ms
    bool imu_valid;              // IMU 数据有效
    bool depth_valid;            // 深度数据有效
    bool estimator_valid;        // 外部状态估计有效
} pid_auv_control_feedback_t; // 整个系统的传感器反馈

typedef struct
{
    // 包含关系：不被其他结构体包含，作为控制系统输入
    int16_t lx;             // 左摇杆 X 轴
    int16_t ly;             // 左摇杆 Y 轴
    int16_t rx;             // 右摇杆 X 轴
    int16_t ry;             // 右摇杆 Y 轴
    uint8_t flags;          // 控制标志
    uint8_t gear;           // 控制档位
    int16_t roll_setpoint;  // 横滚目标，0.01 deg
    int16_t pitch_setpoint; // 俯仰目标，0.01 deg
    int16_t yaw_setpoint;   // 偏航目标，0.01 deg
    int32_t depth_setpoint; // 深度目标，mm
    uint32_t timestamp_ms;  // 接收时间戳，ms
} pid_auv_control_command_t; // 整个系统接收的控制指令

typedef struct
{
    // 包含关系：由 pid_auv_control_t 包含
    float roll_deg;   // 横滚目标，deg
    float pitch_deg;  // 俯仰目标，deg
    float yaw_deg;    // 偏航目标，deg
    float depth_m;    // 深度目标，m
    bool depth_valid; // 深度目标有效
    bool yaw_valid;   // 偏航目标有效
} pid_auv_control_target_t; // 整个系统的闭环控制目标

typedef struct
{
    // 包含关系：由 pid_auv_control_t 包含
    float target_depth_velocity_mps;      // 垂向目标速度，m/s
    float target_depth_acceleration_mps2; // 垂向目标加速度，m/s^2
    float target_roll_rate_dps;           // 横滚目标速度，deg/s
    float target_pitch_rate_dps;          // 俯仰目标速度，deg/s
    float target_yaw_rate_dps;            // 偏航目标速度，deg/s
    float target_body_p_dps;               // 机体系 X 角速度目标，deg/s
    float target_body_q_dps;               // 机体系 Y 角速度目标，deg/s
    float target_body_r_dps;               // 机体系 Z 角速度目标，deg/s
    float propeller_depth_m;               // 螺旋桨中心入水深度，m
    float thrust_efficiency;               // 当前浅水推力效率，[0, 1]
    float thrust_compensation_gain;        // 当前浅水推力补偿倍数
    thruster_mixer_input_t mixer;         // 六自由度混控输入
    thruster_mixer_feedback_t mixer_feedback; // 混控饱和反馈
} pid_auv_control_calculation_t; // 整个系统的中间计算量

typedef struct
{
    // 包含关系：由 pid_auv_control_t 包含
    pid_auv_control_pid_config_t pid;             // 9环PID 参数
    depth_estimator_config_t estimator;           // 深度估算参数
    thruster_mixer_config_t mixer;                // 混控参数
    float gear_scale[PID_AUV_CONTROL_GEAR_COUNT]; // 档位比例
    float stick_deadband;                         // 摇杆死区
    float horizontal_output_limit;                // 水平输出限幅
    float manual_heave_output_limit;              // 手动升沉输出限幅
    float vertical_velocity_limit_mps;            // 垂向速度总限幅，m/s
    float propeller_diameter_m;                    // 垂直螺旋桨直径，m
    float surface_effect_critical_depth_ratio;     // 临界深度与桨径比
    float minimum_thrust_efficiency;               // 水面最低推力效率
    float propeller_depth_offset_m;                // 桨中心相对深度零点偏移，m
    float yaw_rate_limit_dps;                     // 偏航速度限幅，deg/s
    float roll_acceleration_limit_dps2;           // 横滚角加速度限幅
    float pitch_acceleration_limit_dps2;          // 俯仰角加速度限幅
    float yaw_acceleration_limit_dps2;            // 偏航角加速度限幅
    float yaw_brake_rate_threshold_dps;           // 偏航停止角速度阈值
    float yaw_stick_direction;                    // 偏航方向系数
    float heave_stick_direction;                  // 升沉方向系数
    uint32_t yaw_brake_stable_count;              // 偏航停止稳定周期
    uint32_t imu_timeout_ms;                      // IMU 超时,ms
    uint32_t depth_timeout_ms;                    // 深度超时,ms
    uint32_t command_timeout_ms;                  // 指令超时,ms
} pid_auv_control_config_t; // PID 控制系统配置

/**
 * @brief 读取整个系统传感器反馈的回调类型
 * @param[in] p_context 调用上下文
 * @param[out] p_feedback 传感器反馈输出
 * @return 读取成功返回 true，否则返回 false
 */
typedef bool (*pid_auv_control_feedback_read_fn)(
    void *p_context,
    pid_auv_control_feedback_t *p_feedback);

/**
 * @brief 写入单个推进器输出的回调类型
 * @param[in] p_context 调用上下文
 * @param[in] motor_index 推进器索引
 * @param[in] output 推进器输出
 * @return 写入成功返回 true，否则返回 false
 */
typedef bool (*pid_auv_control_motor_write_fn)(
    void *p_context,
    uint8_t motor_index,
    int16_t output);

/**
 * @brief 停止整个系统全部推进器的回调类型
 * @param[in] p_context 调用上下文
 */
typedef void (*pid_auv_control_motor_stop_all_fn)(void *p_context);

/**
 * @brief 读取整个系统毫秒时基的回调类型
 * @param[in] p_context 调用上下文
 * @return 当前系统时间，单位 ms
 */
typedef uint32_t (*pid_auv_control_tick_get_ms_fn)(void *p_context);

typedef struct
{
    // 包含关系：由 pid_auv_control_t 包含
    pid_auv_control_feedback_read_fn pf_feedback_read;   // 反馈读取接口
    pid_auv_control_motor_write_fn pf_motor_write;       // 推进器输出接口
    pid_auv_control_motor_stop_all_fn pf_motor_stop_all; // 全部停止接口
    pid_auv_control_tick_get_ms_fn pf_tick_get_ms;       // 毫秒时基接口
    void *p_context;                                     // 调用上下文
} pid_auv_control_interface_t; // 整个 AUV 控制系统的外部接口

typedef struct
{
    // 包含关系：由 pid_auv_control_t 包含
    float previous_lx;            // 上次左摇杆 X 轴
    float previous_ly;            // 上次左摇杆 Y 轴
    float surge_output;           // 前后渐变输出
    float sway_output;            // 左右渐变输出
    float roll_rate_target_dps;   // 上次横滚目标角速度
    float pitch_rate_target_dps;  // 上次俯仰目标角速度
    float yaw_rate_target_dps;    // 上次偏航目标角速度
    uint32_t yaw_brake_count;     // 偏航停止稳定计数
    uint32_t previous_execute_ms; // 上次执行时间，ms
    uint8_t yaw_stage;            // 当前偏航启用电机数量，0~4
    uint8_t yaw_episode_start_motor; // 本轮偏航起始电机，0~3
    uint8_t yaw_next_start_motor; // 下一轮偏航起始电机，0~3
    bool yaw_braking;             // 偏航制动状态
    pid_auv_control_feedback_t last_valid_feedback;
    uint32_t sensor_loss_start_ms;
    bool last_valid_feedback_available;
    bool sensor_loss_active;
    bool sensor_loss_recovery_pending;
} pid_auv_control_history_t; // 整个 AUV 控制系统的历史状态

typedef struct
{
    // 包含关系：顶层控制实例，不被其他结构体包含
    pid_auv_control_config_t config;           // 九环 PID、深度和系统参数
    pid_auv_control_pid_group_t pid;           // PID 9个环的中间变量
    depth_estimator_t estimator;               // 整个系统的深度中间变量
    pid_auv_control_target_t target;           // 闭环目标
    pid_auv_control_calculation_t calculation; // 整个系统的中间计算量
    pid_auv_control_history_t history;         // 历史数据
    pid_auv_control_interface_t interface;     // 外部接口
    bool initialized;                          // 初始化标志
    bool armed;                                // 解锁标志
    bool registered;                           // 注册标志
} pid_auv_control_t; // 整个 AUV 控制系统的运行实例

//******************************** Typedefs *********************************//

//******************************** Declaring ********************************//

/**
 * @brief 获取整个 AUV 控制系统的默认配置
 * @param[out] p_config 控制系统配置输出
 */
void pid_auv_control_get_default_config(
    pid_auv_control_config_t *p_config);

/**
 * @brief 初始化不依赖硬件回调的整个 AUV 控制系统
 * @param[out] p_instance AUV 控制系统实例
 * @param[in] p_config 控制系统配置
 * @return 初始化结果
 */
pid_auv_control_status_t pid_auv_control_init(
    pid_auv_control_t *p_instance,
    const pid_auv_control_config_t *p_config);

/**
 * @brief 根据反馈和指令计算整个系统的八推进器输出
 * @param[in,out] p_instance AUV 控制系统实例
 * @param[in] p_feedback 本周期传感器反馈
 * @param[in] p_command 本周期控制指令
 * @param[in] dt_s 控制周期，单位 s
 * @param[out] p_motor_output 八推进器输出数组
 * @return 控制计算结果
 */
pid_auv_control_status_t pid_auv_control_calculate(
    pid_auv_control_t *p_instance,
    const pid_auv_control_feedback_t *p_feedback,
    const pid_auv_control_command_t *p_command,
    float dt_s,
    int16_t *p_motor_output);

/**
 * @brief 为整个 AUV 控制系统注册外部资源接口
 * @param[out] p_instance AUV 控制系统实例
 * @param[in] p_interface 外部资源接口
 * @param[in] p_config 控制系统配置
 * @return 注册结果
 */
pid_auv_control_status_t pid_auv_control_register(
    pid_auv_control_t *p_instance,
    const pid_auv_control_interface_t *p_interface,
    const pid_auv_control_config_t *p_config);

/**
 * @brief 注销整个 AUV 控制系统并停止全部推进器
 * @param[in,out] p_instance AUV 控制系统实例
 */
void pid_auv_control_unregister(pid_auv_control_t *p_instance);

/**
 * @brief 锁定整个 AUV 控制系统并停止全部推进器
 * @param[in,out] p_instance AUV 控制系统实例
 */
void pid_auv_control_stop(pid_auv_control_t *p_instance);

/**
 * @brief 复位整个 AUV 控制系统的运行状态
 * @param[in,out] p_instance AUV 控制系统实例
 */
void pid_auv_control_reset(pid_auv_control_t *p_instance);

/**
 * @brief 查询整个 AUV 控制系统是否已注册外部接口
 * @param[in] p_instance AUV 控制系统实例
 * @return 已注册返回 true，否则返回 false
 */
bool pid_auv_control_is_registered(
    const pid_auv_control_t *p_instance);

/**
 * @brief 读取反馈、计算控制量并写入整个系统的推进器
 * @param[in,out] p_instance AUV 控制系统实例
 * @param[in] p_command 当前控制指令
 * @param[in] link_active 通信链路有效标志
 * @return 周期执行结果
 */
pid_auv_control_status_t pid_auv_control_execute(
    pid_auv_control_t *p_instance,
    const pid_auv_control_command_t *p_command,
    bool link_active);

/**
 * @brief 修改整个系统中指定单个 PID 控制环的参数
 * @param[in,out] p_instance AUV 控制系统实例
 * @param[in] loop 待修改的 PID 控制环
 * @param[in] p_config 新的单环 PID 参数
 * @return 参数设置结果
 */
pid_auv_control_status_t pid_auv_control_set_pid_config(
    pid_auv_control_t *p_instance,
    pid_auv_control_pid_loop_t loop,
    const pid_controller_config_t *p_config);

/**
 * @brief 读取整个系统中指定单个 PID 控制环的参数
 * @param[in] p_instance AUV 控制系统实例
 * @param[in] loop 待读取的 PID 控制环
 * @param[out] p_config 单环 PID 参数输出
 * @return 参数读取结果
 */
pid_auv_control_status_t pid_auv_control_get_pid_config(
    const pid_auv_control_t *p_instance,
    pid_auv_control_pid_loop_t loop,
    pid_controller_config_t *p_config);

/**
 * @brief 复位整个系统中指定单个 PID 控制环的状态
 * @param[in,out] p_instance AUV 控制系统实例
 * @param[in] loop 待复位的 PID 控制环
 * @return 单环复位结果
 */
pid_auv_control_status_t pid_auv_control_reset_pid(
    pid_auv_control_t *p_instance,
    pid_auv_control_pid_loop_t loop);

//******************************** Declaring ********************************//

#endif /* PID_AUV_CONTROL_H */
