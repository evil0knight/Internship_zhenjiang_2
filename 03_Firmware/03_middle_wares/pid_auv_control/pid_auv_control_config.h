/******************************************************************************
 * Copyright (C) 2026 Fangzhou Technology, Inc. or its affiliates.
 *
 * All Rights Reserved.
 *
 * @file pid_auv_control_config.h
 *
 * @author YA | R&D Dept. | Fangzhou Technology
 *
 * @brief Defines configuration for the AUV PID control component
 *        定义 AUV PID 控制中间件的集中配置
 *
 * @details Configuration directory 配置目录
 *          01 Fixed Conversion Constants 固定换算常量      line 38
 *          02 Common PID Parameters 公共 PID 参数          line 47
 *          03 Depth Position PID 深度位置环参数            line 73
 *          04 Depth Velocity PID 深度速度环参数            line 83
 *          05 Depth Acceleration PID 深度加速度环参数      line 93
 *          06 Roll Angle PID 横滚角度环参数                line 104
 *          07 Roll Rate PID 横滚角速度环参数               line 114
 *          08 Pitch Angle PID 俯仰角度环参数               line 124
 *          09 Pitch Rate PID 俯仰角速度环参数              line 134
 *          10 Yaw Angle PID 偏航角度环参数                 line 144
 *          11 Yaw Rate PID 偏航角速度环参数                line 154
 *          12 PID Error Detection PID 异常检测参数         line 164
 *          13 Depth Estimator 深度估算参数                 line 171
 *          14 Thruster Mixer 推进器混控参数+引脚接线记录    line 178
 *          15 Operation Limits 操控限幅参数                line 208
 *          16 Safety Timeouts 安全超时参数                 line 221
 *          17 Firmware test switches 固件测试开关统一位于
 *             03_Firmware\01_Service\service\service_control\service_test_config.h
 *          18 #define MOTOR_SPEED_DEAD_BAND 65 电机死区设置在
 *             在03_Firmware\03_bsp\motor\driver\inc\bsp_motor_driver.h
 * 
 *
 * @version V1.0 2026-7-23
 * 
 *
 *****************************************************************************/

#ifndef PID_AUV_CONTROL_CONFIG_H
#define PID_AUV_CONTROL_CONFIG_H

//************** Fixed Conversion Constants 固定换算常量 ******************//

#define PID_AUV_CONTROL_DEG_TO_RAD    0.017453292519943295F // 角度转弧度
#define PID_AUV_CONTROL_DEPTH_MM_TO_M 0.001F                // 毫米转米
#define PID_AUV_CONTROL_ANGLE_SCALE   0.01F                 // 角度指令比例
#define PID_AUV_CONTROL_STICK_SCALE   0.001F                // 摇杆指令比例
#define PID_AUV_CONTROL_MIN_DT_S      0.001F                // 最小控制周期
#define PID_AUV_CONTROL_MAX_DT_S      0.020F                // 最大控制周期
#define PID_AUV_CONTROL_LEVEL_ROLL_DEG  3.3F                // 固定横滚目标
#define PID_AUV_CONTROL_LEVEL_PITCH_DEG 7.1F                // 固定俯仰目标

//**************** Surface Effect Compensation 水面效应补偿 *************//

#define PID_AUV_CONTROL_PROPELLER_DIAMETER_M                0.065F
#define PID_AUV_CONTROL_SURFACE_EFFECT_CRITICAL_DEPTH_RATIO  0.9F
#define PID_AUV_CONTROL_MINIMUM_THRUST_EFFICIENCY            0.20F
#define PID_AUV_CONTROL_PROPELLER_DEPTH_OFFSET_M              0.0F

//**************** Common PID Parameters 公共 PID 参数 ********************//

#define PID_AUV_CONTROL_PID_DEAD_BAND         0.0F  // 单环误差死区
#define PID_AUV_CONTROL_PID_COEFFICIENT_A     0.0F  // 变速积分过渡宽度
#define PID_AUV_CONTROL_PID_COEFFICIENT_B     0.0F  // 全积分误差阈值
#define PID_AUV_CONTROL_PID_OUTPUT_LPF_RC     0.01F // 输出滤波时间常数
#define PID_AUV_CONTROL_PID_DERIVATIVE_LPF_RC 0.02F // 微分滤波时间常数

// 深度内环启用积分限幅、微分先行、梯形积分和微分滤波
// PID_CONTROLLER_INTEGRAL_LIMIT              积分限幅
// PID_CONTROLLER_DERIVATIVE_ON_MEASUREMENT   微分先行
// PID_CONTROLLER_TRAPEZOID_INTEGRAL          梯形积分
// PID_CONTROLLER_DERIVATIVE_FILTER           微分滤波
#define PID_AUV_CONTROL_PID_DEPTH_INNER_IMPROVEMENTS              \
    (PID_CONTROLLER_INTEGRAL_LIMIT |                              \
     PID_CONTROLLER_DERIVATIVE_ON_MEASUREMENT |                   \
     PID_CONTROLLER_TRAPEZOID_INTEGRAL |                          \
     PID_CONTROLLER_DERIVATIVE_FILTER) // 深度内环改进功能

// 姿态内环启用微分先行和微分滤波
// PID_CONTROLLER_DERIVATIVE_ON_MEASUREMENT   微分先行
// PID_CONTROLLER_DERIVATIVE_FILTER           微分滤波
#define PID_AUV_CONTROL_PID_ATTITUDE_INNER_IMPROVEMENTS           \
    (PID_CONTROLLER_DERIVATIVE_ON_MEASUREMENT |                   \
     PID_CONTROLLER_DERIVATIVE_FILTER |                            \
     PID_CONTROLLER_OUTPUT_FILTER) // 姿态内环改进功能

//**************** Depth Position PID 深度位置环参数 **********************//

#define PID_AUV_CONTROL_DEPTH_POSITION_KP          4.0F // 比例系数
#define PID_AUV_CONTROL_DEPTH_POSITION_KI          0.04F // 积分系数
#define PID_AUV_CONTROL_DEPTH_POSITION_KD          1.0F // 微分系数
#define PID_AUV_CONTROL_DEPTH_POSITION_MAX_OUTPUT  0.8F // 速度输出限幅
#define PID_AUV_CONTROL_DEPTH_POSITION_INT_LIMIT   0.1F // 积分输出限幅
#define PID_AUV_CONTROL_DEPTH_POSITION_IMPROVEMENTS              \
    (PID_CONTROLLER_INTEGRAL_LIMIT |                             \
     PID_CONTROLLER_TRAPEZOID_INTEGRAL) // 改进功能

//**************** Depth Velocity PID 深度速度环参数 **********************//

#define PID_AUV_CONTROL_DEPTH_VELOCITY_KP          5.0F // 比例系数
#define PID_AUV_CONTROL_DEPTH_VELOCITY_KI          0.2F // 积分系数
#define PID_AUV_CONTROL_DEPTH_VELOCITY_KD          0.0F // 微分系数
#define PID_AUV_CONTROL_DEPTH_VELOCITY_MAX_OUTPUT  2.0F // 加速度输出限幅
#define PID_AUV_CONTROL_DEPTH_VELOCITY_INT_LIMIT   0.5F // 积分输出限幅
#define PID_AUV_CONTROL_DEPTH_VELOCITY_IMPROVEMENTS              \
    PID_AUV_CONTROL_PID_DEPTH_INNER_IMPROVEMENTS // 改进功能

//************************ Depth Acceleration PID **************************//
// 深度加速度环参数

#define PID_AUV_CONTROL_DEPTH_ACCELERATION_KP          80.0F   // 比例系数
#define PID_AUV_CONTROL_DEPTH_ACCELERATION_KI          5.0F   // 积分系数
#define PID_AUV_CONTROL_DEPTH_ACCELERATION_KD          0.0F   // 微分系数
#define PID_AUV_CONTROL_DEPTH_ACCELERATION_MAX_OUTPUT  300.0F // 推力输出限幅
#define PID_AUV_CONTROL_DEPTH_ACCELERATION_INT_LIMIT   100.0F // 积分输出限幅
#define PID_AUV_CONTROL_DEPTH_ACCELERATION_IMPROVEMENTS          \
    PID_AUV_CONTROL_PID_DEPTH_INNER_IMPROVEMENTS // 改进功能

//******************** Roll Angle PID 横滚角度环参数 **********************//

#define PID_AUV_CONTROL_ROLL_ANGLE_KP          2.0F  // 比例系数
#define PID_AUV_CONTROL_ROLL_ANGLE_KI          0.02F  // 积分系数
#define PID_AUV_CONTROL_ROLL_ANGLE_KD          0.0F  // 微分系数
#define PID_AUV_CONTROL_ROLL_ANGLE_DEAD_BAND   1.0F  // 角度误差死区
#define PID_AUV_CONTROL_ROLL_ANGLE_MAX_OUTPUT  60.0F // 角速度输出限幅
#define PID_AUV_CONTROL_ROLL_ANGLE_INT_LIMIT   10.0F  // 积分输出限幅
#define PID_AUV_CONTROL_ROLL_ANGLE_IMPROVEMENTS                  \
    PID_CONTROLLER_IMPROVE_NONE // 改进功能

//******************* Roll Rate PID 横滚角速度环参数 **********************//

#define PID_AUV_CONTROL_ROLL_RATE_KP          5.0F   // 比例系数
#define PID_AUV_CONTROL_ROLL_RATE_KI          0.0F   // 积分系数
#define PID_AUV_CONTROL_ROLL_RATE_KD          0.0F   // 微分系数
#define PID_AUV_CONTROL_ROLL_RATE_MAX_OUTPUT  600.0F // 推力输出限幅
#define PID_AUV_CONTROL_ROLL_RATE_INT_LIMIT   0.0F   // 积分输出限幅
#define PID_AUV_CONTROL_ROLL_RATE_IMPROVEMENTS                   \
    PID_AUV_CONTROL_PID_ATTITUDE_INNER_IMPROVEMENTS // 改进功能

//******************* Pitch Angle PID 俯仰角度环参数 **********************//

#define PID_AUV_CONTROL_PITCH_ANGLE_KP          2.0F  // 比例系数
#define PID_AUV_CONTROL_PITCH_ANGLE_KI          0.02F  // 积分系数
#define PID_AUV_CONTROL_PITCH_ANGLE_KD          0.5F  // 微分系数
#define PID_AUV_CONTROL_PITCH_ANGLE_DEAD_BAND   1.0F  // 角度误差死区
#define PID_AUV_CONTROL_PITCH_ANGLE_MAX_OUTPUT  60.0F // 角速度输出限幅
#define PID_AUV_CONTROL_PITCH_ANGLE_INT_LIMIT   10.0F  // 积分输出限幅
#define PID_AUV_CONTROL_PITCH_ANGLE_IMPROVEMENTS                 \
    PID_CONTROLLER_IMPROVE_NONE // 改进功能

//****************** Pitch Rate PID 俯仰角速度环参数 **********************//

#define PID_AUV_CONTROL_PITCH_RATE_KP          5.0F   // 比例系数
#define PID_AUV_CONTROL_PITCH_RATE_KI          0.0F   // 积分系数
#define PID_AUV_CONTROL_PITCH_RATE_KD          0.0F   // 微分系数
#define PID_AUV_CONTROL_PITCH_RATE_MAX_OUTPUT  600.0F // 推力输出限幅
#define PID_AUV_CONTROL_PITCH_RATE_INT_LIMIT   0.0F   // 积分输出限幅
#define PID_AUV_CONTROL_PITCH_RATE_IMPROVEMENTS                  \
    PID_AUV_CONTROL_PID_ATTITUDE_INNER_IMPROVEMENTS // 改进功能

//******************** Yaw Angle PID 偏航角度环参数 ***********************//

#define PID_AUV_CONTROL_YAW_ANGLE_KP          0.8F  // 比例系数
#define PID_AUV_CONTROL_YAW_ANGLE_KI          0.04F  // 积分系数
#define PID_AUV_CONTROL_YAW_ANGLE_KD          0.0F  // 微分系数
#define PID_AUV_CONTROL_YAW_ANGLE_DEAD_BAND   0.5F  // 角度误差死区
#define PID_AUV_CONTROL_YAW_ANGLE_MAX_OUTPUT  90.0F // 角速度输出限幅
#define PID_AUV_CONTROL_YAW_ANGLE_INT_LIMIT   9.0F  // 积分输出限幅
#define PID_AUV_CONTROL_YAW_ANGLE_IMPROVEMENTS                   \
    PID_CONTROLLER_IMPROVE_NONE // 改进功能

//******************* Yaw Rate PID 偏航角速度环参数 ***********************//

#define PID_AUV_CONTROL_YAW_RATE_KP          2.3F   // 比例系数
#define PID_AUV_CONTROL_YAW_RATE_KI          0.05F   // 积分系数
#define PID_AUV_CONTROL_YAW_RATE_KD          0.0F   // 微分系数
#define PID_AUV_CONTROL_YAW_RATE_MAX_OUTPUT  600.0F // 推力输出限幅
#define PID_AUV_CONTROL_YAW_RATE_INT_LIMIT   80.0F   // 积分输出限幅
#define PID_AUV_CONTROL_YAW_RATE_IMPROVEMENTS                    \
    PID_AUV_CONTROL_PID_ATTITUDE_INNER_IMPROVEMENTS // 改进功能

//**************** PID Error Detection PID 异常检测参数 *******************//

#define PID_AUV_CONTROL_PID_BLOCKED_COUNT_LIMIT  500U    // 堵转计数阈值:2.5s
#define PID_AUV_CONTROL_PID_BLOCKED_OUTPUT_RATIO 0.001F  // 最小输出比例(对于最大输出的比例)
#define PID_AUV_CONTROL_PID_BLOCKED_TARGET_LIMIT 0.0001F // 最小目标值
#define PID_AUV_CONTROL_PID_BLOCKED_ERROR_RATIO  0.95F   // 堵转误差比例

//****************** Depth Estimator 深度估算参数 *************************//

#define PID_AUV_CONTROL_GRAVITY_MPS2          9.80665F // 重力加速度
#define PID_AUV_CONTROL_ACCELERATION_NOISE    0.01F    // 加速度过程噪声
#define PID_AUV_CONTROL_DEPTH_NOISE           0.0004F  // 深度测量噪声
#define PID_AUV_CONTROL_INITIAL_COVARIANCE    1.0F     // 初始状态协方差

//****************** Thruster Mixer 推进器混控参数 ************************//

// 推进器接线颜色对照（bsp_adapter_port_motor.c）
// H1: 白线 → PA6(TIM3_CH1)  H2: 蓝线 → PA7(TIM3_CH2)
// H3: 黑线 → PB0(TIM3_CH3)  H4: 右1绿线 → PB1(TIM3_CH4)
// V1: 红线 → PD12(TIM4_CH1)  V2: 橙线 → PD13(TIM4_CH2)
// V3: 黄线 → PD14(TIM4_CH3)  V4: 左4绿线 → PD15(TIM4_CH4)

// 每行依次为前后、左右、升沉、横滚、俯仰、偏航混控系数
#define PID_AUV_CONTROL_MIXER_MOTOR_1 \
    { 1.0F, -1.0F,  0.0F,  0.0F,  0.0F,  -1.0F} // 1号水平推进器
#define PID_AUV_CONTROL_MIXER_MOTOR_2 \
    { 1.0F,  1.0F,  0.0F,  0.0F,  0.0F, 1.0F} // 2号水平推进器
#define PID_AUV_CONTROL_MIXER_MOTOR_3 \
    { 1.0F, -1.0F,  0.0F,  0.0F,  0.0F, 1.0F} // 3号水平推进器
#define PID_AUV_CONTROL_MIXER_MOTOR_4 \
    { 1.0F,  1.0F,  0.0F,  0.0F,  0.0F,  -1.0F} // 4号水平推进器
#define PID_AUV_CONTROL_MIXER_MOTOR_5 \
    { 0.0F,  0.0F,  1.0F, -1.0F, -1.0F,  0.0F} // 5号垂直推进器
#define PID_AUV_CONTROL_MIXER_MOTOR_6 \
    { 0.0F,  0.0F,  1.0F, -1.0F,  1.0F,  0.0F} // 6号垂直推进器
#define PID_AUV_CONTROL_MIXER_MOTOR_7 \
    { 0.0F,  0.0F,  1.0F,  1.0F, -1.0F,  0.0F} // 7号垂直推进器
#define PID_AUV_CONTROL_MIXER_MOTOR_8 \
    { 0.0F,  0.0F,  1.0F,  1.0F,  1.0F,  0.0F} // 8号垂直推进器

#define PID_AUV_CONTROL_MIXER_DIRECTION_1 1.0F // 1号推进器方向
#define PID_AUV_CONTROL_MIXER_DIRECTION_2 1.0F // 2号推进器方向
#define PID_AUV_CONTROL_MIXER_DIRECTION_3 -1.0F // 3号推进器方向（实测反转）
#define PID_AUV_CONTROL_MIXER_DIRECTION_4 1.0F // 4号推进器方向
#define PID_AUV_CONTROL_MIXER_DIRECTION_5 1.0F // 5号推进器方向
#define PID_AUV_CONTROL_MIXER_DIRECTION_6 1.0F // 6号推进器方向
#define PID_AUV_CONTROL_MIXER_DIRECTION_7 1.0F // 7号推进器方向
#define PID_AUV_CONTROL_MIXER_DIRECTION_8 -1.0F // 8号推进器方向（实测反转）
#define PID_AUV_CONTROL_MIXER_OUTPUT_LIMIT 1000.0F // 推进器输出限幅
#define PID_AUV_CONTROL_ROLL_PITCH_LIMIT   600.0F  // 单电机横滚俯仰总修正
#define PID_AUV_CONTROL_YAW_LIMIT          600.0F  // 单电机偏航修正
#define PID_AUV_CONTROL_YAW_MINIMUM_OUTPUT 65.0F   // 偏航电机最小有效输出

// 偏航低输出分级：每跨过 1/4 最小有效输出，多启用一个水平推进器
#define PID_AUV_CONTROL_YAW_STAGE_STEP       16.5F
#define PID_AUV_CONTROL_YAW_STAGE_HYSTERESIS 2.0F

//****************** Operation Limits 操控限幅参数 ************************//

#define PID_AUV_CONTROL_GEAR_SCALE_1             0.4F   // 一档输出比例
#define PID_AUV_CONTROL_GEAR_SCALE_2             0.7F   // 二档输出比例
#define PID_AUV_CONTROL_GEAR_SCALE_3             1.0F   // 三档输出比例
#define PID_AUV_CONTROL_STICK_DEAD_BAND           0.05F  // 摇杆死区
#define PID_AUV_CONTROL_HORIZONTAL_OUTPUT_LIMIT 1000.0F // 水平输出限幅
#define PID_AUV_CONTROL_MANUAL_HEAVE_OUTPUT_LIMIT 500.0F // 手动升沉限幅
#define PID_AUV_CONTROL_VERTICAL_VELOCITY_LIMIT   0.5F   // 垂向速度限幅
#define PID_AUV_CONTROL_YAW_RATE_LIMIT            90.0F  // 偏航速度限幅
#define PID_AUV_CONTROL_ROLL_ACCELERATION_LIMIT   3000.0F // 横滚角加速度限幅
#define PID_AUV_CONTROL_PITCH_ACCELERATION_LIMIT  3000.0F // 俯仰角加速度限幅
#define PID_AUV_CONTROL_YAW_ACCELERATION_LIMIT    180.0F // 偏航角加速度限幅
#define PID_AUV_CONTROL_YAW_BRAKE_RATE_THRESHOLD  3.0F   // 偏航停止阈值
#define PID_AUV_CONTROL_YAW_BRAKE_STABLE_COUNT    10U    // 停止稳定周期
#define PID_AUV_CONTROL_YAW_STICK_DIRECTION      -1.0F   // 偏航控制方向
#define PID_AUV_CONTROL_HEAVE_STICK_DIRECTION    -1.0F   // 升沉控制方向

//******************** Safety Timeouts 安全超时参数 ***********************//

#define PID_AUV_CONTROL_IMU_TIMEOUT_MS      50U  // IMU 数据超时
#define PID_AUV_CONTROL_DEPTH_TIMEOUT_MS    150U // 深度数据超时
#define PID_AUV_CONTROL_SENSOR_LOSS_GRACE_MS 5000U // 传感器失效缓存宽限
#define PID_AUV_CONTROL_COMMAND_TIMEOUT_MS  2000U// 控制指令超时

#endif /* PID_AUV_CONTROL_CONFIG_H */
