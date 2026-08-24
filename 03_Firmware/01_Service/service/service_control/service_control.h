/******************************************************************************
 * Copyright (C) 2026 Fangzhou Technology, Inc. or its affiliates.
 *
 * All Rights Reserved.
 *
 * @file service_control.h
 *
 * @brief Declares the periodic AUV control service and injected task input.
 *        声明 AUV 周期控制服务及任务输入资源
 *
 *****************************************************************************/

#ifndef SERVICE_CONTROL_H
#define SERVICE_CONTROL_H

#include "pid_auv_control.h"
#include "service_uart_parse.h"

#include "cmsis_os2.h"

#include <stdbool.h>
#include <stdint.h>

#define SERVICE_CONTROL_TARGET_DEPTH_VALID (1U << 0)
#define SERVICE_CONTROL_TARGET_YAW_VALID   (1U << 1)

typedef struct
{
    float roll_deg;   // 控制器实际横滚目标，deg
    float pitch_deg;  // 控制器实际俯仰目标，deg
    float yaw_deg;    // 控制器当前航向目标，deg
    float depth_m;    // 控制器当前定深目标，m
    uint8_t valid_flags; // bit0: depth，bit1: yaw
} service_control_target_snapshot_t;

typedef struct
{
    osMessageQueueId_t control_mailbox;              // 控制指令队列
    pid_auv_control_t *p_control_instance;            // App 层控制实例
    pid_auv_control_interface_t control_interface;    // 控制资源接口
    pid_auv_control_config_t control_config;          // 控制系统初始配置
} service_control_input_arg_t; // ControlTask 的全部输入资源

#ifdef CONTROL_LINK_DIAGNOSTIC_TEST
typedef struct
{
    uint32_t bits;
    uint32_t error;
    uint32_t execute_status;
    uint32_t progress_age_ms;
    uint32_t command_age_ms;
    uint32_t imu_age_ms;
    uint32_t depth_age_ms;
    uint32_t frame_count;
    uint32_t complete_count;
    uint32_t disconnect_count;
    uint32_t disconnect_link_count;
    uint32_t disconnect_state_count;
    uint32_t disconnect_feedback_count;
    uint32_t disconnect_motor_count;
    uint32_t disconnect_parameter_count;
    uint32_t damping_stable_ms;                    // Reserved; always zero
    float target_roll_deg;
    float target_pitch_deg;
    float target_yaw_deg;
    uint16_t sequence;
    uint8_t flags;
    bool link_active;
    bool motor_test_active;
    bool feedback_valid;
    bool attitude_damping_active;                  // Reserved; always false
    int16_t axis[4];
    int16_t motor_output[PID_AUV_CONTROL_MOTOR_COUNT];
} service_control_diagnostic_snapshot_t;
#endif

/**
 * @brief Initialize and mount the AUV control task resources
 *        初始化并挂载 AUV 控制任务资源
 * @param[out] p_input_arg Control task input resources
 * @param[in] control_mailbox Control command queue
 * @param[in,out] p_control_instance App-owned AUV control instance
 * @return true on success, otherwise false
 */
bool service_control_input_arg_init(
    service_control_input_arg_t *p_input_arg,
    osMessageQueueId_t control_mailbox,
    pid_auv_control_t *p_control_instance);

/**
 * @brief Release the AUV control task resources
 *        释放 AUV 控制任务资源
 * @param[in,out] p_input_arg Control task input resources
 * @return None
 */
void service_control_input_arg_deinit(
    service_control_input_arg_t *p_input_arg);

/**
 * @brief Read one PID loop configuration through the mounted instance
 *        通过已挂载实例读取一个 PID 环参数
 * @param[in] loop PID loop to read
 * @param[out] p_config PID loop configuration output
 * @return PID configuration read result
 */
pid_auv_control_status_t service_control_pid_config_get(
    pid_auv_control_pid_loop_t loop,
    pid_controller_config_t *p_config);

/**
 * @brief Write one PID loop configuration through the mounted instance
 *        通过已挂载实例修改一个 PID 环参数
 * @param[in] loop PID loop to write
 * @param[in] p_config New PID loop configuration
 * @return PID configuration write result
 */
pid_auv_control_status_t service_control_pid_config_set(
    pid_auv_control_pid_loop_t loop,
    const pid_controller_config_t *p_config);

/** Read a thread-safe snapshot of the active top-level PID targets. */
bool service_control_target_snapshot_get(
    service_control_target_snapshot_t *p_snapshot);

/** Temporarily give direct AT motor testing exclusive thruster ownership. */
void service_control_motor_test_set_active(bool active);

#ifdef CONTROL_LINK_DIAGNOSTIC_TEST
bool service_control_diagnostic_snapshot_get(
    service_control_diagnostic_snapshot_t *p_snapshot);
#endif

/**
 * @brief Run the periodic AUV control task
 *        运行 AUV 周期控制任务
 * @param[in] p_argument Control task input resources
 * @return None
 */
void service_control_thread(void *p_argument);

#endif /* SERVICE_CONTROL_H */
