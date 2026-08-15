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

typedef struct
{
    osMessageQueueId_t control_mailbox;              // 控制指令队列
    pid_auv_control_t *p_control_instance;            // App 层控制实例
    pid_auv_control_interface_t control_interface;    // 控制资源接口
    pid_auv_control_config_t control_config;          // 控制系统初始配置
} service_control_input_arg_t; // ControlTask 的全部输入资源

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

/** Temporarily give direct AT motor testing exclusive thruster ownership. */
void service_control_motor_test_set_active(bool active);

/**
 * @brief Run the periodic AUV control task
 *        运行 AUV 周期控制任务
 * @param[in] p_argument Control task input resources
 * @return None
 */
void service_control_thread(void *p_argument);

#endif /* SERVICE_CONTROL_H */
