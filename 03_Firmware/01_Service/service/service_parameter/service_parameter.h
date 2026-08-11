/******************************************************************************
 * Copyright (C) 2026 Fangzhou Technology, Inc. or its affiliates.
 *
 * All Rights Reserved.
 *
 * @file service_parameter.h
 *
 * @author YA | R&D Dept. | Fangzhou Technology
 *
 * @brief Declare the AT parameter and PID tuning command service.
 *        声明 AT 参数与 PID 调参命令服务
 *
 * @version V2.0 2026-07-22
 *
 * @note 1 tab == 4 spaces. Keep each line within 80 columns.
 *
 *****************************************************************************/

#ifndef SERVICE_PARAMETER_H
#define SERVICE_PARAMETER_H

//******************************** Includes *********************************//

#include "service_uart_parse.h"

#include "cmsis_os2.h"

#include <stdbool.h>

//******************************** Includes *********************************//

//******************************** Declaring ********************************//

/**
 * @brief Register the AT and binary parameter request FIFO queue.
 *        注册 AT 与二进制参数请求 FIFO 队列。
 * @param[in] parameter_queue Parameter request queue.
 * @param[out] None.
 * @return true on success, otherwise false.
 */
bool service_parameter_init(osMessageQueueId_t parameter_queue);

/**
 * @brief Release the parameter service and stop active test motors.
 *        释放参数服务并停止正在测试的电机。
 * @param[in] None.
 * @param[out] None.
 * @return None.
 */
void service_parameter_deinit(void);

/**
 * @brief Run the parameter command task.
 *        运行参数命令任务。
 * @param[in] p_argument Unused task argument.
 * @param[out] None.
 * @return None.
 */
void service_parameter_thread(void *p_argument);

/**
 * @brief Process one complete AT command message.
 *        处理一条完整 AT 命令消息。
 * @param[in] p_message Complete AT command message.
 * @param[out] None.
 * @return None.
 */
void service_parameter_process_message(
    const service_uart_at_message_t *p_message);

//******************************** Declaring ********************************//

#endif /* SERVICE_PARAMETER_H */
