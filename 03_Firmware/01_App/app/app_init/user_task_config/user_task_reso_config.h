/******************************************************************************
 * Copyright (C) 2026 Fangzhou Technology, Inc. or its affiliates.
 *
 * All Rights Reserved.
 *
 * @file user_task_reso_config.h
 *
 * @author YA
 *
 * @brief Declares application OS resource configuration.
 *
 * @version V1.0
 *
 * @note 1 tab == 4 spaces. Keep each line within 80 columns.
 *
 *****************************************************************************/

#ifndef USER_TASK_RESO_CONFIG_H
#define USER_TASK_RESO_CONFIG_H

//******************************** Includes *********************************//

#include "cmsis_os2.h"

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

//******************************** Includes *********************************//

//******************************** Defines **********************************//

#define USER_OS_RESOURCES_OK               0
#define USER_OS_RESOURCES_ERROR           (-1)

//******************************** Defines **********************************//

//******************************** Typedef **********************************//

typedef enum
{
    USER_IDX_UART_PARSE_THREAD = 0,
    USER_IDX_CONTROL_THREAD,
    USER_IDX_PARAMETER_THREAD,
    USER_IDX_TEMP_DEPTH_THREAD,
    USER_IDX_JY901S_THREAD,
    USER_IDX_HEALTH_MONITOR_THREAD,
    USER_IDX_MAX
} user_task_idx_e;

typedef enum
{
    USER_QUEUE_UART_PARSE_MAILBOX = 0,
    USER_QUEUE_UART_CONTROL_MAILBOX,
    USER_QUEUE_UART_PARAMETER_QUEUE,
    Queue_IDX_MAX
} user_queue_idx_e;

typedef enum
{
    I2C_Mutex = 0,
    State_Mutex,
    USER_MUTEX_NUM
} user_mutex_idx_e;

typedef enum
{
    I2C1_DMA_Sema = 0,
    Sema_IDX_MAX
} user_sema_idx_e;

typedef struct
{
    const char *p_task_name;
    osThreadFunc_t pf_task_entry;
    uint32_t stack_size;
    osPriority_t priority;
    osThreadId_t task_handle;
    void *p_argument;
} st_usertaskcfg_t;

typedef struct
{
    const char *p_queue_name;
    uint32_t queue_depth;
    uint32_t item_size;
    osMessageQueueId_t queue_handle;
} st_userqueuecfg_t;

typedef struct
{
    const char *p_mutex_name;
    osMutexId_t mutex_handle;
} st_usermutexcfg_t;

typedef struct
{
    const char *p_sema_name;
    uint32_t max_count;
    uint32_t initial_count;
    bool is_binary;
    osSemaphoreId_t sema_handle;
} st_usersemacfg_t;

//******************************** Typedef **********************************//

//******************************** Declaring ********************************//

extern st_userqueuecfg_t st_userqueuecfg[Queue_IDX_MAX];
extern st_usermutexcfg_t st_usermutexcfg[USER_MUTEX_NUM];
extern st_usersemacfg_t st_usersemacfg[Sema_IDX_MAX];
extern st_usertaskcfg_t st_usertaskcfg[USER_IDX_MAX];

int32_t user_os_resources_init(void);
void user_os_resources_deinit(void);
bool user_control_task_configure(osMessageQueueId_t control_mailbox);
void user_control_task_deconfigure(void);

osThreadId_t app_runtime_get_task(user_task_idx_e task_idx);
osMessageQueueId_t app_runtime_get_queue(user_queue_idx_e queue_idx);
osMutexId_t app_runtime_get_mutex(user_mutex_idx_e mutex_idx);
osSemaphoreId_t app_runtime_get_sema(user_sema_idx_e sema_idx);

//******************************** Declaring ********************************//

#endif
