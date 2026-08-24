/******************************************************************************
 * Copyright (C) 2026 Fangzhou Technology, Inc. or its affiliates.
 *
 * All Rights Reserved.
 *
 * @file user_task_reso_config.c
 *
 * @author YA
 *
 * @brief Defines application OS resource configuration.
 *
 * @version V1.0
 *
 * @note 1 tab == 4 spaces. Keep each line within 80 columns.
 *
 *****************************************************************************/

//******************************** Includes *********************************//

#include "user_task_reso_config.h"

#include "bsp_adapter_port_temp_dept.h"
#include "bsp_adapter_port_jy901s.h"
#include "service_control.h"
#include "service_parameter.h"
#include "service_uart_parse.h"
#include "system_health.h"
#include "jy901s_handler.h"
#include "temp_dept_handler.h"

//******************************** Includes *********************************//

//******************************** Functions ********************************//

static void user_release_queues(void);
static void user_release_mutexes(void);
static void user_release_semaphores(void);

//******************************** Functions ********************************//

//******************************** Variables ********************************//

static pid_auv_control_t g_pid_auv_control_instance = {0};
static service_control_input_arg_t g_service_control_input_arg = {0};

st_userqueuecfg_t st_userqueuecfg[Queue_IDX_MAX] =
{
    /* Name, Depth, Item Size, Handle */
    {"UartParseMail", 1U, sizeof(uint32_t), NULL},
    {"UartCtrlMail", 1U, sizeof(auv_control_command_t), NULL},
    {"UartParamQueue", 4U, sizeof(service_uart_at_message_t), NULL}
};

st_usermutexcfg_t st_usermutexcfg[USER_MUTEX_NUM] =
{
    {"I2CMutex", NULL},
    {"StateMutex", NULL}
};

st_usersemacfg_t st_usersemacfg[Sema_IDX_MAX] =
{
    /* Name, Max, Init, Binary, Handle */
    {"I2C1DmaSema", 1U, 0U, true, NULL}
};

st_usertaskcfg_t st_usertaskcfg[USER_IDX_MAX] =
{
    /* Name, Entry, Stack, Priority, Handle, Argument */
    {"uart_parse", service_uart_parse_thread, 128U * 4U,
     osPriorityAboveNormal, NULL, NULL},

    {"auv_control", service_control_thread, 512U * 4U,
     osPriorityHigh, NULL, &g_service_control_input_arg},

    {"parameter", service_parameter_thread, 384U * 4U,
     osPriorityLow, NULL, NULL},

    {"temp_dept_threa", temp_depth_thread, 128U * 4U,
     osPriorityAboveNormal, NULL, &g_temp_dept_handler_input_arg},

    {"jy901s_thread", jy901s_handler_thread, 256U * 4U,
     osPriorityHigh, NULL, &g_jy901s_handler_input_arg},

    {"health_monitor", system_health_thread, 128U * 4U,
     osPriorityLow, NULL, NULL}
};

//******************************** Variables ********************************//

//******************************** Functions ********************************//

bool user_control_task_configure(
    const osMessageQueueId_t control_mailbox)
{
    return service_control_input_arg_init(
        &g_service_control_input_arg,
        control_mailbox,
        &g_pid_auv_control_instance);
}

void user_control_task_deconfigure(void)
{
    service_control_input_arg_deinit(&g_service_control_input_arg);
}

/**
 * @brief Deletes all created application queues.
 * @param[in] None.
 * @return None.
 */
static void user_release_queues(void)
{
    uint32_t index = 0U;

    for (index = 0U; index < Queue_IDX_MAX; index++)
    {
        if (NULL != st_userqueuecfg[index].queue_handle)
        {
            (void)osMessageQueueDelete(
                st_userqueuecfg[index].queue_handle);
            st_userqueuecfg[index].queue_handle = NULL;
        }
    }
}

/**
 * @brief Deletes all created application mutexes.
 * @param[in] None.
 * @return None.
 */
static void user_release_mutexes(void)
{
    uint32_t index = 0U;

    for (index = 0U; index < USER_MUTEX_NUM; index++)
    {
        if (NULL != st_usermutexcfg[index].mutex_handle)
        {
            (void)osMutexDelete(st_usermutexcfg[index].mutex_handle);
            st_usermutexcfg[index].mutex_handle = NULL;
        }
    }
}

/**
 * @brief Deletes all created application semaphores.
 * @param[in] None.
 * @return None.
 */
static void user_release_semaphores(void)
{
    uint32_t index = 0U;

    for (index = 0U; index < Sema_IDX_MAX; index++)
    {
        if (NULL != st_usersemacfg[index].sema_handle)
        {
            (void)osSemaphoreDelete(st_usersemacfg[index].sema_handle);
            st_usersemacfg[index].sema_handle = NULL;
        }
    }
}

/**
 * @brief Initializes configured application OS resources.
 * @param[in] None.
 * @return USER_OS_RESOURCES_OK on success, otherwise an error.
 */
int32_t user_os_resources_init(void)
{
    uint32_t index = 0U;

    for (index = 0U; index < Queue_IDX_MAX; index++)
    {
        osMessageQueueAttr_t attributes = {0};

        if (NULL == st_userqueuecfg[index].p_queue_name)
        {
            continue;
        }

        if ((0U == st_userqueuecfg[index].queue_depth) ||
            (0U == st_userqueuecfg[index].item_size))
        {
            goto init_failed;
        }

        attributes.name = st_userqueuecfg[index].p_queue_name;
        st_userqueuecfg[index].queue_handle = osMessageQueueNew(
            st_userqueuecfg[index].queue_depth,
            st_userqueuecfg[index].item_size,
            &attributes);
        if (NULL == st_userqueuecfg[index].queue_handle)
        {
            goto init_failed;
        }
    }

    for (index = 0U; index < USER_MUTEX_NUM; index++)
    {
        osMutexAttr_t attributes = {0};

        if (NULL == st_usermutexcfg[index].p_mutex_name)
        {
            continue;
        }

        attributes.name = st_usermutexcfg[index].p_mutex_name;
        st_usermutexcfg[index].mutex_handle = osMutexNew(&attributes);
        if (NULL == st_usermutexcfg[index].mutex_handle)
        {
            goto init_failed;
        }
    }

    for (index = 0U; index < Sema_IDX_MAX; index++)
    {
        osSemaphoreAttr_t attributes = {0};
        uint32_t max_count = st_usersemacfg[index].max_count;

        if (NULL == st_usersemacfg[index].p_sema_name)
        {
            continue;
        }

        if (st_usersemacfg[index].is_binary)
        {
            max_count = 1U;
        }

        if ((0U == max_count) ||
            (st_usersemacfg[index].initial_count > max_count))
        {
            goto init_failed;
        }

        attributes.name = st_usersemacfg[index].p_sema_name;
        st_usersemacfg[index].sema_handle = osSemaphoreNew(
            max_count,
            st_usersemacfg[index].initial_count,
            &attributes);
        if (NULL == st_usersemacfg[index].sema_handle)
        {
            goto init_failed;
        }
    }

    return USER_OS_RESOURCES_OK;

init_failed:
    user_release_semaphores();
    user_release_mutexes();
    user_release_queues();

    return USER_OS_RESOURCES_ERROR;
}

/**
 * @brief Releases all configured application OS resources.
 * @param[in] None.
 * @return None.
 */
void user_os_resources_deinit(void)
{
    user_release_semaphores();
    user_release_mutexes();
    user_release_queues();
}

/**
 * @brief Returns one configured application task handle.
 * @param[in] task_idx Task table index.
 * @return Task handle, or NULL for an invalid index.
 */
osThreadId_t app_runtime_get_task(const user_task_idx_e task_idx)
{
    return (((int32_t)task_idx >= 0) && (USER_IDX_MAX > task_idx))
        ? st_usertaskcfg[task_idx].task_handle
        : NULL;
}

/**
 * @brief Returns one configured application queue handle.
 * @param[in] queue_idx Queue table index.
 * @return Queue handle, or NULL for an invalid index.
 */
osMessageQueueId_t app_runtime_get_queue(
    const user_queue_idx_e queue_idx)
{
    return (((int32_t)queue_idx >= 0) && (Queue_IDX_MAX > queue_idx))
        ? st_userqueuecfg[queue_idx].queue_handle
        : NULL;
}

/**
 * @brief Returns one configured application mutex handle.
 * @param[in] mutex_idx Mutex table index.
 * @return Mutex handle, or NULL for an invalid index.
 */
osMutexId_t app_runtime_get_mutex(const user_mutex_idx_e mutex_idx)
{
    return (((int32_t)mutex_idx >= 0) && (USER_MUTEX_NUM > mutex_idx))
        ? st_usermutexcfg[mutex_idx].mutex_handle
        : NULL;
}

/**
 * @brief Returns one configured application semaphore handle.
 * @param[in] sema_idx Semaphore table index.
 * @return Semaphore handle, or NULL for an invalid index.
 */
osSemaphoreId_t app_runtime_get_sema(const user_sema_idx_e sema_idx)
{
    return (((int32_t)sema_idx >= 0) && (Sema_IDX_MAX > sema_idx))
        ? st_usersemacfg[sema_idx].sema_handle
        : NULL;
}

//******************************** Functions ********************************//
