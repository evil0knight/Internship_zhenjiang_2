/******************************************************************************
 * Copyright (C) 2026 Fangzhou Technology, Inc. or its affiliates.
 *
 * All Rights Reserved.
 *
 * @file user_init.c
 *
 * @author YA
 *
 * @brief Initializes application OS resources and tasks.
 *
 * @version V1.0
 *
 * @note 1 tab == 4 spaces. Keep each line within 80 columns.
 *
 *****************************************************************************/

//******************************** Includes *********************************//

#include "user_init.h"

#include "bsp_adapter_port_temp_dept.h"
#include "bsp_adapter_port_jy901s.h"
#include "bsp_uart_driver.h"
#include "i2c_port.h"
#include "main.h"
#include "service_control.h"
#include "service_parameter.h"
#include "service_sensor.h"
#include "service_uart_parse.h"
#include "system_health.h"
#include "user_task_reso_config.h"

#include "cmsis_os2.h"

//******************************** Includes *********************************//

//******************************** Defines **********************************//

#define USER_INIT_DELAY_MS                 200U
#define USER_INIT_STACK_SIZE               (128U * 4U)

//******************************** Defines **********************************//

//******************************** Functions ********************************//

static void user_task_init_function(void *p_argument);
static int32_t user_application_tasks_init(void);
static void user_application_tasks_deinit(void);
static void user_init_error_loop(void);

//******************************** Functions ********************************//

//******************************** Variables ********************************//

static osThreadId_t g_user_init_task_handle = NULL;

auv_state_t g_auv_state =
{
    .temp_depth =
    {
        .temperature = 0,
        .depth = 0,
        .timestamp_ms = 0U,
        .valid = false
    },
    .imu =
    {
        .acc_x = 0.0f,
        .acc_y = 0.0f,
        .acc_z = 0.0f,
        .gyro_x = 0.0f,
        .gyro_y = 0.0f,
        .gyro_z = 0.0f,
        .mag_x = 0.0f,
        .mag_y = 0.0f,
        .mag_z = 0.0f,
        .raw_gyro_x = 0.0f,
        .raw_gyro_y = 0.0f,
        .raw_gyro_z = 0.0f,
        .roll = 0.0f,
        .pitch = 0.0f,
        .yaw = 0.0f,
        .timestamp_ms = 0U,
        .valid = false
    }
};

static const osThreadAttr_t g_user_init_task_attributes =
{
    .name = "userInitTask",
    .stack_size = USER_INIT_STACK_SIZE,
    .priority = osPriorityHigh
};

//******************************** Variables ********************************//

//******************************** Functions ********************************//

/**
 * @brief Creates all configured application tasks.
 * @param[in] None.
 * @return USER_OS_RESOURCES_OK on success, otherwise an error.
 */
static int32_t user_application_tasks_init(void)
{
    uint32_t index = 0U;

    for (index = 0U; index < USER_IDX_MAX; index++)
    {
        osThreadAttr_t attributes = {0};

        if ((NULL == st_usertaskcfg[index].p_task_name) ||
            (NULL == st_usertaskcfg[index].pf_task_entry))
        {
            continue;
        }

        attributes.name = st_usertaskcfg[index].p_task_name;
        attributes.stack_size = st_usertaskcfg[index].stack_size;
        attributes.priority = st_usertaskcfg[index].priority;

        st_usertaskcfg[index].task_handle = osThreadNew(
            st_usertaskcfg[index].pf_task_entry,
            st_usertaskcfg[index].p_argument,
            &attributes);
        if (NULL == st_usertaskcfg[index].task_handle)
        {
            user_application_tasks_deinit();
            return USER_OS_RESOURCES_ERROR;
        }
    }

    return USER_OS_RESOURCES_OK;
}

/**
 * @brief Terminates all created application tasks.
 * @param[in] None.
 * @return None.
 */
static void user_application_tasks_deinit(void)
{
    uint32_t index = 0U;

    for (index = 0U; index < USER_IDX_MAX; index++)
    {
        if (NULL != st_usertaskcfg[index].task_handle)
        {
            (void)osThreadTerminate(st_usertaskcfg[index].task_handle);
            st_usertaskcfg[index].task_handle = NULL;
        }
    }
}

/**
 * @brief Stops the initialization task after an unrecoverable failure.
 * @param[in] None.
 * @return None.
 */
static void user_init_error_loop(void)
{
    for (;;)
    {
        osDelay(1000U);
    }
}

/**
 * @brief Initializes OS resources, shared buses, and application tasks.
 * @param[in] p_argument Unused task argument.
 * @return None.
 */
static void user_task_init_function(void *p_argument)
{
    osMutexId_t i2c_mutex_handle = NULL;
    osMutexId_t state_mutex_handle = NULL;
    osSemaphoreId_t i2c_dma_semaphore_handle = NULL;
    osMessageQueueId_t uart_parse_mailbox = NULL;
    osMessageQueueId_t uart_control_mailbox = NULL;
    osMessageQueueId_t uart_parameter_queue = NULL;

    (void)p_argument;
    system_health_boot_capture();
    osDelay(USER_INIT_DELAY_MS);

    if (USER_OS_RESOURCES_OK != user_os_resources_init())
    {
        user_init_error_loop();
    }

    i2c_mutex_handle = app_runtime_get_mutex(I2C_Mutex);
    state_mutex_handle = app_runtime_get_mutex(State_Mutex);
    i2c_dma_semaphore_handle = app_runtime_get_sema(I2C1_DMA_Sema);
    uart_parse_mailbox = app_runtime_get_queue(
        USER_QUEUE_UART_PARSE_MAILBOX);
    uart_control_mailbox = app_runtime_get_queue(
        USER_QUEUE_UART_CONTROL_MAILBOX);
    uart_parameter_queue = app_runtime_get_queue(
        USER_QUEUE_UART_PARAMETER_QUEUE);
    if ((NULL == i2c_mutex_handle) ||
        (NULL == state_mutex_handle) ||
        (NULL == i2c_dma_semaphore_handle) ||
        (NULL == uart_parse_mailbox) ||
        (NULL == uart_control_mailbox) ||
        (NULL == uart_parameter_queue))
    {
        user_os_resources_deinit();
        user_init_error_loop();
    }

    core_i2c_register_mutex(CORE_I2C_BUS_1, i2c_mutex_handle);
    core_i2c_register_dma_semaphore(
        CORE_I2C_BUS_1,
        i2c_dma_semaphore_handle);
    if (CORE_I2C_OK != core_i2c_init(CORE_I2C_BUS_1))
    {
        core_i2c_register_dma_semaphore(CORE_I2C_BUS_1, NULL);
        core_i2c_register_mutex(CORE_I2C_BUS_1, NULL);
        user_os_resources_deinit();
        user_init_error_loop();
    }

    if (!service_sensor_init(state_mutex_handle))
    {
        core_i2c_register_dma_semaphore(CORE_I2C_BUS_1, NULL);
        core_i2c_register_mutex(CORE_I2C_BUS_1, NULL);
        user_os_resources_deinit();
        user_init_error_loop();
    }

    if (!user_control_task_configure(uart_control_mailbox) ||
        !service_parameter_init(uart_parameter_queue) ||
        !bsp_uart_driver_init(uart_parse_mailbox) ||
        !service_uart_parse_init(
            uart_parse_mailbox,
            uart_control_mailbox,
            uart_parameter_queue,
            bsp_uart_driver_get_circular_buffer()))
    {
        bsp_uart_driver_deinit();
        service_uart_parse_deinit();
        service_parameter_deinit();
        user_control_task_deconfigure();
        core_i2c_register_dma_semaphore(CORE_I2C_BUS_1, NULL);
        core_i2c_register_mutex(CORE_I2C_BUS_1, NULL);
        user_os_resources_deinit();
        user_init_error_loop();
    }

    bsp_temp_dept_register_data_callback(
        service_sensor_temp_depth_update);
    bsp_jy901s_register_data_callback(service_sensor_imu_update);

    if (USER_OS_RESOURCES_OK != user_application_tasks_init())
    {
        bsp_uart_driver_deinit();
        service_uart_parse_deinit();
        service_parameter_deinit();
        user_control_task_deconfigure();
        bsp_jy901s_register_data_callback(NULL);
        bsp_temp_dept_register_data_callback(NULL);
        core_i2c_register_dma_semaphore(CORE_I2C_BUS_1, NULL);
        core_i2c_register_mutex(CORE_I2C_BUS_1, NULL);
        user_os_resources_deinit();
        user_init_error_loop();
    }

    g_user_init_task_handle = NULL;
    osThreadExit();
}

/**
 * @brief Creates the application resource initialization task.
 * @param[in] None.
 * @return None.
 */
void UserAppTask_Init(void)
{
    g_user_init_task_handle = osThreadNew(
        user_task_init_function,
        NULL,
        &g_user_init_task_attributes);

    if (NULL == g_user_init_task_handle)
    {
        Error_Handler();
    }
}

//******************************** Functions ********************************//
