/******************************************************************************
 * Copyright (C) 2026 Fangzhou Technology, Inc. or its affiliates.
 *
 * All Rights Reserved.
 *
 * @file temp_dept_handler.c
 *
 * @brief Continuously samples the MS5837 and publishes each result.
 *
 *****************************************************************************/

#include "temp_dept_handler.h"

#include "service_test_config.h"
#include "system_health.h"

#include <stddef.h>
#include <stdio.h>

#define TEMP_DEPT_SAMPLE_PERIOD_MS         40U
#define TEMP_DEPT_INIT_RETRY_MS            100U
#define TEMP_DEPT_ERROR_RETRY_MS           20U
#define TEMP_DEPT_OVERRUN_YIELD_MS          1U

#ifdef AT_TEST
volatile uint32_t g_temp_depth_thread_debug_bits = 0U;
volatile uint32_t g_temp_depth_thread_debug_loop_count = 0U;
#endif

/**
 * @brief Converts an MS5837 driver status to a handler status.
 *
 * @param[in] status : Status returned by the MS5837 driver.
 *
 * @return temp_dept_status_t : Equivalent temperature-depth status.
 *
 */
static temp_dept_status_t temp_dept_convert_driver_status(
    const ms5837_driver_status_t status)
{
    switch (status)
    {
        case MS5837_DRIVER_OK:
            return TEMP_DEPT_HANDLER_OK;

        case MS5837_DRIVER_ERROR_PARAMENTERS:
            return TEMP_DEPT_HANDLER_PARAMENTERS;

        case MS5837_DRIVER_ERROR_TIMEOUT:
            return TEMP_DEPT_HANDLER_TIMEOUT;

        case MS5837_DRIVER_ERROR_NOMEMORY:
            return TEMP_DEPT_HANDLER_NOMEMORY;

        case MS5837_DRIVER_ERROR_ISR:
            return TEMP_DEPT_HANDLER_ISR;

        case MS5837_DRIVER_ERROR_RESOURCE:
        default:
            return TEMP_DEPT_HANDLER_RESOURCE;
    }
}

/**
 * @brief Binds handler interfaces and initializes one MS5837 instance.
 *
 * @param[in] p_handler_instance : Pointer to the handler instance.
 * @param[in] p_input_arg        : Pointer to injected handler resources.
 *
 * @return temp_dept_status_t : Handler initialization status.
 *
 */
temp_dept_status_t temp_dept_handler_inst(
    temp_dept_handler_t * const p_handler_instance,
    temp_dept_handler_all_input_arg_t * const p_input_arg)
{
    ms5837_driver_status_t driver_status = MS5837_DRIVER_OK;

    if ((NULL == p_handler_instance) ||
        (NULL == p_input_arg) ||
        (NULL == p_handler_instance->p_temp_dept_instance) ||
        (NULL == p_input_arg->p_timebase_driver_interface) ||
        (NULL == p_input_arg->p_iic_driver_interface))
    {
        return TEMP_DEPT_HANDLER_PARAMENTERS;
    }

    p_handler_instance->p_timebase_interface =
        p_input_arg->p_timebase_driver_interface;
    p_handler_instance->p_iic_driver_interface =
        p_input_arg->p_iic_driver_interface;
    p_handler_instance->pf_data_update =
        p_input_arg->pf_data_update;

    driver_status = ms5837_inst(
        p_handler_instance->p_temp_dept_instance,
        p_handler_instance->p_iic_driver_interface,
        p_handler_instance->p_timebase_interface);

    return temp_dept_convert_driver_status(driver_status);
}

/**
 * @brief Samples temperature and depth continuously and publishes results.
 *
 * Steps:
 *  1. Initializes the MS5837 with retry delays after failures.
 *  2. Reads temperature and depth once per configured cycle.
 *  3. Publishes every sample status and maintains the sample period.
 *
 * @param[in] p_argument : Pointer to the handler input arguments.
 *
 * @return None.
 *
 */
void temp_depth_thread(void *p_argument)
{
    int32_t temperature = 0;
    int32_t depth = 0;
    uint32_t cycle_start_ms = 0U;
    uint32_t elapsed_ms = 0U;
    uint32_t timestamp_ms = 0U;
    uint32_t retry_elapsed_ms = 0U;
    temp_dept_status_t status = TEMP_DEPT_HANDLER_RESOURCE;
    ms5837_driver_status_t driver_status = MS5837_DRIVER_ERROR_RESOURCE;
    ms5837_driver_t ms5837_driver_instance = {0};
    temp_dept_handler_t handler_instance = {0};
    temp_dept_handler_all_input_arg_t *p_input_arg = NULL;

    if (NULL == p_argument)
    {
        return;
    }

    p_input_arg = (temp_dept_handler_all_input_arg_t *)p_argument;
    handler_instance.p_temp_dept_instance = &ms5837_driver_instance;

    for (;;)
    {
        system_health_mark(SYSTEM_TASK_TEMP_DEPTH,
            SYSTEM_STAGE_SENSOR_INIT,
            SYSTEM_TRACE_STAGE(SYSTEM_STAGE_SENSOR_INIT));
#ifdef AT_TEST
        g_temp_depth_thread_debug_bits =
            TEMP_DEPTH_THREAD_BIT_INIT_ENTERED;
#endif
        status = temp_dept_handler_inst(&handler_instance, p_input_arg);
        system_health_heartbeat(SYSTEM_TASK_TEMP_DEPTH);
#ifdef AT_TEST
        g_temp_depth_thread_debug_bits |=
            TEMP_DEPTH_THREAD_BIT_INIT_RETURNED;
#endif
        if (TEMP_DEPT_HANDLER_OK == status)
        {
            break;
        }

        if (NULL != p_input_arg->pf_data_update)
        {
            p_input_arg->pf_data_update(status, 0, 0, 0U);
        }

#ifdef MS5837_DEBUG_MODE
        printf("temp depth init failed: %ld\r\n", (long)status);
#endif

        for (retry_elapsed_ms = 0U;
             retry_elapsed_ms < TEMP_DEPT_INIT_RETRY_MS;
             retry_elapsed_ms += SYSTEM_HEALTH_HEARTBEAT_INTERVAL_MS)
        {
            p_input_arg->p_timebase_driver_interface->pf_rtos_yield(
                SYSTEM_HEALTH_HEARTBEAT_INTERVAL_MS);
            system_health_heartbeat(SYSTEM_TASK_TEMP_DEPTH);
        }
    }

    for (;;)
    {
        system_health_mark(SYSTEM_TASK_TEMP_DEPTH,
            SYSTEM_STAGE_SENSOR_SAMPLE,
            SYSTEM_TRACE_STAGE(SYSTEM_STAGE_SENSOR_SAMPLE));
#ifdef AT_TEST
        g_temp_depth_thread_debug_bits =
            TEMP_DEPTH_THREAD_BIT_CYCLE_ENTERED;
#endif
        cycle_start_ms = handler_instance.p_timebase_interface->
            pf_get_tick_count(NULL);

        driver_status = handler_instance.p_temp_dept_instance->
            pf_ms5837_get_temperature_depth(
                handler_instance.p_temp_dept_instance,
                &temperature,
                &depth);
        system_health_mark(SYSTEM_TASK_TEMP_DEPTH,
            SYSTEM_STAGE_SENSOR_RETURN,
            SYSTEM_TRACE_STAGE(SYSTEM_STAGE_SENSOR_RETURN));
#ifdef AT_TEST
        g_temp_depth_thread_debug_bits |=
            TEMP_DEPTH_THREAD_BIT_SAMPLE_RETURNED;
#endif
        status = temp_dept_convert_driver_status(driver_status);
        timestamp_ms = handler_instance.p_timebase_interface->
            pf_get_tick_count(NULL);

        if (NULL != handler_instance.pf_data_update)
        {
            system_health_mark(SYSTEM_TASK_TEMP_DEPTH,
                SYSTEM_STAGE_SENSOR_PUBLISH,
                SYSTEM_TRACE_STAGE(SYSTEM_STAGE_SENSOR_PUBLISH));
            handler_instance.pf_data_update(
                status,
                temperature,
                depth,
                timestamp_ms);
        }
#ifdef AT_TEST
        g_temp_depth_thread_debug_bits |=
            TEMP_DEPTH_THREAD_BIT_CALLBACK_RETURNED;
#endif

#ifdef MS5837_DEBUG_MODE
        if (TEMP_DEPT_HANDLER_OK == status)
        {
            printf("temperature=%ld, depth=%ld\r\n",
                   (long)temperature,
                   (long)depth);
        }
        else
        {
            printf("temp depth sample failed: %ld\r\n", (long)status);
        }
#endif

        elapsed_ms = timestamp_ms - cycle_start_ms;
        if (TEMP_DEPT_HANDLER_OK != status)
        {
#ifdef AT_TEST
            g_temp_depth_thread_debug_bits |=
                TEMP_DEPTH_THREAD_BIT_DELAY_ENTERED;
#endif
            handler_instance.p_timebase_interface->pf_rtos_yield(
                TEMP_DEPT_ERROR_RETRY_MS);
#ifdef AT_TEST
            g_temp_depth_thread_debug_bits |=
                TEMP_DEPTH_THREAD_BIT_DELAY_RETURNED;
#endif
        }
        else if (elapsed_ms < TEMP_DEPT_SAMPLE_PERIOD_MS)
        {
#ifdef AT_TEST
            g_temp_depth_thread_debug_bits |=
                TEMP_DEPTH_THREAD_BIT_DELAY_ENTERED;
#endif
            handler_instance.p_timebase_interface->pf_rtos_yield(
                TEMP_DEPT_SAMPLE_PERIOD_MS - elapsed_ms);
#ifdef AT_TEST
            g_temp_depth_thread_debug_bits |=
                TEMP_DEPTH_THREAD_BIT_DELAY_RETURNED;
#endif
        }
        else
        {
#ifdef AT_TEST
            g_temp_depth_thread_debug_bits |=
                TEMP_DEPTH_THREAD_BIT_DELAY_ENTERED;
#endif
            handler_instance.p_timebase_interface->pf_rtos_yield(
                TEMP_DEPT_OVERRUN_YIELD_MS);
#ifdef AT_TEST
            g_temp_depth_thread_debug_bits |=
                TEMP_DEPTH_THREAD_BIT_DELAY_RETURNED;
#endif
        }
#ifdef AT_TEST
        if (elapsed_ms >= TEMP_DEPT_SAMPLE_PERIOD_MS)
        {
            g_temp_depth_thread_debug_bits |=
                TEMP_DEPTH_THREAD_BIT_PERIOD_OVERRUN;
        }
        g_temp_depth_thread_debug_bits |=
            TEMP_DEPTH_THREAD_BIT_CYCLE_COMPLETE;
        g_temp_depth_thread_debug_loop_count++;
#endif
        system_health_mark(SYSTEM_TASK_TEMP_DEPTH,
            SYSTEM_STAGE_SENSOR_COMPLETE,
            SYSTEM_TRACE_STAGE(SYSTEM_STAGE_SENSOR_COMPLETE));
        system_health_heartbeat(SYSTEM_TASK_TEMP_DEPTH);
    }
}
