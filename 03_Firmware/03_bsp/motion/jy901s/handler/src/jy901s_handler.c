/******************************************************************************
 * Copyright (C) 2026 Fangzhou Technology, Inc. or its affiliates.
 *
 * All Rights Reserved.
 *
 * @file jy901s_handler.c
 *
 * @brief Samples the JY901S and publishes typed IMU data.
 *
 *****************************************************************************/

#include "jy901s_handler.h"

#include "jy901s_config.h"
#include "service_test_config.h"
#include "system_health.h"

#include <stddef.h>
#include <stdio.h>

#ifdef AT_TEST
volatile uint32_t g_jy901s_thread_debug_bits = 0U;
volatile uint32_t g_jy901s_thread_debug_loop_count = 0U;
#endif

/**
 * @brief Converts a JY901S driver status to a handler status.
 *
 * @param[in] status : Status returned by the JY901S driver.
 *
 * @return jy901s_handler_status_t : Equivalent handler status.
 *
 */
static jy901s_handler_status_t jy901s_convert_driver_status(
    const jy901s_driver_status_t status)
{
    switch (status)
    {
        case JY901S_DRIVER_OK:
            return JY901S_HANDLER_OK;

        case JY901S_DRIVER_ERROR_PARAMETERS:
            return JY901S_HANDLER_ERROR_PARAMETERS;

        case JY901S_DRIVER_ERROR_TIMEOUT:
            return JY901S_HANDLER_ERROR_TIMEOUT;

        case JY901S_DRIVER_ERROR_RESOURCE:
        default:
            return JY901S_HANDLER_ERROR_RESOURCE;
    }
}

/**
 * @brief Binds handler interfaces and initializes one JY901S instance.
 *
 * @param[in] p_handler_instance : Pointer to the handler instance.
 * @param[in] p_input_arg        : Pointer to injected handler resources.
 *
 * @return jy901s_handler_status_t : Handler initialization status.
 *
 */
jy901s_handler_status_t jy901s_handler_inst(
    jy901s_handler_t * const p_handler_instance,
    jy901s_handler_input_arg_t * const p_input_arg)
{
    if ((NULL == p_handler_instance) ||
        (NULL == p_input_arg) ||
        (NULL == p_handler_instance->p_driver_instance) ||
        (NULL == p_input_arg->p_driver_interface) ||
        (NULL == p_input_arg->p_timebase_interface) ||
        (NULL == p_input_arg->p_timebase_interface->pf_get_tick_ms) ||
        (NULL == p_input_arg->p_timebase_interface->pf_delay_ms) ||
        (NULL == p_input_arg->p_timebase_interface->pf_delay_until_ms))
    {
        return JY901S_HANDLER_ERROR_PARAMETERS;
    }

    p_handler_instance->p_driver_interface =
        p_input_arg->p_driver_interface;
    p_handler_instance->p_timebase_interface =
        p_input_arg->p_timebase_interface;
    p_handler_instance->pf_data_update = p_input_arg->pf_data_update;

    return jy901s_convert_driver_status(jy901s_driver_init(
        p_handler_instance->p_driver_instance,
        p_handler_instance->p_driver_interface));
}

/**
 * @brief Samples the JY901S continuously and publishes each result.
 *
 * Steps:
 *  1. Initializes the sensor with retry delays after failures.
 *  2. Reads and publishes samples at the configured period.
 *  3. Reinitializes after the consecutive-error threshold is reached.
 *
 * @param[in] p_argument : Pointer to the handler input arguments.
 *
 * @return None.
 *
 */
void jy901s_handler_thread(void *p_argument)
{
    uint32_t consecutive_errors = 0U;
    uint32_t next_deadline_ms = 0U;
    uint32_t timestamp_ms = 0U;
    uint32_t retry_elapsed_ms = 0U;
#ifdef JY901S_DEBUG_MODE
    uint32_t last_sample_debug_ms = 0U;
    uint32_t last_error_debug_ms = 0U;
#endif
    jy901s_driver_status_t driver_status = JY901S_DRIVER_ERROR_RESOURCE;
    jy901s_handler_status_t status = JY901S_HANDLER_ERROR_RESOURCE;
    jy901s_driver_t driver_instance = {0};
    jy901s_handler_t handler_instance = {0};
    jy901s_sample_t sample = {0};
    jy901s_handler_input_arg_t *p_input_arg = NULL;

    if (NULL == p_argument)
    {
        return;
    }

    p_input_arg = (jy901s_handler_input_arg_t *)p_argument;
    if ((NULL == p_input_arg->p_driver_interface) ||
        (NULL == p_input_arg->p_timebase_interface) ||
        (NULL == p_input_arg->p_timebase_interface->pf_get_tick_ms) ||
        (NULL == p_input_arg->p_timebase_interface->pf_delay_ms) ||
        (NULL == p_input_arg->p_timebase_interface->pf_delay_until_ms))
    {
        return;
    }

    handler_instance.p_driver_instance = &driver_instance;

    for (;;)
    {
        system_health_mark(SYSTEM_TASK_JY901S,
            SYSTEM_STAGE_SENSOR_INIT,
            SYSTEM_TRACE_STAGE(SYSTEM_STAGE_SENSOR_INIT));
#ifdef AT_TEST
        g_jy901s_thread_debug_bits = JY901S_THREAD_BIT_INIT_ENTERED;
#endif
        status = jy901s_handler_inst(&handler_instance, p_input_arg);
        system_health_heartbeat(SYSTEM_TASK_JY901S);
#ifdef AT_TEST
        g_jy901s_thread_debug_bits |= JY901S_THREAD_BIT_INIT_RETURNED;
#endif
        if (JY901S_HANDLER_OK != status)
        {
            if (NULL != handler_instance.pf_data_update)
            {
                handler_instance.pf_data_update(status, NULL, 0U);
            }
#ifdef JY901S_DEBUG_MODE
            timestamp_ms = handler_instance.p_timebase_interface->
                pf_get_tick_ms();
            if ((timestamp_ms - last_error_debug_ms) >=
                JY901S_DEBUG_ERROR_INTERVAL_MS)
            {
                printf("jy901s init failed: %ld\r\n", (long)status);
                last_error_debug_ms = timestamp_ms;
            }
#endif
            for (retry_elapsed_ms = 0U;
                 retry_elapsed_ms < JY901S_INIT_RETRY_MS;
                 retry_elapsed_ms += SYSTEM_HEALTH_HEARTBEAT_INTERVAL_MS)
            {
                handler_instance.p_timebase_interface->pf_delay_ms(
                    SYSTEM_HEALTH_HEARTBEAT_INTERVAL_MS);
                system_health_heartbeat(SYSTEM_TASK_JY901S);
            }
            continue;
        }

        consecutive_errors = 0U;
        next_deadline_ms = handler_instance.p_timebase_interface->
            pf_get_tick_ms();

        for (;;)
        {
            system_health_mark(SYSTEM_TASK_JY901S,
                SYSTEM_STAGE_SENSOR_SAMPLE,
                SYSTEM_TRACE_STAGE(SYSTEM_STAGE_SENSOR_SAMPLE));
#ifdef AT_TEST
            g_jy901s_thread_debug_bits =
                JY901S_THREAD_BIT_SAMPLE_ENTERED;
#endif
            next_deadline_ms += JY901S_SAMPLE_PERIOD_MS;
            driver_status = jy901s_driver_read_sample(
                handler_instance.p_driver_instance,
                &sample);
            system_health_mark(SYSTEM_TASK_JY901S,
                SYSTEM_STAGE_SENSOR_RETURN,
                SYSTEM_TRACE_STAGE(SYSTEM_STAGE_SENSOR_RETURN));
#ifdef AT_TEST
            g_jy901s_thread_debug_bits |=
                JY901S_THREAD_BIT_SAMPLE_RETURNED;
#endif
            status = jy901s_convert_driver_status(driver_status);
            timestamp_ms = handler_instance.p_timebase_interface->
                pf_get_tick_ms();

            if (JY901S_HANDLER_OK == status)
            {
                sample.raw_gyro_x = sample.gyro_x;
                sample.raw_gyro_y = sample.gyro_y;
                sample.raw_gyro_z = sample.gyro_z;
            }

            if (JY901S_HANDLER_OK == status)
            {
                consecutive_errors = 0U;
                if (NULL != handler_instance.pf_data_update)
                {
                    system_health_mark(SYSTEM_TASK_JY901S,
                        SYSTEM_STAGE_SENSOR_PUBLISH,
                        SYSTEM_TRACE_STAGE(SYSTEM_STAGE_SENSOR_PUBLISH));
                    handler_instance.pf_data_update(
                        status,
                        &sample,
                        timestamp_ms);
                }
#ifdef AT_TEST
                g_jy901s_thread_debug_bits |=
                    JY901S_THREAD_BIT_CALLBACK_RETURNED;
#endif
#ifdef JY901S_DEBUG_MODE
                if ((timestamp_ms - last_sample_debug_ms) >=
                    JY901S_DEBUG_SAMPLE_INTERVAL_MS)
                {
                    printf("imu acc=%.2f,%.2f,%.2f gyro=%.2f,%.2f,%.2f "
                           "angle=%.2f,%.2f,%.2f\r\n",
                           sample.acc_x, sample.acc_y, sample.acc_z,
                           sample.gyro_x, sample.gyro_y, sample.gyro_z,
                           sample.roll, sample.pitch, sample.yaw);
                    last_sample_debug_ms = timestamp_ms;
                }
#endif
            }
            else
            {
                consecutive_errors++;
                if (NULL != handler_instance.pf_data_update)
                {
                    system_health_mark(SYSTEM_TASK_JY901S,
                        SYSTEM_STAGE_SENSOR_PUBLISH,
                        SYSTEM_TRACE_STAGE(SYSTEM_STAGE_SENSOR_PUBLISH));
                    handler_instance.pf_data_update(status, NULL, 0U);
                }
#ifdef AT_TEST
                g_jy901s_thread_debug_bits |=
                    JY901S_THREAD_BIT_CALLBACK_RETURNED;
#endif
#ifdef JY901S_DEBUG_MODE
                if ((timestamp_ms - last_error_debug_ms) >=
                    JY901S_DEBUG_ERROR_INTERVAL_MS)
                {
                    printf("jy901s sample failed: %ld\r\n", (long)status);
                    last_error_debug_ms = timestamp_ms;
                }
#endif
                if (consecutive_errors >=
                    JY901S_MAX_CONSECUTIVE_ERRORS)
                {
                    break;
                }
            }

            if ((int32_t)(timestamp_ms - next_deadline_ms) >= 0)
            {
                next_deadline_ms = timestamp_ms;
            }
            else
            {
#ifdef AT_TEST
                g_jy901s_thread_debug_bits |=
                    JY901S_THREAD_BIT_DELAY_ENTERED;
#endif
                handler_instance.p_timebase_interface->pf_delay_until_ms(
                    next_deadline_ms);
#ifdef AT_TEST
                g_jy901s_thread_debug_bits |=
                    JY901S_THREAD_BIT_DELAY_RETURNED;
#endif
            }
#ifdef AT_TEST
            g_jy901s_thread_debug_bits |=
                JY901S_THREAD_BIT_SAMPLE_COMPLETE;
            g_jy901s_thread_debug_loop_count++;
#endif
            system_health_mark(SYSTEM_TASK_JY901S,
                SYSTEM_STAGE_SENSOR_COMPLETE,
                SYSTEM_TRACE_STAGE(SYSTEM_STAGE_SENSOR_COMPLETE));
            system_health_heartbeat(SYSTEM_TASK_JY901S);
        }

#ifdef AT_TEST
        g_jy901s_thread_debug_bits |=
            JY901S_THREAD_BIT_RECOVERY_ENTERED;
#endif
        jy901s_driver_deinit(handler_instance.p_driver_instance);
        for (retry_elapsed_ms = 0U;
             retry_elapsed_ms < JY901S_RECOVERY_RETRY_MS;
             retry_elapsed_ms += SYSTEM_HEALTH_HEARTBEAT_INTERVAL_MS)
        {
            handler_instance.p_timebase_interface->pf_delay_ms(
                SYSTEM_HEALTH_HEARTBEAT_INTERVAL_MS);
            system_health_heartbeat(SYSTEM_TASK_JY901S);
        }
#ifdef AT_TEST
        g_jy901s_thread_debug_bits |=
            JY901S_THREAD_BIT_RECOVERY_RETURNED;
#endif
    }
}
