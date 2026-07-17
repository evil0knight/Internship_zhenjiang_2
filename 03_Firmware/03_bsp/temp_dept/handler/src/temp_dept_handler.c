/******************************************************************************
 * Copyright (C) 2026 Fangzhou Technology, Inc. or its affiliates.
 *
 * All Rights Reserved.
 *
 * @file temp_dept_handler.c
 *
 * @author YA
 *
 * @brief Provides the MS5837 temperature and depth handler implementation.
 *
 * Processing flow:
 *
 * 1. temp_dept_handler_inst initializes the handler and its event queue.
 * 2. temp_dept_handler_read queues a temperature and depth read event.
 * 3. temp_depth_thread processes queued events and invokes callbacks.
 *
 * @version V1.0
 *
 * @note 1 tab == 4 spaces. Keep each line within 80 columns.
 *
 *****************************************************************************/

//******************************** Includes *********************************//

#include "temp_dept_handler.h"

#include <stdbool.h>
#include <stddef.h>
#include <stdio.h>

//******************************** Includes *********************************//

//******************************** Defines **********************************//

#define TEMP_DEPT_NOT_INITIATED    false
#define TEMP_DEPT_INITIATED        true
#define TEMP_DEPT_QUEUE_DEPTH      10U
#define TEMP_DEPT_MAX_DELAY        0xFFFFFFFFUL

//******************************** Defines **********************************//

//******************************** Variables ********************************//

struct temp_dept_handler_private_data_t
{
    bool is_initiated;
};

static temp_dept_handler_t *gp_temp_dept_instance = NULL;

static temp_dept_handler_private_data_t g_temp_dept_private_data =
{
    TEMP_DEPT_NOT_INITIATED
};

//******************************** Variables ********************************//

//******************************** Functions ********************************//

/**
 * @brief Mounts the initialized handler for the public read interface.
 *
 * @param[in] p_handler_instance : Pointer to the handler instance.
 *
 * @return None.
 */
static void temp_dept_handler_mount(
    temp_dept_handler_t * const p_handler_instance)
{
    gp_temp_dept_instance = p_handler_instance;
}

/**
 * @brief Creates the event queue and initializes the MS5837 driver.
 *
 * @param[in,out] p_handler_instance : Pointer to the handler instance.
 *
 * @return temp_dept_status_t : Status of the function.
 */
static temp_dept_status_t temp_dept_handler_init(
    temp_dept_handler_t * const p_handler_instance)
{
    temp_dept_status_t status = TEMP_DEPT_HANDLER_OK;
    ms5837_driver_status_t driver_status = MS5837_DRIVER_OK;

#ifdef MS5837_DEBUG_MODE
    printf("temp_dept_handler_init start\r\n");
#endif

    if (NULL == p_handler_instance->p_os_interface->pf_os_queue_create)
    {
#ifdef MS5837_DEBUG_MODE
        printf("pf_os_queue_create is NULL\r\n");
#endif
        return TEMP_DEPT_HANDLER_RESOURCE;
    }

    status = p_handler_instance->p_os_interface->pf_os_queue_create(
        TEMP_DEPT_QUEUE_DEPTH,
        sizeof(temp_dept_event_t),
        &p_handler_instance->p_event_queue_handle);

#ifdef MS5837_DEBUG_MODE
    printf("queue create status: %d\r\n", (int)status);
#endif

    if (TEMP_DEPT_HANDLER_OK != status)
    {
#ifdef MS5837_DEBUG_MODE
        printf("create temperature depth queue failed\r\n");
#endif
        return TEMP_DEPT_HANDLER_RESOURCE;
    }

    driver_status = ms5837_inst(
        p_handler_instance->p_temp_dept_instance,
        p_handler_instance->p_iic_driver_interface,
        p_handler_instance->p_timebase_interface);

#ifdef MS5837_DEBUG_MODE
    printf("ms5837_inst status: %d\r\n", (int)driver_status);
#endif

    if (MS5837_DRIVER_OK != driver_status)
    {
#ifdef MS5837_DEBUG_MODE
        printf("ms5837_inst failed\r\n");
#endif
        return TEMP_DEPT_HANDLER_RESOURCE;
    }

#ifdef MS5837_DEBUG_MODE
    printf("temp_dept_handler_init end\r\n");
#endif

    return TEMP_DEPT_HANDLER_OK;
}

/**
 * @brief Reads or reuses temperature and depth data for one event.
 *
 * @param[in,out] p_handler_instance : Pointer to the handler instance.
 * @param[in] event                  : Event being processed.
 * @param[in,out] p_temperature      : Pointer to cached temperature data.
 * @param[in,out] p_depth            : Pointer to cached depth data.
 *
 * @return temp_dept_status_t : Status of the function.
 */
static temp_dept_status_t temp_dept_handler_get_data(
    temp_dept_handler_t * const p_handler_instance,
    const temp_dept_event_t event,
    int32_t * const p_temperature,
    int32_t * const p_depth)
{
    uint32_t current_tick = 0U;

    if ((NULL == p_handler_instance) ||
        (NULL == p_handler_instance->p_timebase_interface) ||
        (NULL == p_handler_instance->p_timebase_interface->
            pf_get_tick_count) ||
        (NULL == p_handler_instance->p_temp_dept_instance) ||
        (NULL == p_handler_instance->p_temp_dept_instance->
            pf_ms5837_get_temperature) ||
        (NULL == p_handler_instance->p_temp_dept_instance->
            pf_ms5837_get_depth) ||
        (NULL == p_temperature) ||
        (NULL == p_depth))
    {
        return TEMP_DEPT_HANDLER_RESOURCE;
    }

    current_tick = p_handler_instance->p_timebase_interface->
        pf_get_tick_count(NULL);

    switch (event.type)
    {
        case TEMP_DEPT_EVENT_TEMP:
            if ((current_tick - p_handler_instance->last_temp_tick) >
                event.lifetime)
            {
                p_handler_instance->p_temp_dept_instance->
                    pf_ms5837_get_temperature(
                        p_handler_instance->p_temp_dept_instance,
                        p_temperature);
                p_handler_instance->last_temp_tick = current_tick;
            }
            break;

        case TEMP_DEPT_EVENT_DEPTH:
            if ((current_tick - p_handler_instance->last_depth_tick) >
                event.lifetime)
            {
                p_handler_instance->p_temp_dept_instance->
                    pf_ms5837_get_depth(
                        p_handler_instance->p_temp_dept_instance,
                        p_depth);
                p_handler_instance->last_depth_tick = current_tick;
            }
            break;

        case TEMP_DEPT_EVENT_BOTH:
            if ((current_tick - p_handler_instance->last_temp_tick) >
                event.lifetime)
            {
                p_handler_instance->p_temp_dept_instance->
                    pf_ms5837_get_temperature(
                        p_handler_instance->p_temp_dept_instance,
                        p_temperature);
                p_handler_instance->last_temp_tick = current_tick;
#ifdef MS5837_DEBUG_MODE
                printf("new temperature data\r\n");
#endif
            }
            else
            {
#ifdef MS5837_DEBUG_MODE
                printf("old temperature data\r\n");
#endif
            }

            if ((current_tick - p_handler_instance->last_depth_tick) >
                event.lifetime)
            {
                p_handler_instance->p_temp_dept_instance->
                    pf_ms5837_get_depth(
                        p_handler_instance->p_temp_dept_instance,
                        p_depth);
                p_handler_instance->last_depth_tick = current_tick;
#ifdef MS5837_DEBUG_MODE
                printf("new depth data\r\n");
#endif
            }
            else
            {
#ifdef MS5837_DEBUG_MODE
                printf("old depth data\r\n");
#endif
            }
            break;

        default:
            *p_temperature = 0;
            *p_depth = 0;
            return TEMP_DEPT_HANDLER_PARAMENTERS;
    }

    return TEMP_DEPT_HANDLER_OK;
}

/**
 * @brief Instantiates the MS5837 temperature and depth handler.
 *
 * @param[in,out] p_handler_instance : Pointer to the handler instance.
 * @param[in] p_input_arg            : Pointer to the required interfaces.
 *
 * @return temp_dept_status_t : Status of the function.
 */
temp_dept_status_t temp_dept_handler_inst(
    temp_dept_handler_t * const p_handler_instance,
    temp_dept_handler_all_input_arg_t * const p_input_arg)
{
    temp_dept_status_t status = TEMP_DEPT_HANDLER_OK;

#ifdef MS5837_DEBUG_MODE
    printf("temp_dept_handler_inst start\r\n");
#endif

    if (NULL == p_handler_instance)
    {
#ifdef MS5837_DEBUG_MODE
        printf("p_handler_instance is NULL\r\n");
#endif
        return TEMP_DEPT_HANDLER_RESOURCE;
    }

    if (NULL == p_input_arg)
    {
#ifdef MS5837_DEBUG_MODE
        printf("p_input_arg is NULL\r\n");
#endif
        return TEMP_DEPT_HANDLER_RESOURCE;
    }

    if (NULL == p_input_arg->p_timebase_driver_interface)
    {
#ifdef MS5837_DEBUG_MODE
        printf("p_timebase_driver_interface is NULL\r\n");
#endif
        return TEMP_DEPT_HANDLER_RESOURCE;
    }

    if (NULL == p_input_arg->p_iic_driver_interface)
    {
#ifdef MS5837_DEBUG_MODE
        printf("p_iic_driver_interface is NULL\r\n");
#endif
        return TEMP_DEPT_HANDLER_RESOURCE;
    }

    if (NULL == p_input_arg->p_os_interface)
    {
#ifdef MS5837_DEBUG_MODE
        printf("p_os_interface is NULL\r\n");
#endif
        return TEMP_DEPT_HANDLER_RESOURCE;
    }

    if (NULL == p_handler_instance->p_temp_dept_instance)
    {
#ifdef MS5837_DEBUG_MODE
        printf("p_temp_dept_instance is NULL\r\n");
#endif
        return TEMP_DEPT_HANDLER_RESOURCE;
    }

    p_handler_instance->p_timebase_interface =
        p_input_arg->p_timebase_driver_interface;
    p_handler_instance->p_iic_driver_interface =
        p_input_arg->p_iic_driver_interface;
    p_handler_instance->p_os_interface = p_input_arg->p_os_interface;
    p_handler_instance->p_private_data = &g_temp_dept_private_data;
    p_handler_instance->last_temp_tick = 0U;
    p_handler_instance->last_depth_tick = 0U;

    status = temp_dept_handler_init(p_handler_instance);
    if (TEMP_DEPT_HANDLER_OK != status)
    {
        return TEMP_DEPT_HANDLER_RESOURCE;
    }

    p_handler_instance->p_private_data->is_initiated =
        TEMP_DEPT_INITIATED;

#ifdef MS5837_DEBUG_MODE
    printf("temp_dept_handler_inst end\r\n");
#endif

    return TEMP_DEPT_HANDLER_OK;
}

/**
 * @brief Queues one temperature and depth read event.
 *
 * @param[in] p_event : Pointer to the event submitted to the handler.
 *
 * @return temp_dept_status_t : Status of the function.
 */
temp_dept_status_t temp_dept_handler_read(
    temp_dept_event_t * const p_event)
{
    temp_dept_status_t status = TEMP_DEPT_HANDLER_OK;

#ifdef MS5837_DEBUG_MODE
    printf("temp_dept_handler_read\r\n");
#endif

    if ((NULL == gp_temp_dept_instance) ||
        (NULL == gp_temp_dept_instance->p_private_data) ||
        (NULL == gp_temp_dept_instance->p_os_interface) ||
        (NULL == gp_temp_dept_instance->p_os_interface->pf_os_queue_put) ||
        (NULL == p_event))
    {
        return TEMP_DEPT_HANDLER_RESOURCE;
    }

    if (TEMP_DEPT_NOT_INITIATED ==
        gp_temp_dept_instance->p_private_data->is_initiated)
    {
#ifdef MS5837_DEBUG_MODE
        printf("temperature depth handler is not initialized\r\n");
#endif
        return TEMP_DEPT_HANDLER_RESOURCE;
    }

    status = gp_temp_dept_instance->p_os_interface->pf_os_queue_put(
        gp_temp_dept_instance->p_event_queue_handle,
        p_event,
        TEMP_DEPT_MAX_DELAY);

#ifdef MS5837_DEBUG_MODE
    printf("queue put status: %d\r\n", (int)status);
#endif

    if (TEMP_DEPT_HANDLER_OK != status)
    {
#ifdef MS5837_DEBUG_MODE
        printf("queue temperature depth event failed\r\n");
#endif
        return TEMP_DEPT_HANDLER_RESOURCE;
    }

    return TEMP_DEPT_HANDLER_OK;
}

/**
 * @brief Processes queued temperature and depth events.
 *
 * @param[in] p_argument : Pointer to the handler input argument bundle.
 *
 * @return None.
 */
void temp_depth_thread(void *p_argument)
{
    int32_t temperature = 0;
    int32_t depth = 0;
    temp_dept_event_t event = {0};
    temp_dept_status_t status = TEMP_DEPT_HANDLER_OK;
    ms5837_driver_t ms5837_driver_instance = {0};
    temp_dept_handler_t handler_instance = {0};
    temp_dept_handler_all_input_arg_t *p_input_arg = NULL;

#ifdef MS5837_DEBUG_MODE
    printf("temp_depth_thread start\r\n");
#endif

    if (NULL == p_argument)
    {
#ifdef MS5837_DEBUG_MODE
        printf("temp_depth_thread argument is NULL\r\n");
#endif
        return;
    }

    p_input_arg = (temp_dept_handler_all_input_arg_t *)p_argument;
    handler_instance.p_temp_dept_instance = &ms5837_driver_instance;

    status = temp_dept_handler_inst(&handler_instance, p_input_arg);
    if (TEMP_DEPT_HANDLER_OK != status)
    {
#ifdef MS5837_DEBUG_MODE
        printf("temp_dept_handler_inst failed\r\n");
#endif
        return;
    }

    temp_dept_handler_mount(&handler_instance);

#ifdef MS5837_DEBUG_MODE
    printf("ms5837 handler init success\r\n");
#endif

    for (;;)
    {
        status = handler_instance.p_os_interface->pf_os_queue_get(
            handler_instance.p_event_queue_handle,
            &event,
            TEMP_DEPT_MAX_DELAY);

#ifdef MS5837_DEBUG_MODE
        printf("queue get status: %d\r\n", (int)status);
#endif

        if (TEMP_DEPT_HANDLER_OK != status)
        {
            continue;
        }

        status = temp_dept_handler_get_data(
            &handler_instance,
            event,
            &temperature,
            &depth);

        if ((TEMP_DEPT_HANDLER_OK == status) &&
            (NULL != event.pf_callback))
        {
            event.pf_callback(&temperature, &depth);
        }
    }
}

//******************************** Functions ********************************//
