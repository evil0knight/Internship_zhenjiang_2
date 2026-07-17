/******************************************************************************
 * Copyright (C) 2026 Fangzhou Technology, Inc. or its affiliates.
 *
 * All Rights Reserved.
 *
 * @file temp_dept_handler.h
 *
 * @author YA
 *
 * @brief Declares the MS5837 temperature and depth handler interfaces.
 *
 * @version V1.0
 *
 * @note 1 tab == 4 spaces. Keep each line within 80 columns.
 *
 *****************************************************************************/

#ifndef TEMP_DEPT_HANDLER_H
#define TEMP_DEPT_HANDLER_H

//******************************** Includes *********************************//

#include "MS5837_driver.h"

#include <stdint.h>

//******************************** Includes *********************************//

//******************************** Defines **********************************//

typedef enum
{
    TEMP_DEPT_HANDLER_OK = 0,
    TEMP_DEPT_HANDLER_PARAMENTERS,
    TEMP_DEPT_HANDLER_TIMEOUT,
    TEMP_DEPT_HANDLER_RESOURCE,
    TEMP_DEPT_HANDLER_NOMEMORY,
    TEMP_DEPT_HANDLER_ISR,
    TEMP_DEPT_HANDLER_RESERVED = 0x8FFFFFFF
} temp_dept_status_t;

typedef enum
{
    TEMP_DEPT_EVENT_TEMP = 0,
    TEMP_DEPT_EVENT_DEPTH,
    TEMP_DEPT_EVENT_BOTH
} temp_dept_event_data_type_t;

//******************************** Defines **********************************//

//******************************** Declaring ********************************//

typedef struct
{
    int32_t *p_temperature;             /* Temperature output reference. */
    int32_t *p_depth;                   /* Depth output reference.       */
    uint32_t lifetime;                  /* Data lifetime in milliseconds. */
    uint32_t timestamp;                 /* Event creation timestamp.      */
    temp_dept_event_data_type_t type;   /* Requested data type.           */
    void (*pf_callback)(int32_t *, int32_t *);
} temp_dept_event_t;

typedef struct temp_dept_handler_private_data_t
    temp_dept_handler_private_data_t;

typedef struct
{
    temp_dept_status_t (*pf_os_delay_ms)(uint32_t delay_ms);
    temp_dept_status_t (*pf_os_queue_create)(uint32_t item_num,
                                             uint32_t item_size,
                                             void **p_queue_handle);
    temp_dept_status_t (*pf_os_queue_put)(void *p_queue_handle,
                                          void *p_item,
                                          uint32_t timeout);
    temp_dept_status_t (*pf_os_queue_get)(void *p_queue_handle,
                                          void *p_message,
                                          uint32_t timeout);
} temp_dept_handler_os_interface_t;

typedef struct
{
    ms5837_timebase_driver_t *p_timebase_driver_interface;
    ms5837_iic_interface_t *p_iic_driver_interface;
    temp_dept_handler_os_interface_t *p_os_interface;
} temp_dept_handler_all_input_arg_t;

typedef struct
{
    ms5837_timebase_driver_t *p_timebase_interface;
    ms5837_iic_interface_t *p_iic_driver_interface;
    temp_dept_handler_os_interface_t *p_os_interface;
    ms5837_driver_t *p_temp_dept_instance;
    void *p_event_queue_handle;
    temp_dept_handler_private_data_t *p_private_data;
    uint32_t last_temp_tick;
    uint32_t last_depth_tick;
} temp_dept_handler_t;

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
    temp_dept_handler_all_input_arg_t * const p_input_arg);

/**
 * @brief Queues one temperature and depth read event.
 *
 * @param[in] p_event : Pointer to the event submitted to the handler.
 *
 * @return temp_dept_status_t : Status of the function.
 */
temp_dept_status_t temp_dept_handler_read(
    temp_dept_event_t * const p_event);

/**
 * @brief Processes queued temperature and depth events.
 *
 * @param[in] p_argument : Pointer to the handler input argument bundle.
 *
 * @return None.
 */
void temp_depth_thread(void *p_argument);

//******************************** Declaring ********************************//

#endif
