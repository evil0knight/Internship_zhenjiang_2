/******************************************************************************
 * Copyright (C) 2026 Fangzhou Technology, Inc. or its affiliates.
 *
 * All Rights Reserved.
 *
 * @file service_sensor.h
 *
 * @brief Declares the application sensor state service.
 *
 *****************************************************************************/

#ifndef SERVICE_SENSOR_H
#define SERVICE_SENSOR_H

#include "temp_dept_handler.h"
#include "jy901s_handler.h"
#include "auv_state_estimator.h"
#include "user_init.h"

#include "cmsis_os2.h"
#include <stdbool.h>

bool service_sensor_init(osMutexId_t state_mutex_handle);

void service_sensor_temp_depth_update(
    temp_dept_status_t status,
    int32_t temperature,
    int32_t depth,
    uint32_t timestamp_ms);

void service_sensor_imu_update(
    jy901s_handler_status_t status,
    const jy901s_sample_t *p_sample,
    uint32_t timestamp_ms);

void service_sensor_estimator_update(
    const auv_state_estimator_output_t *p_output);

bool service_sensor_get_auv_state(auv_state_t * const p_state);

#endif
