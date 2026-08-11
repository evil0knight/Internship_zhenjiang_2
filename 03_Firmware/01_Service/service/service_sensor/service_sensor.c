/******************************************************************************
 * Copyright (C) 2026 Fangzhou Technology, Inc. or its affiliates.
 *
 * All Rights Reserved.
 *
 * @file service_sensor.c
 *
 * @brief Maintains the mutex-protected AUV sensor state.
 *
 *****************************************************************************/

#include "service_sensor.h"

#include <stddef.h>

static osMutexId_t g_state_mutex_handle = NULL;

/**
 * @brief Registers the mutex that protects the shared AUV sensor state.
 *
 * @param[in] state_mutex_handle : Sensor-state mutex handle.
 *
 * @return bool : True when the mutex is valid and registered.
 *
 */
bool service_sensor_init(const osMutexId_t state_mutex_handle)
{
    if (NULL == state_mutex_handle)
    {
        return false;
    }

    g_state_mutex_handle = state_mutex_handle;
    return true;
}

/**
 * @brief Updates the shared temperature and depth state.
 *
 * Steps:
 *  1. Acquires the configured sensor-state mutex.
 *  2. Stores valid sample data or clears the validity flag.
 *  3. Releases the sensor-state mutex.
 *
 * @param[in] status       : Temperature-depth handler status.
 * @param[in] temperature  : Temperature sample in 0.01 C.
 * @param[in] depth        : Depth sample in millimeters.
 * @param[in] timestamp_ms : Sample timestamp in milliseconds.
 *
 * @return None.
 *
 */
void service_sensor_temp_depth_update(
    const temp_dept_status_t status,
    const int32_t temperature,
    const int32_t depth,
    const uint32_t timestamp_ms)
{
    if (NULL == g_state_mutex_handle)
    {
        return;
    }

    if (osOK != osMutexAcquire(g_state_mutex_handle, osWaitForever))
    {
        return;
    }

    if (TEMP_DEPT_HANDLER_OK == status)
    {
        g_auv_state.temp_depth.temperature = temperature;
        g_auv_state.temp_depth.depth = depth;
        g_auv_state.temp_depth.timestamp_ms = timestamp_ms;
        g_auv_state.temp_depth.valid = true;
    }
    else
    {
        g_auv_state.temp_depth.valid = false;
    }

    (void)osMutexRelease(g_state_mutex_handle);
}

/**
 * @brief Updates the shared inertial measurement state.
 *
 * Steps:
 *  1. Acquires the configured sensor-state mutex.
 *  2. Copies a valid IMU sample or clears the validity flag.
 *  3. Releases the sensor-state mutex.
 *
 * @param[in] status       : JY901S handler status.
 * @param[in] p_sample     : Pointer to the decoded IMU sample.
 * @param[in] timestamp_ms : Sample timestamp in milliseconds.
 *
 * @return None.
 *
 */
void service_sensor_imu_update(
    const jy901s_handler_status_t status,
    const jy901s_sample_t * const p_sample,
    const uint32_t timestamp_ms)
{
    if (NULL == g_state_mutex_handle)
    {
        return;
    }

    if (osOK != osMutexAcquire(g_state_mutex_handle, osWaitForever))
    {
        return;
    }

    if ((JY901S_HANDLER_OK == status) && (NULL != p_sample))
    {
        g_auv_state.imu.acc_x = p_sample->acc_x;
        g_auv_state.imu.acc_y = p_sample->acc_y;
        g_auv_state.imu.acc_z = p_sample->acc_z;
        g_auv_state.imu.gyro_x = p_sample->gyro_x;
        g_auv_state.imu.gyro_y = p_sample->gyro_y;
        g_auv_state.imu.gyro_z = p_sample->gyro_z;
        g_auv_state.imu.mag_x = p_sample->mag_x;
        g_auv_state.imu.mag_y = p_sample->mag_y;
        g_auv_state.imu.mag_z = p_sample->mag_z;
        g_auv_state.imu.raw_gyro_x = p_sample->raw_gyro_x;
        g_auv_state.imu.raw_gyro_y = p_sample->raw_gyro_y;
        g_auv_state.imu.raw_gyro_z = p_sample->raw_gyro_z;
        g_auv_state.imu.roll = p_sample->roll;
        g_auv_state.imu.pitch = p_sample->pitch;
        g_auv_state.imu.yaw = p_sample->yaw;
        g_auv_state.imu.timestamp_ms = timestamp_ms;
        g_auv_state.imu.valid = true;
    }
    else
    {
        g_auv_state.imu.valid = false;
    }

    (void)osMutexRelease(g_state_mutex_handle);
}

void service_sensor_estimator_update(
    const auv_state_estimator_output_t * const p_output)
{
    if ((NULL == p_output) || (NULL == g_state_mutex_handle))
    {
        return;
    }
    if (osOK != osMutexAcquire(g_state_mutex_handle, osWaitForever))
    {
        return;
    }
    g_auv_state.ins.acc_x =
        p_output->filtered_acceleration_body_mps2.x;
    g_auv_state.ins.acc_y =
        p_output->filtered_acceleration_body_mps2.y;
    g_auv_state.ins.acc_z =
        p_output->filtered_acceleration_body_mps2.z;
    g_auv_state.ins.gyro_x =
        p_output->filtered_angular_rate_body_dps.x;
    g_auv_state.ins.gyro_y =
        p_output->filtered_angular_rate_body_dps.y;
    g_auv_state.ins.gyro_z =
        p_output->filtered_angular_rate_body_dps.z;
    g_auv_state.ahrs.qw = p_output->quaternion_body_to_ned.qw;
    g_auv_state.ahrs.qx = p_output->quaternion_body_to_ned.qx;
    g_auv_state.ahrs.qy = p_output->quaternion_body_to_ned.qy;
    g_auv_state.ahrs.qz = p_output->quaternion_body_to_ned.qz;
    g_auv_state.ahrs.roll = p_output->roll_deg;
    g_auv_state.ahrs.pitch = p_output->pitch_deg;
    g_auv_state.ahrs.yaw = p_output->yaw_deg;
    g_auv_state.ahrs.body_rate_x =
        p_output->corrected_angular_rate_body_dps.x;
    g_auv_state.ahrs.body_rate_y =
        p_output->corrected_angular_rate_body_dps.y;
    g_auv_state.ahrs.body_rate_z =
        p_output->corrected_angular_rate_body_dps.z;
    g_auv_state.ahrs.gyro_bias_x = p_output->gyro_bias_body_dps.x;
    g_auv_state.ahrs.gyro_bias_y = p_output->gyro_bias_body_dps.y;
    g_auv_state.ahrs.gyro_bias_z = p_output->gyro_bias_body_dps.z;
    g_auv_state.ahrs.linear_accel_north =
        p_output->linear_acceleration_ned_mps2.x;
    g_auv_state.ahrs.linear_accel_east =
        p_output->linear_acceleration_ned_mps2.y;
    g_auv_state.ahrs.linear_accel_down =
        p_output->linear_acceleration_ned_mps2.z;
    g_auv_state.ahrs.health_flags = p_output->health_flags;
    g_auv_state.ahrs.timestamp_ms = p_output->imu_timestamp_ms;
    g_auv_state.ahrs.valid = p_output->attitude_valid;
    g_auv_state.navigation.depth = p_output->depth_m;
    g_auv_state.navigation.vertical_velocity =
        p_output->vertical_velocity_mps;
    g_auv_state.navigation.vertical_acceleration =
        p_output->vertical_acceleration_mps2;
    g_auv_state.navigation.vertical_acceleration_bias =
        p_output->vertical_accel_bias_mps2;
    g_auv_state.navigation.timestamp_ms = p_output->depth_timestamp_ms;
    g_auv_state.navigation.valid = p_output->navigation_valid;
    (void)osMutexRelease(g_state_mutex_handle);
}

/**
 * @brief Copies the mutex-protected AUV sensor state for a caller.
 *        安全地获取某一时刻完整的 AUV 传感器状态快照
 * @param[out] p_state : Destination for the current sensor state.
 *
 * @return bool : True when the state is copied successfully.
 *
 */
bool service_sensor_get_auv_state(auv_state_t * const p_state)
{
    if ((NULL == p_state) ||
        (NULL == g_state_mutex_handle))
    {
        return false;
    }

    if (osOK != osMutexAcquire(g_state_mutex_handle, osWaitForever))
    {
        return false;
    }

    *p_state = g_auv_state;
    (void)osMutexRelease(g_state_mutex_handle);

    return true;
}
