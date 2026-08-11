/******************************************************************************
 * Copyright (C) 2026 Fangzhou Technology, Inc. or its affiliates.
 *
 * All Rights Reserved.
 *
 * @file jy901s_mount_transform.c
 *
 * @brief Implements the fixed JY901S sensor-to-body mounting transform.
 *
 *****************************************************************************/

//******************************** Includes *********************************//

#include "jy901s_mount_transform.h"

#include <stddef.h>

//******************************** Includes *********************************//

//******************************** Functions ********************************//

/**
 * @brief Convert one native JY901S sample to the AUV FRD body frame.
 * @param[in] p_sensor Native sensor-frame sample.
 * @param[out] p_body FRD body-frame sample.
 * @return true when the sample was converted.
 */
bool jy901s_mount_transform_sample(
    const jy901s_sample_t * const p_sensor,
    jy901s_sample_t * const p_body)
{
    if ((NULL == p_sensor) || (NULL == p_body))
    {
        return false;
    }

    p_body->acc_x = p_sensor->acc_y;
    p_body->acc_y = p_sensor->acc_x;
    p_body->acc_z = -p_sensor->acc_z;
    p_body->gyro_x = p_sensor->gyro_y;
    p_body->gyro_y = p_sensor->gyro_x;
    p_body->gyro_z = -p_sensor->gyro_z;
    p_body->mag_x = p_sensor->mag_y;
    p_body->mag_y = p_sensor->mag_x;
    p_body->mag_z = -p_sensor->mag_z;
    p_body->roll = p_sensor->pitch;
    p_body->pitch = p_sensor->roll;
    p_body->yaw = -p_sensor->yaw;
    p_body->raw_gyro_x = p_sensor->raw_gyro_y;
    p_body->raw_gyro_y = p_sensor->raw_gyro_x;
    p_body->raw_gyro_z = -p_sensor->raw_gyro_z;
    return true;
}

//******************************** Functions ********************************//
