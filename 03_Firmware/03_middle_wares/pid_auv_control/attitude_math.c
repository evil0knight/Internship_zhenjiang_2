/******************************************************************************
 * Copyright (C) 2026 Fangzhou Technology, Inc. or its affiliates.
 *
 * All Rights Reserved.
 *
 * @file attitude_math.c
 *
 * @brief Implements attitude coordinate conversion helpers.
 *
 *****************************************************************************/

//******************************** Includes *********************************//

#include "attitude_math.h"

#include <math.h>
#include <stddef.h>

//******************************** Includes *********************************//

//******************************** Defines **********************************//

#define ATTITUDE_MATH_DEG_TO_RAD 0.017453292519943295F

//******************************** Defines **********************************//

//******************************** Functions ********************************//

/**
 * @brief Convert 3-2-1 Euler angle derivatives to FRD body angular rates.
 * @param[in] roll_deg Current roll angle in degrees.
 * @param[in] pitch_deg Current pitch angle in degrees.
 * @param[in] p_euler_rate Euler roll, pitch, and yaw derivatives in deg/s.
 * @param[out] p_body_rate FRD body p, q, and r rates in deg/s.
 * @return true when the conversion was completed.
 */
bool attitude_math_euler_rate_to_body_rate(
    const float roll_deg,
    const float pitch_deg,
    const attitude_math_rate_t * const p_euler_rate,
    attitude_math_rate_t * const p_body_rate)
{
    float roll_rad = 0.0F;
    float pitch_rad = 0.0F;
    float sin_roll = 0.0F;
    float cos_roll = 0.0F;
    float sin_pitch = 0.0F;
    float cos_pitch = 0.0F;

    if ((NULL == p_euler_rate) || (NULL == p_body_rate))
    {
        return false;
    }

    roll_rad = roll_deg * ATTITUDE_MATH_DEG_TO_RAD;
    pitch_rad = pitch_deg * ATTITUDE_MATH_DEG_TO_RAD;
    sin_roll = sinf(roll_rad);
    cos_roll = cosf(roll_rad);
    sin_pitch = sinf(pitch_rad);
    cos_pitch = cosf(pitch_rad);

    p_body_rate->x_dps = p_euler_rate->x_dps -
        sin_pitch * p_euler_rate->z_dps;
    p_body_rate->y_dps = cos_roll * p_euler_rate->y_dps +
        sin_roll * cos_pitch * p_euler_rate->z_dps;
    p_body_rate->z_dps = -sin_roll * p_euler_rate->y_dps +
        cos_roll * cos_pitch * p_euler_rate->z_dps;
    return true;
}

//******************************** Functions ********************************//
