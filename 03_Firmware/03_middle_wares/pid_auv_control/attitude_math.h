/******************************************************************************
 * Copyright (C) 2026 Fangzhou Technology, Inc. or its affiliates.
 *
 * All Rights Reserved.
 *
 * @file attitude_math.h
 *
 * @brief Declares attitude coordinate conversion helpers.
 *
 *****************************************************************************/

#ifndef ATTITUDE_MATH_H
#define ATTITUDE_MATH_H

//******************************** Includes *********************************//

#include <stdbool.h>

//******************************** Includes *********************************//

//******************************** Typedefs *********************************//

typedef struct
{
    float x_dps;
    float y_dps;
    float z_dps;
} attitude_math_rate_t;

//******************************** Typedefs *********************************//

//******************************** Declaring ********************************//

/**
 * @brief Convert 3-2-1 Euler angle derivatives to FRD body angular rates.
 * @param[in] roll_deg Current roll angle in degrees.
 * @param[in] pitch_deg Current pitch angle in degrees.
 * @param[in] p_euler_rate Euler roll, pitch, and yaw derivatives in deg/s.
 * @param[out] p_body_rate FRD body p, q, and r rates in deg/s.
 * @return true when the conversion was completed.
 */
bool attitude_math_euler_rate_to_body_rate(
    float roll_deg,
    float pitch_deg,
    const attitude_math_rate_t *p_euler_rate,
    attitude_math_rate_t *p_body_rate);

//******************************** Declaring ********************************//

#endif /* ATTITUDE_MATH_H */
