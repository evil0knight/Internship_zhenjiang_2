/******************************************************************************
 * Copyright (C) 2026 Fangzhou Technology, Inc. or its affiliates.
 *
 * All Rights Reserved.
 *
 * @file gyro_kalman_filter.h
 *
 * @brief Declares an independent three-axis scalar gyro Kalman filter.
 *
 *****************************************************************************/

#ifndef GYRO_KALMAN_FILTER_H
#define GYRO_KALMAN_FILTER_H

#include <stdbool.h>

typedef struct
{
    float process_noise;       /* State variance growth, (deg/s)^2/s. */
    float measurement_noise;   /* Measurement variance, (deg/s)^2. */
    float initial_covariance;  /* Initial estimate variance. */
} gyro_kalman_axis_config_t;

typedef struct
{
    gyro_kalman_axis_config_t x;
    gyro_kalman_axis_config_t y;
    gyro_kalman_axis_config_t z;
} gyro_kalman_filter_config_t;

typedef struct
{
    float estimate;
    float covariance;
    float gain;
    bool initialized;
} gyro_kalman_axis_t;

typedef struct
{
    gyro_kalman_filter_config_t config;
    gyro_kalman_axis_t x;
    gyro_kalman_axis_t y;
    gyro_kalman_axis_t z;
    bool initialized;
} gyro_kalman_filter_t;

void gyro_kalman_filter_get_default_config(
    gyro_kalman_filter_config_t *p_config);

bool gyro_kalman_filter_init(
    gyro_kalman_filter_t *p_filter,
    const gyro_kalman_filter_config_t *p_config);

void gyro_kalman_filter_reset(gyro_kalman_filter_t *p_filter);

bool gyro_kalman_filter_update(
    gyro_kalman_filter_t *p_filter,
    float gyro_x_dps,
    float gyro_y_dps,
    float gyro_z_dps,
    float dt_s,
    float *p_filtered_x_dps,
    float *p_filtered_y_dps,
    float *p_filtered_z_dps);

#endif /* GYRO_KALMAN_FILTER_H */
