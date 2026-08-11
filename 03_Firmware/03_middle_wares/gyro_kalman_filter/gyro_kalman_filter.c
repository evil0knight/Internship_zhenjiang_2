/******************************************************************************
 * Copyright (C) 2026 Fangzhou Technology, Inc. or its affiliates.
 *
 * All Rights Reserved.
 *
 * @file gyro_kalman_filter.c
 *
 * @brief Implements independent scalar Kalman filters for body gyro axes.
 *
 *****************************************************************************/

#include "gyro_kalman_filter.h"

#include "gyro_kalman_filter_config.h"

#include <stddef.h>
#include <string.h>

static bool gyro_kalman_float_is_valid(const float value)
{
    return ((value == value) && (value > -1000000.0F) &&
            (value < 1000000.0F));
}

static bool gyro_kalman_axis_config_is_valid(
    const gyro_kalman_axis_config_t * const p_config)
{
    return ((NULL != p_config) &&
            gyro_kalman_float_is_valid(p_config->process_noise) &&
            gyro_kalman_float_is_valid(p_config->measurement_noise) &&
            gyro_kalman_float_is_valid(p_config->initial_covariance) &&
            (0.0F <= p_config->process_noise) &&
            (0.0F < p_config->measurement_noise) &&
            (0.0F < p_config->initial_covariance));
}

static bool gyro_kalman_axis_update(
    gyro_kalman_axis_t * const p_axis,
    const gyro_kalman_axis_config_t * const p_config,
    const float measurement,
    const float dt_s,
    float * const p_output)
{
    float predicted_covariance = 0.0F;
    float denominator = 0.0F;

    if (!p_axis->initialized)
    {
        p_axis->estimate = measurement;
        p_axis->covariance = p_config->initial_covariance;
        p_axis->gain = 1.0F;
        p_axis->initialized = true;
        *p_output = measurement;
        return true;
    }

    predicted_covariance = p_axis->covariance +
        p_config->process_noise * dt_s;
    denominator = predicted_covariance + p_config->measurement_noise;
    if ((0.0F >= denominator) ||
        !gyro_kalman_float_is_valid(denominator))
    {
        return false;
    }

    p_axis->gain = predicted_covariance / denominator;
    p_axis->estimate += p_axis->gain *
        (measurement - p_axis->estimate);
    p_axis->covariance = (1.0F - p_axis->gain) *
        predicted_covariance;
    *p_output = p_axis->estimate;
    return gyro_kalman_float_is_valid(*p_output);
}

void gyro_kalman_filter_get_default_config(
    gyro_kalman_filter_config_t * const p_config)
{
    if (NULL == p_config)
    {
        return;
    }

    p_config->x.process_noise = GYRO_KALMAN_FILTER_RP_PROCESS_NOISE;
    p_config->x.measurement_noise =
        GYRO_KALMAN_FILTER_RP_MEASUREMENT_NOISE;
    p_config->x.initial_covariance =
        GYRO_KALMAN_FILTER_RP_INITIAL_COVARIANCE;
    p_config->y = p_config->x;
    p_config->z.process_noise = GYRO_KALMAN_FILTER_YAW_PROCESS_NOISE;
    p_config->z.measurement_noise =
        GYRO_KALMAN_FILTER_YAW_MEASUREMENT_NOISE;
    p_config->z.initial_covariance =
        GYRO_KALMAN_FILTER_YAW_INITIAL_COVARIANCE;
}

bool gyro_kalman_filter_init(
    gyro_kalman_filter_t * const p_filter,
    const gyro_kalman_filter_config_t * const p_config)
{
    if ((NULL == p_filter) || (NULL == p_config) ||
        !gyro_kalman_axis_config_is_valid(&p_config->x) ||
        !gyro_kalman_axis_config_is_valid(&p_config->y) ||
        !gyro_kalman_axis_config_is_valid(&p_config->z))
    {
        return false;
    }

    (void)memset(p_filter, 0, sizeof(*p_filter));
    p_filter->config = *p_config;
    p_filter->initialized = true;
    return true;
}

void gyro_kalman_filter_reset(gyro_kalman_filter_t * const p_filter)
{
    gyro_kalman_filter_config_t config = {0};

    if (NULL == p_filter)
    {
        return;
    }

    config = p_filter->config;
    (void)memset(p_filter, 0, sizeof(*p_filter));
    p_filter->config = config;
    p_filter->initialized = true;
}

bool gyro_kalman_filter_update(
    gyro_kalman_filter_t * const p_filter,
    const float gyro_x_dps,
    const float gyro_y_dps,
    const float gyro_z_dps,
    const float dt_s,
    float * const p_filtered_x_dps,
    float * const p_filtered_y_dps,
    float * const p_filtered_z_dps)
{
    if ((NULL == p_filter) || !p_filter->initialized ||
        (NULL == p_filtered_x_dps) || (NULL == p_filtered_y_dps) ||
        (NULL == p_filtered_z_dps) ||
        !gyro_kalman_float_is_valid(gyro_x_dps) ||
        !gyro_kalman_float_is_valid(gyro_y_dps) ||
        !gyro_kalman_float_is_valid(gyro_z_dps) ||
        !gyro_kalman_float_is_valid(dt_s) || (0.0F >= dt_s))
    {
        return false;
    }

    return (gyro_kalman_axis_update(
                &p_filter->x, &p_filter->config.x,
                gyro_x_dps, dt_s, p_filtered_x_dps) &&
            gyro_kalman_axis_update(
                &p_filter->y, &p_filter->config.y,
                gyro_y_dps, dt_s, p_filtered_y_dps) &&
            gyro_kalman_axis_update(
                &p_filter->z, &p_filter->config.z,
                gyro_z_dps, dt_s, p_filtered_z_dps));
}
