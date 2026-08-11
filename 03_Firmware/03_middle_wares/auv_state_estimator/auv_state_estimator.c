/******************************************************************************
 * Copyright (C) 2026 Fangzhou Technology, Inc. or its affiliates.
 *
 * All Rights Reserved.
 *
 * @file auv_state_estimator.c
 *
 * @brief Implements inertial filtering, attitude ESKF and vertical KF.
 *
 *****************************************************************************/

#include "auv_state_estimator.h"

#include "auv_state_estimator_config.h"

#include "gyro_kalman_filter_config.h"

#include <math.h>
#include <stddef.h>
#include <string.h>

#define AUV_ESTIMATOR_PI                 3.14159265358979323846F
#define AUV_ESTIMATOR_DEG_TO_RAD         (AUV_ESTIMATOR_PI / 180.0F)
#define AUV_ESTIMATOR_RAD_TO_DEG         (180.0F / AUV_ESTIMATOR_PI)
#define AUV_ESTIMATOR_MIN_VECTOR_NORM    1.0E-6F
#define AUV_ESTIMATOR_INITIAL_GYRO_DPS   5.0F

static bool estimator_float_is_valid(const float value)
{
    return ((value == value) && (value > -1000000.0F) &&
            (value < 1000000.0F));
}

static float estimator_abs(const float value)
{
    return (0.0F > value) ? -value : value;
}

static float vector_norm(const auv_estimator_vector3_t * const p_vector)
{
    return sqrtf((p_vector->x * p_vector->x) +
                 (p_vector->y * p_vector->y) +
                 (p_vector->z * p_vector->z));
}

static bool vector_normalize(auv_estimator_vector3_t * const p_vector)
{
    const float norm = vector_norm(p_vector);

    if (!estimator_float_is_valid(norm) ||
        (AUV_ESTIMATOR_MIN_VECTOR_NORM >= norm))
    {
        return false;
    }
    p_vector->x /= norm;
    p_vector->y /= norm;
    p_vector->z /= norm;
    return true;
}

static auv_estimator_vector3_t vector_cross(
    const auv_estimator_vector3_t * const p_left,
    const auv_estimator_vector3_t * const p_right)
{
    auv_estimator_vector3_t result = {0};

    result.x = (p_left->y * p_right->z) -
        (p_left->z * p_right->y);
    result.y = (p_left->z * p_right->x) -
        (p_left->x * p_right->z);
    result.z = (p_left->x * p_right->y) -
        (p_left->y * p_right->x);
    return result;
}

static auv_estimator_quaternion_t quaternion_multiply(
    const auv_estimator_quaternion_t * const p_left,
    const auv_estimator_quaternion_t * const p_right)
{
    auv_estimator_quaternion_t result = {0};

    result.qw = (p_left->qw * p_right->qw) -
        (p_left->qx * p_right->qx) -
        (p_left->qy * p_right->qy) -
        (p_left->qz * p_right->qz);
    result.qx = (p_left->qw * p_right->qx) +
        (p_left->qx * p_right->qw) +
        (p_left->qy * p_right->qz) -
        (p_left->qz * p_right->qy);
    result.qy = (p_left->qw * p_right->qy) -
        (p_left->qx * p_right->qz) +
        (p_left->qy * p_right->qw) +
        (p_left->qz * p_right->qx);
    result.qz = (p_left->qw * p_right->qz) +
        (p_left->qx * p_right->qy) -
        (p_left->qy * p_right->qx) +
        (p_left->qz * p_right->qw);
    return result;
}

static bool quaternion_normalize(
    auv_estimator_quaternion_t * const p_quaternion)
{
    const float norm = sqrtf((p_quaternion->qw * p_quaternion->qw) +
        (p_quaternion->qx * p_quaternion->qx) +
        (p_quaternion->qy * p_quaternion->qy) +
        (p_quaternion->qz * p_quaternion->qz));

    if (!estimator_float_is_valid(norm) ||
        (AUV_ESTIMATOR_MIN_VECTOR_NORM >= norm))
    {
        return false;
    }
    p_quaternion->qw /= norm;
    p_quaternion->qx /= norm;
    p_quaternion->qy /= norm;
    p_quaternion->qz /= norm;
    return true;
}

static auv_estimator_quaternion_t quaternion_from_euler(
    const float roll,
    const float pitch,
    const float yaw)
{
    const float cr = cosf(0.5F * roll);
    const float sr = sinf(0.5F * roll);
    const float cp = cosf(0.5F * pitch);
    const float sp = sinf(0.5F * pitch);
    const float cy = cosf(0.5F * yaw);
    const float sy = sinf(0.5F * yaw);
    auv_estimator_quaternion_t result = {0};

    result.qw = (cr * cp * cy) + (sr * sp * sy);
    result.qx = (sr * cp * cy) - (cr * sp * sy);
    result.qy = (cr * sp * cy) + (sr * cp * sy);
    result.qz = (cr * cp * sy) - (sr * sp * cy);
    return result;
}

static auv_estimator_vector3_t quaternion_rotate_body_to_ned(
    const auv_estimator_quaternion_t * const p_quaternion,
    const auv_estimator_vector3_t * const p_body)
{
    const float qw = p_quaternion->qw;
    const float qx = p_quaternion->qx;
    const float qy = p_quaternion->qy;
    const float qz = p_quaternion->qz;
    auv_estimator_vector3_t result = {0};

    result.x = (1.0F - (2.0F * ((qy * qy) + (qz * qz)))) *
        p_body->x + (2.0F * ((qx * qy) - (qw * qz))) * p_body->y +
        (2.0F * ((qx * qz) + (qw * qy))) * p_body->z;
    result.y = (2.0F * ((qx * qy) + (qw * qz))) * p_body->x +
        (1.0F - (2.0F * ((qx * qx) + (qz * qz)))) * p_body->y +
        (2.0F * ((qy * qz) - (qw * qx))) * p_body->z;
    result.z = (2.0F * ((qx * qz) - (qw * qy))) * p_body->x +
        (2.0F * ((qy * qz) + (qw * qx))) * p_body->y +
        (1.0F - (2.0F * ((qx * qx) + (qy * qy)))) * p_body->z;
    return result;
}

static auv_estimator_vector3_t quaternion_rotate_ned_to_body(
    const auv_estimator_quaternion_t * const p_quaternion,
    const auv_estimator_vector3_t * const p_ned)
{
    auv_estimator_quaternion_t inverse = *p_quaternion;

    inverse.qx = -inverse.qx;
    inverse.qy = -inverse.qy;
    inverse.qz = -inverse.qz;
    return quaternion_rotate_body_to_ned(&inverse, p_ned);
}

static void low_pass_init(
    auv_estimator_low_pass_2p_t * const p_filter,
    const float sample_hz,
    const float cutoff_hz)
{
    const float ohm = tanf(AUV_ESTIMATOR_PI * cutoff_hz / sample_hz);
    const float c = 1.0F + (2.0F * cosf(AUV_ESTIMATOR_PI / 4.0F) *
        ohm) + (ohm * ohm);

    (void)memset(p_filter, 0, sizeof(*p_filter));
    p_filter->b0 = (ohm * ohm) / c;
    p_filter->b1 = 2.0F * p_filter->b0;
    p_filter->b2 = p_filter->b0;
    p_filter->a1 = (2.0F * ((ohm * ohm) - 1.0F)) / c;
    p_filter->a2 = (1.0F -
        (2.0F * cosf(AUV_ESTIMATOR_PI / 4.0F) * ohm) +
        (ohm * ohm)) / c;
}

static float low_pass_apply(
    auv_estimator_low_pass_2p_t * const p_filter,
    const float sample)
{
    float output = sample;

    if (!p_filter->initialized)
    {
        p_filter->x1 = sample;
        p_filter->x2 = sample;
        p_filter->y1 = sample;
        p_filter->y2 = sample;
        p_filter->initialized = true;
        return sample;
    }
    output = (p_filter->b0 * sample) +
        (p_filter->b1 * p_filter->x1) +
        (p_filter->b2 * p_filter->x2) -
        (p_filter->a1 * p_filter->y1) -
        (p_filter->a2 * p_filter->y2);
    p_filter->x2 = p_filter->x1;
    p_filter->x1 = sample;
    p_filter->y2 = p_filter->y1;
    p_filter->y1 = output;
    return output;
}

static void estimator_initialize_attitude(
    auv_state_estimator_t * const p_estimator)
{
    auv_estimator_vector3_t acceleration =
        p_estimator->initial_acceleration_sum;
    auv_estimator_vector3_t magnetic = p_estimator->initial_magnetic_sum;
    auv_estimator_vector3_t magnetic_level = {0};
    float roll = 0.0F;
    float pitch = 0.0F;
    float yaw = 0.0F;

    acceleration.x /= (float)p_estimator->initial_sample_count;
    acceleration.y /= (float)p_estimator->initial_sample_count;
    acceleration.z /= (float)p_estimator->initial_sample_count;
    magnetic.x /= (float)p_estimator->initial_sample_count;
    magnetic.y /= (float)p_estimator->initial_sample_count;
    magnetic.z /= (float)p_estimator->initial_sample_count;
    roll = atan2f(-acceleration.y, -acceleration.z);
    pitch = atan2f(acceleration.x,
        sqrtf((acceleration.y * acceleration.y) +
              (acceleration.z * acceleration.z)));
    p_estimator->quaternion = quaternion_from_euler(roll, pitch, 0.0F);
    magnetic_level = quaternion_rotate_body_to_ned(
        &p_estimator->quaternion, &magnetic);
    yaw = -atan2f(magnetic_level.y, magnetic_level.x);
    p_estimator->quaternion = quaternion_from_euler(roll, pitch, yaw);
    p_estimator->magnetic_reference_ned =
        quaternion_rotate_body_to_ned(&p_estimator->quaternion, &magnetic);
    (void)vector_normalize(&p_estimator->magnetic_reference_ned);
    p_estimator->magnetic_norm_reference = vector_norm(&magnetic);
    p_estimator->mag_healthy = true;
    p_estimator->attitude_initialized = true;
}

static void estimator_predict_attitude(
    auv_state_estimator_t * const p_estimator,
    const auv_estimator_vector3_t * const p_gyro_radps,
    const float dt_s)
{
    float transition[6][6] = {{0}};
    float temporary[6][6] = {{0}};
    float predicted[6][6] = {{0}};
    auv_estimator_vector3_t omega = {0};
    auv_estimator_quaternion_t delta = {0};
    float angle = 0.0F;
    uint32_t row = 0U;
    uint32_t column = 0U;
    uint32_t index = 0U;

    omega.x = p_gyro_radps->x - p_estimator->gyro_bias_radps.x;
    omega.y = p_gyro_radps->y - p_estimator->gyro_bias_radps.y;
    omega.z = p_gyro_radps->z - p_estimator->gyro_bias_radps.z;
    angle = vector_norm(&omega) * dt_s;
    if (1.0E-6F < angle)
    {
        const float scale = sinf(0.5F * angle) / vector_norm(&omega);

        delta.qw = cosf(0.5F * angle);
        delta.qx = omega.x * scale;
        delta.qy = omega.y * scale;
        delta.qz = omega.z * scale;
    }
    else
    {
        delta.qw = 1.0F;
        delta.qx = 0.5F * omega.x * dt_s;
        delta.qy = 0.5F * omega.y * dt_s;
        delta.qz = 0.5F * omega.z * dt_s;
    }
    p_estimator->quaternion = quaternion_multiply(
        &p_estimator->quaternion, &delta);
    (void)quaternion_normalize(&p_estimator->quaternion);

    for (index = 0U; index < 6U; index++)
    {
        transition[index][index] = 1.0F;
    }
    transition[0][1] += omega.z * dt_s;
    transition[0][2] -= omega.y * dt_s;
    transition[1][0] -= omega.z * dt_s;
    transition[1][2] += omega.x * dt_s;
    transition[2][0] += omega.y * dt_s;
    transition[2][1] -= omega.x * dt_s;
    transition[0][3] = -dt_s;
    transition[1][4] = -dt_s;
    transition[2][5] = -dt_s;

    for (row = 0U; row < 6U; row++)
    {
        for (column = 0U; column < 6U; column++)
        {
            for (index = 0U; index < 6U; index++)
            {
                temporary[row][column] += transition[row][index] *
                    p_estimator->attitude_covariance[index][column];
            }
        }
    }
    for (row = 0U; row < 6U; row++)
    {
        for (column = 0U; column < 6U; column++)
        {
            for (index = 0U; index < 6U; index++)
            {
                predicted[row][column] += temporary[row][index] *
                    transition[column][index];
            }
        }
    }
    for (index = 0U; index < 3U; index++)
    {
        predicted[index][index] +=
            p_estimator->config.gyro_noise_radps *
            p_estimator->config.gyro_noise_radps * dt_s;
        predicted[index + 3U][index + 3U] +=
            p_estimator->config.gyro_bias_noise_radps2 *
            p_estimator->config.gyro_bias_noise_radps2 * dt_s;
    }
    (void)memcpy(p_estimator->attitude_covariance, predicted,
        sizeof(predicted));
}

static bool estimator_fuse_direction(
    auv_state_estimator_t * const p_estimator,
    const auv_estimator_vector3_t * const p_measured,
    const auv_estimator_vector3_t * const p_reference_ned,
    const float measurement_noise)
{
    auv_estimator_vector3_t measured = *p_measured;
    auv_estimator_vector3_t predicted = quaternion_rotate_ned_to_body(
        &p_estimator->quaternion, p_reference_ned);
    auv_estimator_vector3_t residual_vector = {0};
    float residual[3] = {0};
    float state_correction[6] = {0};
    float projection[3][3] = {{0}};
    uint32_t measurement = 0U;
    uint32_t row = 0U;
    uint32_t column = 0U;

    if (!vector_normalize(&measured) || !vector_normalize(&predicted))
    {
        return false;
    }
    residual_vector = vector_cross(&measured, &predicted);
    if (p_estimator->config.direction_gate_rad <
        vector_norm(&residual_vector))
    {
        return false;
    }
    residual[0] = residual_vector.x;
    residual[1] = residual_vector.y;
    residual[2] = residual_vector.z;
    projection[0][0] = 1.0F - (predicted.x * predicted.x);
    projection[0][1] = -(predicted.x * predicted.y);
    projection[0][2] = -(predicted.x * predicted.z);
    projection[1][0] = projection[0][1];
    projection[1][1] = 1.0F - (predicted.y * predicted.y);
    projection[1][2] = -(predicted.y * predicted.z);
    projection[2][0] = projection[0][2];
    projection[2][1] = projection[1][2];
    projection[2][2] = 1.0F - (predicted.z * predicted.z);

    for (measurement = 0U; measurement < 3U; measurement++)
    {
        float h[6] = {0};
        float gain[6] = {0};
        float identity_minus_kh[6][6] = {{0}};
        float temporary[6][6] = {{0}};
        float updated[6][6] = {{0}};
        float innovation = residual[measurement];
        float variance = measurement_noise * measurement_noise;
        uint32_t index = 0U;

        h[0] = projection[measurement][0];
        h[1] = projection[measurement][1];
        h[2] = projection[measurement][2];
        for (index = 0U; index < 6U; index++)
        {
            innovation -= h[index] * state_correction[index];
            for (column = 0U; column < 6U; column++)
            {
                variance += h[index] *
                    p_estimator->attitude_covariance[index][column] *
                    h[column];
            }
        }
        if (!estimator_float_is_valid(variance) || (1.0E-9F >= variance))
        {
            return false;
        }
        for (row = 0U; row < 6U; row++)
        {
            for (index = 0U; index < 6U; index++)
            {
                gain[row] +=
                    p_estimator->attitude_covariance[row][index] *
                    h[index] / variance;
            }
            state_correction[row] += gain[row] * innovation;
        }
        for (row = 0U; row < 6U; row++)
        {
            for (column = 0U; column < 6U; column++)
            {
                identity_minus_kh[row][column] =
                    ((row == column) ? 1.0F : 0.0F) -
                    (gain[row] * h[column]);
            }
        }
        for (row = 0U; row < 6U; row++)
        {
            for (column = 0U; column < 6U; column++)
            {
                for (index = 0U; index < 6U; index++)
                {
                    temporary[row][column] +=
                        identity_minus_kh[row][index] *
                        p_estimator->attitude_covariance[index][column];
                }
            }
        }
        for (row = 0U; row < 6U; row++)
        {
            for (column = 0U; column < 6U; column++)
            {
                for (index = 0U; index < 6U; index++)
                {
                    updated[row][column] += temporary[row][index] *
                        identity_minus_kh[column][index];
                }
                updated[row][column] += gain[row] *
                    measurement_noise * measurement_noise * gain[column];
            }
        }
        (void)memcpy(p_estimator->attitude_covariance, updated,
            sizeof(updated));
    }

    {
        auv_estimator_quaternion_t correction = {0};

        correction.qw = 1.0F;
        correction.qx = 0.5F * state_correction[0];
        correction.qy = 0.5F * state_correction[1];
        correction.qz = 0.5F * state_correction[2];
        (void)quaternion_normalize(&correction);
        p_estimator->quaternion = quaternion_multiply(
            &p_estimator->quaternion, &correction);
        (void)quaternion_normalize(&p_estimator->quaternion);
        p_estimator->gyro_bias_radps.x += state_correction[3];
        p_estimator->gyro_bias_radps.y += state_correction[4];
        p_estimator->gyro_bias_radps.z += state_correction[5];
    }
    return true;
}

static void estimator_predict_vertical(
    auv_state_estimator_t * const p_estimator,
    const float acceleration_down_mps2,
    const float dt_s)
{
    float transition[3][3] = {{0}};
    float temporary[3][3] = {{0}};
    float predicted[3][3] = {{0}};
    const float corrected_acceleration = acceleration_down_mps2 -
        p_estimator->vertical_bias_mps2;
    uint32_t row = 0U;
    uint32_t column = 0U;
    uint32_t index = 0U;

    p_estimator->vertical_depth_m +=
        (p_estimator->vertical_velocity_mps * dt_s) +
        (0.5F * corrected_acceleration * dt_s * dt_s);
    p_estimator->vertical_velocity_mps += corrected_acceleration * dt_s;
    transition[0][0] = 1.0F;
    transition[0][1] = dt_s;
    transition[0][2] = -0.5F * dt_s * dt_s;
    transition[1][1] = 1.0F;
    transition[1][2] = -dt_s;
    transition[2][2] = 1.0F;
    for (row = 0U; row < 3U; row++)
    {
        for (column = 0U; column < 3U; column++)
        {
            for (index = 0U; index < 3U; index++)
            {
                temporary[row][column] += transition[row][index] *
                    p_estimator->vertical_covariance[index][column];
            }
        }
    }
    for (row = 0U; row < 3U; row++)
    {
        for (column = 0U; column < 3U; column++)
        {
            for (index = 0U; index < 3U; index++)
            {
                predicted[row][column] += temporary[row][index] *
                    transition[column][index];
            }
        }
    }
    predicted[1][1] +=
        p_estimator->config.vertical_accel_noise_mps2 *
        p_estimator->config.vertical_accel_noise_mps2 * dt_s * dt_s;
    predicted[2][2] +=
        p_estimator->config.vertical_bias_noise_mps3 *
        p_estimator->config.vertical_bias_noise_mps3 * dt_s;
    (void)memcpy(p_estimator->vertical_covariance, predicted,
        sizeof(predicted));
}

static bool estimator_fuse_depth(
    auv_state_estimator_t * const p_estimator,
    const float depth_m)
{
    const float measurement_variance =
        p_estimator->config.depth_noise_m *
        p_estimator->config.depth_noise_m;
    const float innovation = depth_m - p_estimator->vertical_depth_m;
    const float variance = p_estimator->vertical_covariance[0][0] +
        measurement_variance;
    float gain[3] = {0};
    float first_row[3] = {0};
    uint32_t row = 0U;
    uint32_t column = 0U;

    if ((0.0F >= variance) ||
        (estimator_abs(innovation) >
         p_estimator->config.depth_gate_sigma * sqrtf(variance)))
    {
        return false;
    }
    for (row = 0U; row < 3U; row++)
    {
        gain[row] = p_estimator->vertical_covariance[row][0] / variance;
        first_row[row] = p_estimator->vertical_covariance[0][row];
    }
    p_estimator->vertical_depth_m += gain[0] * innovation;
    p_estimator->vertical_velocity_mps += gain[1] * innovation;
    p_estimator->vertical_bias_mps2 += gain[2] * innovation;
    for (row = 0U; row < 3U; row++)
    {
        for (column = 0U; column < 3U; column++)
        {
            p_estimator->vertical_covariance[row][column] -=
                gain[row] * first_row[column];
        }
    }
    return true;
}

static void estimator_write_output(
    const auv_state_estimator_t * const p_estimator,
    const auv_estimator_vector3_t * const p_filtered_acceleration,
    const auv_estimator_vector3_t * const p_filtered_gyro_dps,
    auv_state_estimator_output_t * const p_output)
{
    const auv_estimator_quaternion_t *p_q = &p_estimator->quaternion;
    auv_estimator_vector3_t acceleration_ned = {0};
    const float sin_pitch = 2.0F *
        ((p_q->qw * p_q->qy) - (p_q->qz * p_q->qx));

    p_output->filtered_acceleration_body_mps2 = *p_filtered_acceleration;
    p_output->filtered_angular_rate_body_dps = *p_filtered_gyro_dps;
    p_output->quaternion_body_to_ned = *p_q;
    p_output->gyro_bias_body_dps.x =
        p_estimator->gyro_bias_radps.x * AUV_ESTIMATOR_RAD_TO_DEG;
    p_output->gyro_bias_body_dps.y =
        p_estimator->gyro_bias_radps.y * AUV_ESTIMATOR_RAD_TO_DEG;
    p_output->gyro_bias_body_dps.z =
        p_estimator->gyro_bias_radps.z * AUV_ESTIMATOR_RAD_TO_DEG;
    p_output->corrected_angular_rate_body_dps.x = p_filtered_gyro_dps->x -
        p_output->gyro_bias_body_dps.x;
    p_output->corrected_angular_rate_body_dps.y = p_filtered_gyro_dps->y -
        p_output->gyro_bias_body_dps.y;
    p_output->corrected_angular_rate_body_dps.z = p_filtered_gyro_dps->z -
        p_output->gyro_bias_body_dps.z;
    acceleration_ned = quaternion_rotate_body_to_ned(
        p_q, p_filtered_acceleration);
    acceleration_ned.z += p_estimator->config.gravity_mps2;
    p_output->linear_acceleration_ned_mps2 = acceleration_ned;
    p_output->roll_deg = atan2f(
        2.0F * ((p_q->qw * p_q->qx) + (p_q->qy * p_q->qz)),
        1.0F - (2.0F * ((p_q->qx * p_q->qx) +
                        (p_q->qy * p_q->qy)))) *
        AUV_ESTIMATOR_RAD_TO_DEG;
    p_output->pitch_deg = asinf(fmaxf(-1.0F, fminf(1.0F, sin_pitch))) *
        AUV_ESTIMATOR_RAD_TO_DEG;
    p_output->yaw_deg = atan2f(
        2.0F * ((p_q->qw * p_q->qz) + (p_q->qx * p_q->qy)),
        1.0F - (2.0F * ((p_q->qy * p_q->qy) +
                        (p_q->qz * p_q->qz)))) *
        AUV_ESTIMATOR_RAD_TO_DEG;
    if (0.0F > p_output->yaw_deg)
    {
        p_output->yaw_deg += 360.0F;
    }
    p_output->depth_m = p_estimator->vertical_depth_m;
    p_output->vertical_velocity_mps =
        p_estimator->vertical_velocity_mps;
    p_output->vertical_accel_bias_mps2 =
        p_estimator->vertical_bias_mps2;
    p_output->vertical_acceleration_mps2 = acceleration_ned.z -
        p_estimator->vertical_bias_mps2;
    p_output->imu_timestamp_ms =
        p_estimator->previous_imu_timestamp_ms;
    p_output->depth_timestamp_ms =
        p_estimator->previous_depth_timestamp_ms;
    p_output->attitude_valid = p_estimator->attitude_initialized;
    p_output->navigation_valid = p_estimator->vertical_initialized;
    if (p_estimator->attitude_initialized)
    {
        p_output->health_flags |= AUV_ESTIMATOR_HEALTH_INITIALIZED;
    }
}

void auv_state_estimator_get_default_config(
    auv_state_estimator_config_t * const p_config)
{
    if (NULL == p_config)
    {
        return;
    }
    p_config->gravity_mps2 = AUV_ESTIMATOR_GRAVITY_MPS2;
    p_config->imu_rate_hz = AUV_ESTIMATOR_IMU_RATE_HZ;
    p_config->gyro_filter_hz = AUV_ESTIMATOR_GYRO_FILTER_HZ;
    p_config->accel_filter_hz = AUV_ESTIMATOR_ACCEL_FILTER_HZ;
    p_config->gyro_noise_radps = AUV_ESTIMATOR_GYRO_NOISE_RADPS;
    p_config->gyro_bias_noise_radps2 =
        AUV_ESTIMATOR_GYRO_BIAS_NOISE_RADPS2;
    p_config->accel_direction_noise =
        AUV_ESTIMATOR_ACCEL_DIRECTION_NOISE;
    p_config->mag_direction_noise = AUV_ESTIMATOR_MAG_DIRECTION_NOISE;
    p_config->accel_gate_mps2 = AUV_ESTIMATOR_ACCEL_GATE_MPS2;
    p_config->direction_gate_rad = AUV_ESTIMATOR_DIRECTION_GATE_RAD;
    p_config->mag_norm_min_ratio = AUV_ESTIMATOR_MAG_NORM_MIN_RATIO;
    p_config->mag_norm_max_ratio = AUV_ESTIMATOR_MAG_NORM_MAX_RATIO;
    p_config->max_dt_s = AUV_ESTIMATOR_MAX_DT_S;
    p_config->depth_noise_m = AUV_ESTIMATOR_DEPTH_NOISE_M;
    p_config->vertical_accel_noise_mps2 =
        AUV_ESTIMATOR_VERTICAL_ACCEL_NOISE_MPS2;
    p_config->vertical_bias_noise_mps3 =
        AUV_ESTIMATOR_VERTICAL_BIAS_NOISE_MPS3;
    p_config->depth_gate_sigma = AUV_ESTIMATOR_DEPTH_GATE_SIGMA;
    p_config->initial_samples = AUV_ESTIMATOR_INITIAL_SAMPLES;
    p_config->mag_recovery_samples = AUV_ESTIMATOR_MAG_RECOVERY_SAMPLES;
}

bool auv_state_estimator_init(
    auv_state_estimator_t * const p_estimator,
    const auv_state_estimator_config_t * const p_config)
{
    uint32_t index = 0U;

    if ((NULL == p_estimator) || (NULL == p_config) ||
        (0.0F >= p_config->gravity_mps2) ||
        (0.0F >= p_config->imu_rate_hz) ||
        (0.0F >= p_config->gyro_filter_hz) ||
        (0.0F >= p_config->accel_filter_hz) ||
        (0U == p_config->initial_samples))
    {
        return false;
    }
    (void)memset(p_estimator, 0, sizeof(*p_estimator));
    p_estimator->config = *p_config;
    {
        gyro_kalman_filter_config_t gyro_kalman_config = {0};

        gyro_kalman_filter_get_default_config(&gyro_kalman_config);
        if (!gyro_kalman_filter_init(
                &p_estimator->gyro_kalman_filter,
                &gyro_kalman_config))
        {
            return false;
        }
    }
    p_estimator->quaternion.qw = 1.0F;
    for (index = 0U; index < 3U; index++)
    {
        low_pass_init(&p_estimator->accel_filter[index],
            p_config->imu_rate_hz, p_config->accel_filter_hz);
        p_estimator->attitude_covariance[index][index] = 0.01F;
        p_estimator->attitude_covariance[index + 3U][index + 3U] =
            0.001F;
        p_estimator->vertical_covariance[index][index] = 1.0F;
    }
    p_estimator->initialized = true;
    return true;
}

void auv_state_estimator_reset(auv_state_estimator_t * const p_estimator)
{
    auv_state_estimator_config_t config = {0};

    if (NULL == p_estimator)
    {
        return;
    }
    config = p_estimator->config;
    (void)auv_state_estimator_init(p_estimator, &config);
}

bool auv_state_estimator_update(
    auv_state_estimator_t * const p_estimator,
    const auv_state_estimator_input_t * const p_input,
    auv_state_estimator_output_t * const p_output)
{
    auv_estimator_vector3_t filtered_acceleration = {0};
    auv_estimator_vector3_t filtered_gyro_dps = {0};
    auv_estimator_vector3_t filtered_gyro_radps = {0};
    const auv_estimator_vector3_t gravity_reference = {0.0F, 0.0F, -1.0F};
    float dt_s = 0.0F;
    bool accel_fused = false;
    bool mag_fused = false;

    if ((NULL == p_estimator) || !p_estimator->initialized ||
        (NULL == p_input) || (NULL == p_output))
    {
        return false;
    }
    (void)memset(p_output, 0, sizeof(*p_output));
    if (!p_input->imu_valid)
    {
        return false;
    }
    if ((0U != p_estimator->previous_imu_timestamp_ms) &&
        (p_estimator->previous_imu_timestamp_ms ==
         p_input->imu_timestamp_ms))
    {
        estimator_write_output(p_estimator,
            &p_estimator->filtered_acceleration_body_mps2,
            &p_estimator->filtered_angular_rate_body_dps,
            p_output);
        return true;
    }
    if (0U != p_estimator->previous_imu_timestamp_ms)
    {
        dt_s = (float)(p_input->imu_timestamp_ms -
            p_estimator->previous_imu_timestamp_ms) * 0.001F;
        if ((0.0F >= dt_s) || (p_estimator->config.max_dt_s < dt_s))
        {
            auv_state_estimator_reset(p_estimator);
            return false;
        }
    }
    else
    {
        dt_s = 1.0F / p_estimator->config.imu_rate_hz;
    }
    p_estimator->previous_imu_timestamp_ms = p_input->imu_timestamp_ms;
    filtered_acceleration.x = low_pass_apply(
        &p_estimator->accel_filter[0], p_input->acceleration_body_mps2.x);
    filtered_acceleration.y = low_pass_apply(
        &p_estimator->accel_filter[1], p_input->acceleration_body_mps2.y);
    filtered_acceleration.z = low_pass_apply(
        &p_estimator->accel_filter[2], p_input->acceleration_body_mps2.z);
#if (0U != GYRO_KALMAN_FILTER_ENABLED)
    if (!gyro_kalman_filter_update(
            &p_estimator->gyro_kalman_filter,
            p_input->angular_rate_body_dps.x,
            p_input->angular_rate_body_dps.y,
            p_input->angular_rate_body_dps.z,
            dt_s,
            &filtered_gyro_dps.x,
            &filtered_gyro_dps.y,
            &filtered_gyro_dps.z))
    {
        return false;
    }
#else
    filtered_gyro_dps = p_input->angular_rate_body_dps;
#endif
    p_estimator->filtered_acceleration_body_mps2 =
        filtered_acceleration;
    p_estimator->filtered_angular_rate_body_dps = filtered_gyro_dps;
    filtered_gyro_radps.x = filtered_gyro_dps.x * AUV_ESTIMATOR_DEG_TO_RAD;
    filtered_gyro_radps.y = filtered_gyro_dps.y * AUV_ESTIMATOR_DEG_TO_RAD;
    filtered_gyro_radps.z = filtered_gyro_dps.z * AUV_ESTIMATOR_DEG_TO_RAD;

    if (!p_estimator->attitude_initialized)
    {
        const float acceleration_error = estimator_abs(
            vector_norm(&filtered_acceleration) -
            p_estimator->config.gravity_mps2);

        if ((p_estimator->config.accel_gate_mps2 >= acceleration_error) &&
            (AUV_ESTIMATOR_INITIAL_GYRO_DPS >=
             vector_norm(&filtered_gyro_dps)) &&
            (AUV_ESTIMATOR_MIN_VECTOR_NORM <
             vector_norm(&p_input->magnetic_field_body)))
        {
            p_estimator->initial_acceleration_sum.x +=
                filtered_acceleration.x;
            p_estimator->initial_acceleration_sum.y +=
                filtered_acceleration.y;
            p_estimator->initial_acceleration_sum.z +=
                filtered_acceleration.z;
            p_estimator->initial_magnetic_sum.x +=
                p_input->magnetic_field_body.x;
            p_estimator->initial_magnetic_sum.y +=
                p_input->magnetic_field_body.y;
            p_estimator->initial_magnetic_sum.z +=
                p_input->magnetic_field_body.z;
            p_estimator->initial_sample_count++;
            if (p_estimator->config.initial_samples <=
                p_estimator->initial_sample_count)
            {
                estimator_initialize_attitude(p_estimator);
            }
        }
        else
        {
            p_estimator->initial_sample_count = 0U;
            (void)memset(&p_estimator->initial_acceleration_sum, 0,
                sizeof(p_estimator->initial_acceleration_sum));
            (void)memset(&p_estimator->initial_magnetic_sum, 0,
                sizeof(p_estimator->initial_magnetic_sum));
        }
        estimator_write_output(p_estimator, &filtered_acceleration,
            &filtered_gyro_dps, p_output);
        return true;
    }

    estimator_predict_attitude(p_estimator, &filtered_gyro_radps, dt_s);
    if (p_estimator->config.accel_gate_mps2 >= estimator_abs(
            vector_norm(&filtered_acceleration) -
            p_estimator->config.gravity_mps2))
    {
        accel_fused = estimator_fuse_direction(p_estimator,
            &filtered_acceleration, &gravity_reference,
            p_estimator->config.accel_direction_noise);
    }
    {
        const float magnetic_norm = vector_norm(
            &p_input->magnetic_field_body);
        const float minimum_norm = p_estimator->magnetic_norm_reference *
            p_estimator->config.mag_norm_min_ratio;
        const float maximum_norm = p_estimator->magnetic_norm_reference *
            p_estimator->config.mag_norm_max_ratio;
        bool magnetic_candidate = (minimum_norm <= magnetic_norm) &&
            (maximum_norm >= magnetic_norm);

        if (magnetic_candidate)
        {
            if (!p_estimator->mag_healthy)
            {
                p_estimator->mag_recovery_count++;
                if (p_estimator->config.mag_recovery_samples <=
                    p_estimator->mag_recovery_count)
                {
                    p_estimator->mag_healthy = true;
                }
            }
            if (p_estimator->mag_healthy)
            {
                mag_fused = estimator_fuse_direction(p_estimator,
                    &p_input->magnetic_field_body,
                    &p_estimator->magnetic_reference_ned,
                    p_estimator->config.mag_direction_noise);
            }
        }
        if (!magnetic_candidate || (p_estimator->mag_healthy && !mag_fused))
        {
            p_estimator->mag_healthy = false;
            p_estimator->mag_recovery_count = 0U;
        }
    }

    estimator_write_output(p_estimator, &filtered_acceleration,
        &filtered_gyro_dps, p_output);
    if (!p_estimator->vertical_initialized && p_input->depth_valid)
    {
        p_estimator->vertical_depth_m = p_input->depth_m;
        p_estimator->previous_depth_timestamp_ms =
            p_input->depth_timestamp_ms;
        p_estimator->vertical_initialized = true;
    }
    if (p_estimator->vertical_initialized)
    {
        estimator_predict_vertical(p_estimator,
            p_output->linear_acceleration_ned_mps2.z, dt_s);
        if (p_input->depth_valid &&
            (p_estimator->previous_depth_timestamp_ms !=
             p_input->depth_timestamp_ms))
        {
            if (estimator_fuse_depth(p_estimator, p_input->depth_m))
            {
                p_output->health_flags |=
                    AUV_ESTIMATOR_HEALTH_DEPTH_FUSED;
            }
            p_estimator->previous_depth_timestamp_ms =
                p_input->depth_timestamp_ms;
        }
    }
    estimator_write_output(p_estimator, &filtered_acceleration,
        &filtered_gyro_dps, p_output);
    if (accel_fused)
    {
        p_output->health_flags |= AUV_ESTIMATOR_HEALTH_ACCEL_FUSED;
    }
    if (mag_fused)
    {
        p_output->health_flags |= AUV_ESTIMATOR_HEALTH_MAG_FUSED;
    }
    else
    {
        p_output->health_flags |= AUV_ESTIMATOR_HEALTH_MAG_REJECTED |
            AUV_ESTIMATOR_HEALTH_YAW_DEGRADED;
    }
    return true;
}
