/******************************************************************************
 * Copyright (C) 2026 Fangzhou Technology, Inc. or its affiliates.
 *
 * All Rights Reserved.
 *
 * @file auv_state_estimator.h
 *
 * @brief Declares the ArduPilot-style AUV state estimator.
 *
 *****************************************************************************/

#ifndef AUV_STATE_ESTIMATOR_H
#define AUV_STATE_ESTIMATOR_H

#include <stdbool.h>
#include <stdint.h>

#include "gyro_kalman_filter.h"

#define AUV_ESTIMATOR_HEALTH_INITIALIZED       (1U << 0)
#define AUV_ESTIMATOR_HEALTH_ACCEL_FUSED       (1U << 1)
#define AUV_ESTIMATOR_HEALTH_MAG_FUSED         (1U << 2)
#define AUV_ESTIMATOR_HEALTH_MAG_REJECTED      (1U << 3)
#define AUV_ESTIMATOR_HEALTH_YAW_DEGRADED      (1U << 4)
#define AUV_ESTIMATOR_HEALTH_DEPTH_FUSED       (1U << 5)

typedef struct
{
    float x;
    float y;
    float z;
} auv_estimator_vector3_t;

typedef struct
{
    float qw;
    float qx;
    float qy;
    float qz;
} auv_estimator_quaternion_t;

typedef struct
{
    float gravity_mps2;
    float imu_rate_hz;
    float gyro_filter_hz;
    float accel_filter_hz;
    float gyro_noise_radps;
    float gyro_bias_noise_radps2;
    float accel_direction_noise;
    float mag_direction_noise;
    float accel_gate_mps2;
    float direction_gate_rad;
    float mag_norm_min_ratio;
    float mag_norm_max_ratio;
    float max_dt_s;
    float depth_noise_m;
    float vertical_accel_noise_mps2;
    float vertical_bias_noise_mps3;
    float depth_gate_sigma;
    uint16_t initial_samples;
    uint16_t mag_recovery_samples;
} auv_state_estimator_config_t;

typedef struct
{
    auv_estimator_vector3_t acceleration_body_mps2;
    auv_estimator_vector3_t angular_rate_body_dps;
    auv_estimator_vector3_t magnetic_field_body;
    float depth_m;
    uint32_t imu_timestamp_ms;
    uint32_t depth_timestamp_ms;
    bool imu_valid;
    bool depth_valid;
} auv_state_estimator_input_t;

typedef struct
{
    auv_estimator_vector3_t filtered_acceleration_body_mps2;
    auv_estimator_vector3_t filtered_angular_rate_body_dps;
    auv_estimator_vector3_t corrected_angular_rate_body_dps;
    auv_estimator_vector3_t gyro_bias_body_dps;
    auv_estimator_vector3_t linear_acceleration_ned_mps2;
    auv_estimator_quaternion_t quaternion_body_to_ned;
    float roll_deg;
    float pitch_deg;
    float yaw_deg;
    float depth_m;
    float vertical_velocity_mps;
    float vertical_acceleration_mps2;
    float vertical_accel_bias_mps2;
    uint32_t imu_timestamp_ms;
    uint32_t depth_timestamp_ms;
    uint32_t health_flags;
    bool attitude_valid;
    bool navigation_valid;
} auv_state_estimator_output_t;

typedef struct
{
    float b0;
    float b1;
    float b2;
    float a1;
    float a2;
    float x1;
    float x2;
    float y1;
    float y2;
    bool initialized;
} auv_estimator_low_pass_2p_t;

typedef struct
{
    auv_state_estimator_config_t config;
    gyro_kalman_filter_t gyro_kalman_filter;
    auv_estimator_low_pass_2p_t accel_filter[3];
    auv_estimator_quaternion_t quaternion;
    auv_estimator_vector3_t gyro_bias_radps;
    auv_estimator_vector3_t magnetic_reference_ned;
    auv_estimator_vector3_t filtered_acceleration_body_mps2;
    auv_estimator_vector3_t filtered_angular_rate_body_dps;
    float attitude_covariance[6][6];
    float vertical_covariance[3][3];
    float vertical_depth_m;
    float vertical_velocity_mps;
    float vertical_bias_mps2;
    float magnetic_norm_reference;
    auv_estimator_vector3_t initial_acceleration_sum;
    auv_estimator_vector3_t initial_magnetic_sum;
    uint32_t previous_imu_timestamp_ms;
    uint32_t previous_depth_timestamp_ms;
    uint16_t initial_sample_count;
    uint16_t mag_recovery_count;
    bool initialized;
    bool attitude_initialized;
    bool vertical_initialized;
    bool mag_healthy;
} auv_state_estimator_t;

void auv_state_estimator_get_default_config(
    auv_state_estimator_config_t *p_config);

bool auv_state_estimator_init(
    auv_state_estimator_t *p_estimator,
    const auv_state_estimator_config_t *p_config);

void auv_state_estimator_reset(auv_state_estimator_t *p_estimator);

bool auv_state_estimator_update(
    auv_state_estimator_t *p_estimator,
    const auv_state_estimator_input_t *p_input,
    auv_state_estimator_output_t *p_output);

#endif /* AUV_STATE_ESTIMATOR_H */
