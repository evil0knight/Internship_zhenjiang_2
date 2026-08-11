/******************************************************************************
 * Copyright (C) 2026 Fangzhou Technology, Inc. or its affiliates.
 *
 * All Rights Reserved.
 *
 * @file auv_state_estimator_config.h
 *
 * @brief Default tuning for the AUV inertial and vertical estimator.
 *
 *****************************************************************************/

#ifndef AUV_STATE_ESTIMATOR_CONFIG_H
#define AUV_STATE_ESTIMATOR_CONFIG_H

#define AUV_ESTIMATOR_GRAVITY_MPS2                 9.80665F
#define AUV_ESTIMATOR_IMU_RATE_HZ                200.0F
#define AUV_ESTIMATOR_GYRO_FILTER_HZ              20.0F
#define AUV_ESTIMATOR_ACCEL_FILTER_HZ             20.0F
#define AUV_ESTIMATOR_GYRO_NOISE_RADPS             0.025F
#define AUV_ESTIMATOR_GYRO_BIAS_NOISE_RADPS2       0.002F
#define AUV_ESTIMATOR_ACCEL_DIRECTION_NOISE        0.035F
#define AUV_ESTIMATOR_MAG_DIRECTION_NOISE          0.060F
#define AUV_ESTIMATOR_ACCEL_GATE_MPS2              1.5F
#define AUV_ESTIMATOR_DIRECTION_GATE_RAD            0.45F
#define AUV_ESTIMATOR_MAG_NORM_MIN_RATIO            0.65F
#define AUV_ESTIMATOR_MAG_NORM_MAX_RATIO            1.35F
#define AUV_ESTIMATOR_INITIAL_SAMPLES              100U
#define AUV_ESTIMATOR_MAG_RECOVERY_SAMPLES          20U
#define AUV_ESTIMATOR_MAX_DT_S                       0.1F
#define AUV_ESTIMATOR_DEPTH_NOISE_M                  0.03F
#define AUV_ESTIMATOR_VERTICAL_ACCEL_NOISE_MPS2      0.2F
#define AUV_ESTIMATOR_VERTICAL_BIAS_NOISE_MPS3       0.01F
#define AUV_ESTIMATOR_DEPTH_GATE_SIGMA               5.0F

#endif /* AUV_STATE_ESTIMATOR_CONFIG_H */
