/******************************************************************************
 * Copyright (C) 2026 Fangzhou Technology, Inc. or its affiliates.
 *
 * All Rights Reserved.
 *
 * @file gyro_kalman_filter_config.h
 *
 * @brief Default tuning for the three-axis gyro Kalman filter.
 *
 *****************************************************************************/

#ifndef GYRO_KALMAN_FILTER_CONFIG_H
#define GYRO_KALMAN_FILTER_CONFIG_H

/* Set to 0 only when performing a hardware filter-bypass comparison. */
#define GYRO_KALMAN_FILTER_ENABLED                 1U

/* Roll and pitch settle near a 10 Hz response at a 200 Hz sample rate. */
#define GYRO_KALMAN_FILTER_RP_PROCESS_NOISE       200.0F
#define GYRO_KALMAN_FILTER_RP_MEASUREMENT_NOISE   25.0F
#define GYRO_KALMAN_FILTER_RP_INITIAL_COVARIANCE   6.75F

/* Yaw is filtered more strongly, near a 5 Hz response at 200 Hz. */
#define GYRO_KALMAN_FILTER_YAW_PROCESS_NOISE      125.0F
#define GYRO_KALMAN_FILTER_YAW_MEASUREMENT_NOISE   25.0F
#define GYRO_KALMAN_FILTER_YAW_INITIAL_COVARIANCE  3.65F

#endif /* GYRO_KALMAN_FILTER_CONFIG_H */
