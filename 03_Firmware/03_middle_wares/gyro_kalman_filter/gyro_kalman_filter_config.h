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

/* Roll and pitch — ~5 Hz response at 200 Hz (取原值与激进值中间).
 * v1 原值: PROCESS=200,  MEASUREMENT=25,  INIT_COV=6.75  (~10Hz)
 * v2 激进: PROCESS=20,   MEASUREMENT=200, INIT_COV=2.0   (~1Hz, 太钝)
 * v3 折中: PROCESS=110,  MEASUREMENT=112, INIT_COV=4.4   (~5Hz) */
#define GYRO_KALMAN_FILTER_RP_PROCESS_NOISE       110.0F
#define GYRO_KALMAN_FILTER_RP_MEASUREMENT_NOISE   112.0F
#define GYRO_KALMAN_FILTER_RP_INITIAL_COVARIANCE    4.4F

/* Yaw — ~2.5 Hz response at 200 Hz (取原值与激进值中间).
 * v1 原值: PROCESS=125,  MEASUREMENT=25,  INIT_COV=3.65  (~5Hz,太抖)
 * v2 激进: PROCESS=12,   MEASUREMENT=200, INIT_COV=1.5   (~0.5Hz, 太钝)
 * v3 折中: PROCESS=68,   MEASUREMENT=112, INIT_COV=2.6   (~2.5Hz) */
#define GYRO_KALMAN_FILTER_YAW_PROCESS_NOISE       68.0F
#define GYRO_KALMAN_FILTER_YAW_MEASUREMENT_NOISE  112.0F
#define GYRO_KALMAN_FILTER_YAW_INITIAL_COVARIANCE   2.6F

#endif /* GYRO_KALMAN_FILTER_CONFIG_H */
