/******************************************************************************
 * Copyright (C) 2026 Fangzhou Technology, Inc. or its affiliates.
 *
 * All Rights Reserved.
 *
 * @file user_init.h
 *
 * @author YA
 *
 * @brief Declares application resource initialization.
 *
 * @version V1.0
 *
 * @note 1 tab == 4 spaces. Keep each line within 80 columns.
 *
 *****************************************************************************/

#ifndef USER_INIT_H
#define USER_INIT_H

//******************************** Includes *********************************//

#include <stdbool.h>
#include <stdint.h>

//******************************** Includes *********************************//

//******************************** Typedef **********************************//

typedef struct
{
    int32_t temperature;
    int32_t depth;
    uint32_t timestamp_ms;
    bool valid;
} temp_depth_state_t;

typedef struct
{
    float acc_x;
    float acc_y;
    float acc_z;
    float gyro_x;
    float gyro_y;
    float gyro_z;
    float mag_x;
    float mag_y;
    float mag_z;
    float raw_gyro_x;
    float raw_gyro_y;
    float raw_gyro_z;
    float roll;
    float pitch;
    float yaw;
    uint32_t timestamp_ms;
    bool valid;
} imu_state_t;

typedef struct
{
    float acc_x;
    float acc_y;
    float acc_z;
    float gyro_x;
    float gyro_y;
    float gyro_z;
} ins_state_t;

typedef struct
{
    float qw;
    float qx;
    float qy;
    float qz;
    float roll;
    float pitch;
    float yaw;
    float body_rate_x;
    float body_rate_y;
    float body_rate_z;
    float gyro_bias_x;
    float gyro_bias_y;
    float gyro_bias_z;
    float linear_accel_north;
    float linear_accel_east;
    float linear_accel_down;
    uint32_t health_flags;
    uint32_t timestamp_ms;
    bool valid;
} ahrs_state_t;

typedef struct
{
    float depth;
    float vertical_velocity;
    float vertical_acceleration;
    float vertical_acceleration_bias;
    uint32_t timestamp_ms;
    bool valid;
} navigation_state_t;

typedef struct
{
    temp_depth_state_t temp_depth;
    imu_state_t imu;
    ins_state_t ins;
    ahrs_state_t ahrs;
    navigation_state_t navigation;
} auv_state_t;

//******************************** Typedef **********************************//

//******************************** Declaring ********************************//

extern auv_state_t g_auv_state;

/**
 * @brief Creates the application resource initialization task.
 * @param[in] None.
 * @return None.
 */
void UserAppTask_Init(void);

//******************************** Declaring ********************************//

#endif
