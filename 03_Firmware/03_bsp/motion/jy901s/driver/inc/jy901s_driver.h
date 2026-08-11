/******************************************************************************
 * Copyright (C) 2026 Fangzhou Technology, Inc. or its affiliates.
 *
 * All Rights Reserved.
 *
 * @file jy901s_driver.h
 *
 * @brief Declares the project-facing JY901S driver.
 *
 *****************************************************************************/

#ifndef JY901S_DRIVER_H
#define JY901S_DRIVER_H

#include "wit_c_sdk.h"

#include <stdbool.h>
#include <stdint.h>

typedef enum
{
    JY901S_DRIVER_OK = 0,
    JY901S_DRIVER_ERROR_PARAMETERS,
    JY901S_DRIVER_ERROR_RESOURCE,
    JY901S_DRIVER_ERROR_TIMEOUT,
    JY901S_DRIVER_RESERVED = 0x7FFFFFFF
} jy901s_driver_status_t;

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
    float roll;
    float pitch;
    float yaw;
    float raw_gyro_x;
    float raw_gyro_y;
    float raw_gyro_z;
} jy901s_sample_t;

typedef struct
{
    WitI2cWrite pf_i2c_write;
    WitI2cRead pf_i2c_read;
    DelaymsCb pf_delay_ms;
} jy901s_driver_interface_t;

typedef struct
{
    jy901s_driver_interface_t *p_interface;
    bool initialized;
} jy901s_driver_t;

jy901s_driver_status_t jy901s_driver_init(
    jy901s_driver_t *p_driver,
    jy901s_driver_interface_t *p_interface);

void jy901s_driver_deinit(jy901s_driver_t *p_driver);

jy901s_driver_status_t jy901s_driver_read_sample(
    jy901s_driver_t *p_driver,
    jy901s_sample_t *p_sample);

#endif
