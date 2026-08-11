/******************************************************************************
 * Copyright (C) 2026 Fangzhou Technology, Inc. or its affiliates.
 *
 * All Rights Reserved.
 *
 * @file jy901s_driver.c
 *
 * @brief Wraps the WIT SDK with typed JY901S samples.
 *
 *****************************************************************************/

#include "jy901s_driver.h"

#include "jy901s_config.h"

#include <stddef.h>

#define JY901S_RAW_FULL_SCALE              32768.0f
#define JY901S_ACC_RANGE_G                 16.0f
#define JY901S_GRAVITY_M_S2                9.80665f
#define JY901S_GYRO_RANGE_DPS              2000.0f
#define JY901S_ANGLE_RANGE_DEG             180.0f

static volatile bool g_register_update_complete = false;
static uint32_t g_expected_register = 0U;
static uint32_t g_expected_register_count = 0U;

/**
 * @brief Marks an expected WIT register update as complete.
 *
 * @param[in] register_address : First register updated by the WIT SDK.
 * @param[in] register_count   : Number of updated registers.
 *
 * @return None.
 *
 */
static void jy901s_register_update(
    const uint32_t register_address,
    const uint32_t register_count)
{
    uint32_t update_end = register_address + register_count;
    uint32_t expected_end = g_expected_register +
        g_expected_register_count;

    if ((register_address <= g_expected_register) &&
        (update_end >= expected_end))
    {
        g_register_update_complete = true;
    }
}

/**
 * @brief Requests registers and verifies that the SDK callback ran.
 *
 * @param[in] register_address : First JY901S register to read.
 * @param[in] register_count   : Number of consecutive registers.
 *
 * @return jy901s_driver_status_t : Status of the register read.
 *
 */
static jy901s_driver_status_t jy901s_read_registers(
    const uint32_t register_address,
    const uint32_t register_count)
{
    g_expected_register = register_address;
    g_expected_register_count = register_count;
    g_register_update_complete = false;

    if (WIT_HAL_OK != WitReadReg(register_address, register_count))
    {
        return JY901S_DRIVER_ERROR_RESOURCE;
    }

    return g_register_update_complete
        ? JY901S_DRIVER_OK
        : JY901S_DRIVER_ERROR_RESOURCE;
}

/**
 * @brief Initializes the JY901S driver through the injected interfaces.
 *
 * Steps:
 *  1. Validates and stores the injected driver interface.
 *  2. Registers I2C, delay, and data-update callbacks with the WIT SDK.
 *  3. Configures and verifies the requested sensor output rate.
 *
 * @param[in] p_driver    : Pointer to the JY901S driver instance.
 * @param[in] p_interface : Pointer to the injected driver interface.
 *
 * @return jy901s_driver_status_t : Driver initialization status.
 *
 */
jy901s_driver_status_t jy901s_driver_init(
    jy901s_driver_t * const p_driver,
    jy901s_driver_interface_t * const p_interface)
{
    if ((NULL == p_driver) ||
        (NULL == p_interface) ||
        (NULL == p_interface->pf_i2c_write) ||
        (NULL == p_interface->pf_i2c_read) ||
        (NULL == p_interface->pf_delay_ms))
    {
        return JY901S_DRIVER_ERROR_PARAMETERS;
    }

    p_driver->initialized = false;
    p_driver->p_interface = p_interface;

    if ((WIT_HAL_OK != WitInit(
            WIT_PROTOCOL_I2C,
            JY901S_I2C_ADDRESS)) ||
        (WIT_HAL_OK != WitI2cFuncRegister(
            p_interface->pf_i2c_write,
            p_interface->pf_i2c_read)) ||
        (WIT_HAL_OK != WitRegisterCallBack(jy901s_register_update)) ||
        (WIT_HAL_OK != WitDelayMsRegister(p_interface->pf_delay_ms)) ||
        (WIT_HAL_OK != WitSetOutputRate(JY901S_OUTPUT_RATE)))
    {
        WitDeInit();
        return JY901S_DRIVER_ERROR_RESOURCE;
    }

    if ((JY901S_DRIVER_OK != jy901s_read_registers(RRATE, 1U)) ||
        (JY901S_OUTPUT_RATE != sReg[RRATE]))
    {
        WitDeInit();
        return JY901S_DRIVER_ERROR_RESOURCE;
    }

    p_driver->initialized = true;
    return JY901S_DRIVER_OK;
}

/**
 * @brief Deinitializes the WIT SDK and clears the driver instance.
 *
 * @param[in] p_driver : Pointer to the JY901S driver instance.
 *
 * @return None.
 *
 */
void jy901s_driver_deinit(jy901s_driver_t * const p_driver)
{
    WitDeInit();
    if (NULL != p_driver)
    {
        p_driver->initialized = false;
        p_driver->p_interface = NULL;
    }
}

/**
 * @brief Reads and converts one complete JY901S IMU sample.
 *
 * Steps:
 *  1. Reads the configured sensor register block.
 *  2. Converts acceleration and angular-rate values to physical units.
 *  3. Converts the three orientation angles to degrees.
 *
 * @param[in]  p_driver : Pointer to the initialized driver instance.
 * @param[out] p_sample : Destination for the converted IMU sample.
 *
 * @return jy901s_driver_status_t : Status of the sample operation.
 *
 */
jy901s_driver_status_t jy901s_driver_read_sample(
    jy901s_driver_t * const p_driver,
    jy901s_sample_t * const p_sample)
{
    if ((NULL == p_driver) ||
        (NULL == p_sample) ||
        (!p_driver->initialized))
    {
        return JY901S_DRIVER_ERROR_PARAMETERS;
    }

    if (JY901S_DRIVER_OK != jy901s_read_registers(
        AX,
        JY901S_READ_REGISTER_COUNT))
    {
        return JY901S_DRIVER_ERROR_RESOURCE;
    }

    p_sample->acc_x = ((float)sReg[AX] / JY901S_RAW_FULL_SCALE) *
        JY901S_ACC_RANGE_G * JY901S_GRAVITY_M_S2;
    p_sample->acc_y = ((float)sReg[AY] / JY901S_RAW_FULL_SCALE) *
        JY901S_ACC_RANGE_G * JY901S_GRAVITY_M_S2;
    p_sample->acc_z = ((float)sReg[AZ] / JY901S_RAW_FULL_SCALE) *
        JY901S_ACC_RANGE_G * JY901S_GRAVITY_M_S2;

    p_sample->gyro_x = ((float)sReg[GX] / JY901S_RAW_FULL_SCALE) *
        JY901S_GYRO_RANGE_DPS;
    p_sample->gyro_y = ((float)sReg[GY] / JY901S_RAW_FULL_SCALE) *
        JY901S_GYRO_RANGE_DPS;
    p_sample->gyro_z = ((float)sReg[GZ] / JY901S_RAW_FULL_SCALE) *
        JY901S_GYRO_RANGE_DPS;

    /* The WIT register interface reports calibrated magnetic counts. */
    p_sample->mag_x = (float)sReg[HX];
    p_sample->mag_y = (float)sReg[HY];
    p_sample->mag_z = (float)sReg[HZ];

    p_sample->roll = ((float)sReg[Roll] / JY901S_RAW_FULL_SCALE) *
        JY901S_ANGLE_RANGE_DEG;
    p_sample->pitch = ((float)sReg[Pitch] / JY901S_RAW_FULL_SCALE) *
        JY901S_ANGLE_RANGE_DEG;
    p_sample->yaw = ((float)sReg[Yaw] / JY901S_RAW_FULL_SCALE) *
        JY901S_ANGLE_RANGE_DEG;

    return JY901S_DRIVER_OK;
}
