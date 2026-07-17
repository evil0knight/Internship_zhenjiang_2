/******************************************************************************
 * Copyright (C) 2026 Fangzhou Technology, Inc. or its affiliates.
 *
 * All Rights Reserved.
 *
 * @file bsp_adapter_port_temp_dept.c
 *
 * @author YA
 *
 * @brief Mounts the MS5837 driver to the MCU I2C platform interfaces.
 *
 * @version V1.0
 *
 * @note 1 tab == 4 spaces. Keep each line within 80 columns.
 *
 *****************************************************************************/

//******************************** Includes *********************************//

#include "bsp_adapter_port_temp_dept.h"

#include "i2c.h"
#include "i2c_port.h"

#include <stddef.h>

//******************************** Includes *********************************//

//******************************** Functions ********************************//

static ms5837_driver_status_t temp_dept_i2c_init(
    ms5837_iic_interface_t * const p_i2c_instance);
static ms5837_driver_status_t temp_dept_i2c_deinit(
    ms5837_iic_interface_t * const p_i2c_instance);
static ms5837_driver_status_t temp_dept_i2c_transmit(
    ms5837_iic_interface_t * const p_i2c_instance,
    const uint16_t slave_address,
    const uint8_t * const p_data,
    const uint16_t data_size,
    const uint32_t timeout_ms);
static ms5837_driver_status_t temp_dept_i2c_receive(
    ms5837_iic_interface_t * const p_i2c_instance,
    const uint16_t slave_address,
    uint8_t * const p_data,
    const uint16_t data_size,
    const uint32_t timeout_ms);

//******************************** Functions ********************************//

//******************************** Variables ********************************//

static ms5837_iic_interface_t g_ms5837_i2c_interface =
{
    .p_iic_handle = &hi2c1,
    .p_iic_mutex_handle = NULL,
    .pf_iic_init = temp_dept_i2c_init,
    .pf_iic_deinit = temp_dept_i2c_deinit,
    .pf_iic_master_transmit = temp_dept_i2c_transmit,
    .pf_iic_master_receive = temp_dept_i2c_receive
};

//******************************** Variables ********************************//

//******************************** Functions ********************************//

/**
 * @brief Converts a platform I2C status to an MS5837 driver status.
 * @param[in] status Platform I2C status.
 * @return Converted MS5837 driver status.
 */
static ms5837_driver_status_t temp_dept_convert_i2c_status(
    const core_i2c_status_t status)
{
    switch (status)
    {
        case CORE_I2C_OK:
            return MS5837_DRIVER_OK;

        case CORE_I2C_ERROR_PARAMETERS:
            return MS5837_DRIVER_ERROR_PARAMENTERS;

        case CORE_I2C_ERROR_TIMEOUT:
            return MS5837_DRIVER_ERROR_TIMEOUT;

        case CORE_I2C_ERROR_RESOURCE:
        default:
            return MS5837_DRIVER_ERROR_RESOURCE;
    }
}

/**
 * @brief Checks whether the shared MCU I2C bus is ready.
 * @param[in] p_i2c_instance Pointer to the MS5837 I2C interface.
 * @return MS5837 driver status.
 */
static ms5837_driver_status_t temp_dept_i2c_init(
    ms5837_iic_interface_t * const p_i2c_instance)
{
    if ((NULL == p_i2c_instance) ||
        (NULL == p_i2c_instance->p_iic_handle) ||
        (NULL == p_i2c_instance->p_iic_mutex_handle))
    {
        return MS5837_DRIVER_ERROR_PARAMENTERS;
    }

    return temp_dept_convert_i2c_status(
        core_i2c_init(CORE_I2C_BUS_1));
}

/**
 * @brief Leaves the shared MCU I2C bus available to other devices.
 * @param[in] p_i2c_instance Pointer to the MS5837 I2C interface.
 * @return MS5837 driver status.
 */
static ms5837_driver_status_t temp_dept_i2c_deinit(
    ms5837_iic_interface_t * const p_i2c_instance)
{
    if ((NULL == p_i2c_instance) ||
        (NULL == p_i2c_instance->p_iic_handle) ||
        (NULL == p_i2c_instance->p_iic_mutex_handle))
    {
        return MS5837_DRIVER_ERROR_PARAMENTERS;
    }

    return temp_dept_convert_i2c_status(
        core_i2c_deinit(CORE_I2C_BUS_1));
}

/**
 * @brief Transmits MS5837 data through the MCU I2C platform.
 * @param[in] p_i2c_instance Pointer to the MS5837 I2C interface.
 * @param[in] slave_address Seven-bit I2C slave address.
 * @param[in] p_data Transmitted data.
 * @param[in] data_size Number of bytes to transmit.
 * @param[in] timeout_ms Transfer timeout in milliseconds.
 * @return MS5837 driver status.
 */
static ms5837_driver_status_t temp_dept_i2c_transmit(
    ms5837_iic_interface_t * const p_i2c_instance,
    const uint16_t slave_address,
    const uint8_t * const p_data,
    const uint16_t data_size,
    const uint32_t timeout_ms)
{
    core_i2c_status_t status = CORE_I2C_OK;

    if ((NULL == p_i2c_instance) ||
        (NULL == p_data) ||
        (0U == data_size))
    {
        return MS5837_DRIVER_ERROR_PARAMENTERS;
    }

    status = core_i2c_write(
        CORE_I2C_BUS_1,
        (uint16_t)(slave_address << 1U),
        p_data,
        data_size,
        timeout_ms);

    return temp_dept_convert_i2c_status(status);
}

/**
 * @brief Receives MS5837 data through the MCU I2C platform.
 * @param[in] p_i2c_instance Pointer to the MS5837 I2C interface.
 * @param[in] slave_address Seven-bit I2C slave address.
 * @param[out] p_data Received data buffer.
 * @param[in] data_size Number of bytes to receive.
 * @param[in] timeout_ms Transfer timeout in milliseconds.
 * @return MS5837 driver status.
 */
static ms5837_driver_status_t temp_dept_i2c_receive(
    ms5837_iic_interface_t * const p_i2c_instance,
    const uint16_t slave_address,
    uint8_t * const p_data,
    const uint16_t data_size,
    const uint32_t timeout_ms)
{
    core_i2c_status_t status = CORE_I2C_OK;

    if ((NULL == p_i2c_instance) ||
        (NULL == p_data) ||
        (0U == data_size))
    {
        return MS5837_DRIVER_ERROR_PARAMENTERS;
    }

    status = core_i2c_read(
        CORE_I2C_BUS_1,
        (uint16_t)(slave_address << 1U),
        p_data,
        data_size,
        timeout_ms);

    return temp_dept_convert_i2c_status(status);
}

/**
 * @brief Returns the MS5837 I2C interface mounted by the BSP adapter.
 * @param[in] None.
 * @return Pointer to the mounted MS5837 I2C interface.
 */
ms5837_iic_interface_t *bsp_temp_dept_get_iic_interface(void)
{
    return &g_ms5837_i2c_interface;
}

//******************************** Functions ********************************//
