/******************************************************************************
 * Copyright (C) 2026 Fangzhou Technology, Inc. or its affiliates.
 *
 * All Rights Reserved.
 *
 * @file i2c_port.c
 *
 * @author YA
 *
 * @brief Provides the MCU hardware I2C platform implementation.
 *
 * @version V1.0
 *
 * @note 1 tab == 4 spaces. Keep each line within 80 columns.
 *
 *****************************************************************************/

//******************************** Includes *********************************//

#include "i2c_port.h"

#include "cmsis_os2.h"
#include "i2c.h"

#include <stddef.h>

//******************************** Includes *********************************//

//******************************** Variables ********************************//

typedef struct
{
    I2C_HandleTypeDef *p_i2c_handle;
    void *p_mutex_handle;
} core_i2c_port_t;

static core_i2c_port_t g_i2c_port[CORE_I2C_BUS_MAX] =
{
    [CORE_I2C_BUS_1] =
    {
        .p_i2c_handle = &hi2c1,
        .p_mutex_handle = NULL
    }
};

//******************************** Variables ********************************//

//******************************** Functions ********************************//

/**
 * @brief Converts milliseconds to CMSIS-RTOS kernel ticks.
 * @param[in] timeout_ms Timeout in milliseconds.
 * @return Timeout in kernel ticks.
 */
static uint32_t core_i2c_timeout_to_ticks(const uint32_t timeout_ms)
{
    uint32_t tick_frequency = osKernelGetTickFreq();
    uint64_t timeout_ticks = 0U;

    if (osWaitForever == timeout_ms)
    {
        return osWaitForever;
    }

    if (0U == tick_frequency)
    {
        return timeout_ms;
    }

    timeout_ticks = ((uint64_t)timeout_ms * tick_frequency + 999U) /
        1000U;
    return (UINT32_MAX < timeout_ticks)
        ? UINT32_MAX
        : (uint32_t)timeout_ticks;
}

/**
 * @brief Takes the mutex registered for one hardware I2C bus.
 * @param[in] bus Target I2C bus.
 * @param[in] timeout_ms Mutex timeout in milliseconds.
 * @return Platform I2C status.
 */
static core_i2c_status_t core_i2c_take_mutex(
    const core_i2c_bus_t bus,
    const uint32_t timeout_ms)
{
    osMutexId_t mutex_handle = NULL;

    if ((CORE_I2C_BUS_MAX <= bus) ||
        (NULL == g_i2c_port[bus].p_mutex_handle))
    {
        return CORE_I2C_ERROR_PARAMETERS;
    }

    mutex_handle = (osMutexId_t)g_i2c_port[bus].p_mutex_handle;
    if (osOK != osMutexAcquire(
        mutex_handle,
        core_i2c_timeout_to_ticks(timeout_ms)))
    {
        return CORE_I2C_ERROR_TIMEOUT;
    }

    return CORE_I2C_OK;
}

/**
 * @brief Gives the mutex registered for one hardware I2C bus.
 * @param[in] bus Target I2C bus.
 * @return Platform I2C status.
 */
static core_i2c_status_t core_i2c_give_mutex(
    const core_i2c_bus_t bus)
{
    osMutexId_t mutex_handle = NULL;

    if ((CORE_I2C_BUS_MAX <= bus) ||
        (NULL == g_i2c_port[bus].p_mutex_handle))
    {
        return CORE_I2C_ERROR_PARAMETERS;
    }

    mutex_handle = (osMutexId_t)g_i2c_port[bus].p_mutex_handle;
    return (osOK == osMutexRelease(mutex_handle))
        ? CORE_I2C_OK
        : CORE_I2C_ERROR_RESOURCE;
}

/**
 * @brief Converts an STM32 HAL status to a platform I2C status.
 * @param[in] hal_status STM32 HAL status.
 * @return Platform I2C status.
 */
static core_i2c_status_t core_i2c_convert_hal_status(
    const HAL_StatusTypeDef hal_status)
{
    if (HAL_OK == hal_status)
    {
        return CORE_I2C_OK;
    }

    return (HAL_TIMEOUT == hal_status)
        ? CORE_I2C_ERROR_TIMEOUT
        : CORE_I2C_ERROR_RESOURCE;
}

/**
 * @brief Registers the mutex used to protect one hardware I2C bus.
 * @param[in] bus Target I2C bus.
 * @param[in] p_mutex_handle Pointer to the OS mutex handle.
 * @return None.
 */
void core_i2c_register_mutex(
    const core_i2c_bus_t bus,
    void * const p_mutex_handle)
{
    if (CORE_I2C_BUS_MAX > bus)
    {
        g_i2c_port[bus].p_mutex_handle = p_mutex_handle;
    }
}

/**
 * @brief Checks whether one hardware I2C bus is ready.
 * @param[in] bus Target I2C bus.
 * @return Platform I2C status.
 */
core_i2c_status_t core_i2c_init(const core_i2c_bus_t bus)
{
    if ((CORE_I2C_BUS_MAX <= bus) ||
        (NULL == g_i2c_port[bus].p_i2c_handle) ||
        (NULL == g_i2c_port[bus].p_mutex_handle))
    {
        return CORE_I2C_ERROR_PARAMETERS;
    }

    return CORE_I2C_OK;
}

/**
 * @brief Leaves one shared hardware I2C bus available to other devices.
 * @param[in] bus Target I2C bus.
 * @return Platform I2C status.
 */
core_i2c_status_t core_i2c_deinit(const core_i2c_bus_t bus)
{
    return core_i2c_init(bus);
}

/**
 * @brief Writes raw data through one mutex-protected hardware I2C bus.
 * @param[in] bus Target I2C bus.
 * @param[in] device_address HAL-formatted device address.
 * @param[in] p_data Transmitted data.
 * @param[in] data_size Number of bytes to transmit.
 * @param[in] timeout_ms Mutex and HAL timeout in milliseconds.
 * @return Platform I2C status.
 */
core_i2c_status_t core_i2c_write(
    const core_i2c_bus_t bus,
    const uint16_t device_address,
    const uint8_t * const p_data,
    const uint16_t data_size,
    const uint32_t timeout_ms)
{
    HAL_StatusTypeDef hal_status = HAL_ERROR;
    core_i2c_status_t status = CORE_I2C_OK;

    if ((CORE_I2C_BUS_MAX <= bus) ||
        (NULL == g_i2c_port[bus].p_i2c_handle) ||
        (NULL == p_data) ||
        (0U == data_size))
    {
        return CORE_I2C_ERROR_PARAMETERS;
    }

    status = core_i2c_take_mutex(bus, timeout_ms);
    if (CORE_I2C_OK != status)
    {
        return status;
    }

    hal_status = HAL_I2C_Master_Transmit(
        g_i2c_port[bus].p_i2c_handle,
        device_address,
        (uint8_t *)p_data,
        data_size,
        timeout_ms);

    status = core_i2c_give_mutex(bus);
    if (CORE_I2C_OK != status)
    {
        return status;
    }

    return core_i2c_convert_hal_status(hal_status);
}

/**
 * @brief Reads raw data through one mutex-protected hardware I2C bus.
 * @param[in] bus Target I2C bus.
 * @param[in] device_address HAL-formatted device address.
 * @param[out] p_data Received data buffer.
 * @param[in] data_size Number of bytes to receive.
 * @param[in] timeout_ms Mutex and HAL timeout in milliseconds.
 * @return Platform I2C status.
 */
core_i2c_status_t core_i2c_read(
    const core_i2c_bus_t bus,
    const uint16_t device_address,
    uint8_t * const p_data,
    const uint16_t data_size,
    const uint32_t timeout_ms)
{
    HAL_StatusTypeDef hal_status = HAL_ERROR;
    core_i2c_status_t status = CORE_I2C_OK;

    if ((CORE_I2C_BUS_MAX <= bus) ||
        (NULL == g_i2c_port[bus].p_i2c_handle) ||
        (NULL == p_data) ||
        (0U == data_size))
    {
        return CORE_I2C_ERROR_PARAMETERS;
    }

    status = core_i2c_take_mutex(bus, timeout_ms);
    if (CORE_I2C_OK != status)
    {
        return status;
    }

    hal_status = HAL_I2C_Master_Receive(
        g_i2c_port[bus].p_i2c_handle,
        device_address,
        p_data,
        data_size,
        timeout_ms);

    status = core_i2c_give_mutex(bus);
    if (CORE_I2C_OK != status)
    {
        return status;
    }

    return core_i2c_convert_hal_status(hal_status);
}

//******************************** Functions ********************************//
