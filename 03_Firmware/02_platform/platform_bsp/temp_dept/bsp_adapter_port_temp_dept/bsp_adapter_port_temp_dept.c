/******************************************************************************
 * Copyright (C) 2026 Fangzhou Technology, Inc. or its affiliates.
 *
 * All Rights Reserved.
 *
 * @file bsp_adapter_port_temp_dept.c
 *
 * @brief Mounts the MS5837 driver to MCU platform interfaces.
 *
 *****************************************************************************/

#include "bsp_adapter_port_temp_dept.h"

#include "FreeRTOS.h"
#include "cmsis_os2.h"
#include "i2c.h"
#include "i2c_port.h"
#include "task.h"

#include <stddef.h>

static ms5837_driver_status_t temp_dept_i2c_init(
    ms5837_iic_interface_t * const p_i2c_instance);
static ms5837_driver_status_t temp_dept_i2c_deinit(
    ms5837_iic_interface_t * const p_i2c_instance);
static ms5837_driver_status_t temp_dept_i2c_transmit(
    ms5837_iic_interface_t * const p_i2c_instance,
    uint16_t slave_address,
    const uint8_t * const p_data,
    uint16_t data_size,
    uint32_t timeout_ms);
static ms5837_driver_status_t temp_dept_i2c_receive(
    ms5837_iic_interface_t * const p_i2c_instance,
    uint16_t slave_address,
    uint8_t * const p_data,
    uint16_t data_size,
    uint32_t timeout_ms);
static uint32_t temp_dept_get_tick_count(
    void * const p_timebase_handle);
#ifdef OS
static void temp_dept_rtos_yield(uint32_t delay_ms);
#endif

static ms5837_timebase_driver_t g_ms5837_timebase_interface =
{
    .pf_get_tick_count = temp_dept_get_tick_count
#ifdef OS
    , .pf_rtos_yield = temp_dept_rtos_yield
#endif
};

static ms5837_iic_interface_t g_ms5837_i2c_interface =
{
    .p_iic_handle = &hi2c1,
    .pf_iic_init = temp_dept_i2c_init,
    .pf_iic_deinit = temp_dept_i2c_deinit,
    .pf_iic_master_transmit = temp_dept_i2c_transmit,
    .pf_iic_master_receive = temp_dept_i2c_receive
};

temp_dept_handler_all_input_arg_t g_temp_dept_handler_input_arg =
{
    .p_timebase_driver_interface = &g_ms5837_timebase_interface,
    .p_iic_driver_interface = &g_ms5837_i2c_interface,
    .pf_data_update = NULL
};

/**
 * @brief Resets the temperature-depth adapter callback registration.
 *
 * @param[in] None.
 *
 * @return None.
 *
 */
void bsp_temp_dept_adapter_init(void)
{
    g_temp_dept_handler_input_arg.pf_data_update = NULL;
}

/**
 * @brief Registers the service callback for temperature-depth samples.
 *
 * @param[in] pf_callback : Sample update callback, or null to unregister.
 *
 * @return None.
 *
 */
void bsp_temp_dept_register_data_callback(
    temp_dept_data_callback_t pf_callback)
{
    g_temp_dept_handler_input_arg.pf_data_update = pf_callback;
}

/**
 * @brief Converts a platform I2C status to an MS5837 driver status.
 *
 * @param[in] status : Status returned by the MCU I2C platform.
 *
 * @return ms5837_driver_status_t : Equivalent MS5837 status.
 *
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
 * @brief Returns the current HAL millisecond tick.
 *
 * @param[in] p_timebase_handle : Unused timebase handle.
 *
 * @return uint32_t : Current tick count in milliseconds.
 *
 */
static uint32_t temp_dept_get_tick_count(
    void * const p_timebase_handle)
{
    (void)p_timebase_handle;
    return osKernelGetTickCount();
}

#ifdef OS
/**
 * @brief Delays the MS5837 driver through FreeRTOS.
 *
 * @param[in] delay_ms : Delay duration in milliseconds.
 *
 * @return None.
 *
 */
static void temp_dept_rtos_yield(const uint32_t delay_ms)
{
    vTaskDelay(pdMS_TO_TICKS(delay_ms));
}
#endif

/**
 * @brief Validates and initializes the shared MS5837 I2C bus.
 *
 * @param[in] p_i2c_instance : Pointer to the injected I2C interface.
 *
 * @return ms5837_driver_status_t : I2C initialization status.
 *
 */
static ms5837_driver_status_t temp_dept_i2c_init(
    ms5837_iic_interface_t * const p_i2c_instance)
{
    if ((NULL == p_i2c_instance) ||
        (NULL == p_i2c_instance->p_iic_handle))
    {
        return MS5837_DRIVER_ERROR_PARAMENTERS;
    }

    return temp_dept_convert_i2c_status(
        core_i2c_init(CORE_I2C_BUS_1));
}

/**
 * @brief Releases the shared MS5837 I2C bus interface.
 *
 * @param[in] p_i2c_instance : Pointer to the injected I2C interface.
 *
 * @return ms5837_driver_status_t : I2C deinitialization status.
 *
 */
static ms5837_driver_status_t temp_dept_i2c_deinit(
    ms5837_iic_interface_t * const p_i2c_instance)
{
    if ((NULL == p_i2c_instance) ||
        (NULL == p_i2c_instance->p_iic_handle))
    {
        return MS5837_DRIVER_ERROR_PARAMENTERS;
    }

    return temp_dept_convert_i2c_status(
        core_i2c_deinit(CORE_I2C_BUS_1));
}

/**
 * @brief Transmits bytes to the MS5837 through platform I2C.
 *
 * @param[in] p_i2c_instance : Pointer to the injected I2C interface.
 * @param[in] slave_address  : Seven-bit MS5837 slave address.
 * @param[in] p_data         : Pointer to transmitted data.
 * @param[in] data_size      : Number of bytes to transmit.
 * @param[in] timeout_ms     : Operation timeout in milliseconds.
 *
 * @return ms5837_driver_status_t : Status of the transmit operation.
 *
 */
static ms5837_driver_status_t temp_dept_i2c_transmit(
    ms5837_iic_interface_t * const p_i2c_instance,
    const uint16_t slave_address,
    const uint8_t * const p_data,
    const uint16_t data_size,
    const uint32_t timeout_ms)
{
    if ((NULL == p_i2c_instance) ||
        (NULL == p_data) ||
        (0U == data_size))
    {
        return MS5837_DRIVER_ERROR_PARAMENTERS;
    }

    return temp_dept_convert_i2c_status(
        core_i2c_write(
            CORE_I2C_BUS_1,
            (uint16_t)(slave_address << 1U),
            p_data,
            data_size,
            timeout_ms));
}

/**
 * @brief Receives bytes from the MS5837 through platform I2C.
 *
 * @param[in]  p_i2c_instance : Pointer to the injected I2C interface.
 * @param[in]  slave_address  : Seven-bit MS5837 slave address.
 * @param[out] p_data         : Destination for received data.
 * @param[in]  data_size      : Number of bytes to receive.
 * @param[in]  timeout_ms     : Operation timeout in milliseconds.
 *
 * @return ms5837_driver_status_t : Status of the receive operation.
 *
 */
static ms5837_driver_status_t temp_dept_i2c_receive(
    ms5837_iic_interface_t * const p_i2c_instance,
    const uint16_t slave_address,
    uint8_t * const p_data,
    const uint16_t data_size,
    const uint32_t timeout_ms)
{
    if ((NULL == p_i2c_instance) ||
        (NULL == p_data) ||
        (0U == data_size))
    {
        return MS5837_DRIVER_ERROR_PARAMENTERS;
    }

    return temp_dept_convert_i2c_status(
        core_i2c_read(
            CORE_I2C_BUS_1,
            (uint16_t)(slave_address << 1U),
            p_data,
            data_size,
            timeout_ms));
}

/**
 * @brief Returns the mounted MS5837 I2C interface.
 *
 * @param[in] None.
 *
 * @return ms5837_iic_interface_t * : Pointer to the I2C interface.
 *
 */
ms5837_iic_interface_t *bsp_temp_dept_get_iic_interface(void)
{
    return &g_ms5837_i2c_interface;
}
