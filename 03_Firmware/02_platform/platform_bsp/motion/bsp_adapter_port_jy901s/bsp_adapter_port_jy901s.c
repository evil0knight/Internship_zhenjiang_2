/******************************************************************************
 * Copyright (C) 2026 Fangzhou Technology, Inc. or its affiliates.
 *
 * All Rights Reserved.
 *
 * @file bsp_adapter_port_jy901s.c
 *
 * @brief Mounts the WIT JY901S SDK to MCU platform interfaces.
 *
 *****************************************************************************/

//******************************** Includes *********************************//

#include "bsp_adapter_port_jy901s.h"

#include "i2c_port.h"
#include "jy901s_config.h"
#include "jy901s_mount_transform.h"

#include "cmsis_os2.h"
#include "stm32f4xx_hal.h"

#include <stddef.h>

//******************************** Includes *********************************//

//******************************** Functions ********************************//

static int32_t jy901s_i2c_write(
    uint8_t device_address,
    uint8_t register_address,
    uint8_t *p_data,
    uint32_t data_size);
static int32_t jy901s_i2c_read(
    uint8_t device_address,
    uint8_t register_address,
    uint8_t *p_data,
    uint32_t data_size);
static void jy901s_delay_ms(uint16_t delay_ms);
static uint32_t jy901s_get_tick_ms(void);
static void jy901s_handler_delay_ms(uint32_t delay_ms);
static void jy901s_delay_until_ms(uint32_t deadline_ms);
static void jy901s_publish_body_sample(
    jy901s_handler_status_t status,
    const jy901s_sample_t *p_sample,
    uint32_t timestamp_ms);

//******************************** Functions ********************************//

//******************************** Variables ********************************//

static jy901s_data_callback_t g_jy901s_data_callback = NULL;

static jy901s_driver_interface_t g_jy901s_driver_interface =
{
    .pf_i2c_write = jy901s_i2c_write,
    .pf_i2c_read = jy901s_i2c_read,
    .pf_delay_ms = jy901s_delay_ms
};

static jy901s_timebase_interface_t g_jy901s_timebase_interface =
{
    .pf_get_tick_ms = jy901s_get_tick_ms,
    .pf_delay_ms = jy901s_handler_delay_ms,
    .pf_delay_until_ms = jy901s_delay_until_ms
};

jy901s_handler_input_arg_t g_jy901s_handler_input_arg =
{
    .p_driver_interface = &g_jy901s_driver_interface,
    .p_timebase_interface = &g_jy901s_timebase_interface,
    .pf_data_update = jy901s_publish_body_sample
};

//******************************** Variables ********************************//

//******************************** Functions ********************************//

/**
 * @brief Resets the JY901S adapter callback registration.
 *
 * @param[in] None.
 *
 * @return None.
 *
 */
void bsp_jy901s_adapter_init(void)
{
    g_jy901s_data_callback = NULL;
    g_jy901s_handler_input_arg.pf_data_update =
        jy901s_publish_body_sample;
}

/**
 * @brief Registers the service callback for decoded JY901S samples.
 *
 * @param[in] pf_callback : Sample update callback, or null to unregister.
 *
 * @return None.
 *
 */
void bsp_jy901s_register_data_callback(
    jy901s_data_callback_t pf_callback)
{
    g_jy901s_data_callback = pf_callback;
}

/**
 * @brief Publish one JY901S sample in the canonical FRD body frame.
 * @param[in] status Handler sample status.
 * @param[in] p_sample Native sensor-frame sample.
 * @param[in] timestamp_ms Sample timestamp in milliseconds.
 */
static void jy901s_publish_body_sample(
    const jy901s_handler_status_t status,
    const jy901s_sample_t * const p_sample,
    const uint32_t timestamp_ms)
{
    jy901s_sample_t body_sample = {0};

    if (NULL == g_jy901s_data_callback)
    {
        return;
    }

    if ((JY901S_HANDLER_OK != status) ||
        !jy901s_mount_transform_sample(p_sample, &body_sample))
    {
        g_jy901s_data_callback(status, NULL, timestamp_ms);
        return;
    }

    g_jy901s_data_callback(status, &body_sample, timestamp_ms);
}

/**
 * @brief Writes JY901S registers through the MCU I2C platform.
 *
 * @param[in] device_address   : HAL-formatted JY901S device address.
 * @param[in] register_address : First register address to write.
 * @param[in] p_data           : Pointer to transmitted register data.
 * @param[in] data_size        : Number of bytes to transmit.
 *
 * @return int32_t : One on success, otherwise zero.
 *
 */
static int32_t jy901s_i2c_write(
    const uint8_t device_address,
    const uint8_t register_address,
    uint8_t * const p_data,
    const uint32_t data_size)
{
    if ((NULL == p_data) || (0U == data_size) ||
        (UINT16_MAX < data_size))
    {
        return 0;
    }

    return (CORE_I2C_OK == core_i2c_mem_write(
        CORE_I2C_BUS_1,
        device_address,
        register_address,
        CORE_I2C_MEM_ADDRESS_8BIT,
        p_data,
        (uint16_t)data_size,
        JY901S_I2C_TIMEOUT_MS)) ? 1 : 0;
}

/**
 * @brief Reads JY901S registers through DMA-backed platform I2C.
 *
 * @param[in]  device_address   : HAL-formatted JY901S device address.
 * @param[in]  register_address : First register address to read.
 * @param[out] p_data           : Destination for received register data.
 * @param[in]  data_size        : Number of bytes to receive.
 *
 * @return int32_t : One on success, otherwise zero.
 *
 */
static int32_t jy901s_i2c_read(
    const uint8_t device_address,
    const uint8_t register_address,
    uint8_t * const p_data,
    const uint32_t data_size)
{
    if ((NULL == p_data) || (0U == data_size) ||
        (UINT16_MAX < data_size))
    {
        return 0;
    }

    return (CORE_I2C_OK == core_i2c_mem_read_dma(
        CORE_I2C_BUS_1,
        device_address,
        register_address,
        CORE_I2C_MEM_ADDRESS_8BIT,
        p_data,
        (uint16_t)data_size,
        JY901S_I2C_TIMEOUT_MS)) ? 1 : 0;
}

/**
 * @brief Delays the WIT SDK by a specified number of milliseconds.
 *
 * @param[in] delay_ms : Delay duration in milliseconds.
 *
 * @return None.
 *
 */
static void jy901s_delay_ms(const uint16_t delay_ms)
{
    (void)osDelay(delay_ms);
}

/**
 * @brief Returns the current HAL millisecond tick.
 *
 * @param[in] None.
 *
 * @return uint32_t : Current tick count in milliseconds.
 *
 */
static uint32_t jy901s_get_tick_ms(void)
{
    return osKernelGetTickCount();
}

/**
 * @brief Delays the JY901S handler by a millisecond duration.
 *
 * @param[in] delay_ms : Delay duration in milliseconds.
 *
 * @return None.
 *
 */
static void jy901s_handler_delay_ms(const uint32_t delay_ms)
{
    (void)osDelay(delay_ms);
}

/**
 * @brief Delays the handler until one absolute millisecond deadline.
 *
 * @param[in] deadline_ms : Absolute HAL tick deadline.
 *
 * @return None.
 *
 */
static void jy901s_delay_until_ms(const uint32_t deadline_ms)
{
    uint32_t now_ms = osKernelGetTickCount();

    if ((int32_t)(deadline_ms - now_ms) > 0)
    {
        (void)osDelay(deadline_ms - now_ms);
    }
}

//******************************** Functions ********************************//
