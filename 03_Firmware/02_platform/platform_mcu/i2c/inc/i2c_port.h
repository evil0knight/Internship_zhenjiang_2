/******************************************************************************
 * Copyright (C) 2026 Fangzhou Technology, Inc. or its affiliates.
 *
 * All Rights Reserved.
 *
 * @file i2c_port.h
 *
 * @author YA
 *
 * @brief Declares the MCU hardware I2C platform interfaces.
 *
 * @version V1.0
 *
 * @note 1 tab == 4 spaces. Keep each line within 80 columns.
 *
 *****************************************************************************/

#ifndef I2C_PORT_H
#define I2C_PORT_H

//******************************** Includes *********************************//

#include "service_test_config.h"

#include <stdint.h>

//******************************** Includes *********************************//

//******************************** Defines **********************************//

typedef enum
{
    CORE_I2C_OK = 0,
    CORE_I2C_ERROR_PARAMETERS,
    CORE_I2C_ERROR_TIMEOUT,
    CORE_I2C_ERROR_RESOURCE,
    CORE_I2C_RESERVED = 0x7FFFFFFF
} core_i2c_status_t;

typedef enum
{
    CORE_I2C_BUS_1 = 0,
    CORE_I2C_BUS_MAX
} core_i2c_bus_t;

typedef enum
{
    CORE_I2C_MEM_ADDRESS_8BIT = 1,
    CORE_I2C_MEM_ADDRESS_16BIT = 2,
    CORE_I2C_MEM_ADDRESS_RESERVED = 0x7FFFFFFF
} core_i2c_mem_address_size_t;

#ifdef I2C_DIAGNOSTIC_TEST
typedef enum
{
    CORE_I2C_DEBUG_OPERATION_NONE = 0,
    CORE_I2C_DEBUG_OPERATION_WRITE,
    CORE_I2C_DEBUG_OPERATION_READ,
    CORE_I2C_DEBUG_OPERATION_MEM_WRITE,
    CORE_I2C_DEBUG_OPERATION_MEM_READ_DMA
} core_i2c_debug_operation_t;

typedef enum
{
    CORE_I2C_DEBUG_BIT_REQUEST = (1UL << 0),
    CORE_I2C_DEBUG_BIT_MUTEX_ACQUIRED = (1UL << 1),
    CORE_I2C_DEBUG_BIT_TRANSFER_STARTED = (1UL << 2),
    CORE_I2C_DEBUG_BIT_TRANSFER_COMPLETE = (1UL << 3),
    CORE_I2C_DEBUG_BIT_MUTEX_RELEASED = (1UL << 4)
} core_i2c_debug_bit_t;

typedef enum
{
    CORE_I2C_DEBUG_ERROR_NONE = 0,
    CORE_I2C_DEBUG_ERROR_MUTEX_ACQUIRE,
    CORE_I2C_DEBUG_ERROR_HAL_TRANSFER,
    CORE_I2C_DEBUG_ERROR_DMA_START,
    CORE_I2C_DEBUG_ERROR_DMA_WAIT,
    CORE_I2C_DEBUG_ERROR_DMA_RESULT,
    CORE_I2C_DEBUG_ERROR_MUTEX_RELEASE
} core_i2c_debug_error_t;

extern volatile uint32_t g_i2c_debug_operation;
extern volatile uint32_t g_i2c_debug_bits;
extern volatile uint32_t g_i2c_debug_error;
extern volatile uint32_t g_i2c_debug_failure_operation;
extern volatile uint32_t g_i2c_debug_failure_bits;
extern volatile uint32_t g_i2c_debug_hal_status;
extern volatile uint32_t g_i2c_debug_progress_ms;
extern volatile uint32_t g_i2c_debug_complete_count;
extern volatile uint32_t g_i2c_debug_failure_count;
extern volatile uint32_t g_i2c_debug_recovery_count;
extern volatile uint32_t g_i2c_debug_recovery_failure_count;
extern volatile uint32_t g_i2c_debug_recovery_clock_pulses;
extern volatile uint32_t g_i2c_debug_recovery_scl;
extern volatile uint32_t g_i2c_debug_recovery_sda;
extern volatile uint32_t g_i2c_debug_recovery_busy;
extern volatile uint32_t g_i2c_debug_failure_hal_error;
extern volatile uint32_t g_i2c_debug_failure_hal_state;
extern volatile uint32_t g_i2c_debug_failure_sr1;
extern volatile uint32_t g_i2c_debug_failure_sr2;
extern volatile uint32_t g_i2c_debug_failure_duration_ms;
extern volatile uint32_t g_i2c_debug_failure_mutex_wait_ms;
extern volatile uint32_t g_i2c_debug_failure_scl;
extern volatile uint32_t g_i2c_debug_failure_sda;
extern volatile uint32_t g_i2c_debug_failure_busy;
#endif

//******************************** Defines **********************************//

//******************************** Declaring ********************************//

/**
 * @brief Registers the mutex used to protect one hardware I2C bus.
 * @param[in] bus Target I2C bus.
 * @param[in] p_mutex_handle Pointer to the OS mutex handle.
 * @return None.
 */
void core_i2c_register_mutex(
    const core_i2c_bus_t bus,
    void * const p_mutex_handle);

/**
 * @brief Registers the DMA completion semaphore for one hardware I2C bus.
 * @param[in] bus Target I2C bus.
 * @param[in] p_semaphore_handle Pointer to the binary semaphore handle.
 * @return None.
 */
void core_i2c_register_dma_semaphore(
    const core_i2c_bus_t bus,
    void * const p_semaphore_handle);

/**
 * @brief Checks whether one hardware I2C bus is ready.
 * @param[in] bus Target I2C bus.
 * @return Platform I2C status.
 */
core_i2c_status_t core_i2c_init(const core_i2c_bus_t bus);

/**
 * @brief Leaves one shared hardware I2C bus available to other devices.
 * @param[in] bus Target I2C bus.
 * @return Platform I2C status.
 */
core_i2c_status_t core_i2c_deinit(const core_i2c_bus_t bus);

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
    const uint32_t timeout_ms);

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
    const uint32_t timeout_ms);

core_i2c_status_t core_i2c_mem_write(
    core_i2c_bus_t bus,
    uint16_t device_address,
    uint16_t register_address,
    core_i2c_mem_address_size_t register_address_size,
    const uint8_t *p_data,
    uint16_t data_size,
    uint32_t timeout_ms);

core_i2c_status_t core_i2c_mem_read_dma(
    core_i2c_bus_t bus,
    uint16_t device_address,
    uint16_t register_address,
    core_i2c_mem_address_size_t register_address_size,
    uint8_t *p_data,
    uint16_t data_size,
    uint32_t timeout_ms);

//******************************** Declaring ********************************//

#endif
