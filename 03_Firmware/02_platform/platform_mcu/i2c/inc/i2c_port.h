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

/* Temporary fault instrumentation. Comment out for production firmware. */
//#define I2C_DIAGNOSTIC_TEST

//******************************** Includes *********************************//

#include <stdbool.h>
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
    CORE_I2C_DIAG_OPERATION_NONE = 0,
    CORE_I2C_DIAG_OPERATION_WRITE,
    CORE_I2C_DIAG_OPERATION_READ,
    CORE_I2C_DIAG_OPERATION_MEM_WRITE,
    CORE_I2C_DIAG_OPERATION_MEM_READ_DMA
} core_i2c_diagnostic_operation_t;

typedef enum
{
    CORE_I2C_DIAG_REASON_NONE = 0,
    CORE_I2C_DIAG_REASON_MUTEX_TIMEOUT,
    CORE_I2C_DIAG_REASON_MUTEX_RELEASE,
    CORE_I2C_DIAG_REASON_HAL_TRANSFER,
    CORE_I2C_DIAG_REASON_DMA_START,
    CORE_I2C_DIAG_REASON_DMA_WAIT,
    CORE_I2C_DIAG_REASON_DMA_RECOVERY
} core_i2c_diagnostic_reason_t;

typedef struct
{
    uint32_t event_sequence;
    uint32_t success_count;
    uint32_t failure_count;
    uint32_t mutex_timeout_count;
    uint32_t mutex_release_failure_count;
    uint32_t hal_busy_count;
    uint32_t hal_timeout_count;
    uint32_t hal_error_count;
    uint32_t dma_start_failure_count;
    uint32_t dma_wait_timeout_count;
    uint32_t recovery_attempt_count;
    uint32_t recovery_failure_count;
    uint32_t consecutive_failures;
    uint32_t last_success_ms;
    uint32_t last_failure_ms;
    uint32_t hal_state;
    uint32_t hal_error;
    uintptr_t mutex_owner;
    core_i2c_diagnostic_operation_t last_operation;
    core_i2c_diagnostic_reason_t last_reason;
    core_i2c_status_t last_core_status;
    uint32_t last_hal_status;
    uint32_t dma_state;
    bool fault_active;
} core_i2c_diagnostic_t;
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

#ifdef I2C_DIAGNOSTIC_TEST
bool core_i2c_get_diagnostic(
    core_i2c_bus_t bus,
    core_i2c_diagnostic_t *p_diagnostic);
#endif

//******************************** Declaring ********************************//

#endif
