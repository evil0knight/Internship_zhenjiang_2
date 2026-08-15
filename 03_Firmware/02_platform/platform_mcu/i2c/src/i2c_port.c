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

//******************************** Defines **********************************//

#define CORE_I2C_ABORT_TIMEOUT_MS          5U

#ifdef I2C_DIAGNOSTIC_TEST
#define CORE_I2C_DIAG_HAL_STATUS_NONE      UINT32_MAX
#endif

typedef enum
{
    CORE_I2C_DMA_IDLE = 0,
    CORE_I2C_DMA_ACTIVE,
    CORE_I2C_DMA_COMPLETE,
    CORE_I2C_DMA_ERROR,
    CORE_I2C_DMA_ABORTING,
    CORE_I2C_DMA_ABORTED
} core_i2c_dma_state_t;

//******************************** Defines **********************************//

//******************************** Variables ********************************//

typedef struct
{
    I2C_HandleTypeDef *p_i2c_handle;
    void *p_mutex_handle;
    void *p_dma_semaphore_handle;
    volatile core_i2c_dma_state_t dma_state;
    uint16_t dma_device_address;
} core_i2c_port_t;

static core_i2c_port_t g_i2c_port[CORE_I2C_BUS_MAX] =
{
    [CORE_I2C_BUS_1] =
    {
        .p_i2c_handle = &hi2c1,
        .p_mutex_handle = NULL,
        .p_dma_semaphore_handle = NULL,
        .dma_state = CORE_I2C_DMA_IDLE,
        .dma_device_address = 0U
    }
};

#ifdef I2C_DIAGNOSTIC_TEST
static volatile core_i2c_diagnostic_t
    g_i2c_diagnostic[CORE_I2C_BUS_MAX] = {0};
#endif

//******************************** Variables ********************************//

//******************************** Functions ********************************//

#ifdef I2C_DIAGNOSTIC_TEST
static void core_i2c_diagnostic_record_success(
    core_i2c_bus_t bus,
    core_i2c_diagnostic_operation_t operation,
    HAL_StatusTypeDef hal_status);
static void core_i2c_diagnostic_record_failure(
    core_i2c_bus_t bus,
    core_i2c_diagnostic_operation_t operation,
    core_i2c_diagnostic_reason_t reason,
    core_i2c_status_t core_status,
    uint32_t hal_status);
#endif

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

#ifdef I2C_DIAGNOSTIC_TEST
static void core_i2c_diagnostic_record_success(
    const core_i2c_bus_t bus,
    const core_i2c_diagnostic_operation_t operation,
    const HAL_StatusTypeDef hal_status)
{
    volatile core_i2c_diagnostic_t *p_diagnostic = NULL;

    if (CORE_I2C_BUS_MAX <= bus)
    {
        return;
    }
    p_diagnostic = &g_i2c_diagnostic[bus];
    if (p_diagnostic->fault_active)
    {
        p_diagnostic->event_sequence++;
    }
    p_diagnostic->success_count++;
    p_diagnostic->consecutive_failures = 0U;
    p_diagnostic->last_success_ms = osKernelGetTickCount();
    p_diagnostic->last_operation = operation;
    p_diagnostic->last_core_status = CORE_I2C_OK;
    p_diagnostic->last_hal_status = (uint32_t)hal_status;
    p_diagnostic->fault_active = false;
}

static void core_i2c_diagnostic_record_failure(
    const core_i2c_bus_t bus,
    const core_i2c_diagnostic_operation_t operation,
    const core_i2c_diagnostic_reason_t reason,
    const core_i2c_status_t core_status,
    const uint32_t hal_status)
{
    volatile core_i2c_diagnostic_t *p_diagnostic = NULL;

    if (CORE_I2C_BUS_MAX <= bus)
    {
        return;
    }
    p_diagnostic = &g_i2c_diagnostic[bus];
    p_diagnostic->event_sequence++;
    p_diagnostic->failure_count++;
    p_diagnostic->consecutive_failures++;
    p_diagnostic->last_failure_ms = osKernelGetTickCount();
    p_diagnostic->last_operation = operation;
    p_diagnostic->last_reason = reason;
    p_diagnostic->last_core_status = core_status;
    p_diagnostic->last_hal_status = hal_status;
    p_diagnostic->fault_active = true;

    if (CORE_I2C_DIAG_REASON_MUTEX_TIMEOUT == reason)
    {
        p_diagnostic->mutex_timeout_count++;
    }
    else if (CORE_I2C_DIAG_REASON_MUTEX_RELEASE == reason)
    {
        p_diagnostic->mutex_release_failure_count++;
    }
    else if (CORE_I2C_DIAG_REASON_DMA_START == reason)
    {
        p_diagnostic->dma_start_failure_count++;
    }
    else if (CORE_I2C_DIAG_REASON_DMA_RECOVERY == reason)
    {
        p_diagnostic->recovery_failure_count++;
    }

    if (CORE_I2C_DIAG_HAL_STATUS_NONE != hal_status)
    {
        if ((uint32_t)HAL_BUSY == hal_status)
        {
            p_diagnostic->hal_busy_count++;
        }
        else if ((uint32_t)HAL_TIMEOUT == hal_status)
        {
            p_diagnostic->hal_timeout_count++;
        }
        else if ((uint32_t)HAL_OK != hal_status)
        {
            p_diagnostic->hal_error_count++;
        }
    }
}
#endif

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
 * @brief Converts a platform address-size value to the HAL format.
 *
 * @param[in] address_size : Platform register-address size.
 *
 * @return uint16_t : STM32 HAL register-address size.
 *
 */
static uint16_t core_i2c_convert_mem_address_size(
    const core_i2c_mem_address_size_t address_size)
{
    return (CORE_I2C_MEM_ADDRESS_16BIT == address_size)
        ? I2C_MEMADD_SIZE_16BIT
        : I2C_MEMADD_SIZE_8BIT;
}

/**
 * @brief Removes stale completion tokens from one DMA semaphore.
 *
 * @param[in] p_port : Pointer to the selected I2C port state.
 *
 * @return None.
 *
 */
static void core_i2c_drain_dma_semaphore(core_i2c_port_t * const p_port)
{
    osSemaphoreId_t semaphore_handle = NULL;

    if ((NULL == p_port) || (NULL == p_port->p_dma_semaphore_handle))
    {
        return;
    }

    semaphore_handle = (osSemaphoreId_t)p_port->p_dma_semaphore_handle;
    while (osOK == osSemaphoreAcquire(semaphore_handle, 0U))
    {
    }
}

/**
 * @brief Aborts and recovers one timed-out I2C DMA receive operation.
 *
 * Steps:
 *  1. Requests an interrupt-driven I2C transfer abort.
 *  2. Waits briefly for the abort-complete callback.
 *  3. Falls back to DMA abort and I2C reinitialization when required.
 *
 * @param[in] p_port : Pointer to the timed-out I2C port state.
 *
 * @return core_i2c_status_t : Timeout or recovery failure status.
 *
 */
static core_i2c_status_t core_i2c_recover_dma_timeout(
    core_i2c_port_t * const p_port)
{
    osSemaphoreId_t semaphore_handle = NULL;

    if ((NULL == p_port) ||
        (NULL == p_port->p_i2c_handle) ||
        (NULL == p_port->p_dma_semaphore_handle))
    {
        return CORE_I2C_ERROR_PARAMETERS;
    }

    semaphore_handle = (osSemaphoreId_t)p_port->p_dma_semaphore_handle;
    p_port->dma_state = CORE_I2C_DMA_ABORTING;

    if (HAL_OK == HAL_I2C_Master_Abort_IT(
        p_port->p_i2c_handle,
        p_port->dma_device_address))
    {
        if ((osOK == osSemaphoreAcquire(
            semaphore_handle,
            core_i2c_timeout_to_ticks(CORE_I2C_ABORT_TIMEOUT_MS))) &&
            (CORE_I2C_DMA_ABORTED == p_port->dma_state))
        {
            p_port->dma_state = CORE_I2C_DMA_IDLE;
            return CORE_I2C_ERROR_TIMEOUT;
        }
    }

    if (NULL != p_port->p_i2c_handle->hdmarx)
    {
        (void)HAL_DMA_Abort(p_port->p_i2c_handle->hdmarx);
    }

    (void)HAL_I2C_DeInit(p_port->p_i2c_handle);
    if (HAL_OK != HAL_I2C_Init(p_port->p_i2c_handle))
    {
        p_port->dma_state = CORE_I2C_DMA_IDLE;
        return CORE_I2C_ERROR_RESOURCE;
    }

    core_i2c_drain_dma_semaphore(p_port);
    p_port->dma_state = CORE_I2C_DMA_IDLE;
    return CORE_I2C_ERROR_TIMEOUT;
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
 * @brief Registers the completion semaphore for one I2C DMA bus.
 *
 * @param[in] bus                : Target I2C bus.
 * @param[in] p_semaphore_handle : Pointer to the OS semaphore handle.
 *
 * @return None.
 *
 */
void core_i2c_register_dma_semaphore(
    const core_i2c_bus_t bus,
    void * const p_semaphore_handle)
{
    if (CORE_I2C_BUS_MAX > bus)
    {
        g_i2c_port[bus].p_dma_semaphore_handle = p_semaphore_handle;
        g_i2c_port[bus].dma_state = CORE_I2C_DMA_IDLE;
    }
}

#ifdef I2C_DIAGNOSTIC_TEST
bool core_i2c_get_diagnostic(
    const core_i2c_bus_t bus,
    core_i2c_diagnostic_t * const p_diagnostic)
{
    core_i2c_port_t *p_port = NULL;
    osThreadId_t mutex_owner = NULL;

    if ((CORE_I2C_BUS_MAX <= bus) || (NULL == p_diagnostic))
    {
        return false;
    }
    p_port = &g_i2c_port[bus];
    *p_diagnostic = g_i2c_diagnostic[bus];
    p_diagnostic->dma_state = (uint32_t)p_port->dma_state;
    if (NULL != p_port->p_i2c_handle)
    {
        p_diagnostic->hal_state = (uint32_t)HAL_I2C_GetState(
            p_port->p_i2c_handle);
        p_diagnostic->hal_error = HAL_I2C_GetError(
            p_port->p_i2c_handle);
    }
    if (NULL != p_port->p_mutex_handle)
    {
        mutex_owner = osMutexGetOwner(
            (osMutexId_t)p_port->p_mutex_handle);
    }
    p_diagnostic->mutex_owner = (uintptr_t)mutex_owner;
    return true;
}
#endif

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
#ifdef I2C_DIAGNOSTIC_TEST
        core_i2c_diagnostic_record_failure(
            bus,
            CORE_I2C_DIAG_OPERATION_WRITE,
            CORE_I2C_DIAG_REASON_MUTEX_TIMEOUT,
            status,
            CORE_I2C_DIAG_HAL_STATUS_NONE);
#endif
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
#ifdef I2C_DIAGNOSTIC_TEST
        core_i2c_diagnostic_record_failure(
            bus,
            CORE_I2C_DIAG_OPERATION_WRITE,
            CORE_I2C_DIAG_REASON_MUTEX_RELEASE,
            status,
            (uint32_t)hal_status);
#endif
        return status;
    }
    status = core_i2c_convert_hal_status(hal_status);
#ifdef I2C_DIAGNOSTIC_TEST
    if (CORE_I2C_OK == status)
    {
        core_i2c_diagnostic_record_success(
            bus, CORE_I2C_DIAG_OPERATION_WRITE, hal_status);
    }
    else
    {
        core_i2c_diagnostic_record_failure(
            bus,
            CORE_I2C_DIAG_OPERATION_WRITE,
            CORE_I2C_DIAG_REASON_HAL_TRANSFER,
            status,
            (uint32_t)hal_status);
    }
#endif
    return status;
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
#ifdef I2C_DIAGNOSTIC_TEST
        core_i2c_diagnostic_record_failure(
            bus,
            CORE_I2C_DIAG_OPERATION_READ,
            CORE_I2C_DIAG_REASON_MUTEX_TIMEOUT,
            status,
            CORE_I2C_DIAG_HAL_STATUS_NONE);
#endif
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
#ifdef I2C_DIAGNOSTIC_TEST
        core_i2c_diagnostic_record_failure(
            bus,
            CORE_I2C_DIAG_OPERATION_READ,
            CORE_I2C_DIAG_REASON_MUTEX_RELEASE,
            status,
            (uint32_t)hal_status);
#endif
        return status;
    }
    status = core_i2c_convert_hal_status(hal_status);
#ifdef I2C_DIAGNOSTIC_TEST
    if (CORE_I2C_OK == status)
    {
        core_i2c_diagnostic_record_success(
            bus, CORE_I2C_DIAG_OPERATION_READ, hal_status);
    }
    else
    {
        core_i2c_diagnostic_record_failure(
            bus,
            CORE_I2C_DIAG_OPERATION_READ,
            CORE_I2C_DIAG_REASON_HAL_TRANSFER,
            status,
            (uint32_t)hal_status);
    }
#endif
    return status;
}

/**
 * @brief Writes registers through one mutex-protected hardware I2C bus.
 *
 * @param[in] bus                   : Target I2C bus.
 * @param[in] device_address        : HAL-formatted device address.
 * @param[in] register_address      : Target register address.
 * @param[in] register_address_size : Register-address width.
 * @param[in] p_data                : Pointer to transmitted data.
 * @param[in] data_size             : Number of bytes to transmit.
 * @param[in] timeout_ms            : Operation timeout in milliseconds.
 *
 * @return core_i2c_status_t : Status of the register write.
 *
 */
core_i2c_status_t core_i2c_mem_write(
    const core_i2c_bus_t bus,
    const uint16_t device_address,
    const uint16_t register_address,
    const core_i2c_mem_address_size_t register_address_size,
    const uint8_t * const p_data,
    const uint16_t data_size,
    const uint32_t timeout_ms)
{
    HAL_StatusTypeDef hal_status = HAL_ERROR;
    core_i2c_status_t status = CORE_I2C_OK;

    if ((CORE_I2C_BUS_MAX <= bus) ||
        (NULL == g_i2c_port[bus].p_i2c_handle) ||
        (NULL == p_data) ||
        (0U == data_size) ||
        ((CORE_I2C_MEM_ADDRESS_8BIT != register_address_size) &&
         (CORE_I2C_MEM_ADDRESS_16BIT != register_address_size)))
    {
        return CORE_I2C_ERROR_PARAMETERS;
    }

    status = core_i2c_take_mutex(bus, timeout_ms);
    if (CORE_I2C_OK != status)
    {
#ifdef I2C_DIAGNOSTIC_TEST
        core_i2c_diagnostic_record_failure(
            bus,
            CORE_I2C_DIAG_OPERATION_MEM_WRITE,
            CORE_I2C_DIAG_REASON_MUTEX_TIMEOUT,
            status,
            CORE_I2C_DIAG_HAL_STATUS_NONE);
#endif
        return status;
    }

    hal_status = HAL_I2C_Mem_Write(
        g_i2c_port[bus].p_i2c_handle,
        device_address,
        register_address,
        core_i2c_convert_mem_address_size(register_address_size),
        (uint8_t *)p_data,
        data_size,
        timeout_ms);

    status = core_i2c_give_mutex(bus);
    if (CORE_I2C_OK != status)
    {
#ifdef I2C_DIAGNOSTIC_TEST
        core_i2c_diagnostic_record_failure(
            bus,
            CORE_I2C_DIAG_OPERATION_MEM_WRITE,
            CORE_I2C_DIAG_REASON_MUTEX_RELEASE,
            status,
            (uint32_t)hal_status);
#endif
        return status;
    }
    status = core_i2c_convert_hal_status(hal_status);
#ifdef I2C_DIAGNOSTIC_TEST
    if (CORE_I2C_OK == status)
    {
        core_i2c_diagnostic_record_success(
            bus, CORE_I2C_DIAG_OPERATION_MEM_WRITE, hal_status);
    }
    else
    {
        core_i2c_diagnostic_record_failure(
            bus,
            CORE_I2C_DIAG_OPERATION_MEM_WRITE,
            CORE_I2C_DIAG_REASON_HAL_TRANSFER,
            status,
            (uint32_t)hal_status);
    }
#endif
    return status;
}

/**
 * @brief Reads registers with DMA through a protected hardware I2C bus.
 *
 * Steps:
 *  1. Acquires the bus mutex and starts the DMA register read.
 *  2. Waits for a completion or error callback through a semaphore.
 *  3. Recovers timed-out DMA transfers and releases the bus mutex.
 *
 * @param[in]  bus                   : Target I2C bus.
 * @param[in]  device_address        : HAL-formatted device address.
 * @param[in]  register_address      : First register address to read.
 * @param[in]  register_address_size : Register-address width.
 * @param[out] p_data                : Destination for received data.
 * @param[in]  data_size             : Number of bytes to receive.
 * @param[in]  timeout_ms            : Operation timeout in milliseconds.
 *
 * @return core_i2c_status_t : Status of the DMA register read.
 *
 */
core_i2c_status_t core_i2c_mem_read_dma(
    const core_i2c_bus_t bus,
    const uint16_t device_address,
    const uint16_t register_address,
    const core_i2c_mem_address_size_t register_address_size,
    uint8_t * const p_data,
    const uint16_t data_size,
    const uint32_t timeout_ms)
{
    core_i2c_port_t *p_port = NULL;
    osSemaphoreId_t semaphore_handle = NULL;
    core_i2c_status_t status = CORE_I2C_OK;
    HAL_StatusTypeDef hal_status = HAL_OK;
#ifdef I2C_DIAGNOSTIC_TEST
    core_i2c_diagnostic_reason_t diagnostic_reason =
        CORE_I2C_DIAG_REASON_NONE;
    uint32_t diagnostic_hal_status = CORE_I2C_DIAG_HAL_STATUS_NONE;
#endif

    if ((CORE_I2C_BUS_MAX <= bus) ||
        (NULL == p_data) ||
        (0U == data_size) ||
        ((CORE_I2C_MEM_ADDRESS_8BIT != register_address_size) &&
         (CORE_I2C_MEM_ADDRESS_16BIT != register_address_size)))
    {
        return CORE_I2C_ERROR_PARAMETERS;
    }

    p_port = &g_i2c_port[bus];
    if ((NULL == p_port->p_i2c_handle) ||
        (NULL == p_port->p_dma_semaphore_handle))
    {
        return CORE_I2C_ERROR_PARAMETERS;
    }

    status = core_i2c_take_mutex(bus, timeout_ms);
    if (CORE_I2C_OK != status)
    {
#ifdef I2C_DIAGNOSTIC_TEST
        core_i2c_diagnostic_record_failure(
            bus,
            CORE_I2C_DIAG_OPERATION_MEM_READ_DMA,
            CORE_I2C_DIAG_REASON_MUTEX_TIMEOUT,
            status,
            CORE_I2C_DIAG_HAL_STATUS_NONE);
#endif
        return status;
    }

    core_i2c_drain_dma_semaphore(p_port);
    p_port->dma_device_address = device_address;
    p_port->dma_state = CORE_I2C_DMA_ACTIVE;

    hal_status = HAL_I2C_Mem_Read_DMA(
        p_port->p_i2c_handle,
        device_address,
        register_address,
        core_i2c_convert_mem_address_size(register_address_size),
        p_data,
        data_size);
    if (HAL_OK != hal_status)
    {
        p_port->dma_state = CORE_I2C_DMA_IDLE;
        status = core_i2c_give_mutex(bus);
#ifdef I2C_DIAGNOSTIC_TEST
        core_i2c_diagnostic_record_failure(
            bus,
            CORE_I2C_DIAG_OPERATION_MEM_READ_DMA,
            CORE_I2C_DIAG_REASON_DMA_START,
            CORE_I2C_ERROR_RESOURCE,
            (uint32_t)hal_status);
        if (CORE_I2C_OK != status)
        {
            core_i2c_diagnostic_record_failure(
                bus,
                CORE_I2C_DIAG_OPERATION_MEM_READ_DMA,
                CORE_I2C_DIAG_REASON_MUTEX_RELEASE,
                status,
                (uint32_t)hal_status);
        }
#endif
        return CORE_I2C_ERROR_RESOURCE;
    }

    semaphore_handle = (osSemaphoreId_t)p_port->p_dma_semaphore_handle;
    if (osOK != osSemaphoreAcquire(
        semaphore_handle,
        core_i2c_timeout_to_ticks(timeout_ms)))
    {
#ifdef I2C_DIAGNOSTIC_TEST
        g_i2c_diagnostic[bus].dma_wait_timeout_count++;
        g_i2c_diagnostic[bus].recovery_attempt_count++;
        diagnostic_reason = CORE_I2C_DIAG_REASON_DMA_WAIT;
#endif
        status = core_i2c_recover_dma_timeout(p_port);
#ifdef I2C_DIAGNOSTIC_TEST
        if (CORE_I2C_ERROR_RESOURCE == status)
        {
            diagnostic_reason = CORE_I2C_DIAG_REASON_DMA_RECOVERY;
        }
#endif
    }
    else
    {
        status = (CORE_I2C_DMA_COMPLETE == p_port->dma_state)
            ? CORE_I2C_OK
            : CORE_I2C_ERROR_RESOURCE;
#ifdef I2C_DIAGNOSTIC_TEST
        if (CORE_I2C_OK != status)
        {
            diagnostic_reason = CORE_I2C_DIAG_REASON_HAL_TRANSFER;
            diagnostic_hal_status = (uint32_t)HAL_ERROR;
        }
#endif
        p_port->dma_state = CORE_I2C_DMA_IDLE;
    }

    if (CORE_I2C_OK != core_i2c_give_mutex(bus))
    {
#ifdef I2C_DIAGNOSTIC_TEST
        core_i2c_diagnostic_record_failure(
            bus,
            CORE_I2C_DIAG_OPERATION_MEM_READ_DMA,
            CORE_I2C_DIAG_REASON_MUTEX_RELEASE,
            CORE_I2C_ERROR_RESOURCE,
            diagnostic_hal_status);
#endif
        return CORE_I2C_ERROR_RESOURCE;
    }
#ifdef I2C_DIAGNOSTIC_TEST
    if (CORE_I2C_OK == status)
    {
        core_i2c_diagnostic_record_success(
            bus, CORE_I2C_DIAG_OPERATION_MEM_READ_DMA, HAL_OK);
    }
    else
    {
        core_i2c_diagnostic_record_failure(
            bus,
            CORE_I2C_DIAG_OPERATION_MEM_READ_DMA,
            diagnostic_reason,
            status,
            diagnostic_hal_status);
    }
#endif
    return status;
}

/**
 * @brief Completes an active platform I2C DMA receive operation.
 *
 * @param[in] p_i2c_handle : HAL I2C handle that completed reception.
 *
 * @return None.
 *
 * @note This HAL callback runs in interrupt context.
 *
 */
void HAL_I2C_MemRxCpltCallback(I2C_HandleTypeDef *p_i2c_handle)
{
    uint32_t index = 0U;

    for (index = 0U; index < CORE_I2C_BUS_MAX; index++)
    {
        if ((p_i2c_handle == g_i2c_port[index].p_i2c_handle) &&
            (CORE_I2C_DMA_ACTIVE == g_i2c_port[index].dma_state) &&
            (NULL != g_i2c_port[index].p_dma_semaphore_handle))
        {
            g_i2c_port[index].dma_state = CORE_I2C_DMA_COMPLETE;
            (void)osSemaphoreRelease(
                (osSemaphoreId_t)g_i2c_port[index].p_dma_semaphore_handle);
            break;
        }
    }
}

/**
 * @brief Reports an I2C DMA error to the waiting platform operation.
 *
 * @param[in] p_i2c_handle : HAL I2C handle that reported an error.
 *
 * @return None.
 *
 * @note This HAL callback runs in interrupt context.
 *
 */
void HAL_I2C_ErrorCallback(I2C_HandleTypeDef *p_i2c_handle)
{
    uint32_t index = 0U;

    for (index = 0U; index < CORE_I2C_BUS_MAX; index++)
    {
        if ((p_i2c_handle == g_i2c_port[index].p_i2c_handle) &&
            ((CORE_I2C_DMA_ACTIVE == g_i2c_port[index].dma_state) ||
             (CORE_I2C_DMA_ABORTING == g_i2c_port[index].dma_state)) &&
            (NULL != g_i2c_port[index].p_dma_semaphore_handle))
        {
            g_i2c_port[index].dma_state = CORE_I2C_DMA_ERROR;
            (void)osSemaphoreRelease(
                (osSemaphoreId_t)g_i2c_port[index].p_dma_semaphore_handle);
            break;
        }
    }
}

/**
 * @brief Reports completion of an interrupt-driven I2C abort.
 *
 * @param[in] p_i2c_handle : HAL I2C handle whose abort completed.
 *
 * @return None.
 *
 * @note This HAL callback runs in interrupt context.
 *
 */
void HAL_I2C_AbortCpltCallback(I2C_HandleTypeDef *p_i2c_handle)
{
    uint32_t index = 0U;

    for (index = 0U; index < CORE_I2C_BUS_MAX; index++)
    {
        if ((p_i2c_handle == g_i2c_port[index].p_i2c_handle) &&
            (CORE_I2C_DMA_ABORTING == g_i2c_port[index].dma_state) &&
            (NULL != g_i2c_port[index].p_dma_semaphore_handle))
        {
            g_i2c_port[index].dma_state = CORE_I2C_DMA_ABORTED;
            (void)osSemaphoreRelease(
                (osSemaphoreId_t)g_i2c_port[index].p_dma_semaphore_handle);
            break;
        }
    }
}

//******************************** Functions ********************************//
