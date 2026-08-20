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

#include "FreeRTOS.h"
#include "task.h"

#include <stdbool.h>
#include <stddef.h>

//******************************** Includes *********************************//

//******************************** Defines **********************************//

#define CORE_I2C_ABORT_TIMEOUT_MS          5U
#define CORE_I2C_IRQ_PRIORITY              5U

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
volatile uint32_t g_i2c_debug_operation = CORE_I2C_DEBUG_OPERATION_NONE;
volatile uint32_t g_i2c_debug_bits = 0U;
volatile uint32_t g_i2c_debug_error = CORE_I2C_DEBUG_ERROR_NONE;
volatile uint32_t g_i2c_debug_failure_operation =
    CORE_I2C_DEBUG_OPERATION_NONE;
volatile uint32_t g_i2c_debug_failure_bits = 0U;
volatile uint32_t g_i2c_debug_hal_status = UINT32_MAX;
volatile uint32_t g_i2c_debug_progress_ms = 0U;
volatile uint32_t g_i2c_debug_complete_count = 0U;
volatile uint32_t g_i2c_debug_failure_count = 0U;
volatile uint32_t g_i2c_debug_recovery_count = 0U;
volatile uint32_t g_i2c_debug_recovery_failure_count = 0U;
volatile uint32_t g_i2c_debug_recovery_clock_pulses = 0U;
volatile uint32_t g_i2c_debug_recovery_scl = 1U;
volatile uint32_t g_i2c_debug_recovery_sda = 1U;
volatile uint32_t g_i2c_debug_recovery_busy = 0U;
volatile uint32_t g_i2c_debug_failure_hal_error = HAL_I2C_ERROR_NONE;
volatile uint32_t g_i2c_debug_failure_hal_state = HAL_I2C_STATE_RESET;
volatile uint32_t g_i2c_debug_failure_sr1 = 0U;
volatile uint32_t g_i2c_debug_failure_sr2 = 0U;
volatile uint32_t g_i2c_debug_failure_duration_ms = 0U;
volatile uint32_t g_i2c_debug_failure_mutex_wait_ms = 0U;
volatile uint32_t g_i2c_debug_failure_scl = 1U;
volatile uint32_t g_i2c_debug_failure_sda = 1U;
volatile uint32_t g_i2c_debug_failure_busy = 0U;
static uint32_t g_i2c_debug_start_ms = 0U;
static uint32_t g_i2c_debug_mutex_wait_ms = 0U;
#endif

//******************************** Variables ********************************//

//******************************** Functions ********************************//

#ifdef I2C_DIAGNOSTIC_TEST
static void core_i2c_debug_mark(const uint32_t bits)
{
    uint32_t now_ms = osKernelGetTickCount();

    taskENTER_CRITICAL();
    g_i2c_debug_bits |= bits;
    if (0U != (bits & CORE_I2C_DEBUG_BIT_MUTEX_ACQUIRED))
    {
        g_i2c_debug_mutex_wait_ms = now_ms - g_i2c_debug_start_ms;
    }
    g_i2c_debug_progress_ms = now_ms;
    taskEXIT_CRITICAL();
}

static void core_i2c_debug_begin(
    const core_i2c_debug_operation_t operation,
    const uint32_t request_start_ms)
{
    uint32_t now_ms = osKernelGetTickCount();

    taskENTER_CRITICAL();
    g_i2c_debug_operation = (uint32_t)operation;
    g_i2c_debug_bits = CORE_I2C_DEBUG_BIT_REQUEST;
    g_i2c_debug_start_ms = request_start_ms;
    g_i2c_debug_progress_ms = now_ms;
    taskEXIT_CRITICAL();
}

static void core_i2c_debug_fail(
    const core_i2c_debug_error_t error,
    const uint32_t hal_status)
{
    I2C_HandleTypeDef *p_i2c_handle =
        g_i2c_port[CORE_I2C_BUS_1].p_i2c_handle;
    uint32_t now_ms = osKernelGetTickCount();

    taskENTER_CRITICAL();
    g_i2c_debug_failure_operation = g_i2c_debug_operation;
    g_i2c_debug_failure_bits = g_i2c_debug_bits;
    g_i2c_debug_error = (uint32_t)error;
    g_i2c_debug_hal_status = hal_status;
    g_i2c_debug_failure_duration_ms = now_ms - g_i2c_debug_start_ms;
    g_i2c_debug_failure_mutex_wait_ms =
        (CORE_I2C_DEBUG_ERROR_MUTEX_ACQUIRE == error)
        ? g_i2c_debug_failure_duration_ms
        : g_i2c_debug_mutex_wait_ms;
    if (NULL != p_i2c_handle)
    {
        g_i2c_debug_failure_hal_error = HAL_I2C_GetError(p_i2c_handle);
        g_i2c_debug_failure_hal_state =
            (uint32_t)HAL_I2C_GetState(p_i2c_handle);
        g_i2c_debug_failure_sr1 = p_i2c_handle->Instance->SR1;
        g_i2c_debug_failure_sr2 = p_i2c_handle->Instance->SR2;
        g_i2c_debug_failure_busy =
            (0U != (g_i2c_debug_failure_sr2 & I2C_SR2_BUSY)) ? 1U : 0U;
    }
    g_i2c_debug_failure_scl =
        (GPIO_PIN_SET == HAL_GPIO_ReadPin(GPIOB, GPIO_PIN_6)) ? 1U : 0U;
    g_i2c_debug_failure_sda =
        (GPIO_PIN_SET == HAL_GPIO_ReadPin(GPIOB, GPIO_PIN_7)) ? 1U : 0U;
    g_i2c_debug_failure_count++;
    g_i2c_debug_progress_ms = now_ms;
    taskEXIT_CRITICAL();
}

static void core_i2c_debug_complete(void)
{
    taskENTER_CRITICAL();
    g_i2c_debug_complete_count++;
    g_i2c_debug_bits = 0U;
    g_i2c_debug_error = CORE_I2C_DEBUG_ERROR_NONE;
    g_i2c_debug_progress_ms = osKernelGetTickCount();
    taskEXIT_CRITICAL();
}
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
 * @brief Reinitializes one I2C peripheral after its HAL state gets stuck.
 * @param[in,out] p_port Pointer to the selected I2C port state.
 * @return CORE_I2C_OK on success, otherwise a resource error.
 */
static core_i2c_status_t core_i2c_reinitialize(
    core_i2c_port_t * const p_port)
{
    GPIO_InitTypeDef gpio = {0};
    uint32_t pulse_count = 0U;
    uint32_t scl = 0U;
    uint32_t sda = 0U;
    uint32_t busy = 0U;

    if ((NULL == p_port) || (NULL == p_port->p_i2c_handle))
    {
        return CORE_I2C_ERROR_PARAMETERS;
    }

    if (NULL != p_port->p_i2c_handle->hdmarx)
    {
        (void)HAL_DMA_Abort(p_port->p_i2c_handle->hdmarx);
    }

    (void)HAL_I2C_DeInit(p_port->p_i2c_handle);

    __HAL_RCC_GPIOB_CLK_ENABLE();
    gpio.Pin = GPIO_PIN_6 | GPIO_PIN_7;
    gpio.Mode = GPIO_MODE_OUTPUT_OD;
    gpio.Pull = GPIO_PULLUP;
    gpio.Speed = GPIO_SPEED_FREQ_VERY_HIGH;
    HAL_GPIO_Init(GPIOB, &gpio);
    HAL_GPIO_WritePin(
        GPIOB, GPIO_PIN_6 | GPIO_PIN_7, GPIO_PIN_SET);
    HAL_Delay(1U);

    while ((GPIO_PIN_RESET == HAL_GPIO_ReadPin(GPIOB, GPIO_PIN_7)) &&
           (9U > pulse_count))
    {
        HAL_GPIO_WritePin(GPIOB, GPIO_PIN_6, GPIO_PIN_RESET);
        HAL_Delay(1U);
        HAL_GPIO_WritePin(GPIOB, GPIO_PIN_6, GPIO_PIN_SET);
        HAL_Delay(1U);
        pulse_count++;
    }

    /* Generate STOP before restoring PB6/PB7 to the I2C alternate function. */
    HAL_GPIO_WritePin(GPIOB, GPIO_PIN_7, GPIO_PIN_RESET);
    HAL_Delay(1U);
    HAL_GPIO_WritePin(GPIOB, GPIO_PIN_6, GPIO_PIN_SET);
    HAL_Delay(1U);
    HAL_GPIO_WritePin(GPIOB, GPIO_PIN_7, GPIO_PIN_SET);
    HAL_Delay(1U);

    HAL_GPIO_DeInit(GPIOB, GPIO_PIN_6 | GPIO_PIN_7);
    if (HAL_OK != HAL_I2C_Init(p_port->p_i2c_handle))
    {
        p_port->dma_state = CORE_I2C_DMA_IDLE;
#ifdef I2C_DIAGNOSTIC_TEST
        g_i2c_debug_recovery_count++;
        g_i2c_debug_recovery_failure_count++;
        g_i2c_debug_recovery_clock_pulses = pulse_count;
#endif
        return CORE_I2C_ERROR_RESOURCE;
    }

    HAL_Delay(1U);
    scl = (GPIO_PIN_SET == HAL_GPIO_ReadPin(GPIOB, GPIO_PIN_6)) ? 1U : 0U;
    sda = (GPIO_PIN_SET == HAL_GPIO_ReadPin(GPIOB, GPIO_PIN_7)) ? 1U : 0U;
    busy = (0U != (p_port->p_i2c_handle->Instance->SR2 & I2C_SR2_BUSY))
        ? 1U
        : 0U;
#ifdef I2C_DIAGNOSTIC_TEST
    g_i2c_debug_recovery_count++;
    g_i2c_debug_recovery_clock_pulses = pulse_count;
    g_i2c_debug_recovery_scl = scl;
    g_i2c_debug_recovery_sda = sda;
    g_i2c_debug_recovery_busy = busy;
#endif
    core_i2c_drain_dma_semaphore(p_port);
    p_port->dma_state = CORE_I2C_DMA_IDLE;
    if ((0U == scl) || (0U == sda) || (0U != busy))
    {
#ifdef I2C_DIAGNOSTIC_TEST
        g_i2c_debug_recovery_failure_count++;
#endif
        return CORE_I2C_ERROR_RESOURCE;
    }
    return CORE_I2C_OK;
}

/**
 * @brief Checks whether a failed HAL call left the shared bus unusable.
 * @param[in] p_port Pointer to the selected I2C port state.
 * @param[in] hal_status Status returned by the transfer call.
 * @return true when the peripheral must be reinitialized.
 */
static bool core_i2c_recovery_required(
    const core_i2c_port_t * const p_port,
    const HAL_StatusTypeDef hal_status)
{
    uint32_t hal_error = HAL_I2C_ERROR_NONE;
    HAL_I2C_StateTypeDef hal_state = HAL_I2C_STATE_RESET;
    uint32_t sr2 = 0U;
    bool scl_high = false;
    bool sda_high = false;

    if ((HAL_OK == hal_status) ||
        (NULL == p_port) ||
        (NULL == p_port->p_i2c_handle))
    {
        return false;
    }

    hal_error = HAL_I2C_GetError(p_port->p_i2c_handle);
    hal_state = HAL_I2C_GetState(p_port->p_i2c_handle);
    sr2 = p_port->p_i2c_handle->Instance->SR2;
    scl_high = (GPIO_PIN_SET ==
        HAL_GPIO_ReadPin(GPIOB, GPIO_PIN_6));
    sda_high = (GPIO_PIN_SET ==
        HAL_GPIO_ReadPin(GPIOB, GPIO_PIN_7));

    /* A lone address/data NACK does not prove that the bus is stuck. The
     * following transaction will return HAL_BUSY and recover the peripheral
     * if BUSY really persists. This avoids reinitializing I2C1 for every
     * transient MS5837 NACK while preserving recovery for electrical faults. */
    if ((HAL_ERROR == hal_status) &&
        (HAL_I2C_ERROR_AF == hal_error) &&
        (HAL_I2C_STATE_READY == hal_state) &&
        scl_high && sda_high)
    {
        return false;
    }

    return (HAL_BUSY == hal_status) ||
        (HAL_I2C_STATE_READY != hal_state) ||
        (0U != (sr2 & I2C_SR2_BUSY)) ||
        !scl_high || !sda_high ||
        (0U != (hal_error & (HAL_I2C_ERROR_BERR |
                            HAL_I2C_ERROR_ARLO |
                            HAL_I2C_ERROR_OVR |
                            HAL_I2C_ERROR_DMA |
                            HAL_I2C_ERROR_TIMEOUT |
                            HAL_I2C_WRONG_START)));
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

    if (CORE_I2C_OK != core_i2c_reinitialize(p_port))
    {
        return CORE_I2C_ERROR_RESOURCE;
    }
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

    HAL_NVIC_SetPriority(
        I2C1_EV_IRQn, CORE_I2C_IRQ_PRIORITY, 0U);
    HAL_NVIC_EnableIRQ(I2C1_EV_IRQn);
    HAL_NVIC_SetPriority(
        I2C1_ER_IRQn, CORE_I2C_IRQ_PRIORITY, 0U);
    HAL_NVIC_EnableIRQ(I2C1_ER_IRQn);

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
#ifdef I2C_DIAGNOSTIC_TEST
    uint32_t request_start_ms = 0U;
#endif

    if ((CORE_I2C_BUS_MAX <= bus) ||
        (NULL == g_i2c_port[bus].p_i2c_handle) ||
        (NULL == p_data) ||
        (0U == data_size))
    {
        return CORE_I2C_ERROR_PARAMETERS;
    }

#ifdef I2C_DIAGNOSTIC_TEST
    request_start_ms = osKernelGetTickCount();
#endif
    status = core_i2c_take_mutex(bus, timeout_ms);
#ifdef I2C_DIAGNOSTIC_TEST
    core_i2c_debug_begin(
        CORE_I2C_DEBUG_OPERATION_WRITE, request_start_ms);
#endif
    if (CORE_I2C_OK != status)
    {
#ifdef I2C_DIAGNOSTIC_TEST
        core_i2c_debug_fail(
            CORE_I2C_DEBUG_ERROR_MUTEX_ACQUIRE, UINT32_MAX);
#endif
        return status;
    }
#ifdef I2C_DIAGNOSTIC_TEST
    core_i2c_debug_mark(CORE_I2C_DEBUG_BIT_MUTEX_ACQUIRED);
#endif

#ifdef I2C_DIAGNOSTIC_TEST
    core_i2c_debug_mark(CORE_I2C_DEBUG_BIT_TRANSFER_STARTED);
#endif
    hal_status = HAL_I2C_Master_Transmit(
        g_i2c_port[bus].p_i2c_handle,
        device_address,
        (uint8_t *)p_data,
        data_size,
        timeout_ms);
#ifdef I2C_DIAGNOSTIC_TEST
    if (HAL_OK == hal_status)
    {
        core_i2c_debug_mark(CORE_I2C_DEBUG_BIT_TRANSFER_COMPLETE);
    }
    else
    {
        core_i2c_debug_fail(
            CORE_I2C_DEBUG_ERROR_HAL_TRANSFER,
            (uint32_t)hal_status);
    }
#endif
    if (core_i2c_recovery_required(&g_i2c_port[bus], hal_status))
    {
        (void)core_i2c_reinitialize(&g_i2c_port[bus]);
    }

    status = core_i2c_give_mutex(bus);
    if (CORE_I2C_OK != status)
    {
#ifdef I2C_DIAGNOSTIC_TEST
        core_i2c_debug_fail(
            CORE_I2C_DEBUG_ERROR_MUTEX_RELEASE,
            (uint32_t)hal_status);
#endif
        return status;
    }
#ifdef I2C_DIAGNOSTIC_TEST
    core_i2c_debug_mark(CORE_I2C_DEBUG_BIT_MUTEX_RELEASED);
#endif

    status = core_i2c_convert_hal_status(hal_status);
#ifdef I2C_DIAGNOSTIC_TEST
    if (CORE_I2C_OK == status)
    {
        core_i2c_debug_complete();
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
#ifdef I2C_DIAGNOSTIC_TEST
    uint32_t request_start_ms = 0U;
#endif

    if ((CORE_I2C_BUS_MAX <= bus) ||
        (NULL == g_i2c_port[bus].p_i2c_handle) ||
        (NULL == p_data) ||
        (0U == data_size))
    {
        return CORE_I2C_ERROR_PARAMETERS;
    }

#ifdef I2C_DIAGNOSTIC_TEST
    request_start_ms = osKernelGetTickCount();
#endif
    status = core_i2c_take_mutex(bus, timeout_ms);
#ifdef I2C_DIAGNOSTIC_TEST
    core_i2c_debug_begin(
        CORE_I2C_DEBUG_OPERATION_READ, request_start_ms);
#endif
    if (CORE_I2C_OK != status)
    {
#ifdef I2C_DIAGNOSTIC_TEST
        core_i2c_debug_fail(
            CORE_I2C_DEBUG_ERROR_MUTEX_ACQUIRE, UINT32_MAX);
#endif
        return status;
    }
#ifdef I2C_DIAGNOSTIC_TEST
    core_i2c_debug_mark(CORE_I2C_DEBUG_BIT_MUTEX_ACQUIRED);
#endif

#ifdef I2C_DIAGNOSTIC_TEST
    core_i2c_debug_mark(CORE_I2C_DEBUG_BIT_TRANSFER_STARTED);
#endif
    hal_status = HAL_I2C_Master_Receive(
        g_i2c_port[bus].p_i2c_handle,
        device_address,
        p_data,
        data_size,
        timeout_ms);
#ifdef I2C_DIAGNOSTIC_TEST
    if (HAL_OK == hal_status)
    {
        core_i2c_debug_mark(CORE_I2C_DEBUG_BIT_TRANSFER_COMPLETE);
    }
    else
    {
        core_i2c_debug_fail(
            CORE_I2C_DEBUG_ERROR_HAL_TRANSFER,
            (uint32_t)hal_status);
    }
#endif
    if (core_i2c_recovery_required(&g_i2c_port[bus], hal_status))
    {
        (void)core_i2c_reinitialize(&g_i2c_port[bus]);
    }

    status = core_i2c_give_mutex(bus);
    if (CORE_I2C_OK != status)
    {
#ifdef I2C_DIAGNOSTIC_TEST
        core_i2c_debug_fail(
            CORE_I2C_DEBUG_ERROR_MUTEX_RELEASE,
            (uint32_t)hal_status);
#endif
        return status;
    }
#ifdef I2C_DIAGNOSTIC_TEST
    core_i2c_debug_mark(CORE_I2C_DEBUG_BIT_MUTEX_RELEASED);
#endif

    status = core_i2c_convert_hal_status(hal_status);
#ifdef I2C_DIAGNOSTIC_TEST
    if (CORE_I2C_OK == status)
    {
        core_i2c_debug_complete();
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
#ifdef I2C_DIAGNOSTIC_TEST
    uint32_t request_start_ms = 0U;
#endif

    if ((CORE_I2C_BUS_MAX <= bus) ||
        (NULL == g_i2c_port[bus].p_i2c_handle) ||
        (NULL == p_data) ||
        (0U == data_size) ||
        ((CORE_I2C_MEM_ADDRESS_8BIT != register_address_size) &&
         (CORE_I2C_MEM_ADDRESS_16BIT != register_address_size)))
    {
        return CORE_I2C_ERROR_PARAMETERS;
    }

#ifdef I2C_DIAGNOSTIC_TEST
    request_start_ms = osKernelGetTickCount();
#endif
    status = core_i2c_take_mutex(bus, timeout_ms);
#ifdef I2C_DIAGNOSTIC_TEST
    core_i2c_debug_begin(
        CORE_I2C_DEBUG_OPERATION_MEM_WRITE, request_start_ms);
#endif
    if (CORE_I2C_OK != status)
    {
#ifdef I2C_DIAGNOSTIC_TEST
        core_i2c_debug_fail(
            CORE_I2C_DEBUG_ERROR_MUTEX_ACQUIRE, UINT32_MAX);
#endif
        return status;
    }
#ifdef I2C_DIAGNOSTIC_TEST
    core_i2c_debug_mark(CORE_I2C_DEBUG_BIT_MUTEX_ACQUIRED);
#endif

#ifdef I2C_DIAGNOSTIC_TEST
    core_i2c_debug_mark(CORE_I2C_DEBUG_BIT_TRANSFER_STARTED);
#endif
    hal_status = HAL_I2C_Mem_Write(
        g_i2c_port[bus].p_i2c_handle,
        device_address,
        register_address,
        core_i2c_convert_mem_address_size(register_address_size),
        (uint8_t *)p_data,
        data_size,
        timeout_ms);
#ifdef I2C_DIAGNOSTIC_TEST
    if (HAL_OK == hal_status)
    {
        core_i2c_debug_mark(CORE_I2C_DEBUG_BIT_TRANSFER_COMPLETE);
    }
    else
    {
        core_i2c_debug_fail(
            CORE_I2C_DEBUG_ERROR_HAL_TRANSFER,
            (uint32_t)hal_status);
    }
#endif
    if (core_i2c_recovery_required(&g_i2c_port[bus], hal_status))
    {
        (void)core_i2c_reinitialize(&g_i2c_port[bus]);
    }

    status = core_i2c_give_mutex(bus);
    if (CORE_I2C_OK != status)
    {
#ifdef I2C_DIAGNOSTIC_TEST
        core_i2c_debug_fail(
            CORE_I2C_DEBUG_ERROR_MUTEX_RELEASE,
            (uint32_t)hal_status);
#endif
        return status;
    }
#ifdef I2C_DIAGNOSTIC_TEST
    core_i2c_debug_mark(CORE_I2C_DEBUG_BIT_MUTEX_RELEASED);
#endif

    status = core_i2c_convert_hal_status(hal_status);
#ifdef I2C_DIAGNOSTIC_TEST
    if (CORE_I2C_OK == status)
    {
        core_i2c_debug_complete();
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
    HAL_StatusTypeDef hal_status = HAL_ERROR;
#ifdef I2C_DIAGNOSTIC_TEST
    uint32_t request_start_ms = 0U;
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

#ifdef I2C_DIAGNOSTIC_TEST
    request_start_ms = osKernelGetTickCount();
#endif
    status = core_i2c_take_mutex(bus, timeout_ms);
#ifdef I2C_DIAGNOSTIC_TEST
    core_i2c_debug_begin(
        CORE_I2C_DEBUG_OPERATION_MEM_READ_DMA, request_start_ms);
#endif
    if (CORE_I2C_OK != status)
    {
#ifdef I2C_DIAGNOSTIC_TEST
        core_i2c_debug_fail(
            CORE_I2C_DEBUG_ERROR_MUTEX_ACQUIRE, UINT32_MAX);
#endif
        return status;
    }
#ifdef I2C_DIAGNOSTIC_TEST
    core_i2c_debug_mark(CORE_I2C_DEBUG_BIT_MUTEX_ACQUIRED);
#endif

    core_i2c_drain_dma_semaphore(p_port);
    p_port->dma_device_address = device_address;
    p_port->dma_state = CORE_I2C_DMA_ACTIVE;

#ifdef I2C_DIAGNOSTIC_TEST
    core_i2c_debug_mark(CORE_I2C_DEBUG_BIT_TRANSFER_STARTED);
#endif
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
        if (core_i2c_recovery_required(p_port, hal_status))
        {
            (void)core_i2c_reinitialize(p_port);
        }
        status = core_i2c_give_mutex(bus);
#ifdef I2C_DIAGNOSTIC_TEST
        if (CORE_I2C_OK == status)
        {
            core_i2c_debug_mark(CORE_I2C_DEBUG_BIT_MUTEX_RELEASED);
            core_i2c_debug_fail(
                CORE_I2C_DEBUG_ERROR_DMA_START,
                (uint32_t)hal_status);
        }
        else
        {
            core_i2c_debug_fail(
                CORE_I2C_DEBUG_ERROR_MUTEX_RELEASE,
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
        core_i2c_debug_fail(
            CORE_I2C_DEBUG_ERROR_DMA_WAIT,
            (uint32_t)hal_status);
#endif
        status = core_i2c_recover_dma_timeout(p_port);
    }
    else
    {
#ifdef I2C_DIAGNOSTIC_TEST
        core_i2c_debug_mark(CORE_I2C_DEBUG_BIT_TRANSFER_COMPLETE);
#endif
        status = (CORE_I2C_DMA_COMPLETE == p_port->dma_state)
            ? CORE_I2C_OK
            : CORE_I2C_ERROR_RESOURCE;
        p_port->dma_state = CORE_I2C_DMA_IDLE;
#ifdef I2C_DIAGNOSTIC_TEST
        if (CORE_I2C_OK != status)
        {
            core_i2c_debug_fail(
                CORE_I2C_DEBUG_ERROR_DMA_RESULT,
                (uint32_t)hal_status);
        }
#endif
    }

    if (CORE_I2C_OK != core_i2c_give_mutex(bus))
    {
#ifdef I2C_DIAGNOSTIC_TEST
        core_i2c_debug_fail(
            CORE_I2C_DEBUG_ERROR_MUTEX_RELEASE,
            (uint32_t)hal_status);
#endif
        return CORE_I2C_ERROR_RESOURCE;
    }
#ifdef I2C_DIAGNOSTIC_TEST
    core_i2c_debug_mark(CORE_I2C_DEBUG_BIT_MUTEX_RELEASED);
#endif

#ifdef I2C_DIAGNOSTIC_TEST
    if (CORE_I2C_OK == status)
    {
        core_i2c_debug_complete();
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

/**
 * @brief Dispatches I2C1 event interrupts to the STM32 HAL.
 */
void I2C1_EV_IRQHandler(void)
{
    HAL_I2C_EV_IRQHandler(&hi2c1);
}

/**
 * @brief Dispatches I2C1 error interrupts to the STM32 HAL.
 */
void I2C1_ER_IRQHandler(void)
{
    HAL_I2C_ER_IRQHandler(&hi2c1);
}

//******************************** Functions ********************************//
