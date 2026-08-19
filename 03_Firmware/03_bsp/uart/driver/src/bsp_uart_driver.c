/******************************************************************************
 * Copyright (C) 2026 Fangzhou Technology, Inc. or its affiliates.
 *
 * All Rights Reserved.
 *
 * @file bsp_uart_driver.c
 *
 * @author YA
 *
 * @brief Receives UART4 DMA data and serializes UART4 transmissions.
 *
 * @version V1.0
 *
 * @note 1 tab == 4 spaces. Keep each line within 80 columns.
 *
 *****************************************************************************/

//******************************** Includes *********************************//

#include "bsp_uart_driver.h"

#include "service_uart_parse.h"
#include "usart.h"

#include "FreeRTOS.h"
#include "queue.h"
#include "task.h"

#include <stddef.h>

//******************************** Includes *********************************//

//******************************** Defines **********************************//

#define BSP_UART_TX_MUTEX_TIMEOUT_MS       50U
#define BSP_UART_TX_FRAME_BITS             10ULL
#define BSP_UART_TX_TIME_SCALE_MS          1000ULL
#define BSP_UART_TX_MARGIN_MS              20ULL

//******************************** Defines **********************************//

//******************************** Functions ********************************//

static uint32_t bsp_uart_advance_head(uint32_t current_position);
static void bsp_uart_notify_from_isr(void);
static uint32_t bsp_uart_tx_timeout_get(uint16_t data_size);
static bool bsp_uart_wait_tx_flag(
    uint32_t flag,
    uint32_t start_ms,
    uint32_t timeout_ms);

//******************************** Functions ********************************//

//******************************** Variables ********************************//

static circular_buffer_t g_uart_circular_buffer = {0};
static osMessageQueueId_t g_parse_mailbox = NULL;
static osMutexId_t g_uart_tx_mutex = NULL;
static volatile uint32_t g_uart_rx_last_error = HAL_UART_ERROR_NONE;
static volatile uint32_t g_uart_rx_error_count = 0U;
static volatile uint32_t g_uart_rx_overrun_count = 0U;
static volatile uint32_t g_uart_rx_framing_count = 0U;
static volatile uint32_t g_uart_rx_noise_count = 0U;
static volatile uint32_t g_uart_rx_parity_count = 0U;
static volatile uint32_t g_uart_rx_recovery_count = 0U;
static volatile uint32_t g_uart_rx_recovery_failure_count = 0U;
static volatile bool g_uart_rx_recovery_pending = false;

//******************************** Variables ********************************//

//******************************** Functions ********************************//

/**
 * @brief Initializes circular DMA reception and its parser mailbox.
 *
 * @param[in] parse_mailbox : Mailbox used to wake the parser service.
 *
 * @return bool : True when the mailbox is registered and DMA is started.
 *
 */
bool bsp_uart_driver_init(const osMessageQueueId_t parse_mailbox)
{
    osMutexAttr_t mutex_attributes = {0};

    if (NULL == parse_mailbox)
    {
        return false;
    }

    mutex_attributes.name = "Uart4TxMutex";
    g_uart_tx_mutex = osMutexNew(&mutex_attributes);
    if (NULL == g_uart_tx_mutex)
    {
        return false;
    }

    mid_circular_buffer_init(&g_uart_circular_buffer);
    g_parse_mailbox = parse_mailbox;
    g_uart_rx_last_error = HAL_UART_ERROR_NONE;
    g_uart_rx_error_count = 0U;
    g_uart_rx_overrun_count = 0U;
    g_uart_rx_framing_count = 0U;
    g_uart_rx_noise_count = 0U;
    g_uart_rx_parity_count = 0U;
    g_uart_rx_recovery_count = 0U;
    g_uart_rx_recovery_failure_count = 0U;
    g_uart_rx_recovery_pending = false;

    if (HAL_OK != HAL_UARTEx_ReceiveToIdle_DMA(
        &huart4,
        g_uart_circular_buffer.data,
        MID_CIRCULAR_BUFFER_SIZE))
    {
        g_parse_mailbox = NULL;
        (void)osMutexDelete(g_uart_tx_mutex);
        g_uart_tx_mutex = NULL;
        return false;
    }

    return true;
}

/**
 * @brief Stops UART DMA and releases all registered driver resources.
 *
 * @param[in] None.
 *
 * @return None.
 *
 */
void bsp_uart_driver_deinit(void)
{
    (void)HAL_UART_DMAStop(&huart4);
    g_parse_mailbox = NULL;
    g_uart_rx_recovery_pending = false;
    mid_circular_buffer_init(&g_uart_circular_buffer);
    if (NULL != g_uart_tx_mutex)
    {
        (void)osMutexDelete(g_uart_tx_mutex);
        g_uart_tx_mutex = NULL;
    }
}

/**
 * @brief Returns the UART DMA circular buffer instance.
 *
 * @param[in] None.
 *
 * @return circular_buffer_t * : Pointer to the receive buffer.
 *
 */
circular_buffer_t *bsp_uart_driver_get_circular_buffer(void)
{
    return &g_uart_circular_buffer;
}

/**
 * @brief Sends one complete UART4 byte sequence without interleaving.
 *
 * @param[in] p_data    : Bytes to transmit.
 * @param[in] data_size : Number of bytes to transmit.
 *
 * @return bool : True when every byte is accepted by the UART HAL.
 */
bool bsp_uart_driver_transmit(
    const uint8_t * const p_data,
    const uint16_t data_size)
{
    uint16_t index = 0U;
    uint32_t start_ms = 0U;
    uint32_t timeout_ms = 0U;
    bool status = false;

    if ((NULL == p_data) || (0U == data_size))
    {
        return false;
    }

    if ((NULL != g_uart_tx_mutex) &&
        (osOK != osMutexAcquire(
            g_uart_tx_mutex,
            BSP_UART_TX_MUTEX_TIMEOUT_MS)))
    {
        return false;
    }

#ifdef AT_TEST
    if (service_at_link_debug_tx_is_active())
    {
        service_at_link_debug_mark(AT_LINK_BIT_UART_MUTEX_ACQUIRED);
    }
#endif

    if (HAL_UART_STATE_READY != huart4.gState)
    {
        goto release_mutex;
    }

    huart4.gState = HAL_UART_STATE_BUSY_TX;
    start_ms = HAL_GetTick();
    timeout_ms = bsp_uart_tx_timeout_get(data_size);
    for (index = 0U; index < data_size; index++)
    {
        if (!bsp_uart_wait_tx_flag(
            UART_FLAG_TXE,
            start_ms,
            timeout_ms))
        {
            goto restore_tx_state;
        }
        huart4.Instance->DR = p_data[index];
    }

    status = bsp_uart_wait_tx_flag(
        UART_FLAG_TC,
        start_ms,
        timeout_ms);
#ifdef AT_TEST
    if (status && service_at_link_debug_tx_is_active())
    {
        service_at_link_debug_mark(AT_LINK_BIT_UART_TX_COMPLETE);
    }
#endif

restore_tx_state:
    huart4.gState = HAL_UART_STATE_READY;

release_mutex:
    if (NULL != g_uart_tx_mutex)
    {
        (void)osMutexRelease(g_uart_tx_mutex);
    }

    return status;
}

bool bsp_uart_driver_receive_maintain(void)
{
    if (!g_uart_rx_recovery_pending)
    {
        return false;
    }

    g_uart_rx_recovery_pending = false;
    mid_circular_buffer_init(&g_uart_circular_buffer);
    if (HAL_OK != HAL_UARTEx_ReceiveToIdle_DMA(
            &huart4,
            g_uart_circular_buffer.data,
            MID_CIRCULAR_BUFFER_SIZE))
    {
        g_uart_rx_recovery_failure_count++;
        g_uart_rx_recovery_pending = true;
        return false;
    }

    g_uart_rx_recovery_count++;
    return true;
}

bool bsp_uart_driver_rx_diagnostic_get(
    bsp_uart_rx_diagnostic_t * const p_diagnostic)
{
    if (NULL == p_diagnostic)
    {
        return false;
    }

    taskENTER_CRITICAL();
    p_diagnostic->last_error = g_uart_rx_last_error;
    p_diagnostic->error_count = g_uart_rx_error_count;
    p_diagnostic->overrun_count = g_uart_rx_overrun_count;
    p_diagnostic->framing_count = g_uart_rx_framing_count;
    p_diagnostic->noise_count = g_uart_rx_noise_count;
    p_diagnostic->parity_count = g_uart_rx_parity_count;
    p_diagnostic->recovery_count = g_uart_rx_recovery_count;
    p_diagnostic->recovery_failure_count =
        g_uart_rx_recovery_failure_count;
    p_diagnostic->recovery_pending = g_uart_rx_recovery_pending;
    taskEXIT_CRITICAL();

    return true;
}

static uint32_t bsp_uart_tx_timeout_get(const uint16_t data_size)
{
    uint64_t transmit_bits = (uint64_t)data_size * BSP_UART_TX_FRAME_BITS;
    uint64_t transmit_ms = 0ULL;

    if (0U == huart4.Init.BaudRate)
    {
        return (uint32_t)BSP_UART_TX_MARGIN_MS;
    }

    transmit_ms =
        ((transmit_bits * BSP_UART_TX_TIME_SCALE_MS) +
         huart4.Init.BaudRate - 1U) /
        huart4.Init.BaudRate;
    return (uint32_t)(transmit_ms + BSP_UART_TX_MARGIN_MS);
}

static bool bsp_uart_wait_tx_flag(
    const uint32_t flag,
    const uint32_t start_ms,
    const uint32_t timeout_ms)
{
    while (RESET == __HAL_UART_GET_FLAG(&huart4, flag))
    {
        if ((HAL_GetTick() - start_ms) >= timeout_ms)
        {
            return false;
        }
    }

    return true;
}

/**
 * @brief Handles a UART DMA half-transfer receive event.
 *
 * @param[in] number_of_data : Current DMA position in bytes.
 *
 * @return None.
 *
 * @note This function runs in interrupt context.
 *
 */
void dma_half_irq_callback(const uint32_t number_of_data)
{
    if (0U != bsp_uart_advance_head(number_of_data))
    {
        bsp_uart_notify_from_isr();
    }
}

/**
 * @brief Handles a UART DMA transfer-complete receive event.
 *
 * @param[in] number_of_data : Current DMA position in bytes.
 *
 * @return None.
 *
 * @note This function runs in interrupt context.
 *
 */
void dma_comp_irq_callback(const uint32_t number_of_data)
{
    if (0U != bsp_uart_advance_head(number_of_data))
    {
        bsp_uart_notify_from_isr();
    }
}

/**
 * @brief Handles a UART idle-line receive event.
 *
 * @param[in] number_of_data : Current DMA position in bytes.
 *
 * @return None.
 *
 * @note This function runs in interrupt context.
 *
 */
void uart_idle_irq_callback(const uint32_t number_of_data)
{
    if (0U != bsp_uart_advance_head(number_of_data))
    {
        bsp_uart_notify_from_isr();
    }
}

/**
 * @brief Advances the receive head to one reported DMA position.
 *
 * Steps:
 *  1. Converts the monotonic head to a physical buffer position.
 *  2. Calculates the forward distance with circular wrap handling.
 *  3. Advances the circular buffer head by the calculated distance.
 *
 * @param[in] current_position : DMA position reported by the HAL.
 *
 * @return uint32_t : Number of newly available receive bytes.
 *
 */
static uint32_t bsp_uart_advance_head(
    const uint32_t current_position)
{
    uint32_t head = 0U;
    uint32_t head_position = 0U;
    uint32_t move_size = 0U;

    if ((0U == current_position) ||
        (MID_CIRCULAR_BUFFER_SIZE < current_position) ||
        !mid_circular_buffer_get_head(
            &g_uart_circular_buffer,
            &head))
    {
        return 0U;
    }

    head_position = head % MID_CIRCULAR_BUFFER_SIZE;
    if (current_position < head_position)
    {
        move_size = current_position +
            MID_CIRCULAR_BUFFER_SIZE - head_position;
    }
    else
    {
        move_size = current_position - head_position;
    }

    if ((0U != move_size) &&
        !mid_circular_buffer_head_increment(
            &g_uart_circular_buffer,
            move_size))
    {
        return 0U;
    }

    return move_size;
}

/**
 * @brief Wakes the parser thread after UART data becomes available.
 *
 * @param[in] None.
 *
 * @return None.
 *
 * @note This function runs in interrupt context and may request a yield.
 *
 */
static void bsp_uart_notify_from_isr(void)
{
    BaseType_t higher_priority_task_woken = pdFALSE;
    uint32_t notify_value = BSP_UART_PARSE_NOTIFY_VALUE;

    if (NULL == g_parse_mailbox)
    {
        return;
    }

    (void)xQueueOverwriteFromISR(
        (QueueHandle_t)g_parse_mailbox,
        &notify_value,
        &higher_priority_task_woken);
    portYIELD_FROM_ISR(higher_priority_task_woken);
}

/**
 * @brief Dispatches a HAL receive event by its DMA buffer position.
 *
 * @param[in] p_uart_handle : UART handle that generated the event.
 * @param[in] size          : Current receive position in the DMA buffer.
 *
 * @return None.
 *
 * @note This HAL callback runs in interrupt context.
 *
 */
void HAL_UARTEx_RxEventCallback(
    UART_HandleTypeDef * const p_uart_handle,
    const uint16_t size)
{
    if ((NULL == p_uart_handle) ||
        (UART4 != p_uart_handle->Instance))
    {
        return;
    }

    if ((MID_CIRCULAR_BUFFER_SIZE / 2U) == size)
    {
        dma_half_irq_callback(size);
    }
    else if (MID_CIRCULAR_BUFFER_SIZE == size)
    {
        dma_comp_irq_callback(size);
    }
    else
    {
        uart_idle_irq_callback(size);
    }
}

void HAL_UART_ErrorCallback(
    UART_HandleTypeDef * const p_uart_handle)
{
    uint32_t error = HAL_UART_ERROR_NONE;

    if ((NULL == p_uart_handle) ||
        (UART4 != p_uart_handle->Instance))
    {
        return;
    }

    error = p_uart_handle->ErrorCode;
    g_uart_rx_last_error = error;
    g_uart_rx_error_count++;
    if (0U != (error & HAL_UART_ERROR_ORE))
    {
        g_uart_rx_overrun_count++;
    }
    if (0U != (error & HAL_UART_ERROR_FE))
    {
        g_uart_rx_framing_count++;
    }
    if (0U != (error & HAL_UART_ERROR_NE))
    {
        g_uart_rx_noise_count++;
    }
    if (0U != (error & HAL_UART_ERROR_PE))
    {
        g_uart_rx_parity_count++;
    }
    g_uart_rx_recovery_pending = true;
    bsp_uart_notify_from_isr();
}

//******************************** Functions ********************************//
