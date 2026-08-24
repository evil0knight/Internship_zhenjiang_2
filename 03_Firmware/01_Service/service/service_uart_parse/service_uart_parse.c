/******************************************************************************
 * Copyright (C) 2026 Fangzhou Technology, Inc. or its affiliates.
 *
 * All Rights Reserved.
 *
 * @file service_uart_parse.c
 *
 * @author YA | R&D Dept. | Fangzhou Technology
 *
 * @brief Implement binary-frame and AT-command UART stream parsing.
 *
 * @version V2.0 2026-07-22
 *
 * @note 1 tab == 4 spaces. Keep each line within 80 columns.
 *
 *****************************************************************************/

//******************************** Includes *********************************//

#include "service_uart_parse.h"

#include "bsp_uart_driver.h"
#include "system_health.h"
#ifdef AT_TEST
#include "jy901s_handler.h"
#include "temp_dept_handler.h"
#endif

#include "FreeRTOS.h"
#include "queue.h"

#include <stddef.h>
#include <string.h>

//******************************** Includes *********************************//

//******************************** Defines **********************************//

#define SERVICE_UART_CRC_INIT              0xFFFFU
#define SERVICE_UART_CRC_POLYNOMIAL        0x1021U
#define SERVICE_UART_CONTROL_AXIS_LIMIT    1000
#define SERVICE_UART_CONTROL_ANGLE_LIMIT   4500
#define SERVICE_UART_CONTROL_YAW_LIMIT     18000
#define SERVICE_UART_CONTROL_FLAGS_MASK    0x0FU
#define SERVICE_UART_CONTROL_GEAR_MAX      2U
#define SERVICE_UART_FRAME_FIXED_SIZE      10U
#define SERVICE_UART_FRAME_MAX_SIZE        \
    (SERVICE_UART_FRAME_FIXED_SIZE + SERVICE_UART_PAYLOAD_MAX_SIZE)
#define SERVICE_UART_AT_TIMEOUT_MS         500U
#define SERVICE_UART_POLL_PERIOD_MS        50U

#define SERVICE_UART_RESPONSE_BUSY         "ERROR:BUSY\r\n"
#define SERVICE_UART_RESPONSE_LINE_LONG    "ERROR:LINE_TOO_LONG\r\n"
#define SERVICE_UART_RESPONSE_SYNTAX       "ERROR:SYNTAX\r\n"
#define SERVICE_UART_RESPONSE_TIMEOUT      "ERROR:TIMEOUT\r\n"
#ifdef AT_TEST
#define SERVICE_UART_TEST_STAGE_RESPONSE   \
    "+TESTSTAGE:BITS=0x00000000,STACK=0x00000000\r\n"
#define SERVICE_UART_TEST_STAGE_BITS_INDEX 18U
#define SERVICE_UART_TEST_STAGE_STACK_INDEX 35U
#define SERVICE_UART_HEX_DIGIT_COUNT       8U
#endif

//******************************** Defines **********************************//

//******************************** Typedef **********************************//

typedef enum
{
    SERVICE_UART_WAIT_START = 0,
    SERVICE_UART_WAIT_BINARY_SOF2,
    SERVICE_UART_READ_BINARY_HEADER,
    SERVICE_UART_READ_BINARY_PAYLOAD,
    SERVICE_UART_READ_BINARY_CRC,
    SERVICE_UART_WAIT_AT_T,
    SERVICE_UART_READ_AT_LINE,
    SERVICE_UART_DISCARD_AT_LINE
} service_uart_parse_state_t;

//******************************** Typedef **********************************//

//******************************** Functions ********************************//

static void service_uart_parse_byte(uint8_t data);
static void service_uart_parse_idle_byte(uint8_t data);
static void service_uart_parse_binary_header(uint8_t data);
static void service_uart_parse_binary_payload(uint8_t data);
static void service_uart_parse_binary_crc(uint8_t data);
static void service_uart_parse_at_byte(uint8_t data);
static void service_uart_publish_at_line(void);
static void service_uart_check_at_timeout(void);
static void service_uart_parser_reset(void);
static uint8_t service_uart_ascii_to_upper(uint8_t data);
static uint16_t service_uart_crc16_update(
    uint16_t crc,
    uint8_t data);
static uint16_t service_uart_read_u16_le(const uint8_t *p_data);
static int16_t service_uart_read_i16_le(const uint8_t *p_data);
static int32_t service_uart_read_i32_le(const uint8_t *p_data);
static bool service_uart_decode_control(
    const service_uart_frame_t *p_frame,
    auv_control_command_t *p_command);
static void service_uart_publish_control(
    const service_uart_frame_t *p_frame);
#ifdef AT_TEST
static void service_uart_write_hex32(char *p_output, uint32_t value);
static void service_uart_send_test_stage(void);
static bool service_uart_debug_append_text(
    char *p_output,
    uint32_t output_size,
    uint32_t *p_index,
    const char *p_text);
static bool service_uart_debug_append_hex32(
    char *p_output,
    uint32_t output_size,
    uint32_t *p_index,
    uint32_t value);
static void service_uart_send_parameter_debug(void);
#endif

//******************************** Functions ********************************//

//******************************** Variables ********************************//

static osMessageQueueId_t g_parse_mailbox = NULL;
static osMessageQueueId_t g_control_mailbox = NULL;
static osMessageQueueId_t g_parameter_queue = NULL;
static circular_buffer_t *g_circular_buffer = NULL;
static service_uart_parse_state_t g_parse_state =
    SERVICE_UART_WAIT_START;
static service_uart_frame_t g_receive_frame = {0};
static uint8_t g_header_data[SERVICE_UART_HEADER_SIZE] = {0};
static uint16_t g_header_index = 0U;
static uint16_t g_payload_index = 0U;
static uint16_t g_crc_index = 0U;
static uint16_t g_calculated_crc = SERVICE_UART_CRC_INIT;
static uint16_t g_received_crc = 0U;
static char g_at_line[SERVICE_UART_AT_LINE_MAX_SIZE] = {0};
static uint16_t g_at_line_index = 0U;
static uint32_t g_at_last_byte_ms = 0U;
#ifdef AT_TEST
volatile uint32_t g_at_link_debug_bits = 0U;
volatile uint32_t g_uart_parse_debug_loop_count = 0U;
volatile uint32_t g_control_debug_loop_count = 0U;
static volatile bool g_at_link_debug_tx_active = false;
static volatile uint32_t g_test_handler_debug_bits = 0U;
static volatile uint32_t g_test_handler_stack_free = UINT32_MAX;
volatile uint32_t g_parameter_thread_debug_bits = 0U;
volatile uint32_t g_parameter_thread_debug_loop_count = 0U;
static osThreadId_t g_parameter_thread_debug_id = NULL;
static char g_parameter_debug_response[256] = {0};
#endif
#ifdef CONTROL_LINK_DIAGNOSTIC_TEST
volatile uint32_t g_control_link_debug_bits = 0U;
volatile uint32_t g_control_link_debug_error =
    CONTROL_LINK_ERROR_NONE;
volatile uint32_t g_control_link_debug_complete_count = 0U;
volatile uint32_t g_control_link_debug_frame_count = 0U;
volatile uint32_t g_control_link_debug_progress_ms = 0U;
#endif

//******************************** Variables ********************************//

//******************************** Functions ********************************//

#ifdef AT_TEST
void service_at_link_debug_begin(void)
{
    taskENTER_CRITICAL();
    g_at_link_debug_bits = 0U;
    g_at_link_debug_tx_active = false;
    taskEXIT_CRITICAL();
}

void service_uart_parse_debug_heartbeat(void)
{
    g_uart_parse_debug_loop_count++;
}

void service_control_debug_heartbeat(void)
{
    g_control_debug_loop_count++;
}

void service_at_link_debug_mark(const uint32_t bits)
{
    taskENTER_CRITICAL();
    g_at_link_debug_bits |= bits;
    taskEXIT_CRITICAL();
}

uint32_t service_at_link_debug_get(void)
{
    uint32_t bits = 0U;

    taskENTER_CRITICAL();
    bits = g_at_link_debug_bits;
    taskEXIT_CRITICAL();
    return bits;
}

void service_at_link_debug_tx_set_active(const bool active)
{
    taskENTER_CRITICAL();
    g_at_link_debug_tx_active = active;
    taskEXIT_CRITICAL();
}

bool service_at_link_debug_tx_is_active(void)
{
    return g_at_link_debug_tx_active;
}

void service_test_handler_debug_begin(const uint32_t stack_free_bytes)
{
    taskENTER_CRITICAL();
    g_test_handler_debug_bits = TEST_HANDLER_BIT_ENTERED;
    g_test_handler_stack_free = stack_free_bytes;
    taskEXIT_CRITICAL();
}

void service_test_handler_debug_mark(
    const uint32_t bits,
    const uint32_t stack_free_bytes)
{
    taskENTER_CRITICAL();
    g_test_handler_debug_bits |= bits;
    if (stack_free_bytes < g_test_handler_stack_free)
    {
        g_test_handler_stack_free = stack_free_bytes;
    }
    taskEXIT_CRITICAL();
}

uint32_t service_test_handler_debug_bits_get(void)
{
    return g_test_handler_debug_bits;
}

uint32_t service_test_handler_debug_stack_get(void)
{
    return g_test_handler_stack_free;
}

void service_parameter_thread_debug_register(
    const osThreadId_t thread_id)
{
    taskENTER_CRITICAL();
    g_parameter_thread_debug_id = thread_id;
    g_parameter_thread_debug_bits = 0U;
    g_parameter_thread_debug_loop_count = 0U;
    taskEXIT_CRITICAL();
}

void service_parameter_thread_debug_iteration_begin(void)
{
    taskENTER_CRITICAL();
    g_parameter_thread_debug_bits =
        PARAMETER_THREAD_BIT_QUEUE_WAIT;
    taskEXIT_CRITICAL();
}

void service_parameter_thread_debug_mark(const uint32_t bits)
{
    taskENTER_CRITICAL();
    g_parameter_thread_debug_bits |= bits;
    taskEXIT_CRITICAL();
}

void service_parameter_thread_debug_iteration_complete(void)
{
    taskENTER_CRITICAL();
    g_parameter_thread_debug_loop_count++;
    g_parameter_thread_debug_bits = 0U;
    taskEXIT_CRITICAL();
}

static void service_uart_write_hex32(
    char * const p_output,
    const uint32_t value)
{
    static const char hex_digits[] = "0123456789ABCDEF";
    uint32_t index = 0U;

    for (index = 0U; index < SERVICE_UART_HEX_DIGIT_COUNT; index++)
    {
        uint32_t shift = 28U - (index * 4U);
        p_output[index] = hex_digits[(value >> shift) & 0x0FU];
    }
}

static void service_uart_send_test_stage(void)
{
    char response[] = SERVICE_UART_TEST_STAGE_RESPONSE;

    service_uart_write_hex32(
        &response[SERVICE_UART_TEST_STAGE_BITS_INDEX],
        service_test_handler_debug_bits_get());
    service_uart_write_hex32(
        &response[SERVICE_UART_TEST_STAGE_STACK_INDEX],
        service_test_handler_debug_stack_get());
    (void)service_uart_send_text(response);
}

static bool service_uart_debug_append_text(
    char * const p_output,
    const uint32_t output_size,
    uint32_t * const p_index,
    const char * const p_text)
{
    size_t text_length = 0U;

    if ((NULL == p_output) || (NULL == p_index) || (NULL == p_text))
    {
        return false;
    }
    text_length = strlen(p_text);
    if ((output_size <= *p_index) ||
        (text_length >= (output_size - *p_index)))
    {
        return false;
    }
    (void)memcpy(&p_output[*p_index], p_text, text_length);
    *p_index += (uint32_t)text_length;
    p_output[*p_index] = '\0';
    return true;
}

static bool service_uart_debug_append_hex32(
    char * const p_output,
    const uint32_t output_size,
    uint32_t * const p_index,
    const uint32_t value)
{
    if ((NULL == p_output) || (NULL == p_index) ||
        (output_size <= *p_index) ||
        (SERVICE_UART_HEX_DIGIT_COUNT >= (output_size - *p_index)))
    {
        return false;
    }
    service_uart_write_hex32(&p_output[*p_index], value);
    *p_index += SERVICE_UART_HEX_DIGIT_COUNT;
    p_output[*p_index] = '\0';
    return true;
}

static void service_uart_send_parameter_debug(void)
{
    uint32_t index = 0U;
    uint32_t bits = 0U;
    uint32_t loop_count = 0U;
    uint32_t state = (uint32_t)osThreadError;
    uint32_t stack_free = 0U;
    uint32_t queue_count = osMessageQueueGetCount(g_parameter_queue);
    uint32_t queue_space = osMessageQueueGetSpace(g_parameter_queue);
    uint32_t parse_loops = g_uart_parse_debug_loop_count;
    uint32_t control_loops = g_control_debug_loop_count;
    uint32_t temp_bits = g_temp_depth_thread_debug_bits;
    uint32_t temp_loops = g_temp_depth_thread_debug_loop_count;
    uint32_t imu_bits = g_jy901s_thread_debug_bits;
    uint32_t imu_loops = g_jy901s_thread_debug_loop_count;
    osThreadId_t thread_id = NULL;

    taskENTER_CRITICAL();
    bits = g_parameter_thread_debug_bits;
    loop_count = g_parameter_thread_debug_loop_count;
    thread_id = g_parameter_thread_debug_id;
    taskEXIT_CRITICAL();
    if (NULL != thread_id)
    {
        state = (uint32_t)osThreadGetState(thread_id);
        stack_free = osThreadGetStackSpace(thread_id);
    }

    g_parameter_debug_response[0] = '\0';
    if (!service_uart_debug_append_text(
            g_parameter_debug_response,
            sizeof(g_parameter_debug_response),
            &index,
            "+PARAMDBG:BITS=0x") ||
        !service_uart_debug_append_hex32(
            g_parameter_debug_response,
            sizeof(g_parameter_debug_response),
            &index,
            bits) ||
        !service_uart_debug_append_text(
            g_parameter_debug_response,
            sizeof(g_parameter_debug_response),
            &index,
            ",LOOPS=0x") ||
        !service_uart_debug_append_hex32(
            g_parameter_debug_response,
            sizeof(g_parameter_debug_response),
            &index,
            loop_count) ||
        !service_uart_debug_append_text(
            g_parameter_debug_response,
            sizeof(g_parameter_debug_response),
            &index,
            ",STATE=0x") ||
        !service_uart_debug_append_hex32(
            g_parameter_debug_response,
            sizeof(g_parameter_debug_response),
            &index,
            state) ||
        !service_uart_debug_append_text(
            g_parameter_debug_response,
            sizeof(g_parameter_debug_response),
            &index,
            ",STACK=0x") ||
        !service_uart_debug_append_hex32(
            g_parameter_debug_response,
            sizeof(g_parameter_debug_response),
            &index,
            stack_free) ||
        !service_uart_debug_append_text(
            g_parameter_debug_response,
            sizeof(g_parameter_debug_response),
            &index,
            ",QCOUNT=0x") ||
        !service_uart_debug_append_hex32(
            g_parameter_debug_response,
            sizeof(g_parameter_debug_response),
            &index,
            queue_count) ||
        !service_uart_debug_append_text(
            g_parameter_debug_response,
            sizeof(g_parameter_debug_response),
            &index,
            ",QSPACE=0x") ||
        !service_uart_debug_append_hex32(
            g_parameter_debug_response,
            sizeof(g_parameter_debug_response),
            &index,
            queue_space) ||
        !service_uart_debug_append_text(
            g_parameter_debug_response,
            sizeof(g_parameter_debug_response),
            &index,
            ",PARSE=0x") ||
        !service_uart_debug_append_hex32(
            g_parameter_debug_response,
            sizeof(g_parameter_debug_response),
            &index,
            parse_loops) ||
        !service_uart_debug_append_text(
            g_parameter_debug_response,
            sizeof(g_parameter_debug_response),
            &index,
            ",CTRL=0x") ||
        !service_uart_debug_append_hex32(
            g_parameter_debug_response,
            sizeof(g_parameter_debug_response),
            &index,
            control_loops) ||
        !service_uart_debug_append_text(
            g_parameter_debug_response,
            sizeof(g_parameter_debug_response),
            &index,
            ",TEMP=0x") ||
        !service_uart_debug_append_hex32(
            g_parameter_debug_response,
            sizeof(g_parameter_debug_response),
            &index,
            temp_bits) ||
        !service_uart_debug_append_text(
            g_parameter_debug_response,
            sizeof(g_parameter_debug_response),
            &index,
            ",TLOOPS=0x") ||
        !service_uart_debug_append_hex32(
            g_parameter_debug_response,
            sizeof(g_parameter_debug_response),
            &index,
            temp_loops) ||
        !service_uart_debug_append_text(
            g_parameter_debug_response,
            sizeof(g_parameter_debug_response),
            &index,
            ",IMU=0x") ||
        !service_uart_debug_append_hex32(
            g_parameter_debug_response,
            sizeof(g_parameter_debug_response),
            &index,
            imu_bits) ||
        !service_uart_debug_append_text(
            g_parameter_debug_response,
            sizeof(g_parameter_debug_response),
            &index,
            ",ILOOPS=0x") ||
        !service_uart_debug_append_hex32(
            g_parameter_debug_response,
            sizeof(g_parameter_debug_response),
            &index,
            imu_loops) ||
        !service_uart_debug_append_text(
            g_parameter_debug_response,
            sizeof(g_parameter_debug_response),
            &index,
            "\r\n"))
    {
        return;
    }
    (void)service_uart_send_text(g_parameter_debug_response);
}
#endif

#ifdef CONTROL_LINK_DIAGNOSTIC_TEST
void service_control_link_debug_mark(
    const uint32_t bits)
{
    taskENTER_CRITICAL();
    g_control_link_debug_bits |= bits;
    g_control_link_debug_progress_ms = osKernelGetTickCount();
    taskEXIT_CRITICAL();
}

void service_control_link_debug_fail(
    const control_link_diagnostic_error_t error)
{
    taskENTER_CRITICAL();
    g_control_link_debug_error = (uint32_t)error;
    g_control_link_debug_progress_ms = osKernelGetTickCount();
    taskEXIT_CRITICAL();
}

void service_control_link_debug_complete(void)
{
    taskENTER_CRITICAL();
    g_control_link_debug_complete_count++;
    g_control_link_debug_bits = 0U;
    g_control_link_debug_error = CONTROL_LINK_ERROR_NONE;
    g_control_link_debug_progress_ms = osKernelGetTickCount();
    taskEXIT_CRITICAL();
}
#endif

/**
 * @brief Register UART parser resources and reset both protocol states.
 *        注册 UART 解析资源并复位两种协议状态。
 * @param[in] parse_mailbox ISR-to-parser notification mailbox.
 * @param[in] control_mailbox Latest-control overwrite mailbox.
 * @param[in] parameter_queue AT-command FIFO queue.
 * @param[in] p_circular_buffer UART DMA circular buffer.
 * @param[out] None.
 * @return true on success, otherwise false.
 */
bool service_uart_parse_init(
    const osMessageQueueId_t parse_mailbox,
    const osMessageQueueId_t control_mailbox,
    const osMessageQueueId_t parameter_queue,
    circular_buffer_t * const p_circular_buffer)
{
    if ((NULL == parse_mailbox) ||
        (NULL == control_mailbox) ||
        (NULL == parameter_queue) ||
        (NULL == p_circular_buffer))
    {
        return false;
    }

    g_parse_mailbox = parse_mailbox;
    g_control_mailbox = control_mailbox;
    g_parameter_queue = parameter_queue;
    g_circular_buffer = p_circular_buffer;
    service_uart_parser_reset();

    return true;
}

/**
 * @brief Release UART parser resources and reset protocol state.
 *        释放 UART 解析资源并复位协议状态。
 * @param[in] None.
 * @param[out] None.
 * @return None.
 */
void service_uart_parse_deinit(void)
{
    g_parse_mailbox = NULL;
    g_control_mailbox = NULL;
    g_parameter_queue = NULL;
    g_circular_buffer = NULL;
    service_uart_parser_reset();
}

/**
 * @brief Encode and transmit one binary UART frame.
 *        编码并发送一个二进制 UART 帧。
 * @param[in] message_type Binary message type.
 * @param[in] sequence Frame sequence.
 * @param[in] p_payload Payload bytes or NULL for an empty payload.
 * @param[in] payload_length Payload byte count.
 * @param[out] None.
 * @return true on success, otherwise false.
 */
bool service_uart_send_frame(
    const auv_uart_message_type_t message_type,
    const uint16_t sequence,
    const uint8_t * const p_payload,
    const uint16_t payload_length)
{
    uint8_t frame[SERVICE_UART_FRAME_MAX_SIZE] = {0};
    uint16_t crc = SERVICE_UART_CRC_INIT;
    uint16_t crc_offset = 0U;
    uint16_t index = 0U;

    if ((SERVICE_UART_PAYLOAD_MAX_SIZE < payload_length) ||
        ((0U != payload_length) && (NULL == p_payload)))
    {
        return false;
    }

    frame[0] = SERVICE_UART_SOF1;
    frame[1] = SERVICE_UART_SOF2;
    frame[2] = SERVICE_UART_PROTOCOL_VERSION;
    frame[3] = (uint8_t)message_type;
    frame[4] = (uint8_t)(sequence & 0xFFU);
    frame[5] = (uint8_t)(sequence >> 8U);
    frame[6] = (uint8_t)(payload_length & 0xFFU);
    frame[7] = (uint8_t)(payload_length >> 8U);
    if (0U != payload_length)
    {
        (void)memcpy(&frame[8], p_payload, payload_length);
    }

    crc_offset = (uint16_t)(8U + payload_length);
    for (index = 2U; index < crc_offset; index++)
    {
        crc = service_uart_crc16_update(crc, frame[index]);
    }
    frame[crc_offset] = (uint8_t)(crc & 0xFFU);
    frame[crc_offset + 1U] = (uint8_t)(crc >> 8U);

    return bsp_uart_driver_transmit(
        frame,
        (uint16_t)(crc_offset + 2U));
}

/**
 * @brief Transmit one zero-terminated AT response string.
 *        发送一条以零结尾的 AT 响应字符串。
 * @param[in] p_text Zero-terminated response text.
 * @param[out] None.
 * @return true on success, otherwise false.
 */
bool service_uart_send_text(const char * const p_text)
{
    size_t text_length = 0U;

    if (NULL == p_text)
    {
        return false;
    }

    text_length = strlen(p_text);
    if ((0U == text_length) || (UINT16_MAX < text_length))
    {
        return false;
    }

    return bsp_uart_driver_transmit(
        (const uint8_t *)p_text,
        (uint16_t)text_length);
}

/**
 * @brief Wait for UART notifications and parse all buffered bytes.
 *        等待 UART 通知并解析缓冲区中的全部字节。
 * @param[in] p_argument Unused task argument.
 * @param[out] None.
 * @return None.
 */
void service_uart_parse_thread(void *p_argument)
{
    uint8_t data = 0U;
    uint32_t notify_value = 0U;

    (void)p_argument;
    for (;;)
    {
#ifdef AT_TEST
        service_uart_parse_debug_heartbeat();
#endif
        system_health_mark(SYSTEM_TASK_UART_PARSE,
            SYSTEM_STAGE_UART_WAIT,
            SYSTEM_TRACE_STAGE(SYSTEM_STAGE_UART_WAIT));
        (void)osMessageQueueGet(
            g_parse_mailbox,
            &notify_value,
            NULL,
            SERVICE_UART_POLL_PERIOD_MS);

        system_health_mark(SYSTEM_TASK_UART_PARSE,
            SYSTEM_STAGE_UART_DMA,
            SYSTEM_TRACE_STAGE(SYSTEM_STAGE_UART_DMA));
        if (bsp_uart_driver_receive_maintain())
        {
            service_uart_parser_reset();
        }

        system_health_mark(SYSTEM_TASK_UART_PARSE,
            SYSTEM_STAGE_UART_READ,
            SYSTEM_TRACE_STAGE(SYSTEM_STAGE_UART_READ));
        while (mid_circular_buffer_read(g_circular_buffer, &data))
        {
            system_health_mark(SYSTEM_TASK_UART_PARSE,
                SYSTEM_STAGE_UART_PARSE,
                SYSTEM_TRACE_STAGE(SYSTEM_STAGE_UART_PARSE));
            service_uart_parse_byte(data);
        }

        service_uart_check_at_timeout();
        system_health_mark(SYSTEM_TASK_UART_PARSE,
            SYSTEM_STAGE_UART_COMPLETE,
            SYSTEM_TRACE_STAGE(SYSTEM_STAGE_UART_COMPLETE));
        system_health_heartbeat(SYSTEM_TASK_UART_PARSE);
    }
}

/**
 * @brief Dispatch one validated binary frame by message type.
 *        按消息类型分发一个已通过校验的二进制帧。
 * @param[in] p_frame Validated binary frame.
 * @param[out] None.
 * @return None.
 */
void service_uart_frame_received(
    const service_uart_frame_t * const p_frame)
{
    if (NULL == p_frame)
    {
        return;
    }

    switch ((auv_uart_message_type_t)p_frame->message_type)
    {
        case AUV_UART_MSG_CONTROL:
#ifdef CONTROL_LINK_DIAGNOSTIC_TEST
            g_control_link_debug_frame_count++;
            service_control_link_debug_mark(
                CONTROL_LINK_BIT_CONTROL_TYPE);
#endif
            service_uart_publish_control(p_frame);
            break;

        case AUV_UART_MSG_HEARTBEAT:
        case AUV_UART_MSG_TELEMETRY:
        default:
            break;
    }
}

/**
 * @brief Route one byte to the active binary or AT parser state.
 *        将一个字节送入当前二进制或 AT 解析状态。
 * @param[in] data Next UART byte.
 * @param[out] None.
 * @return None.
 */
static void service_uart_parse_byte(const uint8_t data)
{
    switch (g_parse_state)
    {
        case SERVICE_UART_WAIT_START:
            service_uart_parse_idle_byte(data);
            break;

        case SERVICE_UART_WAIT_BINARY_SOF2:
            if (SERVICE_UART_SOF2 == data)
            {
#ifdef CONTROL_LINK_DIAGNOSTIC_TEST
                service_control_link_debug_mark(CONTROL_LINK_BIT_SOF2);
#endif
                g_parse_state = SERVICE_UART_READ_BINARY_HEADER;
                g_calculated_crc = SERVICE_UART_CRC_INIT;
            }
            else
            {
#ifdef CONTROL_LINK_DIAGNOSTIC_TEST
                service_control_link_debug_fail(CONTROL_LINK_ERROR_SOF2);
#endif
                service_uart_parser_reset();
                service_uart_parse_idle_byte(data);
            }
            break;

        case SERVICE_UART_READ_BINARY_HEADER:
            service_uart_parse_binary_header(data);
            break;

        case SERVICE_UART_READ_BINARY_PAYLOAD:
            service_uart_parse_binary_payload(data);
            break;

        case SERVICE_UART_READ_BINARY_CRC:
            service_uart_parse_binary_crc(data);
            break;

        case SERVICE_UART_WAIT_AT_T:
        case SERVICE_UART_READ_AT_LINE:
        case SERVICE_UART_DISCARD_AT_LINE:
            service_uart_parse_at_byte(data);
            break;

        default:
            service_uart_parser_reset();
            break;
    }
}

/**
 * @brief Detect the first byte of a binary frame or AT command.
 *        检测二进制帧或 AT 命令的首字节。
 * @param[in] data Candidate first byte.
 * @param[out] None.
 * @return None.
 */
static void service_uart_parse_idle_byte(const uint8_t data)
{
    if (SERVICE_UART_SOF1 == data)
    {
#ifdef CONTROL_LINK_DIAGNOSTIC_TEST
        taskENTER_CRITICAL();
        g_control_link_debug_bits = CONTROL_LINK_BIT_SOF1;
        g_control_link_debug_error = CONTROL_LINK_ERROR_NONE;
        g_control_link_debug_progress_ms = osKernelGetTickCount();
        taskEXIT_CRITICAL();
#endif
        g_parse_state = SERVICE_UART_WAIT_BINARY_SOF2;
    }
    else if (('A' == data) || ('a' == data))
    {
        g_at_line[0] = 'A';
        g_at_line_index = 1U;
        g_at_last_byte_ms = osKernelGetTickCount();
        g_parse_state = SERVICE_UART_WAIT_AT_T;
    }
}

/**
 * @brief Decode one binary header byte and validate the complete header.
 *        解码一个二进制帧头字节并校验完整帧头。
 * @param[in] data Next header byte.
 * @param[out] None.
 * @return None.
 */
static void service_uart_parse_binary_header(const uint8_t data)
{
    g_header_data[g_header_index] = data;
    g_header_index++;
    g_calculated_crc = service_uart_crc16_update(
        g_calculated_crc,
        data);

    if (SERVICE_UART_HEADER_SIZE > g_header_index)
    {
        return;
    }

    g_receive_frame.version = g_header_data[0];
    g_receive_frame.message_type = g_header_data[1];
    g_receive_frame.sequence = service_uart_read_u16_le(
        &g_header_data[2]);
    g_receive_frame.payload_length = service_uart_read_u16_le(
        &g_header_data[4]);

    if ((SERVICE_UART_PROTOCOL_VERSION != g_receive_frame.version) ||
        (SERVICE_UART_PAYLOAD_MAX_SIZE <
         g_receive_frame.payload_length))
    {
#ifdef CONTROL_LINK_DIAGNOSTIC_TEST
        service_control_link_debug_fail(CONTROL_LINK_ERROR_HEADER);
#endif
        service_uart_parser_reset();
        return;
    }

#ifdef CONTROL_LINK_DIAGNOSTIC_TEST
    service_control_link_debug_mark(CONTROL_LINK_BIT_HEADER_VALID);
#endif

    g_parse_state = (0U == g_receive_frame.payload_length)
        ? SERVICE_UART_READ_BINARY_CRC
        : SERVICE_UART_READ_BINARY_PAYLOAD;
}

/**
 * @brief Store one binary payload byte and advance to CRC when complete.
 *        保存一个二进制 Payload 字节，完成后进入 CRC 状态。
 * @param[in] data Next payload byte.
 * @param[out] None.
 * @return None.
 */
static void service_uart_parse_binary_payload(const uint8_t data)
{
    g_receive_frame.payload[g_payload_index] = data;
    g_payload_index++;
    g_calculated_crc = service_uart_crc16_update(
        g_calculated_crc,
        data);

    if (g_receive_frame.payload_length <= g_payload_index)
    {
        g_parse_state = SERVICE_UART_READ_BINARY_CRC;
    }
}

/**
 * @brief Store and validate the little-endian binary frame CRC.
 *        保存并校验二进制帧的小端 CRC。
 * @param[in] data Next CRC byte.
 * @param[out] None.
 * @return None.
 */
static void service_uart_parse_binary_crc(const uint8_t data)
{
    if (0U == g_crc_index)
    {
        g_received_crc = data;
        g_crc_index = 1U;
        return;
    }

    g_received_crc |= (uint16_t)((uint16_t)data << 8U);
    if (g_received_crc == g_calculated_crc)
    {
#ifdef CONTROL_LINK_DIAGNOSTIC_TEST
        service_control_link_debug_mark(CONTROL_LINK_BIT_CRC_VALID);
#endif
        service_uart_frame_received(&g_receive_frame);
    }
#ifdef CONTROL_LINK_DIAGNOSTIC_TEST
    else
    {
        service_control_link_debug_fail(CONTROL_LINK_ERROR_CRC);
    }
#endif

    service_uart_parser_reset();
}

/**
 * @brief Collect one AT byte, line terminator, or discard state.
 *        处理一个 AT 文本、结束符或丢弃状态字节。
 * @param[in] data Next AT stream byte.
 * @param[out] None.
 * @return None.
 */
static void service_uart_parse_at_byte(const uint8_t data)
{
    if (SERVICE_UART_WAIT_AT_T == g_parse_state)
    {
        if (('T' == data) || ('t' == data))
        {
            g_at_line[g_at_line_index] = 'T';
            g_at_line_index++;
            g_at_last_byte_ms = osKernelGetTickCount();
            g_parse_state = SERVICE_UART_READ_AT_LINE;
            return;
        }

        (void)service_uart_send_text(SERVICE_UART_RESPONSE_SYNTAX);
        service_uart_parser_reset();
        service_uart_parse_idle_byte(data);
        return;
    }

    g_at_last_byte_ms = osKernelGetTickCount();
    if (SERVICE_UART_DISCARD_AT_LINE == g_parse_state)
    {
        if (('\r' == data) || ('\n' == data))
        {
            (void)service_uart_send_text(
                SERVICE_UART_RESPONSE_LINE_LONG);
            service_uart_parser_reset();
        }
        else if (SERVICE_UART_SOF1 == data)
        {
            service_uart_parser_reset();
            service_uart_parse_idle_byte(data);
        }
        return;
    }

    if (('\r' == data) || ('\n' == data))
    {
        service_uart_publish_at_line();
        service_uart_parser_reset();
        return;
    }

    if ((0x20U > data) || (0x7EU < data))
    {
        (void)service_uart_send_text(SERVICE_UART_RESPONSE_SYNTAX);
        service_uart_parser_reset();
        service_uart_parse_idle_byte(data);
        return;
    }

    if ((SERVICE_UART_AT_LINE_MAX_SIZE - 1U) <= g_at_line_index)
    {
        g_parse_state = SERVICE_UART_DISCARD_AT_LINE;
        return;
    }

    g_at_line[g_at_line_index] =
        (char)service_uart_ascii_to_upper(data);
    g_at_line_index++;
}

/**
 * @brief Queue one complete AT line for the parameter service.
 *        将一条完整 AT 行投递给参数服务。
 * @param[in] None.
 * @param[out] None.
 * @return None.
 */
static void service_uart_publish_at_line(void)
{
    service_uart_at_message_t message;
    osStatus_t queue_status = osError;
#ifdef AT_TEST
    bool trace_command = false;
#endif

    (void)memset(&message, 0, sizeof(message));

    if ((2U > g_at_line_index) || (NULL == g_parameter_queue))
    {
        (void)service_uart_send_text(SERVICE_UART_RESPONSE_SYNTAX);
        return;
    }

    g_at_line[g_at_line_index] = '\0';
    message.data_length = g_at_line_index;
    message.timestamp_ms = osKernelGetTickCount();
    (void)memcpy(
        message.data,
        g_at_line,
        (size_t)g_at_line_index + 1U);

#ifdef AT_TEST
    trace_command = (0 != strcmp(message.data, "AT+TEST?"));
    if (trace_command)
    {
        service_at_link_debug_begin();
    }
#endif

    queue_status = osMessageQueuePut(
        g_parameter_queue,
        &message,
        0U,
        0U);
    if (osOK != queue_status)
    {
#ifdef AT_TEST
        service_uart_send_test_stage();
        service_uart_send_parameter_debug();
#endif
        (void)service_uart_send_text(SERVICE_UART_RESPONSE_BUSY);
    }
#ifdef AT_TEST
    else if (trace_command)
    {
        service_at_link_debug_mark(AT_LINK_BIT_LINE_QUEUED);
    }
#endif
}

/**
 * @brief Reset an incomplete AT line after its inter-byte timeout.
 *        AT 行字节间隔超时后复位不完整命令。
 * @param[in] None.
 * @param[out] None.
 * @return None.
 */
static void service_uart_check_at_timeout(void)
{
    uint32_t now_ms = 0U;

    if ((SERVICE_UART_WAIT_AT_T != g_parse_state) &&
        (SERVICE_UART_READ_AT_LINE != g_parse_state) &&
        (SERVICE_UART_DISCARD_AT_LINE != g_parse_state))
    {
        return;
    }

    now_ms = osKernelGetTickCount();
    if ((now_ms - g_at_last_byte_ms) >= SERVICE_UART_AT_TIMEOUT_MS)
    {
        (void)service_uart_send_text(SERVICE_UART_RESPONSE_TIMEOUT);
        service_uart_parser_reset();
    }
}

/**
 * @brief Reset all binary and AT parser context.
 *        复位全部二进制与 AT 解析上下文。
 * @param[in] None.
 * @param[out] None.
 * @return None.
 */
static void service_uart_parser_reset(void)
{
    g_parse_state = SERVICE_UART_WAIT_START;
    (void)memset(&g_receive_frame, 0, sizeof(g_receive_frame));
    (void)memset(g_header_data, 0, sizeof(g_header_data));
    (void)memset(g_at_line, 0, sizeof(g_at_line));
    g_header_index = 0U;
    g_payload_index = 0U;
    g_crc_index = 0U;
    g_calculated_crc = SERVICE_UART_CRC_INIT;
    g_received_crc = 0U;
    g_at_line_index = 0U;
    g_at_last_byte_ms = 0U;
}

/**
 * @brief Convert one ASCII lowercase letter to uppercase.
 *        将一个 ASCII 小写字母转换为大写。
 * @param[in] data ASCII byte.
 * @param[out] None.
 * @return Uppercase byte or the unchanged input byte.
 */
static uint8_t service_uart_ascii_to_upper(const uint8_t data)
{
    if (('a' <= data) && ('z' >= data))
    {
        return (uint8_t)(data - ('a' - 'A'));
    }

    return data;
}

/**
 * @brief Update CRC16-CCITT-FALSE with one byte.
 *        使用一个字节更新 CRC16-CCITT-FALSE。
 * @param[in] crc Current CRC value.
 * @param[in] data Next byte.
 * @param[out] None.
 * @return Updated CRC value.
 */
static uint16_t service_uart_crc16_update(
    uint16_t crc,
    const uint8_t data)
{
    uint8_t bit = 0U;

    crc ^= (uint16_t)((uint16_t)data << 8U);
    for (bit = 0U; bit < 8U; bit++)
    {
        if (0U != (crc & 0x8000U))
        {
            crc = (uint16_t)((crc << 1U) ^
                             SERVICE_UART_CRC_POLYNOMIAL);
        }
        else
        {
            crc <<= 1U;
        }
    }

    return crc;
}

/**
 * @brief Read one little-endian unsigned 16-bit value.
 *        读取一个小端无符号 16 位值。
 * @param[in] p_data Source bytes.
 * @param[out] None.
 * @return Decoded value.
 */
static uint16_t service_uart_read_u16_le(
    const uint8_t * const p_data)
{
    return (uint16_t)p_data[0] |
           (uint16_t)((uint16_t)p_data[1] << 8U);
}

/**
 * @brief Read one little-endian signed 16-bit value.
 *        读取一个小端有符号 16 位值。
 * @param[in] p_data Source bytes.
 * @param[out] None.
 * @return Decoded value.
 */
static int16_t service_uart_read_i16_le(
    const uint8_t * const p_data)
{
    return (int16_t)service_uart_read_u16_le(p_data);
}

/**
 * @brief Read one little-endian signed 32-bit value.
 * @param[in] p_data Source bytes.
 * @return Decoded value.
 */
static int32_t service_uart_read_i32_le(
    const uint8_t * const p_data)
{
    uint32_t value = (uint32_t)p_data[0] |
        ((uint32_t)p_data[1] << 8U) |
        ((uint32_t)p_data[2] << 16U) |
        ((uint32_t)p_data[3] << 24U);

    return (int32_t)value;
}

/**
 * @brief Decode and validate one binary control frame.
 *        解码并校验一个二进制控制帧。
 * @param[in] p_frame Validated binary frame.
 * @param[out] p_command Decoded control command.
 * @return true when all control fields are valid.
 */
static bool service_uart_decode_control(
    const service_uart_frame_t * const p_frame,
    auv_control_command_t * const p_command)
{
    if ((NULL == p_frame) ||
        (NULL == p_command) ||
        (SERVICE_UART_CONTROL_PAYLOAD_SIZE !=
         p_frame->payload_length))
    {
        return false;
    }

    p_command->lx = service_uart_read_i16_le(&p_frame->payload[0]);
    p_command->ly = service_uart_read_i16_le(&p_frame->payload[2]);
    p_command->rx = service_uart_read_i16_le(&p_frame->payload[4]);
    p_command->ry = service_uart_read_i16_le(&p_frame->payload[6]);
    p_command->flags = p_frame->payload[8];
    p_command->gear = p_frame->payload[9];
    p_command->roll_setpoint = service_uart_read_i16_le(
        &p_frame->payload[10]);
    p_command->pitch_setpoint = service_uart_read_i16_le(
        &p_frame->payload[12]);
    p_command->yaw_setpoint = service_uart_read_i16_le(
        &p_frame->payload[14]);
    p_command->depth_setpoint = service_uart_read_i32_le(
        &p_frame->payload[16]);
    p_command->sequence = p_frame->sequence;
    p_command->timestamp_ms = osKernelGetTickCount();

    return ((-SERVICE_UART_CONTROL_AXIS_LIMIT <= p_command->lx) &&
            (SERVICE_UART_CONTROL_AXIS_LIMIT >= p_command->lx) &&
            (-SERVICE_UART_CONTROL_AXIS_LIMIT <= p_command->ly) &&
            (SERVICE_UART_CONTROL_AXIS_LIMIT >= p_command->ly) &&
            (-SERVICE_UART_CONTROL_AXIS_LIMIT <= p_command->rx) &&
            (SERVICE_UART_CONTROL_AXIS_LIMIT >= p_command->rx) &&
            (-SERVICE_UART_CONTROL_AXIS_LIMIT <= p_command->ry) &&
            (SERVICE_UART_CONTROL_AXIS_LIMIT >= p_command->ry) &&
            (-SERVICE_UART_CONTROL_ANGLE_LIMIT <=
             p_command->roll_setpoint) &&
            (SERVICE_UART_CONTROL_ANGLE_LIMIT >=
             p_command->roll_setpoint) &&
            (-SERVICE_UART_CONTROL_ANGLE_LIMIT <=
             p_command->pitch_setpoint) &&
            (SERVICE_UART_CONTROL_ANGLE_LIMIT >=
             p_command->pitch_setpoint) &&
            (-SERVICE_UART_CONTROL_YAW_LIMIT <=
             p_command->yaw_setpoint) &&
            (SERVICE_UART_CONTROL_YAW_LIMIT >=
             p_command->yaw_setpoint) &&
            (0 <= p_command->depth_setpoint) &&
            (0U == (p_command->flags &
                    (uint8_t)(~SERVICE_UART_CONTROL_FLAGS_MASK))) &&
            (SERVICE_UART_CONTROL_GEAR_MAX >= p_command->gear));
}

/**
 * @brief Decode and overwrite the latest control command mailbox.
 *        解码并覆盖最新控制命令邮箱。
 * @param[in] p_frame Validated binary control frame.
 * @param[out] None.
 * @return None.
 */
static void service_uart_publish_control(
    const service_uart_frame_t * const p_frame)
{
    auv_control_command_t command = {0};

    if (service_uart_decode_control(p_frame, &command))
    {
#ifdef CONTROL_LINK_DIAGNOSTIC_TEST
        service_control_link_debug_mark(CONTROL_LINK_BIT_PAYLOAD_VALID);
#endif
        if (pdPASS == xQueueOverwrite(
                (QueueHandle_t)g_control_mailbox,
                &command))
        {
#ifdef CONTROL_LINK_DIAGNOSTIC_TEST
            service_control_link_debug_mark(CONTROL_LINK_BIT_QUEUED);
            g_control_link_debug_error = CONTROL_LINK_ERROR_NONE;
#endif
        }
#ifdef CONTROL_LINK_DIAGNOSTIC_TEST
        else
        {
            service_control_link_debug_fail(CONTROL_LINK_ERROR_QUEUE);
        }
#endif
    }
#ifdef CONTROL_LINK_DIAGNOSTIC_TEST
    else
    {
        service_control_link_debug_fail(CONTROL_LINK_ERROR_PAYLOAD);
    }
#endif
}

//******************************** Functions ********************************//
