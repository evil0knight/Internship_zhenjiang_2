/******************************************************************************
 * Copyright (C) 2026 Fangzhou Technology, Inc. or its affiliates.
 *
 * All Rights Reserved.
 *
 * @file service_uart_parse.h
 *
 * @author YA | R&D Dept. | Fangzhou Technology
 *
 * @brief Declare the binary-frame and AT-command UART service.
 *
 * @version V2.0 2026-07-22
 *
 * @note 1 tab == 4 spaces. Keep each line within 80 columns.
 *
 *****************************************************************************/

#ifndef SERVICE_UART_PARSE_H
#define SERVICE_UART_PARSE_H

//******************************** Includes *********************************//

#include "mid_circular_buffer.h"
#include "service_test_config.h"

#include "cmsis_os2.h"

#include <stdbool.h>
#include <stdint.h>

//******************************** Includes *********************************//

//******************************** Defines **********************************//

#define SERVICE_UART_SOF1                  0xAAU
#define SERVICE_UART_SOF2                  0x55U
#define SERVICE_UART_PROTOCOL_VERSION      0x02U
#define SERVICE_UART_HEADER_SIZE           6U
#define SERVICE_UART_PAYLOAD_MAX_SIZE      128U
#define SERVICE_UART_CONTROL_PAYLOAD_SIZE  20U
#define SERVICE_UART_AT_LINE_MAX_SIZE      96U

//******************************** Defines **********************************//

//******************************** Typedef **********************************//

#ifdef AT_TEST
typedef enum
{
    AT_LINK_BIT_LINE_QUEUED = (1UL << 0),
    AT_LINK_BIT_PARAMETER_DEQUEUED = (1UL << 1),
    AT_LINK_BIT_COMMAND_MATCHED = (1UL << 2),
    AT_LINK_BIT_PID_GET_ENTERED = (1UL << 3),
    AT_LINK_BIT_PID_LOOP_SEND_ENTERED = (1UL << 4),
    AT_LINK_BIT_PID_CONFIG_READ = (1UL << 5),
    AT_LINK_BIT_PID_RESPONSE_FORMATTED = (1UL << 6),
    AT_LINK_BIT_UART_SEND_ENTERED = (1UL << 7),
    AT_LINK_BIT_UART_MUTEX_ACQUIRED = (1UL << 8),
    AT_LINK_BIT_UART_TX_COMPLETE = (1UL << 9),
    AT_LINK_BIT_PID_GET_COMPLETE = (1UL << 10)
} at_link_diagnostic_bit_t;

typedef enum
{
    TEST_HANDLER_BIT_ENTERED = (1UL << 0),
    TEST_HANDLER_BIT_CONTROL_SNAPSHOT_STARTED = (1UL << 1),
    TEST_HANDLER_BIT_CONTROL_SNAPSHOT_COMPLETE = (1UL << 2),
    TEST_HANDLER_BIT_CONTROL_FORMATTED = (1UL << 3),
    TEST_HANDLER_BIT_CONTROL_SENT = (1UL << 4),
    TEST_HANDLER_BIT_I2C_FORMATTED = (1UL << 5),
    TEST_HANDLER_BIT_I2C_SENT = (1UL << 6),
    TEST_HANDLER_BIT_UART_SNAPSHOT_COMPLETE = (1UL << 7),
    TEST_HANDLER_BIT_UART_FORMATTED = (1UL << 8),
    TEST_HANDLER_BIT_UART_SENT = (1UL << 9),
    TEST_HANDLER_BIT_AT_FORMATTED = (1UL << 10),
    TEST_HANDLER_BIT_AT_SENT = (1UL << 11),
    TEST_HANDLER_BIT_COMPLETE = (1UL << 12)
} test_handler_diagnostic_bit_t;

typedef enum
{
    PARAMETER_THREAD_BIT_QUEUE_WAIT = (1UL << 0),
    PARAMETER_THREAD_BIT_QUEUE_RETURNED = (1UL << 1),
    PARAMETER_THREAD_BIT_MESSAGE_RECEIVED = (1UL << 2),
    PARAMETER_THREAD_BIT_PROCESS_RETURNED = (1UL << 3),
    PARAMETER_THREAD_BIT_TIMEOUT_CHECK_RETURNED = (1UL << 4)
} parameter_thread_diagnostic_bit_t;

extern volatile uint32_t g_at_link_debug_bits;
extern volatile uint32_t g_uart_parse_debug_loop_count;
extern volatile uint32_t g_control_debug_loop_count;
extern volatile uint32_t g_parameter_thread_debug_bits;
extern volatile uint32_t g_parameter_thread_debug_loop_count;

void service_at_link_debug_begin(void);
void service_uart_parse_debug_heartbeat(void);
void service_control_debug_heartbeat(void);
void service_at_link_debug_mark(uint32_t bits);
uint32_t service_at_link_debug_get(void);
void service_at_link_debug_tx_set_active(bool active);
bool service_at_link_debug_tx_is_active(void);
void service_test_handler_debug_begin(uint32_t stack_free_bytes);
void service_test_handler_debug_mark(
    uint32_t bits,
    uint32_t stack_free_bytes);
uint32_t service_test_handler_debug_bits_get(void);
uint32_t service_test_handler_debug_stack_get(void);
void service_parameter_thread_debug_register(osThreadId_t thread_id);
void service_parameter_thread_debug_iteration_begin(void);
void service_parameter_thread_debug_mark(uint32_t bits);
void service_parameter_thread_debug_iteration_complete(void);
#endif

/**
 * @brief Describe the UART mixed-protocol contract.
 *        描述 UART 混合协议约定。
 *
 * Binary input / 二进制输入:
 * AA 55 | Version | Type | Sequence | Length | Payload | CRC16
 *
 * AT input / AT 文本输入:
 * AT
 * AT+MOTOR=<ID>,<SPEED>[,<ID>,<SPEED>...]
 * AT+MOTOR?
 * AT+MSTOP
 * AT+SENSOR?
 * AT+PIDTARGET?
 * AT+PIDSET=<LOOP>,<FIELD>,<VALUE>
 * AT+PIDGET=<LOOP>,<FIELD>
 * AT+HELP
 * AT+HELP?
 *
 * MOTOR ID is 1 through 8 and SPEED is -1000 through 1000.
 * MOTOR 编号范围为 1 到 8，SPEED 范围为 -1000 到 1000。
 * PIDSET writes one field while disarmed and PIDGET reads one field.
 * PIDSET 仅在未解锁时修改单字段，PIDGET 可随时读取单字段
 * PID changes remain valid until the system restarts.
 * PID 修改仅在本次运行中有效，重启后恢复集中配置默认值
 *
 * PID LOOP values / PID 环名称:
 * DEPTH_POSITION, DEPTH_VELOCITY, DEPTH_ACCELERATION
 * ROLL_ANGLE, ROLL_RATE, PITCH_ANGLE, PITCH_RATE
 * YAW_ANGLE, YAW_RATE
 *
 * PID FIELD values / PID 参数名称:
 * KP, KI, KD, MAX_OUTPUT, DEAD_BAND, IMPROVEMENTS
 * INTEGRAL_LIMIT, COEFFICIENT_A, COEFFICIENT_B
 * OUTPUT_LPF_RC, DERIVATIVE_LPF_RC
 * IMPROVEMENTS accepts decimal or 0x-prefixed hexadecimal values.
 * IMPROVEMENTS 支持十进制或带 0x 前缀的十六进制数值
 * Commands accept CR, LF, or CRLF terminators.
 * 命令支持 CR、LF 或 CRLF 结束符。
 */

/**
 * @brief Describe supported binary UART message types.
 *        描述当前支持的二进制 UART 消息类型。
 *
 */
typedef enum
{
    AUV_UART_MSG_CONTROL = 0x01,
    AUV_UART_MSG_TELEMETRY = 0x10,
    AUV_UART_MSG_HEARTBEAT = 0x11
} auv_uart_message_type_t;

#ifdef CONTROL_LINK_DIAGNOSTIC_TEST
typedef enum
{
    CONTROL_LINK_BIT_SOF1 = (1UL << 0),
    CONTROL_LINK_BIT_SOF2 = (1UL << 1),
    CONTROL_LINK_BIT_HEADER_VALID = (1UL << 2),
    CONTROL_LINK_BIT_CRC_VALID = (1UL << 3),
    CONTROL_LINK_BIT_CONTROL_TYPE = (1UL << 4),
    CONTROL_LINK_BIT_PAYLOAD_VALID = (1UL << 5),
    CONTROL_LINK_BIT_QUEUED = (1UL << 6),
    CONTROL_LINK_BIT_DEQUEUED = (1UL << 7),
    CONTROL_LINK_BIT_LINK_ACTIVE = (1UL << 8),
    CONTROL_LINK_BIT_COMMAND_ARMED = (1UL << 9),
    CONTROL_LINK_BIT_MOTOR_TEST_CLEAR = (1UL << 10),
    CONTROL_LINK_BIT_FEEDBACK_READ = (1UL << 11),
    CONTROL_LINK_BIT_PID_MIXER_COMPLETE = (1UL << 12),
    CONTROL_LINK_BIT_MOTOR_1 = (1UL << 16),
    CONTROL_LINK_BIT_MOTOR_2 = (1UL << 17),
    CONTROL_LINK_BIT_MOTOR_3 = (1UL << 18),
    CONTROL_LINK_BIT_MOTOR_4 = (1UL << 19),
    CONTROL_LINK_BIT_MOTOR_5 = (1UL << 20),
    CONTROL_LINK_BIT_MOTOR_6 = (1UL << 21),
    CONTROL_LINK_BIT_MOTOR_7 = (1UL << 22),
    CONTROL_LINK_BIT_MOTOR_8 = (1UL << 23)
} control_link_diagnostic_bit_t;

typedef enum
{
    CONTROL_LINK_ERROR_NONE = 0,
    CONTROL_LINK_ERROR_SOF2,
    CONTROL_LINK_ERROR_HEADER,
    CONTROL_LINK_ERROR_CRC,
    CONTROL_LINK_ERROR_PAYLOAD,
    CONTROL_LINK_ERROR_QUEUE,
    CONTROL_LINK_ERROR_COMMAND_TIMEOUT,
    CONTROL_LINK_ERROR_MOTOR_TEST_ACTIVE,
    CONTROL_LINK_ERROR_FEEDBACK_READ,
    CONTROL_LINK_ERROR_EXECUTE_PARAMETER,
    CONTROL_LINK_ERROR_EXECUTE_STATE,
    CONTROL_LINK_ERROR_EXECUTE_FEEDBACK,
    CONTROL_LINK_ERROR_EXECUTE_MOTOR,
    CONTROL_LINK_ERROR_MOTOR_ADAPTER
} control_link_diagnostic_error_t;

extern volatile uint32_t g_control_link_debug_bits;
extern volatile uint32_t g_control_link_debug_error;
extern volatile uint32_t g_control_link_debug_complete_count;
extern volatile uint32_t g_control_link_debug_frame_count;
extern volatile uint32_t g_control_link_debug_progress_ms;

void service_control_link_debug_mark(
    uint32_t bits);
void service_control_link_debug_fail(
    control_link_diagnostic_error_t error);
void service_control_link_debug_complete(void);
#endif

/**
 * @brief Store one validated binary UART frame.
 *        保存一个已通过校验的二进制 UART 帧。
 */
typedef struct
{
    uint8_t version; /* Version. / 协议版本。 */
    uint8_t message_type; /* Type. / 消息类型。 */
    uint16_t sequence; /* Sequence. / 帧序号。 */
    uint16_t payload_length; /* Length. / Payload 长度。 */
    uint8_t payload[SERVICE_UART_PAYLOAD_MAX_SIZE];
} service_uart_frame_t;

/**
 * @brief Store one decoded AUV control command.
 *        保存一个已解码的 AUV 控制命令。
 */
typedef struct
{
    int16_t lx; /* Left X axis. / 左摇杆 X 轴。 */
    int16_t ly; /* Left Y axis. / 左摇杆 Y 轴。 */
    int16_t rx; /* Right X axis. / 右摇杆 X 轴。 */
    int16_t ry; /* Right Y axis. / 右摇杆 Y 轴。 */
    uint8_t flags; /* Control flags. / 控制标志。 */
    uint8_t gear; /* Control gear. / 控制档位。 */
    int16_t roll_setpoint; /* Roll target. / 横滚目标。 */
    int16_t pitch_setpoint; /* Pitch target. / 俯仰目标。 */
    int16_t yaw_setpoint; /* Yaw target in 0.01 degree. / 偏航目标。 */
    int32_t depth_setpoint; /* Depth target in millimetres. / 深度目标。 */
    uint16_t sequence; /* Frame sequence. / 帧序号。 */
    uint32_t timestamp_ms; /* Receive time. / 接收时间。 */
} auv_control_command_t;

/**
 * @brief Store one complete AT command line for the parameter service.
 *        保存一条交给参数服务处理的完整 AT 命令行。
 */
typedef struct
{
    uint16_t data_length; /* Text length. / 文本长度。 */
    uint32_t timestamp_ms; /* Receive time. / 接收时间。 */
    char data[SERVICE_UART_AT_LINE_MAX_SIZE];
} service_uart_at_message_t;

//******************************** Typedef **********************************//

//******************************** Declaring ********************************//

/**
 * @brief Register UART parser resources and reset both protocol states.
 *        注册 UART 解析资源并复位两种协议状态。
 * @param[in] parse_mailbox ISR-to-parser notification mailbox.
 * @param[in] control_mailbox Latest-control overwrite mailbox.
 * @param[in] parameter_queue Parameter-request FIFO queue.
 * @param[in] p_circular_buffer UART DMA circular buffer.
 * @param[out] None.
 * @return true on success, otherwise false.
 */
bool service_uart_parse_init(
    osMessageQueueId_t parse_mailbox,
    osMessageQueueId_t control_mailbox,
    osMessageQueueId_t parameter_queue,
    circular_buffer_t *p_circular_buffer);

/**
 * @brief Release UART parser resources and protocol states.
 *        释放 UART 解析资源并复位协议状态。
 * @param[in] None.
 * @param[out] None.
 * @return None.
 */
void service_uart_parse_deinit(void);

/**
 * @brief Run the UART stream parser task.
 *        运行 UART 字节流解析任务。
 * @param[in] p_argument Unused task argument.
 * @param[out] None.
 * @return None.
 */
void service_uart_parse_thread(void *p_argument);

/**
 * @brief Dispatch one validated binary UART frame.
 *        分发一个已通过校验的二进制 UART 帧。
 * @param[in] p_frame Validated frame.
 * @param[out] None.
 * @return None.
 */
void service_uart_frame_received(
    const service_uart_frame_t *p_frame);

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
    auv_uart_message_type_t message_type,
    uint16_t sequence,
    const uint8_t *p_payload,
    uint16_t payload_length);

/**
 * @brief Transmit one zero-terminated AT response string.
 *        发送一条以零结尾的 AT 响应字符串。
 * @param[in] p_text Zero-terminated response text.
 * @param[out] None.
 * @return true on success, otherwise false.
 */
bool service_uart_send_text(const char *p_text);

//******************************** Declaring ********************************//

#endif /* SERVICE_UART_PARSE_H */
