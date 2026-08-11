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
#define SERVICE_UART_PARAMETER_GET_SIZE    2U
#define SERVICE_UART_PARAMETER_SET_SIZE    46U
#define SERVICE_UART_AT_LINE_MAX_SIZE      96U

//******************************** Defines **********************************//

//******************************** Typedef **********************************//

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
 * Parameter request payload / 参数请求 Payload:
 * GET: Operation(0x00), Loop(0..8)
 * SET: Operation(0x01), Loop(0..8), PID configuration(44 bytes)
 *
 * Parameter response payload / 参数应答 Payload:
 * Status, Operation, Loop[, PID configuration(44 bytes)]
 * The response echoes the request sequence. Successful GET and SET responses
 * include the current complete configuration of the selected loop.
 * 应答沿用请求序号，成功的查询和写入均返回对应环的完整当前参数。
 */
typedef enum
{
    AUV_UART_MSG_CONTROL = 0x01,
    AUV_UART_MSG_TELEMETRY = 0x10,
    AUV_UART_MSG_HEARTBEAT = 0x11,
    AUV_UART_MSG_PARAMETER_REQUEST = 0x20,
    AUV_UART_MSG_PARAMETER_RESPONSE = 0x21
} auv_uart_message_type_t;

typedef enum
{
    AUV_UART_PARAMETER_GET = 0,
    AUV_UART_PARAMETER_SET
} auv_uart_parameter_operation_t;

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

typedef enum
{
    SERVICE_UART_PARAMETER_MESSAGE_AT = 0,
    SERVICE_UART_PARAMETER_MESSAGE_BINARY
} service_uart_parameter_message_type_t;

/** @brief Store one AT or binary request for the parameter task. */
typedef struct
{
    service_uart_parameter_message_type_t type;
    union
    {
        service_uart_at_message_t at;
        service_uart_frame_t frame;
    } content;
} service_uart_parameter_message_t;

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
