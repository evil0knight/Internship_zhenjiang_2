/******************************************************************************
 * Copyright (C) 2026 Fangzhou Technology, Inc. or its affiliates.
 *
 * All Rights Reserved.
 *
 * @file service_parameter.c
 *
 * @author YA | R&D Dept. | Fangzhou Technology
 *
 * @brief Implement AT parameters, PID tuning, and motor bench commands.
 *        实现 AT 参数、PID 调参与电机台架命令
 *
 * @version V2.0 2026-07-22
 *
 * @note 1 tab == 4 spaces. Keep each line within 80 columns.
 *
 *****************************************************************************/

//******************************** Includes *********************************//

#include "service_parameter.h"

#include "bsp_adapter_port_motor.h"
#include "bsp_uart_driver.h"
#include "boot_flag.h"
#include "i2c_port.h"
#include "service_control.h"
#include "service_sensor.h"
#include "stm32f4xx_hal.h"
#include "system_health.h"

#include <errno.h>
#include <float.h>
#include <limits.h>
#include <stddef.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

//******************************** Includes *********************************//

//******************************** Defines **********************************//

#define SERVICE_PARAMETER_MOTOR_COUNT      8U
#define SERVICE_PARAMETER_MOTOR_TIMEOUT_MS 20000U
#define SERVICE_PARAMETER_POLL_PERIOD_MS   50U
#define SERVICE_PARAMETER_RESPONSE_SIZE    256U
#define SERVICE_PARAMETER_ANGLE_SCALE      100.0F
#define SERVICE_PARAMETER_INT16_MAX        32767.0F
#define SERVICE_PARAMETER_INT16_MIN        (-32768.0F)

#define SERVICE_PARAMETER_COMMAND_AT       "AT"
#define SERVICE_PARAMETER_COMMAND_MOTOR    "AT+MOTOR="
#define SERVICE_PARAMETER_COMMAND_MOTOR_Q  "AT+MOTOR?"
#define SERVICE_PARAMETER_COMMAND_MSTOP    "AT+MSTOP"
#define SERVICE_PARAMETER_COMMAND_SENSOR_Q "AT+SENSOR?"
#define SERVICE_PARAMETER_COMMAND_PID_TARGET_Q "AT+PIDTARGET?"
#define SERVICE_PARAMETER_COMMAND_TEST_Q   "AT+TEST?"
#define SERVICE_PARAMETER_COMMAND_PID_SET  "AT+PIDSET="
#define SERVICE_PARAMETER_COMMAND_PID_GET  "AT+PIDGET="
#define SERVICE_PARAMETER_COMMAND_PID_GET_Q "AT+PIDGET?"
#define SERVICE_PARAMETER_COMMAND_FWUPDATE "AT+FWUPDATE"
#define SERVICE_PARAMETER_COMMAND_CRASH_Q  "AT+CRASH?"
#define SERVICE_PARAMETER_COMMAND_CRASHCLR "AT+CRASHCLR"
#define SERVICE_PARAMETER_COMMAND_HELP     "AT+HELP"
#define SERVICE_PARAMETER_COMMAND_HELP_Q   "AT+HELP?"

#define SERVICE_PARAMETER_RESPONSE_OK      "OK\r\n"
#define SERVICE_PARAMETER_ERROR_SYNTAX     "ERROR:SYNTAX\r\n"
#define SERVICE_PARAMETER_ERROR_RANGE      "ERROR:RANGE\r\n"
#define SERVICE_PARAMETER_ERROR_UNSUPPORT  "ERROR:UNSUPPORTED\r\n"
#define SERVICE_PARAMETER_ERROR_BUSY       "ERROR:BUSY\r\n"
#define SERVICE_PARAMETER_ERROR_MOTOR      "ERROR:MOTOR\r\n"
#define SERVICE_PARAMETER_ERROR_TIMEOUT    "ERROR:TIMEOUT\r\n"
#define SERVICE_PARAMETER_ERROR_FLASH      "ERROR:FLASH\r\n"

//******************************** Defines **********************************//

//******************************** Typedef **********************************//

typedef enum
{
    SERVICE_PARAMETER_PARSE_OK = 0,
    SERVICE_PARAMETER_PARSE_SYNTAX,
    SERVICE_PARAMETER_PARSE_RANGE
} service_parameter_parse_result_t;

typedef enum
{
    SERVICE_PARAMETER_MATCH_EXACT = 0,
    SERVICE_PARAMETER_MATCH_PREFIX
} service_parameter_match_t;

typedef enum
{
    SERVICE_PARAMETER_PID_FIELD_KP = 0,
    SERVICE_PARAMETER_PID_FIELD_KI,
    SERVICE_PARAMETER_PID_FIELD_KD,
    SERVICE_PARAMETER_PID_FIELD_MAX_OUTPUT,
    SERVICE_PARAMETER_PID_FIELD_DEAD_BAND,
    SERVICE_PARAMETER_PID_FIELD_IMPROVEMENTS,
    SERVICE_PARAMETER_PID_FIELD_INTEGRAL_LIMIT,
    SERVICE_PARAMETER_PID_FIELD_COEFFICIENT_A,
    SERVICE_PARAMETER_PID_FIELD_COEFFICIENT_B,
    SERVICE_PARAMETER_PID_FIELD_OUTPUT_LPF_RC,
    SERVICE_PARAMETER_PID_FIELD_DERIVATIVE_LPF_RC
} service_parameter_pid_field_t;

typedef void (*service_parameter_command_handler_t)(
    const service_uart_at_message_t *p_message);

typedef struct
{
    const char *p_command;
    service_parameter_match_t match_type;
    service_parameter_command_handler_t pf_handler;
} service_parameter_command_entry_t;

typedef struct
{
    const char *p_name;
    pid_auv_control_pid_loop_t loop;
} service_parameter_pid_loop_entry_t;

typedef struct
{
    const char *p_name;
    service_parameter_pid_field_t field;
} service_parameter_pid_field_entry_t;

//******************************** Typedef **********************************//

//******************************** Functions ********************************//

static void service_parameter_handle_at(
    const service_uart_at_message_t *p_message);
static void service_parameter_handle_motor_set(
    const service_uart_at_message_t *p_message);
static void service_parameter_handle_motor_query(
    const service_uart_at_message_t *p_message);
static void service_parameter_handle_motor_stop(
    const service_uart_at_message_t *p_message);
static void service_parameter_handle_sensor_query(
    const service_uart_at_message_t *p_message);
static void service_parameter_handle_pid_target_query(
    const service_uart_at_message_t *p_message);
#ifdef AT_TEST
static void service_parameter_handle_test_query(
    const service_uart_at_message_t *p_message);
#endif
static void service_parameter_handle_pid_set(
    const service_uart_at_message_t *p_message);
static void service_parameter_handle_pid_get(
    const service_uart_at_message_t *p_message);
static void service_parameter_handle_pid_get_all(
    const service_uart_at_message_t *p_message);
static void service_parameter_handle_fwupdate(
    const service_uart_at_message_t *p_message);
static void service_parameter_handle_crash_query(
    const service_uart_at_message_t *p_message);
static void service_parameter_handle_crash_clear(
    const service_uart_at_message_t *p_message);
static void service_parameter_handle_help_query(
    const service_uart_at_message_t *p_message);
static service_parameter_parse_result_t
    service_parameter_parse_motor_updates(
        const char *p_text,
        bool *p_update_group,
        int16_t *p_speed_group);
static service_parameter_parse_result_t
    service_parameter_parse_integer(
        const char **pp_text,
        int32_t *p_value);
static service_parameter_parse_result_t
    service_parameter_parse_pid_loop(
        const char **pp_text,
        pid_auv_control_pid_loop_t *p_loop);
static bool service_parameter_find_pid_loop(
    const char *p_text,
    size_t text_length,
    pid_auv_control_pid_loop_t *p_loop);
static service_parameter_parse_result_t
    service_parameter_parse_pid_field(
        const char **pp_text,
        char delimiter,
        service_parameter_pid_field_t *p_field);
static service_parameter_parse_result_t
    service_parameter_parse_float(
        const char *p_text,
        float *p_value);
static service_parameter_parse_result_t
    service_parameter_parse_uint32(
        const char *p_text,
        uint32_t *p_value);
static service_parameter_parse_result_t
    service_parameter_update_pid_field(
        pid_controller_config_t *p_config,
        service_parameter_pid_field_t field,
        const char *p_value);
static float service_parameter_read_pid_float(
    const pid_controller_config_t *p_config,
    service_parameter_pid_field_t field);
static bool service_parameter_send_pid_loop(
    pid_auv_control_pid_loop_t loop);
static bool service_parameter_command_matches(
    const service_parameter_command_entry_t *p_entry,
    const char *p_text);
static bool service_parameter_motor_is_active(void);
static void service_parameter_motor_clear(void);
static void service_parameter_check_motor_timeout(void);
static int16_t service_parameter_angle_to_i16(float angle);
static void service_parameter_send_parse_error(
    service_parameter_parse_result_t result);

//******************************** Functions ********************************//

//******************************** Variables ********************************//

static osMessageQueueId_t g_parameter_queue = NULL;
static int16_t g_motor_speed[SERVICE_PARAMETER_MOTOR_COUNT] = {0};
static bool g_motor_command_is_active = false;
static uint32_t g_last_motor_command_ms = 0U;
static char g_parameter_response[SERVICE_PARAMETER_RESPONSE_SIZE] = {0};
#ifdef AT_TEST
static char g_test_response[512] = {0};
#endif

static const service_parameter_pid_loop_entry_t g_pid_loop_table[] =
{
    {"DEPTH_POSITION", PID_AUV_LOOP_DEPTH_POSITION},
    {"DEPTH_VELOCITY", PID_AUV_LOOP_DEPTH_VELOCITY},
    {"DEPTH_ACCELERATION", PID_AUV_LOOP_DEPTH_ACCELERATION},
    {"ROLL_ANGLE", PID_AUV_LOOP_ROLL_ANGLE},
    {"ROLL_RATE", PID_AUV_LOOP_ROLL_RATE},
    {"PITCH_ANGLE", PID_AUV_LOOP_PITCH_ANGLE},
    {"PITCH_RATE", PID_AUV_LOOP_PITCH_RATE},
    {"YAW_ANGLE", PID_AUV_LOOP_YAW_ANGLE},
    {"YAW_RATE", PID_AUV_LOOP_YAW_RATE}
};

static const service_parameter_pid_field_entry_t g_pid_field_table[] =
{
    {"KP", SERVICE_PARAMETER_PID_FIELD_KP},
    {"KI", SERVICE_PARAMETER_PID_FIELD_KI},
    {"KD", SERVICE_PARAMETER_PID_FIELD_KD},
    {"MAX_OUTPUT", SERVICE_PARAMETER_PID_FIELD_MAX_OUTPUT},
    {"DEAD_BAND", SERVICE_PARAMETER_PID_FIELD_DEAD_BAND},
    {"IMPROVEMENTS", SERVICE_PARAMETER_PID_FIELD_IMPROVEMENTS},
    {"INTEGRAL_LIMIT", SERVICE_PARAMETER_PID_FIELD_INTEGRAL_LIMIT},
    {"COEFFICIENT_A", SERVICE_PARAMETER_PID_FIELD_COEFFICIENT_A},
    {"COEFFICIENT_B", SERVICE_PARAMETER_PID_FIELD_COEFFICIENT_B},
    {"OUTPUT_LPF_RC", SERVICE_PARAMETER_PID_FIELD_OUTPUT_LPF_RC},
    {
        "DERIVATIVE_LPF_RC",
        SERVICE_PARAMETER_PID_FIELD_DERIVATIVE_LPF_RC
    }
};

static const service_parameter_command_entry_t g_command_table[] =
{
    {
        SERVICE_PARAMETER_COMMAND_AT,
        SERVICE_PARAMETER_MATCH_EXACT,
        service_parameter_handle_at
    },
    {
        SERVICE_PARAMETER_COMMAND_MOTOR,
        SERVICE_PARAMETER_MATCH_PREFIX,
        service_parameter_handle_motor_set
    },
    {
        SERVICE_PARAMETER_COMMAND_MOTOR_Q,
        SERVICE_PARAMETER_MATCH_EXACT,
        service_parameter_handle_motor_query
    },
    {
        SERVICE_PARAMETER_COMMAND_MSTOP,
        SERVICE_PARAMETER_MATCH_EXACT,
        service_parameter_handle_motor_stop
    },
    {
        SERVICE_PARAMETER_COMMAND_SENSOR_Q,
        SERVICE_PARAMETER_MATCH_EXACT,
        service_parameter_handle_sensor_query
    },
    {
        SERVICE_PARAMETER_COMMAND_PID_TARGET_Q,
        SERVICE_PARAMETER_MATCH_EXACT,
        service_parameter_handle_pid_target_query
    },
#ifdef AT_TEST
    {
        SERVICE_PARAMETER_COMMAND_TEST_Q,
        SERVICE_PARAMETER_MATCH_EXACT,
        service_parameter_handle_test_query
    },
#endif
    {
        SERVICE_PARAMETER_COMMAND_PID_SET,
        SERVICE_PARAMETER_MATCH_PREFIX,
        service_parameter_handle_pid_set
    },
    {
        SERVICE_PARAMETER_COMMAND_PID_GET,
        SERVICE_PARAMETER_MATCH_PREFIX,
        service_parameter_handle_pid_get
    },
    {
        SERVICE_PARAMETER_COMMAND_PID_GET_Q,
        SERVICE_PARAMETER_MATCH_EXACT,
        service_parameter_handle_pid_get_all
    },
    {
        SERVICE_PARAMETER_COMMAND_FWUPDATE,
        SERVICE_PARAMETER_MATCH_EXACT,
        service_parameter_handle_fwupdate
    },
    {
        SERVICE_PARAMETER_COMMAND_CRASH_Q,
        SERVICE_PARAMETER_MATCH_EXACT,
        service_parameter_handle_crash_query
    },
    {
        SERVICE_PARAMETER_COMMAND_CRASHCLR,
        SERVICE_PARAMETER_MATCH_EXACT,
        service_parameter_handle_crash_clear
    },
    {
        SERVICE_PARAMETER_COMMAND_HELP,
        SERVICE_PARAMETER_MATCH_EXACT,
        service_parameter_handle_help_query
    },
    {
        SERVICE_PARAMETER_COMMAND_HELP_Q,
        SERVICE_PARAMETER_MATCH_EXACT,
        service_parameter_handle_help_query
    }
};

//******************************** Variables ********************************//

//******************************** Functions ********************************//

/**
 * @brief Register the AT command FIFO queue.
 *        注册 AT 命令 FIFO 队列。
 * @param[in] parameter_queue AT command queue.
 * @param[out] None.
 * @return true on success, otherwise false.
 */
bool service_parameter_init(
    const osMessageQueueId_t parameter_queue)
{
    if (NULL == parameter_queue)
    {
        return false;
    }

    g_parameter_queue = parameter_queue;
    service_parameter_motor_clear();
    return true;
}

/**
 * @brief Release the parameter service and stop active test motors.
 *        释放参数服务并停止正在测试的电机。
 * @param[in] None.
 * @param[out] None.
 * @return None.
 */
void service_parameter_deinit(void)
{
    if (g_motor_command_is_active)
    {
        (void)drv_adapter_motor_stop_all();
    }

    service_parameter_motor_clear();
    g_parameter_queue = NULL;
}

/**
 * @brief Wait for AT commands and monitor the motor test timeout.
 *        等待 AT 命令并监控电机测试超时。
 * @param[in] p_argument Unused task argument.
 * @param[out] None.
 * @return None.
 */
void service_parameter_thread(void *p_argument)
{
    service_uart_at_message_t message;
    osStatus_t queue_status = osError;

    (void)p_argument;
    (void)memset(&message, 0, sizeof(message));
#ifdef AT_TEST
    service_parameter_thread_debug_register(osThreadGetId());
#endif

    for (;;)
    {
#ifdef AT_TEST
        service_parameter_thread_debug_iteration_begin();
#endif
        system_health_mark(SYSTEM_TASK_PARAMETER,
            SYSTEM_STAGE_PARAMETER_WAIT,
            SYSTEM_TRACE_STAGE(SYSTEM_STAGE_PARAMETER_WAIT));
        queue_status = osMessageQueueGet(
            g_parameter_queue,
            &message,
            NULL,
            SERVICE_PARAMETER_POLL_PERIOD_MS);
#ifdef AT_TEST
        service_parameter_thread_debug_mark(
            PARAMETER_THREAD_BIT_QUEUE_RETURNED);
#endif
        if (osOK == queue_status)
        {
            system_health_mark(SYSTEM_TASK_PARAMETER,
                SYSTEM_STAGE_PARAMETER_DISPATCH,
                SYSTEM_TRACE_STAGE(SYSTEM_STAGE_PARAMETER_DISPATCH));
#ifdef AT_TEST
            service_parameter_thread_debug_mark(
                PARAMETER_THREAD_BIT_MESSAGE_RECEIVED);
            if (0 != strcmp(message.data, SERVICE_PARAMETER_COMMAND_TEST_Q))
            {
                service_at_link_debug_mark(
                    AT_LINK_BIT_PARAMETER_DEQUEUED);
            }
#endif
            service_parameter_process_message(&message);
            system_health_mark(SYSTEM_TASK_PARAMETER,
                SYSTEM_STAGE_PARAMETER_RESPONSE,
                SYSTEM_TRACE_STAGE(SYSTEM_STAGE_PARAMETER_RESPONSE));
#ifdef AT_TEST
            service_parameter_thread_debug_mark(
                PARAMETER_THREAD_BIT_PROCESS_RETURNED);
#endif
        }

        service_parameter_check_motor_timeout();
        system_health_mark(SYSTEM_TASK_PARAMETER,
            SYSTEM_STAGE_PARAMETER_COMPLETE,
            SYSTEM_TRACE_STAGE(SYSTEM_STAGE_PARAMETER_COMPLETE));
        system_health_heartbeat(SYSTEM_TASK_PARAMETER);
#ifdef AT_TEST
        service_parameter_thread_debug_mark(
            PARAMETER_THREAD_BIT_TIMEOUT_CHECK_RETURNED);
        service_parameter_thread_debug_iteration_complete();
#endif
    }
}

/**
 * @brief Dispatch one complete AT command through the static command table.
 *        通过静态命令表分发一条完整 AT 命令。
 * @param[in] p_message Complete AT command message.
 * @param[out] None.
 * @return None.
 */
void service_parameter_process_message(
    const service_uart_at_message_t * const p_message)
{
    uint32_t index = 0U;

    if ((NULL == p_message) ||
        (0U == p_message->data_length) ||
        (SERVICE_UART_AT_LINE_MAX_SIZE <= p_message->data_length) ||
        ('\0' != p_message->data[p_message->data_length]))
    {
        (void)service_uart_send_text(
            SERVICE_PARAMETER_ERROR_SYNTAX);
        return;
    }

    for (index = 0U;
         index < (sizeof(g_command_table) /
                  sizeof(g_command_table[0]));
         index++)
    {//遍历at指令然后实施函数
        if (service_parameter_command_matches(
            &g_command_table[index],
            p_message->data))
        {
            system_health_mark(SYSTEM_TASK_PARAMETER,
                SYSTEM_STAGE_PARAMETER_HANDLER,
                SYSTEM_TRACE_STAGE(SYSTEM_STAGE_PARAMETER_HANDLER));
#ifdef AT_TEST
            if (0 != strcmp(
                    p_message->data,
                    SERVICE_PARAMETER_COMMAND_TEST_Q))
            {
                service_at_link_debug_mark(AT_LINK_BIT_COMMAND_MATCHED);
            }
#endif
            g_command_table[index].pf_handler(p_message);
            return;
        }
    }

    (void)service_uart_send_text(
        SERVICE_PARAMETER_ERROR_UNSUPPORT);
}

/**
 * @brief Respond to the base AT communication test command.
 *        响应基础 AT 通信测试命令。
 * @param[in] p_message Complete AT command message.
 * @param[out] None.
 * @return None.
 */
static void service_parameter_handle_at(
    const service_uart_at_message_t * const p_message)
{
    (void)p_message;
    (void)service_uart_send_text(SERVICE_PARAMETER_RESPONSE_OK);
}

/**
 * @brief Validate and apply one multi-motor AT command.
 *        校验并执行一条多电机 AT 命令。
 * @param[in] p_message Complete AT command message.
 * @param[out] None.
 * @return None.
 */
static void service_parameter_handle_motor_set(
    const service_uart_at_message_t * const p_message)
{
    bool update_group[SERVICE_PARAMETER_MOTOR_COUNT] = {false};
    int16_t speed_group[SERVICE_PARAMETER_MOTOR_COUNT] = {0};
    service_parameter_parse_result_t parse_result =
        SERVICE_PARAMETER_PARSE_OK;
    motor_status_t motor_status = MOTOR_OK;
    uint32_t index = 0U;
    uint32_t now_ms = osKernelGetTickCount();
    bool motor_test_requested = false;
//----------------------↑define --------------------------------------------//

    if ((now_ms - p_message->timestamp_ms) >=
        SERVICE_PARAMETER_MOTOR_TIMEOUT_MS)
    {
        (void)service_uart_send_text(
            SERVICE_PARAMETER_ERROR_TIMEOUT);
        return;
    }//指令是否超时

    parse_result = service_parameter_parse_motor_updates(
        &p_message->data[
            sizeof(SERVICE_PARAMETER_COMMAND_MOTOR) - 1U],
        update_group,
        speed_group);//解码AT指令并且获得各个电机的速度
    if (SERVICE_PARAMETER_PARSE_OK != parse_result)
    {
        service_parameter_send_parse_error(parse_result);
        return;
    }

    for (index = 0U; index < SERVICE_PARAMETER_MOTOR_COUNT; index++)
    {
        int16_t requested_speed = update_group[index]
            ? speed_group[index]
            : g_motor_speed[index];
        if (0 != requested_speed)
        {
            motor_test_requested = true;
            break;
        }
    }
    service_control_motor_test_set_active(motor_test_requested);

    for (index = 0U; index < SERVICE_PARAMETER_MOTOR_COUNT; index++)
    {
        if (!update_group[index])//这里是检查速度是否被更新
        {
            continue;
        }

        motor_status = drv_adapter_motor_set_speed(
            (motor_index_t)index,
            speed_group[index]);//这里就根据上面解码获得的speed_group设置速度了
        if (MOTOR_OK != motor_status)
        {
            (void)drv_adapter_motor_stop_all();
            service_parameter_motor_clear();
            (void)service_uart_send_text(
                SERVICE_PARAMETER_ERROR_MOTOR);
            return;
        }

        g_motor_speed[index] = speed_group[index];
    }

    g_last_motor_command_ms = p_message->timestamp_ms;
    g_motor_command_is_active = service_parameter_motor_is_active();
    (void)service_uart_send_text(SERVICE_PARAMETER_RESPONSE_OK);
}

/**
 * @brief Return the cached speed command for all eight motors.
 *        返回八路电机的缓存速度命令。
 * @param[in] p_message Complete AT command message.
 * @param[out] None.
 * @return None.
 */
static void service_parameter_handle_motor_query(
    const service_uart_at_message_t * const p_message)
{
    int text_length = 0;

    (void)p_message;
    text_length = snprintf(
        g_parameter_response,
        sizeof(g_parameter_response),
        "+MOTOR:%d,%d,%d,%d,%d,%d,%d,%d\r\nOK\r\n",
        (int)g_motor_speed[0],
        (int)g_motor_speed[1],
        (int)g_motor_speed[2],
        (int)g_motor_speed[3],
        (int)g_motor_speed[4],
        (int)g_motor_speed[5],
        (int)g_motor_speed[6],
        (int)g_motor_speed[7]);
    if ((0 >= text_length) ||
        ((int)sizeof(g_parameter_response) <= text_length))
    {
        (void)service_uart_send_text(SERVICE_PARAMETER_ERROR_BUSY);
        return;
    }

    (void)service_uart_send_text(g_parameter_response);
}

/**
 * @brief Stop every motor and clear the AT motor command cache.
 *        停止全部电机并清除 AT 电机命令缓存。
 * @param[in] p_message Complete AT command message.
 * @param[out] None.
 * @return None.
 */
static void service_parameter_handle_motor_stop(
    const service_uart_at_message_t * const p_message)
{
    (void)p_message;

    if (MOTOR_OK != drv_adapter_motor_stop_all())
    {
        (void)service_uart_send_text(SERVICE_PARAMETER_ERROR_MOTOR);
        return;
    }

    service_parameter_motor_clear();
    (void)service_uart_send_text(SERVICE_PARAMETER_RESPONSE_OK);
}

/**
 * @brief Return one integer-formatted sensor-state snapshot.
 *        返回一份整数格式的传感器状态快照。
 * @param[in] p_message Complete AT command message.
 * @param[out] None.
 * @return None.
 */
static void service_parameter_handle_sensor_query(
    const service_uart_at_message_t * const p_message)
{
    auv_state_t state = {0};
    int32_t temperature = 0;
    int32_t depth = 0;
    uint8_t valid_flags = 0U;
    int16_t roll = 0;
    int16_t pitch = 0;
    int16_t yaw = 0;
    int text_length = 0;

    (void)p_message;
    if (!service_sensor_get_auv_state(&state))
    {
        (void)service_uart_send_text(SERVICE_PARAMETER_ERROR_BUSY);
        return;
    }

    if (state.temp_depth.valid)
    {
        valid_flags |= 0x01U;
        temperature = state.temp_depth.temperature;
        depth = state.temp_depth.depth;
    }
    if (state.imu.valid)
    {
        valid_flags |= 0x02U;
        roll = service_parameter_angle_to_i16(state.imu.roll);
        pitch = service_parameter_angle_to_i16(state.imu.pitch);
        yaw = service_parameter_angle_to_i16(state.imu.yaw);
    }

    text_length = snprintf(
        g_parameter_response,
        sizeof(g_parameter_response),
        "+SENSOR:VALID=%u,TEMP=%ld,DEPTH=%ld,"
        "ROLL=%d,PITCH=%d,YAW=%d\r\nOK\r\n",
        (unsigned int)valid_flags,
        (long)temperature,
        (long)depth,
        (int)roll,
        (int)pitch,
        (int)yaw);
    if ((0 >= text_length) ||
        ((int)sizeof(g_parameter_response) <= text_length))
    {
        (void)service_uart_send_text(SERVICE_PARAMETER_ERROR_BUSY);
        return;
    }

    (void)service_uart_send_text(g_parameter_response);
}

/**
 * @brief Return the active Roll, Pitch, Yaw and Depth PID targets.
 * @param[in] p_message Complete AT command message.
 * @return None.
 */
static void service_parameter_handle_pid_target_query(
    const service_uart_at_message_t * const p_message)
{
    service_control_target_snapshot_t target = {0};
    int text_length = 0;

    (void)p_message;
    if (!service_control_target_snapshot_get(&target))
    {
        (void)service_uart_send_text(SERVICE_PARAMETER_ERROR_BUSY);
        return;
    }

    text_length = snprintf(
        g_parameter_response,
        sizeof(g_parameter_response),
        "+PIDTARGET:VALID=0x%02X,ROLL_DEG=%.7g,PITCH_DEG=%.7g,"
        "YAW_DEG=%.7g,DEPTH_M=%.7g\r\nOK\r\n",
        (unsigned int)target.valid_flags,
        (double)target.roll_deg,
        (double)target.pitch_deg,
        (double)target.yaw_deg,
        (double)target.depth_m);
    if ((0 >= text_length) ||
        ((int)sizeof(g_parameter_response) <= text_length))
    {
        (void)service_uart_send_text(SERVICE_PARAMETER_ERROR_BUSY);
        return;
    }

    (void)service_uart_send_text(g_parameter_response);
}

#ifdef AT_TEST
/**
 * @brief Return control-path and I2C diagnostic snapshots.
 *        返回控制链路与 I2C 诊断快照。
 * @param[in] p_message Complete AT command message.
 * @return None.
 */
static void service_parameter_handle_test_query(
    const service_uart_at_message_t * const p_message)
{
    service_control_diagnostic_snapshot_t control = {0};
    bsp_uart_rx_diagnostic_t uart = {0};
    uint32_t i2c_age_ms = 0U;
    int text_length = 0;

    (void)p_message;
    service_test_handler_debug_begin(
        osThreadGetStackSpace(osThreadGetId()));
    service_test_handler_debug_mark(
        TEST_HANDLER_BIT_CONTROL_SNAPSHOT_STARTED,
        osThreadGetStackSpace(osThreadGetId()));
    if (!service_control_diagnostic_snapshot_get(&control))
    {
        (void)service_uart_send_text(SERVICE_PARAMETER_ERROR_BUSY);
        return;
    }
    service_test_handler_debug_mark(
        TEST_HANDLER_BIT_CONTROL_SNAPSHOT_COMPLETE,
        osThreadGetStackSpace(osThreadGetId()));

    text_length = snprintf(
        g_test_response,
        sizeof(g_test_response),
        "+TESTCTRL:BITS=0x%08lX,ERR=%lu,EXEC=%lu,AGE=%lu,"
        "SEQ=%u,FLAGS=0x%02X,CMD_AGE=%lu,LINK=%u,TEST=%u,"
        "AXIS=%d/%d/%d/%d,FB=%u,IMU_AGE=%lu,DEPTH_AGE=%lu,"
        "OUT=%d/%d/%d/%d/%d/%d/%d/%d,FRAMES=%lu,DONE=%lu,"
        "DAMP=%u,DAMP_MS=%lu,ROLL_T=%.7g,PITCH_T=%.7g,YAW_T=%.7g,DROP=%lu,"
        "DLINK=%lu,DSTATE=%lu,DFB=%lu,DMOTOR=%lu,DPARAM=%lu\r\n",
        (unsigned long)control.bits,
        (unsigned long)control.error,
        (unsigned long)control.execute_status,
        (unsigned long)control.progress_age_ms,
        (unsigned int)control.sequence,
        (unsigned int)control.flags,
        (unsigned long)control.command_age_ms,
        control.link_active ? 1U : 0U,
        control.motor_test_active ? 1U : 0U,
        (int)control.axis[0],
        (int)control.axis[1],
        (int)control.axis[2],
        (int)control.axis[3],
        control.feedback_valid ? 1U : 0U,
        (unsigned long)control.imu_age_ms,
        (unsigned long)control.depth_age_ms,
        (int)control.motor_output[0],
        (int)control.motor_output[1],
        (int)control.motor_output[2],
        (int)control.motor_output[3],
        (int)control.motor_output[4],
        (int)control.motor_output[5],
        (int)control.motor_output[6],
        (int)control.motor_output[7],
        (unsigned long)control.frame_count,
        (unsigned long)control.complete_count,
        control.attitude_damping_active ? 1U : 0U,
        (unsigned long)control.damping_stable_ms,
        (double)control.target_roll_deg,
        (double)control.target_pitch_deg,
        (double)control.target_yaw_deg,
        (unsigned long)control.disconnect_count,
        (unsigned long)control.disconnect_link_count,
        (unsigned long)control.disconnect_state_count,
        (unsigned long)control.disconnect_feedback_count,
        (unsigned long)control.disconnect_motor_count,
        (unsigned long)control.disconnect_parameter_count);
    service_test_handler_debug_mark(
        TEST_HANDLER_BIT_CONTROL_FORMATTED,
        osThreadGetStackSpace(osThreadGetId()));
    if ((0 >= text_length) ||
        ((int)sizeof(g_test_response) <= text_length) ||
        !service_uart_send_text(g_test_response))
    {
        return;
    }
    service_test_handler_debug_mark(
        TEST_HANDLER_BIT_CONTROL_SENT,
        osThreadGetStackSpace(osThreadGetId()));

    i2c_age_ms = osKernelGetTickCount() - g_i2c_debug_progress_ms;
    text_length = snprintf(
        g_test_response,
        sizeof(g_test_response),
        "+TESTI2C:BITS=0x%02lX,LAST_BITS=0x%02lX,ERR=%lu,"
        "OP=%lu,HAL=%lu,HAL_ERR=0x%08lX,STATE=0x%08lX,"
        "SR1=0x%04lX,SR2=0x%04lX,DUR=%lu,MUTEX=%lu,AGE=%lu,"
        "DONE=%lu,FAIL=%lu,RECOVER=%lu,"
        "RECOVER_FAIL=%lu,PULSES=%lu,SCL=%lu,SDA=%lu,BUSY=%lu\r\n",
        (unsigned long)g_i2c_debug_bits,
        (unsigned long)g_i2c_debug_failure_bits,
        (unsigned long)g_i2c_debug_error,
        (unsigned long)g_i2c_debug_failure_operation,
        (unsigned long)g_i2c_debug_hal_status,
        (unsigned long)g_i2c_debug_failure_hal_error,
        (unsigned long)g_i2c_debug_failure_hal_state,
        (unsigned long)g_i2c_debug_failure_sr1,
        (unsigned long)g_i2c_debug_failure_sr2,
        (unsigned long)g_i2c_debug_failure_duration_ms,
        (unsigned long)g_i2c_debug_failure_mutex_wait_ms,
        (unsigned long)i2c_age_ms,
        (unsigned long)g_i2c_debug_complete_count,
        (unsigned long)g_i2c_debug_failure_count,
        (unsigned long)g_i2c_debug_recovery_count,
        (unsigned long)g_i2c_debug_recovery_failure_count,
        (unsigned long)g_i2c_debug_recovery_clock_pulses,
        (unsigned long)g_i2c_debug_failure_scl,
        (unsigned long)g_i2c_debug_failure_sda,
        (unsigned long)g_i2c_debug_failure_busy);
    service_test_handler_debug_mark(
        TEST_HANDLER_BIT_I2C_FORMATTED,
        osThreadGetStackSpace(osThreadGetId()));
    if ((0 >= text_length) ||
        ((int)sizeof(g_test_response) <= text_length) ||
        !service_uart_send_text(g_test_response))
    {
        return;
    }
    service_test_handler_debug_mark(
        TEST_HANDLER_BIT_I2C_SENT,
        osThreadGetStackSpace(osThreadGetId()));

    if (!bsp_uart_driver_rx_diagnostic_get(&uart))
    {
        (void)service_uart_send_text(SERVICE_PARAMETER_ERROR_BUSY);
        return;
    }
    service_test_handler_debug_mark(
        TEST_HANDLER_BIT_UART_SNAPSHOT_COMPLETE,
        osThreadGetStackSpace(osThreadGetId()));
    text_length = snprintf(
        g_test_response,
        sizeof(g_test_response),
        "+TESTUART:ERR=0x%08lX,ERRORS=%lu,ORE=%lu,FE=%lu,NE=%lu,"
        "PE=%lu,RECOVER=%lu,FAIL=%lu,PENDING=%u\r\n",
        (unsigned long)uart.last_error,
        (unsigned long)uart.error_count,
        (unsigned long)uart.overrun_count,
        (unsigned long)uart.framing_count,
        (unsigned long)uart.noise_count,
        (unsigned long)uart.parity_count,
        (unsigned long)uart.recovery_count,
        (unsigned long)uart.recovery_failure_count,
        uart.recovery_pending ? 1U : 0U);
    service_test_handler_debug_mark(
        TEST_HANDLER_BIT_UART_FORMATTED,
        osThreadGetStackSpace(osThreadGetId()));
    if ((0 >= text_length) ||
        ((int)sizeof(g_test_response) <= text_length) ||
        !service_uart_send_text(g_test_response))
    {
        return;
    }
    service_test_handler_debug_mark(
        TEST_HANDLER_BIT_UART_SENT,
        osThreadGetStackSpace(osThreadGetId()));

    text_length = snprintf(
        g_test_response,
        sizeof(g_test_response),
        "+TESTAT:BITS=0x%08lX\r\n",
        (unsigned long)service_at_link_debug_get());
    service_test_handler_debug_mark(
        TEST_HANDLER_BIT_AT_FORMATTED,
        osThreadGetStackSpace(osThreadGetId()));
    if ((0 >= text_length) ||
        ((int)sizeof(g_test_response) <= text_length) ||
        !service_uart_send_text(g_test_response))
    {
        return;
    }
    service_test_handler_debug_mark(
        TEST_HANDLER_BIT_AT_SENT,
        osThreadGetStackSpace(osThreadGetId()));

    if (service_uart_send_text(SERVICE_PARAMETER_RESPONSE_OK))
    {
        service_test_handler_debug_mark(
            TEST_HANDLER_BIT_COMPLETE,
            osThreadGetStackSpace(osThreadGetId()));
    }
}
#endif

/**
 * @brief Parse and update one field of one PID loop
 *        解析并修改一个 PID 环中的一个参数
 * @param[in] p_message Complete PIDSET command message
 * @return None
 */
static void service_parameter_handle_pid_set(
    const service_uart_at_message_t * const p_message)
{
    /* 定位 payload：跳过 "PIDSET" 命令前缀，
     * 例如原始数据为 "PIDSET=DEPTH,KP,0.5"，p_cursor 指向 "=DEPTH,KP,0.5" */
    const char *p_cursor = &p_message->data[
        sizeof(SERVICE_PARAMETER_COMMAND_PID_SET) - 1U];

    /* 初始化为非法值，保证提前退出路径的安全 */
    pid_auv_control_pid_loop_t loop = PID_AUV_LOOP_COUNT;
    service_parameter_pid_field_t field =
        SERVICE_PARAMETER_PID_FIELD_KP;
    pid_controller_config_t config = {0};
    service_parameter_parse_result_t parse_result =
        SERVICE_PARAMETER_PARSE_OK;

    /* ---------- 第1步：从 AT payload 中解析标识符 ---------- */

    /* 例如从 "=DEPTH,KP,0.5" 中解析出环名称 "DEPTH" */
    parse_result = service_parameter_parse_pid_loop(&p_cursor, &loop);
    if (SERVICE_PARAMETER_PARSE_OK == parse_result)
    {
        /* 例如从剩余的 ",KP,0.5" 中解析出字段名 "KP" */
        parse_result = service_parameter_parse_pid_field(
            &p_cursor,
            ',',
            &field);
    }
    if (SERVICE_PARAMETER_PARSE_OK != parse_result)
    {
        service_parameter_send_parse_error(parse_result);
        return;
    }

    /* ---------- 第2步：从控制层读取当前 PID 配置 ---------- */

    if (PID_AUV_CONTROL_OK != service_control_pid_config_get(
            loop,
            &config))
    {
        /* 控制模块忙或环名称非法 */
        (void)service_uart_send_text(SERVICE_PARAMETER_ERROR_BUSY);
        return;
    }

    /* ---------- 第3步：将新值写入本地副本并校验 ---------- */

    /* 将解析出的数值写入本地 config 副本的对应字段 */
    parse_result = service_parameter_update_pid_field(
        &config,
        field,
        p_cursor);
    if ((SERVICE_PARAMETER_PARSE_OK != parse_result) ||
        !pid_controller_config_is_valid(&config))
    {
        /* 字符串格式错误 → 语法错误；数值超限 → 范围错误 */
        service_parameter_send_parse_error(
            (SERVICE_PARAMETER_PARSE_SYNTAX == parse_result)
                ? SERVICE_PARAMETER_PARSE_SYNTAX
                : SERVICE_PARAMETER_PARSE_RANGE);
        return;
    }

    /* ---------- 第4步：写回控制层 ---------- */

    if (PID_AUV_CONTROL_OK != service_control_pid_config_set(
            loop,
            &config))
    {
        (void)service_uart_send_text(SERVICE_PARAMETER_ERROR_BUSY);
        return;
    }

    (void)service_uart_send_text(SERVICE_PARAMETER_RESPONSE_OK);
}

/**
 * @brief Return one field or the complete configuration of one PID loop.
 *        返回一个 PID 环的单字段或完整配置。
 * @param[in] p_message Complete PIDGET command message
 * @return None
 */
static void service_parameter_handle_pid_get(
    const service_uart_at_message_t * const p_message)
{
    const char *p_cursor = &p_message->data[
        sizeof(SERVICE_PARAMETER_COMMAND_PID_GET) - 1U];
    pid_auv_control_pid_loop_t loop = PID_AUV_LOOP_COUNT;
    service_parameter_pid_field_t field =
        SERVICE_PARAMETER_PID_FIELD_KP;
    pid_controller_config_t config = {0};
    service_parameter_parse_result_t parse_result =
        SERVICE_PARAMETER_PARSE_OK;
    int text_length = 0;

#ifdef AT_TEST
    service_at_link_debug_mark(AT_LINK_BIT_PID_GET_ENTERED);
#endif

    if (NULL == strchr(p_cursor, ','))
    {
        if (!service_parameter_find_pid_loop(
                p_cursor,
                strlen(p_cursor),
                &loop))
        {
            (void)service_uart_send_text(SERVICE_PARAMETER_ERROR_SYNTAX);
            return;
        }
        if (!service_parameter_send_pid_loop(loop))
        {
            (void)service_uart_send_text(SERVICE_PARAMETER_ERROR_BUSY);
            return;
        }
        if (service_uart_send_text(SERVICE_PARAMETER_RESPONSE_OK))
        {
#ifdef AT_TEST
            service_at_link_debug_mark(AT_LINK_BIT_PID_GET_COMPLETE);
#endif
        }
        return;
    }

    parse_result = service_parameter_parse_pid_loop(&p_cursor, &loop);
    if (SERVICE_PARAMETER_PARSE_OK == parse_result)
    {
        parse_result = service_parameter_parse_pid_field(
            &p_cursor,
            '\0',
            &field);
    }
    if (SERVICE_PARAMETER_PARSE_OK != parse_result)
    {
        service_parameter_send_parse_error(parse_result);
        return;
    }
    if (PID_AUV_CONTROL_OK != service_control_pid_config_get(
            loop,
            &config))
    {
        (void)service_uart_send_text(SERVICE_PARAMETER_ERROR_BUSY);
        return;
    }

    if (SERVICE_PARAMETER_PID_FIELD_IMPROVEMENTS == field)
    {
        text_length = snprintf(
            g_parameter_response,
            sizeof(g_parameter_response),
            "+PID:%s,%s,0x%lX\r\nOK\r\n",
            g_pid_loop_table[(uint32_t)loop].p_name,
            g_pid_field_table[(uint32_t)field].p_name,
            (unsigned long)config.improvements);
    }
    else
    {
        text_length = snprintf(
            g_parameter_response,
            sizeof(g_parameter_response),
            "+PID:%s,%s,%.7g\r\nOK\r\n",
            g_pid_loop_table[(uint32_t)loop].p_name,
            g_pid_field_table[(uint32_t)field].p_name,
            (double)service_parameter_read_pid_float(
                &config,
                field));
    }
    if ((0 >= text_length) ||
        ((int)sizeof(g_parameter_response) <= text_length))
    {
        (void)service_uart_send_text(SERVICE_PARAMETER_ERROR_BUSY);
        return;
    }

    (void)service_uart_send_text(g_parameter_response);
}

/**
 * @brief Return the complete configuration of every PID loop.
 *        返回全部 PID 环的完整配置。
 * @param[in] p_message Complete PIDGET query message.
 * @return None.
 */
static void service_parameter_handle_pid_get_all(
    const service_uart_at_message_t * const p_message)
{
    uint32_t index = 0U;

    (void)p_message;
    for (index = 0U;
         index < (sizeof(g_pid_loop_table) /
                  sizeof(g_pid_loop_table[0]));
         index++)
    {
        if (!service_parameter_send_pid_loop(
                g_pid_loop_table[index].loop))
        {
            (void)service_uart_send_text(SERVICE_PARAMETER_ERROR_BUSY);
            return;
        }
    }
    (void)service_uart_send_text(SERVICE_PARAMETER_RESPONSE_OK);
}

/**
 * @brief Stop propulsion, request Bootloader mode, and reset the MCU.
 * @param[in] p_message Complete FWUPDATE command message.
 * @return None.
 */
static void service_parameter_handle_fwupdate(
    const service_uart_at_message_t * const p_message)
{
    (void)p_message;
    (void)drv_adapter_motor_stop_all();
    service_parameter_motor_clear();

    if (!boot_flag_request_upgrade())
    {
        (void)service_uart_send_text(SERVICE_PARAMETER_ERROR_FLASH);
        return;
    }
    HAL_NVIC_SystemReset();
}

/**
 * @brief Return the retained record from the preceding boot.
 * @param[in] p_message Complete CRASH query message.
 * @return None.
 */
static void service_parameter_handle_crash_query(
    const service_uart_at_message_t * const p_message)
{
    system_health_record_t record = {0};
    uint32_t index = 0U;
    int text_length = 0;

    (void)p_message;
    if (!system_health_get_last_record(&record))
    {
        (void)service_uart_send_text("+CRASH:NONE\r\nOK\r\n");
        return;
    }

    text_length = snprintf(g_parameter_response,
        sizeof(g_parameter_response),
        "+CRASH:VER=%lu,CHECK=0x%08lX,RESET=0x%08lX,"
        "FAILED=%lu,TICK=%lu\r\n",
        (unsigned long)record.version,
        (unsigned long)record.checksum,
        (unsigned long)record.reset_reason,
        (unsigned long)record.failed_task,
        (unsigned long)record.failure_tick);
    if ((0 >= text_length) ||
        ((int)sizeof(g_parameter_response) <= text_length) ||
        !service_uart_send_text(g_parameter_response))
    {
        return;
    }

    for (index = 0U; index < SYSTEM_TASK_COUNT; index++)
    {
        text_length = snprintf(g_parameter_response,
            sizeof(g_parameter_response),
            "+CRASHTASK:%lu,TRACE=0x%08lX,STAGE=%lu,HB=%lu\r\n",
            (unsigned long)index,
            (unsigned long)record.tasks[index].trace_bits,
            (unsigned long)record.tasks[index].last_stage,
            (unsigned long)record.tasks[index].heartbeat);
        if ((0 >= text_length) ||
            ((int)sizeof(g_parameter_response) <= text_length) ||
            !service_uart_send_text(g_parameter_response))
        {
            return;
        }
    }
    (void)service_uart_send_text(SERVICE_PARAMETER_RESPONSE_OK);
}

/**
 * @brief Clear the queryable record from the preceding boot.
 * @param[in] p_message Complete CRASHCLR command message.
 * @return None.
 */
static void service_parameter_handle_crash_clear(
    const service_uart_at_message_t * const p_message)
{
    (void)p_message;
    system_health_clear_last_record();
    (void)service_uart_send_text(SERVICE_PARAMETER_RESPONSE_OK);
}

/**
 * @brief Return the supported AT command list.
 *        返回支持的 AT 命令列表。
 * @param[in] p_message Complete AT command message.
 * @param[out] None.
 * @return None.
 */
static void service_parameter_handle_help_query(
    const service_uart_at_message_t * const p_message)
{
    (void)p_message;
    (void)service_uart_send_text(
        "+HELP:\r\nAT,\r\nAT+MOTOR=<ID>,<SPEED>[,...],\r\nAT+MOTOR?,"
        "\r\nAT+MSTOP,\r\nAT+SENSOR?,"
        "\r\nAT+PIDTARGET?,"
        "\r\nAT+PIDSET=<LOOP>,<FIELD>,<VALUE>,"
        "\r\nAT+PIDGET=<LOOP>,<FIELD>,"
        "\r\nAT+PIDGET=<LOOP>,\r\nAT+PIDGET?,"
#ifdef AT_TEST
        "\r\nAT+TEST?,"
#endif
        "\r\nAT+FWUPDATE,"
        "\r\nAT+CRASH?,\r\nAT+CRASHCLR,"
        "\r\nAT+HELP,\r\nAT+HELP?\r\nOK\r\n");
}

/**
 * @brief Parse motor-number and speed pairs into local update arrays.
 *        将电机编号和速度对解析到局部更新数组。
 * @param[in] p_text Text after the AT+MOTOR= prefix.
 * @param[out] p_update_group Per-motor update flags.
 * @param[out] p_speed_group Per-motor requested speeds.
 * @return Parse result describing success, syntax, or range failure.
 */
static service_parameter_parse_result_t
    service_parameter_parse_motor_updates(
        const char *p_text,
        bool *p_update_group,
        int16_t *p_speed_group)
{
    const char *p_cursor = p_text;
    service_parameter_parse_result_t result =
        SERVICE_PARAMETER_PARSE_OK;
    int32_t motor_number = 0;
    int32_t speed = 0;
    uint32_t item_count = 0U;
    uint32_t motor_index = 0U;

    if ((NULL == p_text) ||
        (NULL == p_update_group) ||
        (NULL == p_speed_group) ||
        ('\0' == *p_text))
    {
        return SERVICE_PARAMETER_PARSE_SYNTAX;
    }

    for (;;)
    {
        result = service_parameter_parse_integer(
            &p_cursor,
            &motor_number);
        if (SERVICE_PARAMETER_PARSE_OK != result)
        {
            return result;
        }
        if ((1 > motor_number) ||
            ((int32_t)SERVICE_PARAMETER_MOTOR_COUNT < motor_number))
        {
            return SERVICE_PARAMETER_PARSE_RANGE;
        }
        if (',' != *p_cursor)
        {
            return SERVICE_PARAMETER_PARSE_SYNTAX;
        }
        p_cursor++;

        result = service_parameter_parse_integer(&p_cursor, &speed);
        if (SERVICE_PARAMETER_PARSE_OK != result)
        {
            return result;
        }
        if ((MOTOR_SPEED_MIN > speed) || (MOTOR_SPEED_MAX < speed))
        {
            return SERVICE_PARAMETER_PARSE_RANGE;
        }

        motor_index = (uint32_t)(motor_number - 1);
        if (p_update_group[motor_index])
        {
            return SERVICE_PARAMETER_PARSE_SYNTAX;
        }
        p_update_group[motor_index] = true;
        p_speed_group[motor_index] = (int16_t)speed;
        item_count++;

        if ('\0' == *p_cursor)
        {
            break;
        }
        if ((',' != *p_cursor) ||
            (SERVICE_PARAMETER_MOTOR_COUNT <= item_count))
        {
            return SERVICE_PARAMETER_PARSE_SYNTAX;
        }
        p_cursor++;
        if ('\0' == *p_cursor)
        {
            return SERVICE_PARAMETER_PARSE_SYNTAX;
        }
    }

    return (0U == item_count)
        ? SERVICE_PARAMETER_PARSE_SYNTAX
        : SERVICE_PARAMETER_PARSE_OK;
}

/**
 * @brief Parse one bounded signed decimal integer without library tokenizers.
 *        不使用库分词器解析一个有界有符号十进制整数。
 * @param[in,out] pp_text Current text cursor and resulting end cursor.
 * @param[out] p_value Parsed signed value.
 * @return Parse result describing success, syntax, or overflow.
 */
static service_parameter_parse_result_t
    service_parameter_parse_integer(
        const char **pp_text,
        int32_t *p_value)
{
    const char *p_cursor = NULL;
    uint32_t magnitude = 0U;
    uint32_t limit = (uint32_t)INT32_MAX;
    bool is_negative = false;

    if ((NULL == pp_text) ||
        (NULL == *pp_text) ||
        (NULL == p_value))
    {
        return SERVICE_PARAMETER_PARSE_SYNTAX;
    }

    p_cursor = *pp_text;
    if (('-' == *p_cursor) || ('+' == *p_cursor))
    {
        is_negative = ('-' == *p_cursor);
        p_cursor++;
    }
    if (('0' > *p_cursor) || ('9' < *p_cursor))
    {
        return SERVICE_PARAMETER_PARSE_SYNTAX;
    }

    if (is_negative)
    {
        limit = (uint32_t)INT32_MAX + 1U;
    }

    while (('0' <= *p_cursor) && ('9' >= *p_cursor))
    {
        uint32_t digit = (uint32_t)(*p_cursor - '0');

        if (magnitude > ((limit - digit) / 10U))
        {
            return SERVICE_PARAMETER_PARSE_RANGE;
        }
        magnitude = (magnitude * 10U) + digit;
        p_cursor++;
    }

    if (is_negative)
    {
        if (((uint32_t)INT32_MAX + 1U) == magnitude)
        {
            *p_value = INT32_MIN;
        }
        else
        {
            *p_value = -(int32_t)magnitude;
        }
    }
    else
    {
        *p_value = (int32_t)magnitude;
    }

    *pp_text = p_cursor;
    return SERVICE_PARAMETER_PARSE_OK;
}

/**
 * @brief Parse one PID loop name followed by a comma
 *        解析一个以逗号结束的 PID 环名称
 * @param[in,out] pp_text Current text cursor and next field cursor
 * @param[out] p_loop Parsed PID loop
 * @return Parse result describing success or syntax failure
 */
static service_parameter_parse_result_t
    service_parameter_parse_pid_loop(
        const char **pp_text,
        pid_auv_control_pid_loop_t *p_loop)
{
    const char *p_end = NULL;
    size_t name_length = 0U;

    if ((NULL == pp_text) || (NULL == *pp_text) || (NULL == p_loop))
    {
        return SERVICE_PARAMETER_PARSE_SYNTAX;
    }
    p_end = strchr(*pp_text, ',');
    if ((NULL == p_end) || (p_end == *pp_text))
    {
        return SERVICE_PARAMETER_PARSE_SYNTAX;
    }
    name_length = (size_t)(p_end - *pp_text);
    if (!service_parameter_find_pid_loop(*pp_text, name_length, p_loop))
    {
        return SERVICE_PARAMETER_PARSE_SYNTAX;
    }
    *pp_text = p_end + 1;
    return SERVICE_PARAMETER_PARSE_OK;
}

/** @brief Find one PID loop by its exact wire name. */
static bool service_parameter_find_pid_loop(
    const char * const p_text,
    const size_t text_length,
    pid_auv_control_pid_loop_t * const p_loop)
{
    uint32_t index = 0U;

    if ((NULL == p_text) || (NULL == p_loop) || (0U == text_length))
    {
        return false;
    }
    for (index = 0U;
         index < (sizeof(g_pid_loop_table) /
                  sizeof(g_pid_loop_table[0]));
         index++)
    {
        if ((text_length == strlen(g_pid_loop_table[index].p_name)) &&
            (0 == strncmp(
                p_text,
                g_pid_loop_table[index].p_name,
                text_length)))
        {
            *p_loop = g_pid_loop_table[index].loop;
            return true;
        }
    }
    return false;
}

/**
 * @brief Parse one PID field name up to the required delimiter
 *        解析一个直到指定分隔符的 PID 参数名称
 * @param[in,out] pp_text Current text cursor and next value cursor
 * @param[in] delimiter Required trailing delimiter or string terminator
 * @param[out] p_field Parsed PID field
 * @return Parse result describing success or syntax failure
 */
static service_parameter_parse_result_t
    service_parameter_parse_pid_field(
        const char **pp_text,
        const char delimiter,
        service_parameter_pid_field_t *p_field)
{
    const char *p_end = NULL;
    size_t name_length = 0U;
    uint32_t index = 0U;

    if ((NULL == pp_text) || (NULL == *pp_text) || (NULL == p_field))
    {
        return SERVICE_PARAMETER_PARSE_SYNTAX;
    }
    p_end = ('\0' == delimiter)
        ? (*pp_text + strlen(*pp_text))
        : strchr(*pp_text, delimiter);
    if ((NULL == p_end) || (p_end == *pp_text) ||
        (('\0' == delimiter) && ('\0' != *p_end)))
    {
        return SERVICE_PARAMETER_PARSE_SYNTAX;
    }
    name_length = (size_t)(p_end - *pp_text);

    for (index = 0U;
         index < (sizeof(g_pid_field_table) /
                  sizeof(g_pid_field_table[0]));
         index++)
    {
        if ((name_length == strlen(g_pid_field_table[index].p_name)) &&
            (0 == strncmp(
                *pp_text,
                g_pid_field_table[index].p_name,
                name_length)))
        {
            *p_field = g_pid_field_table[index].field;
            *pp_text = ('\0' == delimiter) ? p_end : (p_end + 1);
            return SERVICE_PARAMETER_PARSE_OK;
        }
    }

    return SERVICE_PARAMETER_PARSE_SYNTAX;
}

/**
 * @brief Parse one strict decimal floating-point value
 *        解析一个严格格式的十进制浮点数
 * @param[in] p_text Complete value text
 * @param[out] p_value Parsed floating-point value
 * @return Parse result describing success, syntax, or range failure
 */
static service_parameter_parse_result_t
    service_parameter_parse_float(
        const char *p_text,
        float *p_value)
{
    const char *p_cursor = p_text;
    char *p_end = NULL;
    double value = 0.0;
    uint32_t digit_count = 0U;
    uint32_t exponent_digit_count = 0U;

    if ((NULL == p_text) || (NULL == p_value) || ('\0' == *p_text))
    {
        return SERVICE_PARAMETER_PARSE_SYNTAX;
    }
    if (('-' == *p_cursor) || ('+' == *p_cursor))
    {
        p_cursor++;
    }
    while (('0' <= *p_cursor) && ('9' >= *p_cursor))
    {
        digit_count++;
        p_cursor++;
    }
    if ('.' == *p_cursor)
    {
        p_cursor++;
        while (('0' <= *p_cursor) && ('9' >= *p_cursor))
        {
            digit_count++;
            p_cursor++;
        }
    }
    if (0U == digit_count)
    {
        return SERVICE_PARAMETER_PARSE_SYNTAX;
    }
    if (('e' == *p_cursor) || ('E' == *p_cursor))
    {
        p_cursor++;
        if (('-' == *p_cursor) || ('+' == *p_cursor))
        {
            p_cursor++;
        }
        while (('0' <= *p_cursor) && ('9' >= *p_cursor))
        {
            exponent_digit_count++;
            p_cursor++;
        }
        if (0U == exponent_digit_count)
        {
            return SERVICE_PARAMETER_PARSE_SYNTAX;
        }
    }
    if ('\0' != *p_cursor)
    {
        return SERVICE_PARAMETER_PARSE_SYNTAX;
    }

    errno = 0;
    value = strtod(p_text, &p_end);
    if ((p_end != p_cursor) || (ERANGE == errno) ||
        (value > (double)FLT_MAX) || (value < -(double)FLT_MAX))
    {
        return SERVICE_PARAMETER_PARSE_RANGE;
    }
    *p_value = (float)value;
    return SERVICE_PARAMETER_PARSE_OK;
}

/**
 * @brief Parse one decimal or hexadecimal unsigned 32-bit value
 *        解析一个十进制或十六进制无符号 32 位整数
 * @param[in] p_text Complete value text
 * @param[out] p_value Parsed unsigned value
 * @return Parse result describing success, syntax, or range failure
 */
static service_parameter_parse_result_t
    service_parameter_parse_uint32(
        const char *p_text,
        uint32_t *p_value)
{
    const char *p_cursor = p_text;
    uint32_t value = 0U;
    uint32_t base = 10U;
    uint32_t digit_count = 0U;

    if ((NULL == p_text) || (NULL == p_value) || ('\0' == *p_text))
    {
        return SERVICE_PARAMETER_PARSE_SYNTAX;
    }
    if (('0' == p_cursor[0]) &&
        (('x' == p_cursor[1]) || ('X' == p_cursor[1])))
    {
        base = 16U;
        p_cursor += 2;
    }

    while ('\0' != *p_cursor)
    {
        uint32_t digit = 0U;

        if (('0' <= *p_cursor) && ('9' >= *p_cursor))
        {
            digit = (uint32_t)(*p_cursor - '0');
        }
        else if ((16U == base) &&
                 ('a' <= *p_cursor) && ('f' >= *p_cursor))
        {
            digit = (uint32_t)(*p_cursor - 'a') + 10U;
        }
        else if ((16U == base) &&
                 ('A' <= *p_cursor) && ('F' >= *p_cursor))
        {
            digit = (uint32_t)(*p_cursor - 'A') + 10U;
        }
        else
        {
            return SERVICE_PARAMETER_PARSE_SYNTAX;
        }
        if ((digit >= base) ||
            (value > ((UINT32_MAX - digit) / base)))
        {
            return SERVICE_PARAMETER_PARSE_RANGE;
        }
        value = (value * base) + digit;
        digit_count++;
        p_cursor++;
    }

    if (0U == digit_count)
    {
        return SERVICE_PARAMETER_PARSE_SYNTAX;
    }
    *p_value = value;
    return SERVICE_PARAMETER_PARSE_OK;
}

/**
 * @brief Parse and store one selected PID field
 *        解析并保存一个指定的 PID 参数
 * @param[in,out] p_config PID loop configuration
 * @param[in] field PID field to update
 * @param[in] p_value Complete field value text
 * @return Parse result describing success, syntax, or range failure
 */
static service_parameter_parse_result_t
    service_parameter_update_pid_field(
        pid_controller_config_t *p_config,
        const service_parameter_pid_field_t field,
        const char *p_value)
{
    service_parameter_parse_result_t result =
        SERVICE_PARAMETER_PARSE_OK;
    float float_value = 0.0F;
    uint32_t uint_value = 0U;

    if ((NULL == p_config) || (NULL == p_value))
    {
        return SERVICE_PARAMETER_PARSE_SYNTAX;
    }
    if (SERVICE_PARAMETER_PID_FIELD_IMPROVEMENTS == field)
    {
        result = service_parameter_parse_uint32(p_value, &uint_value);
        if (SERVICE_PARAMETER_PARSE_OK == result)
        {
            p_config->improvements = uint_value;
        }
        return result;
    }

    result = service_parameter_parse_float(p_value, &float_value);
    if (SERVICE_PARAMETER_PARSE_OK != result)
    {
        return result;
    }
    switch (field)
    {
        case SERVICE_PARAMETER_PID_FIELD_KP:
            p_config->kp = float_value;
            break;
        case SERVICE_PARAMETER_PID_FIELD_KI:
            p_config->ki = float_value;
            break;
        case SERVICE_PARAMETER_PID_FIELD_KD:
            p_config->kd = float_value;
            break;
        case SERVICE_PARAMETER_PID_FIELD_MAX_OUTPUT:
            p_config->max_output = float_value;
            break;
        case SERVICE_PARAMETER_PID_FIELD_DEAD_BAND:
            p_config->dead_band = float_value;
            break;
        case SERVICE_PARAMETER_PID_FIELD_INTEGRAL_LIMIT:
            p_config->integral_limit = float_value;
            break;
        case SERVICE_PARAMETER_PID_FIELD_COEFFICIENT_A:
            p_config->coefficient_a = float_value;
            break;
        case SERVICE_PARAMETER_PID_FIELD_COEFFICIENT_B:
            p_config->coefficient_b = float_value;
            break;
        case SERVICE_PARAMETER_PID_FIELD_OUTPUT_LPF_RC:
            p_config->output_lpf_rc = float_value;
            break;
        case SERVICE_PARAMETER_PID_FIELD_DERIVATIVE_LPF_RC:
            p_config->derivative_lpf_rc = float_value;
            break;
        default:
            return SERVICE_PARAMETER_PARSE_SYNTAX;
    }
    return SERVICE_PARAMETER_PARSE_OK;
}

/**
 * @brief Read one selected floating-point PID field
 *        读取一个指定的浮点 PID 参数
 * @param[in] p_config PID loop configuration
 * @param[in] field PID field to read
 * @return Selected field value
 */
static float service_parameter_read_pid_float(
    const pid_controller_config_t * const p_config,
    const service_parameter_pid_field_t field)
{
    switch (field)
    {
        case SERVICE_PARAMETER_PID_FIELD_KP:
            return p_config->kp;
        case SERVICE_PARAMETER_PID_FIELD_KI:
            return p_config->ki;
        case SERVICE_PARAMETER_PID_FIELD_KD:
            return p_config->kd;
        case SERVICE_PARAMETER_PID_FIELD_MAX_OUTPUT:
            return p_config->max_output;
        case SERVICE_PARAMETER_PID_FIELD_DEAD_BAND:
            return p_config->dead_band;
        case SERVICE_PARAMETER_PID_FIELD_INTEGRAL_LIMIT:
            return p_config->integral_limit;
        case SERVICE_PARAMETER_PID_FIELD_COEFFICIENT_A:
            return p_config->coefficient_a;
        case SERVICE_PARAMETER_PID_FIELD_COEFFICIENT_B:
            return p_config->coefficient_b;
        case SERVICE_PARAMETER_PID_FIELD_OUTPUT_LPF_RC:
            return p_config->output_lpf_rc;
        case SERVICE_PARAMETER_PID_FIELD_DERIVATIVE_LPF_RC:
            return p_config->derivative_lpf_rc;
        default:
            return 0.0F;
    }
}

/** @brief Send all wire fields for one PID loop on one AT response line. */
static bool service_parameter_send_pid_loop(
    const pid_auv_control_pid_loop_t loop)
{
    pid_controller_config_t config = {0};
    pid_auv_control_status_t config_status = PID_AUV_CONTROL_ERROR_STATE;
    bool send_status = false;
    int text_length = 0;

#ifdef AT_TEST
    service_at_link_debug_mark(AT_LINK_BIT_PID_LOOP_SEND_ENTERED);
#endif
    if (PID_AUV_LOOP_COUNT <= loop)
    {
        return false;
    }
    config_status = service_control_pid_config_get(loop, &config);
#ifdef AT_TEST
    service_at_link_debug_mark(AT_LINK_BIT_PID_CONFIG_READ);
#endif
    if (PID_AUV_CONTROL_OK != config_status)
    {
        return false;
    }
    text_length = snprintf(
        g_parameter_response,
        sizeof(g_parameter_response),
        "+PIDLOOP:%s,%.7g,%.7g,%.7g,%.7g,%.7g,0x%lX,"
        "%.7g,%.7g,%.7g,%.7g,%.7g\r\n",
        g_pid_loop_table[(uint32_t)loop].p_name,
        (double)config.kp,
        (double)config.ki,
        (double)config.kd,
        (double)config.max_output,
        (double)config.dead_band,
        (unsigned long)config.improvements,
        (double)config.integral_limit,
        (double)config.coefficient_a,
        (double)config.coefficient_b,
        (double)config.output_lpf_rc,
        (double)config.derivative_lpf_rc);
    if ((0 >= text_length) ||
        ((int)sizeof(g_parameter_response) <= text_length))
    {
        return false;
    }
#ifdef AT_TEST
    service_at_link_debug_mark(AT_LINK_BIT_PID_RESPONSE_FORMATTED);
    service_at_link_debug_mark(AT_LINK_BIT_UART_SEND_ENTERED);
    service_at_link_debug_tx_set_active(true);
#endif
    send_status = service_uart_send_text(g_parameter_response);
#ifdef AT_TEST
    service_at_link_debug_tx_set_active(false);
#endif
    return send_status;
}

/**
 * @brief Compare one AT line against an exact or prefix table entry.
 *        按精确或前缀方式匹配一条 AT 命令表项。
 * @param[in] p_entry Command table entry.
 * @param[in] p_text Complete AT line.
 * @param[out] None.
 * @return true when the line matches the entry.
 */
static bool service_parameter_command_matches(
    const service_parameter_command_entry_t * const p_entry,
    const char * const p_text)
{
    size_t command_length = 0U;

    if ((NULL == p_entry) ||
        (NULL == p_entry->p_command) ||
        (NULL == p_entry->pf_handler) ||
        (NULL == p_text))
    {
        return false;
    }

    if (SERVICE_PARAMETER_MATCH_EXACT == p_entry->match_type)
    {
        return (0 == strcmp(p_text, p_entry->p_command));
    }

    command_length = strlen(p_entry->p_command);
    return (0 == strncmp(
        p_text,
        p_entry->p_command,
        command_length));
}

/**
 * @brief Check whether any cached motor command is nonzero.
 *        检查缓存中是否存在非零电机命令。
 * @param[in] None.
 * @param[out] None.
 * @return true when at least one motor command is active.
 */
static bool service_parameter_motor_is_active(void)
{
    uint32_t index = 0U;

    for (index = 0U; index < SERVICE_PARAMETER_MOTOR_COUNT; index++)
    {
        if (0 != g_motor_speed[index])
        {
            return true;
        }
    }

    return false;
}

/**
 * @brief Clear all cached motor commands and watchdog state.
 *        清除全部电机命令缓存和看门狗状态。
 * @param[in] None.
 * @param[out] None.
 * @return None.
 */
static void service_parameter_motor_clear(void)
{
    (void)memset(g_motor_speed, 0, sizeof(g_motor_speed));
    g_motor_command_is_active = false;
    g_last_motor_command_ms = 0U;
    service_control_motor_test_set_active(false);
}

/**
 * @brief Stop all test motors after two seconds without a valid command.
 *        两秒未收到有效命令时停止全部测试电机。
 * @param[in] None.
 * @param[out] None.
 * @return None.
 */
static void service_parameter_check_motor_timeout(void)
{
    uint32_t now_ms = 0U;

    if (!g_motor_command_is_active)
    {
        return;
    }

    now_ms = osKernelGetTickCount();
    if ((now_ms - g_last_motor_command_ms) >=
        SERVICE_PARAMETER_MOTOR_TIMEOUT_MS)
    {
        (void)drv_adapter_motor_stop_all();
        service_parameter_motor_clear();
    }
}

/**
 * @brief Convert a degree value to saturated 0.01-degree units.
 *        将角度转换为饱和的 0.01 度整数。
 * @param[in] angle Angle in degrees.
 * @param[out] None.
 * @return Converted signed 16-bit angle.
 */
static int16_t service_parameter_angle_to_i16(const float angle)
{
    float scaled_angle = angle * SERVICE_PARAMETER_ANGLE_SCALE;

    if (angle != angle)
    {
        return 0;
    }
    if (SERVICE_PARAMETER_INT16_MAX <= scaled_angle)
    {
        return (int16_t)INT16_MAX;
    }
    if (SERVICE_PARAMETER_INT16_MIN >= scaled_angle)
    {
        return (int16_t)INT16_MIN;
    }

    scaled_angle += (0.0F <= scaled_angle) ? 0.5F : -0.5F;
    return (int16_t)scaled_angle;
}

/**
 * @brief Send the AT response for a motor parse failure.
 *        发送电机命令解析失败对应的 AT 响应。
 * @param[in] result Motor command parse result.
 * @param[out] None.
 * @return None.
 */
static void service_parameter_send_parse_error(
    const service_parameter_parse_result_t result)
{
    if (SERVICE_PARAMETER_PARSE_RANGE == result)
    {
        (void)service_uart_send_text(SERVICE_PARAMETER_ERROR_RANGE);
    }
    else
    {
        (void)service_uart_send_text(SERVICE_PARAMETER_ERROR_SYNTAX);
    }
}

//******************************** Functions ********************************//
