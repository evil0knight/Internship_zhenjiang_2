#ifndef SYSTEM_HEALTH_H
#define SYSTEM_HEALTH_H

#include <stdbool.h>
#include <stdint.h>

#define SYSTEM_HEALTH_RECORD_VERSION       1U
#define SYSTEM_HEALTH_TASK_TIMEOUT_MS      500U
#define SYSTEM_HEALTH_HEARTBEAT_INTERVAL_MS 100U
#define SYSTEM_HEALTH_TASK_NONE            0xFFFFFFFFU

typedef enum
{
    SYSTEM_TASK_CONTROL = 0,
    SYSTEM_TASK_UART_PARSE,
    SYSTEM_TASK_PARAMETER,
    SYSTEM_TASK_TEMP_DEPTH,
    SYSTEM_TASK_JY901S,
    SYSTEM_TASK_COUNT
} system_health_task_t;

typedef struct
{
    uint32_t trace_bits;
    uint32_t last_stage;
    uint32_t heartbeat;
} system_health_task_record_t;

typedef struct
{
    uint32_t magic;
    uint32_t version;
    uint32_t checksum;
    uint32_t reset_reason;
    uint32_t failed_task;
    uint32_t failure_tick;
    system_health_task_record_t tasks[SYSTEM_TASK_COUNT];
} system_health_record_t;

enum
{
    SYSTEM_STAGE_CONTROL_ESTIMATE = 1U,
    SYSTEM_STAGE_CONTROL_COMMAND,
    SYSTEM_STAGE_CONTROL_PID,
    SYSTEM_STAGE_CONTROL_MOTOR,
    SYSTEM_STAGE_CONTROL_COMPLETE
};

enum
{
    SYSTEM_STAGE_UART_WAIT = 1U,
    SYSTEM_STAGE_UART_DMA,
    SYSTEM_STAGE_UART_READ,
    SYSTEM_STAGE_UART_PARSE,
    SYSTEM_STAGE_UART_COMPLETE
};

enum
{
    SYSTEM_STAGE_PARAMETER_WAIT = 1U,
    SYSTEM_STAGE_PARAMETER_DISPATCH,
    SYSTEM_STAGE_PARAMETER_HANDLER,
    SYSTEM_STAGE_PARAMETER_RESPONSE,
    SYSTEM_STAGE_PARAMETER_COMPLETE
};

enum
{
    SYSTEM_STAGE_SENSOR_INIT = 1U,
    SYSTEM_STAGE_SENSOR_SAMPLE,
    SYSTEM_STAGE_SENSOR_RETURN,
    SYSTEM_STAGE_SENSOR_PUBLISH,
    SYSTEM_STAGE_SENSOR_COMPLETE
};

#define SYSTEM_TRACE_STAGE(stage)          (1UL << ((stage) - 1U))

void system_health_boot_capture(void);
void system_health_thread(void *p_argument);
void system_health_mark(
    system_health_task_t task,
    uint32_t stage,
    uint32_t trace_bit);
void system_health_heartbeat(system_health_task_t task);
bool system_health_get_last_record(system_health_record_t *p_record);
void system_health_clear_last_record(void);
bool system_health_fwupdate_begin(void);
void system_health_fwupdate_cancel(void);

#endif
