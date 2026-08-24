#include "system_health.h"

#include "cmsis_os2.h"
#include "stm32f4xx.h"

#include <stddef.h>

#define SYSTEM_HEALTH_RECORD_MAGIC         0x48564C41U
#define SYSTEM_HEALTH_MONITOR_PERIOD_MS    100U
#define SYSTEM_HEALTH_IWDG_NORMAL_PR       4U
#define SYSTEM_HEALTH_IWDG_NORMAL_RLR      999U
#define SYSTEM_HEALTH_IWDG_UPDATE_PR       6U
#define SYSTEM_HEALTH_IWDG_UPDATE_RLR      4095U
#define SYSTEM_HEALTH_UPDATE_WAIT_MS       1000U
#define SYSTEM_HEALTH_MOTOR_NEUTRAL        1500U

typedef enum
{
    SYSTEM_HEALTH_UPDATE_NORMAL = 0,
    SYSTEM_HEALTH_UPDATE_LONG_REQUESTED,
    SYSTEM_HEALTH_UPDATE_LONG_ACTIVE,
    SYSTEM_HEALTH_UPDATE_NORMAL_REQUESTED
} system_health_update_state_t;

static volatile system_health_task_record_t
    g_live_tasks[SYSTEM_TASK_COUNT];
static system_health_record_t g_last_record;
static bool g_last_record_valid = false;
static uint32_t g_boot_reset_reason = 0U;
static volatile system_health_update_state_t g_update_state =
    SYSTEM_HEALTH_UPDATE_NORMAL;

__attribute__((section(".system_health_noinit"), used))
static volatile system_health_record_t g_retained_record;

static bool system_health_task_is_critical(const uint32_t task)
{
    return (SYSTEM_TASK_CONTROL == task) ||
        (SYSTEM_TASK_UART_PARSE == task) ||
        (SYSTEM_TASK_PARAMETER == task);
}

static uint32_t system_health_checksum(
    const system_health_record_t *p_record)
{
    const uint32_t *p_words = (const uint32_t *)p_record;
    uint32_t checksum = 0x9E3779B9U;
    uint32_t index = 0U;

    for (index = 0U;
         index < (sizeof(*p_record) / sizeof(uint32_t));
         index++)
    {
        if (2U != index)
        {
            checksum = (checksum << 5U) ^ (checksum >> 2U) ^
                p_words[index];
        }
    }
    return checksum;
}

static void system_health_store_record(
    const uint32_t failed_task,
    const uint32_t failure_tick)
{
    system_health_record_t record = {0};
    volatile uint32_t *p_retained_words =
        (volatile uint32_t *)&g_retained_record;
    const uint32_t *p_record_words = (const uint32_t *)&record;
    uint32_t index = 0U;

    record.magic = SYSTEM_HEALTH_RECORD_MAGIC;
    record.version = SYSTEM_HEALTH_RECORD_VERSION;
    record.reset_reason = g_boot_reset_reason;
    record.failed_task = failed_task;
    record.failure_tick = failure_tick;
    for (index = 0U; index < SYSTEM_TASK_COUNT; index++)
    {
        record.tasks[index].trace_bits = g_live_tasks[index].trace_bits;
        record.tasks[index].last_stage = g_live_tasks[index].last_stage;
        record.tasks[index].heartbeat = g_live_tasks[index].heartbeat;
    }
    record.checksum = system_health_checksum(&record);

    g_retained_record.magic = 0U;
    __DMB();
    for (index = 1U;
         index < (sizeof(record) / sizeof(uint32_t));
         index++)
    {
        p_retained_words[index] = p_record_words[index];
    }
    __DMB();
    g_retained_record.magic = SYSTEM_HEALTH_RECORD_MAGIC;
    __DMB();
}

static void system_health_iwdg_configure(
    const uint32_t prescaler,
    const uint32_t reload)
{
    IWDG->KR = 0x5555U;
    while (0U != (IWDG->SR & (IWDG_SR_PVU | IWDG_SR_RVU)))
    {
    }
    IWDG->PR = prescaler;
    IWDG->RLR = reload;
    while (0U != (IWDG->SR & (IWDG_SR_PVU | IWDG_SR_RVU)))
    {
    }
}

static void system_health_motors_neutral(void)
{
    TIM3->CCR1 = SYSTEM_HEALTH_MOTOR_NEUTRAL;
    TIM3->CCR2 = SYSTEM_HEALTH_MOTOR_NEUTRAL;
    TIM3->CCR3 = SYSTEM_HEALTH_MOTOR_NEUTRAL;
    TIM3->CCR4 = SYSTEM_HEALTH_MOTOR_NEUTRAL;
    TIM4->CCR1 = SYSTEM_HEALTH_MOTOR_NEUTRAL;
    TIM4->CCR2 = SYSTEM_HEALTH_MOTOR_NEUTRAL;
    TIM4->CCR3 = SYSTEM_HEALTH_MOTOR_NEUTRAL;
    TIM4->CCR4 = SYSTEM_HEALTH_MOTOR_NEUTRAL;
}

void system_health_boot_capture(void)
{
    system_health_record_t record = g_retained_record;

    g_boot_reset_reason = RCC->CSR;
    RCC->CSR |= RCC_CSR_RMVF;
    if ((SYSTEM_HEALTH_RECORD_MAGIC == record.magic) &&
        (SYSTEM_HEALTH_RECORD_VERSION == record.version) &&
        (record.checksum == system_health_checksum(&record)))
    {
        g_last_record = record;
        g_last_record.reset_reason = g_boot_reset_reason;
        g_last_record.checksum = system_health_checksum(&g_last_record);
        g_last_record_valid = true;
    }
    g_retained_record.magic = 0U;
}

void system_health_mark(
    const system_health_task_t task,
    const uint32_t stage,
    const uint32_t trace_bit)
{
    if ((uint32_t)task < SYSTEM_TASK_COUNT)
    {
        g_live_tasks[task].last_stage = stage;
        g_live_tasks[task].trace_bits |= trace_bit;
    }
}

void system_health_heartbeat(const system_health_task_t task)
{
    if ((uint32_t)task < SYSTEM_TASK_COUNT)
    {
        g_live_tasks[task].heartbeat++;
    }
}

bool system_health_get_last_record(system_health_record_t *p_record)
{
    if ((NULL == p_record) || !g_last_record_valid)
    {
        return false;
    }
    *p_record = g_last_record;
    return true;
}

void system_health_clear_last_record(void)
{
    g_last_record_valid = false;
}

bool system_health_fwupdate_begin(void)
{
    uint32_t start_tick = osKernelGetTickCount();

    g_update_state = SYSTEM_HEALTH_UPDATE_LONG_REQUESTED;
    while (SYSTEM_HEALTH_UPDATE_LONG_ACTIVE != g_update_state)
    {
        if ((osKernelGetTickCount() - start_tick) >=
            SYSTEM_HEALTH_UPDATE_WAIT_MS)
        {
            g_update_state = SYSTEM_HEALTH_UPDATE_NORMAL_REQUESTED;
            return false;
        }
        osDelay(1U);
    }
    return true;
}

void system_health_fwupdate_cancel(void)
{
    uint32_t start_tick = osKernelGetTickCount();

    g_update_state = SYSTEM_HEALTH_UPDATE_NORMAL_REQUESTED;
    while (SYSTEM_HEALTH_UPDATE_NORMAL != g_update_state)
    {
        if ((osKernelGetTickCount() - start_tick) >=
            SYSTEM_HEALTH_UPDATE_WAIT_MS)
        {
            break;
        }
        osDelay(1U);
    }
}

void system_health_thread(void *p_argument)
{
    uint32_t last_heartbeat[SYSTEM_TASK_COUNT] = {0};
    uint32_t last_progress_tick[SYSTEM_TASK_COUNT] = {0};
    uint32_t now = osKernelGetTickCount();
    uint32_t index = 0U;

    (void)p_argument;
    for (index = 0U; index < SYSTEM_TASK_COUNT; index++)
    {
        last_heartbeat[index] = g_live_tasks[index].heartbeat;
        last_progress_tick[index] = now;
    }

    IWDG->KR = 0x5555U;
    IWDG->PR = 4U;
    IWDG->RLR = 999U;
    IWDG->KR = 0xAAAAU;
    IWDG->KR = 0xCCCCU;

    for (;;)
    {
        osDelay(SYSTEM_HEALTH_MONITOR_PERIOD_MS);
        now = osKernelGetTickCount();

        if (SYSTEM_HEALTH_UPDATE_LONG_REQUESTED == g_update_state)
        {
            system_health_iwdg_configure(
                SYSTEM_HEALTH_IWDG_UPDATE_PR,
                SYSTEM_HEALTH_IWDG_UPDATE_RLR);
            IWDG->KR = 0xAAAAU;
            g_update_state = SYSTEM_HEALTH_UPDATE_LONG_ACTIVE;
        }
        else if (SYSTEM_HEALTH_UPDATE_NORMAL_REQUESTED == g_update_state)
        {
            system_health_iwdg_configure(
                SYSTEM_HEALTH_IWDG_NORMAL_PR,
                SYSTEM_HEALTH_IWDG_NORMAL_RLR);
            IWDG->KR = 0xAAAAU;
            for (index = 0U; index < SYSTEM_TASK_COUNT; index++)
            {
                last_heartbeat[index] =
                    g_live_tasks[index].heartbeat;
                last_progress_tick[index] = now;
            }
            g_update_state = SYSTEM_HEALTH_UPDATE_NORMAL;
        }

        if (SYSTEM_HEALTH_UPDATE_LONG_ACTIVE != g_update_state)
        {
            for (index = 0U; index < SYSTEM_TASK_COUNT; index++)
            {
                if (!system_health_task_is_critical(index))
                {
                    continue;
                }
                if (last_heartbeat[index] !=
                    g_live_tasks[index].heartbeat)
                {
                    last_heartbeat[index] =
                        g_live_tasks[index].heartbeat;
                    last_progress_tick[index] = now;
                }
                else if ((now - last_progress_tick[index]) >=
                         SYSTEM_HEALTH_TASK_TIMEOUT_MS)
                {
                    system_health_motors_neutral();
                    system_health_store_record(index, now);
                    for (;;)
                    {
                        osDelay(SYSTEM_HEALTH_MONITOR_PERIOD_MS);
                    }
                }
            }
        }

        system_health_store_record(SYSTEM_HEALTH_TASK_NONE, now);
        if (SYSTEM_HEALTH_UPDATE_LONG_ACTIVE != g_update_state)
        {
            IWDG->KR = 0xAAAAU;
        }
    }
}
