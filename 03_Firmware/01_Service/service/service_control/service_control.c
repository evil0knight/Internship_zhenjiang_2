/******************************************************************************
 * Copyright (C) 2026 Fangzhou Technology, Inc. or its affiliates.
 *
 * All Rights Reserved.
 *
 * @file service_control.c
 *
 * @brief Adapts application resources to the reusable AUV PID component.
 *        将应用层资源适配到可复用的 AUV PID 控制中间件
 *
 *****************************************************************************/

#include "service_control.h"

#include "bsp_adapter_port_motor.h"
#include "service_sensor.h"
#include "service_test_config.h"
#include "system_health.h"

#include <stddef.h>
#include <string.h>

#define SERVICE_CONTROL_PERIOD_MS          1U
#define SERVICE_CONTROL_DIVIDER            5U
#define SERVICE_CONTROL_TIMEOUT_MS         200U
static bool service_control_feedback_read(
    void *p_context,
    pid_auv_control_feedback_t *p_feedback);
static bool service_control_motor_write(
    void *p_context,
    uint8_t motor_index,
    int16_t output);
static void service_control_motor_stop_all(void *p_context);
static uint32_t service_control_tick_get_ms(void *p_context);
static void service_control_clear_command(
    auv_control_command_t *p_command);
static void service_control_convert_command(
    const auv_control_command_t *p_source,
    pid_auv_control_command_t *p_destination);
static bool service_control_estimator_update(void);
#ifdef CONTROL_LINK_DIAGNOSTIC_TEST
static void service_control_debug_record_execute(
    pid_auv_control_status_t status,
    const auv_control_command_t *p_command,
    bool link_active);
typedef enum
{
    SERVICE_CONTROL_DROP_LINK = 0,
    SERVICE_CONTROL_DROP_STATE,
    SERVICE_CONTROL_DROP_FEEDBACK,
    SERVICE_CONTROL_DROP_MOTOR,
    SERVICE_CONTROL_DROP_PARAMETER
} service_control_drop_reason_t;
static void service_control_debug_record_drop(
    service_control_drop_reason_t reason);
#endif

static pid_auv_control_t *g_p_control_instance = NULL; // App 层控制实例
static auv_state_estimator_t g_state_estimator = {0};
static auv_state_estimator_config_t g_state_estimator_config = {0};
static auv_state_estimator_output_t g_state_estimator_output = {0};
static uint32_t g_estimator_imu_timestamp_ms = 0U;
static volatile bool g_motor_test_active = false;
#ifdef CONTROL_LINK_DIAGNOSTIC_TEST
static auv_control_command_t g_control_debug_command = {0};
static pid_auv_control_status_t g_control_debug_execute_status =
    PID_AUV_CONTROL_OK;
static uint32_t g_control_debug_imu_timestamp_ms = 0U;
static uint32_t g_control_debug_depth_timestamp_ms = 0U;
static int16_t
    g_control_debug_motor_output[PID_AUV_CONTROL_MOTOR_COUNT] = {0};
static bool g_control_debug_feedback_valid = false;
static bool g_control_debug_link_active = false;
static uint32_t g_control_debug_disconnect_count = 0U;
static uint32_t g_control_debug_disconnect_link_count = 0U;
static uint32_t g_control_debug_disconnect_state_count = 0U;
static uint32_t g_control_debug_disconnect_feedback_count = 0U;
static uint32_t g_control_debug_disconnect_motor_count = 0U;
static uint32_t g_control_debug_disconnect_parameter_count = 0U;
static bool g_control_debug_running = false;
#endif

/**
 * @brief Initialize and mount the AUV control task resources
 *        初始化并挂载 AUV 控制任务资源
 * @param[out] p_input_arg Control task input resources
 * @param[in] control_mailbox Control command queue
 * @param[in,out] p_control_instance App-owned AUV control instance
 * @return true on success, otherwise false
 */
bool service_control_input_arg_init(
    service_control_input_arg_t * const p_input_arg,
    const osMessageQueueId_t control_mailbox,
    pid_auv_control_t * const p_control_instance)
{
    if ((NULL == p_input_arg) || (NULL == control_mailbox) ||
        (NULL == p_control_instance))
    {
        return false;
    }

    (void)memset(p_input_arg, 0, sizeof(*p_input_arg));
    p_input_arg->control_mailbox = control_mailbox;
    p_input_arg->p_control_instance = p_control_instance;
    p_input_arg->control_interface.pf_feedback_read =
        service_control_feedback_read;
    p_input_arg->control_interface.pf_motor_write =
        service_control_motor_write;
    p_input_arg->control_interface.pf_motor_stop_all =
        service_control_motor_stop_all;
    p_input_arg->control_interface.pf_tick_get_ms =
        service_control_tick_get_ms;
    p_input_arg->control_interface.p_context = NULL;
    pid_auv_control_get_default_config(&p_input_arg->control_config);
    g_p_control_instance = p_control_instance;

    return true;
}

/**
 * @brief Release the AUV control task resources
 *        释放 AUV 控制任务资源
 * @param[in,out] p_input_arg Control task input resources
 * @return None
 */
void service_control_input_arg_deinit(
    service_control_input_arg_t * const p_input_arg)
{
    if (NULL == p_input_arg)
    {
        return;
    }

    if (g_p_control_instance == p_input_arg->p_control_instance)
    {
        g_p_control_instance = NULL;
    }
    if (NULL != p_input_arg->p_control_instance)
    {
        pid_auv_control_unregister(p_input_arg->p_control_instance);
    }
    (void)memset(p_input_arg, 0, sizeof(*p_input_arg));
}

/**
 * @brief Read one PID loop configuration through the mounted instance
 *        通过已挂载实例读取一个 PID 环参数
 * @param[in] loop PID loop to read
 * @param[out] p_config PID loop configuration output
 * @return PID configuration read result
 */
pid_auv_control_status_t service_control_pid_config_get(
    const pid_auv_control_pid_loop_t loop,
    pid_controller_config_t * const p_config)
{
    pid_auv_control_status_t status = PID_AUV_CONTROL_ERROR_STATE;
    int32_t lock_state = osKernelLock();

    if (0 > lock_state)
    {
        return PID_AUV_CONTROL_ERROR_STATE;
    }
    if (NULL != g_p_control_instance)
    {
        status = pid_auv_control_get_pid_config(
            g_p_control_instance,
            loop,
            p_config);
    }
    (void)osKernelRestoreLock(lock_state);
    return status;
}

/**
 * @brief Write one PID loop configuration through the mounted instance
 *        通过已挂载实例修改一个 PID 环参数
 * @param[in] loop PID loop to write
 * @param[in] p_config New PID loop configuration
 * @return PID configuration write result
 */
pid_auv_control_status_t service_control_pid_config_set(
    const pid_auv_control_pid_loop_t loop,
    const pid_controller_config_t * const p_config)
{
    pid_auv_control_status_t status = PID_AUV_CONTROL_ERROR_STATE;
    int32_t lock_state = osKernelLock();

    if (0 > lock_state)
    {
        return PID_AUV_CONTROL_ERROR_STATE;
    }
    if (NULL != g_p_control_instance)
    {
        status = pid_auv_control_set_pid_config(
            g_p_control_instance,
            loop,
            p_config);
    }
    (void)osKernelRestoreLock(lock_state);
    return status;
}

/**
 * @brief Read the top-level targets currently used by the PID controller.
 * @param[out] p_snapshot Target values and Depth/Yaw validity flags.
 * @return true when an initialized control instance was available.
 */
bool service_control_target_snapshot_get(
    service_control_target_snapshot_t * const p_snapshot)
{
    int32_t lock_state = 0;

    if (NULL == p_snapshot)
    {
        return false;
    }

    lock_state = osKernelLock();
    if (0 > lock_state)
    {
        return false;
    }

    (void)memset(p_snapshot, 0, sizeof(*p_snapshot));
    if ((NULL == g_p_control_instance) ||
        !g_p_control_instance->initialized)
    {
        (void)osKernelRestoreLock(lock_state);
        return false;
    }

    p_snapshot->roll_deg = g_p_control_instance->target.roll_deg;
    p_snapshot->pitch_deg = g_p_control_instance->target.pitch_deg;
    p_snapshot->yaw_deg = g_p_control_instance->target.yaw_deg;
    p_snapshot->depth_m = g_p_control_instance->target.depth_m;
    if (g_p_control_instance->target.depth_valid)
    {
        p_snapshot->valid_flags |= SERVICE_CONTROL_TARGET_DEPTH_VALID;
    }
    if (g_p_control_instance->target.yaw_valid)
    {
        p_snapshot->valid_flags |= SERVICE_CONTROL_TARGET_YAW_VALID;
    }

    (void)osKernelRestoreLock(lock_state);
    return true;
}

void service_control_motor_test_set_active(const bool active)
{
    g_motor_test_active = active;
}

#ifdef CONTROL_LINK_DIAGNOSTIC_TEST
bool service_control_diagnostic_snapshot_get(
    service_control_diagnostic_snapshot_t * const p_snapshot)
{
    uint32_t now_ms = 0U;
    int32_t lock_state = 0;

    if (NULL == p_snapshot)
    {
        return false;
    }

    lock_state = osKernelLock();
    if (0 > lock_state)
    {
        return false;
    }

    now_ms = osKernelGetTickCount();
    (void)memset(p_snapshot, 0, sizeof(*p_snapshot));
    p_snapshot->bits = g_control_link_debug_bits;
    p_snapshot->error = g_control_link_debug_error;
    p_snapshot->execute_status = (uint32_t)g_control_debug_execute_status;
    p_snapshot->progress_age_ms =
        now_ms - g_control_link_debug_progress_ms;
    p_snapshot->command_age_ms =
        now_ms - g_control_debug_command.timestamp_ms;
    p_snapshot->imu_age_ms = (0U == g_control_debug_imu_timestamp_ms)
        ? UINT32_MAX
        : now_ms - g_control_debug_imu_timestamp_ms;
    p_snapshot->depth_age_ms = (0U == g_control_debug_depth_timestamp_ms)
        ? UINT32_MAX
        : now_ms - g_control_debug_depth_timestamp_ms;
    p_snapshot->frame_count = g_control_link_debug_frame_count;
    p_snapshot->complete_count = g_control_link_debug_complete_count;
    p_snapshot->disconnect_count = g_control_debug_disconnect_count;
    p_snapshot->disconnect_link_count = g_control_debug_disconnect_link_count;
    p_snapshot->disconnect_state_count = g_control_debug_disconnect_state_count;
    p_snapshot->disconnect_feedback_count =
        g_control_debug_disconnect_feedback_count;
    p_snapshot->disconnect_motor_count =
        g_control_debug_disconnect_motor_count;
    p_snapshot->disconnect_parameter_count =
        g_control_debug_disconnect_parameter_count;
    p_snapshot->sequence = g_control_debug_command.sequence;
    p_snapshot->flags = g_control_debug_command.flags;
    p_snapshot->link_active = g_control_debug_link_active;
    p_snapshot->motor_test_active = g_motor_test_active;
    p_snapshot->feedback_valid = g_control_debug_feedback_valid;
    if ((NULL != g_p_control_instance) &&
        g_p_control_instance->initialized)
    {
        p_snapshot->target_roll_deg =
            g_p_control_instance->target.roll_deg;
        p_snapshot->target_pitch_deg =
            g_p_control_instance->target.pitch_deg;
        p_snapshot->target_yaw_deg =
            g_p_control_instance->target.yaw_deg;
    }
    p_snapshot->axis[0] = g_control_debug_command.lx;
    p_snapshot->axis[1] = g_control_debug_command.ly;
    p_snapshot->axis[2] = g_control_debug_command.rx;
    p_snapshot->axis[3] = g_control_debug_command.ry;
    (void)memcpy(
        p_snapshot->motor_output,
        g_control_debug_motor_output,
        sizeof(p_snapshot->motor_output));

    (void)osKernelRestoreLock(lock_state);
    return true;
}
#endif

/**
 * @brief Run the periodic AUV control task
 *        运行 AUV 周期控制任务
 * @param[in] p_argument Control task input resources
 * @return None
 */
void service_control_thread(void *p_argument)
{
    service_control_input_arg_t *p_input_arg =
        (service_control_input_arg_t *)p_argument;
    auv_control_command_t command = {0};           // 当前使用的指令(带hold逻辑)
    auv_control_command_t received_command = {0};  // 刚从队列取出的最新指令
    pid_auv_control_command_t control_command = {0}; // 转换后传给中间件
    uint32_t next_tick = osKernelGetTickCount();   // 下一次唤醒的系统tick
    uint32_t cycle_count = 0U;                      // 分频计数器
    bool link_active = false;                       // 是否收到过有效遥控指令
    pid_auv_control_status_t status = PID_AUV_CONTROL_ERROR_PARAMETER;

    // ---------- 启动阶段：注册PID控制实例 ----------
    // pid_auv_control_register: 初始化9环PID+深度估算+混控，挂载回调接口
    if ((NULL == p_input_arg) ||
        (NULL == p_input_arg->control_mailbox) ||
        (NULL == p_input_arg->p_control_instance))
    {
        service_control_motor_stop_all(NULL); // 注册失败 → 全停推进器
        osThreadExit();                       // 退出任务线程
        return;
    }
    status = pid_auv_control_register(
        p_input_arg->p_control_instance,
        &p_input_arg->control_interface,
        &p_input_arg->control_config);
    if (PID_AUV_CONTROL_OK != status)
    {
        service_control_motor_stop_all(NULL);
        osThreadExit();
        return;
    }
    auv_state_estimator_get_default_config(&g_state_estimator_config);
    if (!auv_state_estimator_init(
            &g_state_estimator, &g_state_estimator_config))
    {
        service_control_motor_stop_all(NULL);
        osThreadExit();
        return;
    }

    // ---------- 主循环：1ms节拍，5ms执行一次控制 ----------
    for (;;)
    {
#ifdef AT_TEST
        service_control_debug_heartbeat();
#endif
        system_health_mark(SYSTEM_TASK_CONTROL,
            SYSTEM_STAGE_CONTROL_ESTIMATE,
            SYSTEM_TRACE_STAGE(SYSTEM_STAGE_CONTROL_ESTIMATE));
        (void)service_control_estimator_update();

        // ----- ① 尝试取最新控制指令（非阻塞，无新帧则跳过） -----
        system_health_mark(SYSTEM_TASK_CONTROL,
            SYSTEM_STAGE_CONTROL_COMMAND,
            SYSTEM_TRACE_STAGE(SYSTEM_STAGE_CONTROL_COMMAND));
        if (osOK == osMessageQueueGet(
            p_input_arg->control_mailbox,
            &received_command,
            NULL,
            0U))                                // 0 = 非阻塞
        {
            command = received_command;         // 更新指令缓存
            link_active = true;                 // 标记：链路活跃
#ifdef CONTROL_LINK_DIAGNOSTIC_TEST
            g_control_debug_command = received_command;
            service_control_link_debug_mark(CONTROL_LINK_BIT_DEQUEUED);
#endif
        }

        // ----- ② 指令超时检测：超过200ms无新帧 → 视为断链 -----
        if (link_active &&
            ((osKernelGetTickCount() - command.timestamp_ms) >
             SERVICE_CONTROL_TIMEOUT_MS))       // 200ms超时
        {
#ifdef CONTROL_LINK_DIAGNOSTIC_TEST
            if (0U != (command.flags & PID_AUV_CONTROL_FLAG_ARMED))
            {
                service_control_debug_record_drop(
                    SERVICE_CONTROL_DROP_LINK);
                service_control_link_debug_fail(
                    CONTROL_LINK_ERROR_COMMAND_TIMEOUT);
            }
#endif
            service_control_clear_command(&command); // 清零指令
            link_active = false;                     // 标记：断链
        }

        // ----- ③ 每5次循环(5ms)执行一次PID控制 -----
        if (0U == cycle_count)
        {
            // 将串口指令格式转换为PID中间件格式
            service_control_convert_command(&command, &control_command);
#ifdef CONTROL_LINK_DIAGNOSTIC_TEST
            g_control_debug_link_active = link_active;
            if (link_active)
            {
                service_control_link_debug_mark(
                    CONTROL_LINK_BIT_LINK_ACTIVE);
            }
            if (link_active &&
                (0U != (control_command.flags &
                        PID_AUV_CONTROL_FLAG_ARMED)) &&
                (0U == (control_command.flags &
                        PID_AUV_CONTROL_FLAG_ESTOP)))
            {
                service_control_link_debug_mark(
                    CONTROL_LINK_BIT_COMMAND_ARMED);
            }
#endif
            // pid_auv_control_execute: 读取反馈 → 安全检查 → 9环PID → 混控 → 写推进器
            // 未解锁/断链/急停/超时 → 内部调 pid_auv_control_stop() 全停电机
            if (!g_motor_test_active)
            {
#ifdef CONTROL_LINK_DIAGNOSTIC_TEST
                if (link_active &&
                    (0U != (control_command.flags &
                            PID_AUV_CONTROL_FLAG_ARMED)) &&
                    (0U == (control_command.flags &
                            PID_AUV_CONTROL_FLAG_ESTOP)))
                {
                    service_control_link_debug_mark(
                        CONTROL_LINK_BIT_MOTOR_TEST_CLEAR);
                }
#endif
                system_health_mark(SYSTEM_TASK_CONTROL,
                    SYSTEM_STAGE_CONTROL_PID,
                    SYSTEM_TRACE_STAGE(SYSTEM_STAGE_CONTROL_PID));
                status = pid_auv_control_execute(
                    p_input_arg->p_control_instance,
                    &control_command,
                    link_active);
#ifdef CONTROL_LINK_DIAGNOSTIC_TEST
                service_control_debug_record_execute(
                    status, &command, link_active);
#endif
            }
#ifdef CONTROL_LINK_DIAGNOSTIC_TEST
            else if (link_active &&
                     (0U != (control_command.flags &
                             PID_AUV_CONTROL_FLAG_ARMED)))
            {
                service_control_link_debug_fail(
                    CONTROL_LINK_ERROR_MOTOR_TEST_ACTIVE);
            }
#endif
        }

        // ----- ④ 分频器：0→1→2→3→4→0... -----
        cycle_count++;
        if (SERVICE_CONTROL_DIVIDER <= cycle_count) // DIVIDER = 5
        {
            cycle_count = 0U;
        }

        // ----- ⑤ 严格节拍：绝对时间递增，防累计漂移 -----
        system_health_mark(SYSTEM_TASK_CONTROL,
            SYSTEM_STAGE_CONTROL_COMPLETE,
            SYSTEM_TRACE_STAGE(SYSTEM_STAGE_CONTROL_COMPLETE));
        system_health_heartbeat(SYSTEM_TASK_CONTROL);
        next_tick += SERVICE_CONTROL_PERIOD_MS;      // 1ms步进
        (void)osDelayUntil(next_tick);               // 等待至绝对tick
    }
}

#ifdef CONTROL_LINK_DIAGNOSTIC_TEST
static void service_control_debug_record_drop(
    const service_control_drop_reason_t reason)
{
    if (!g_control_debug_running)
    {
        return;
    }

    g_control_debug_disconnect_count++;
    g_control_debug_running = false;
    switch (reason)
    {
        case SERVICE_CONTROL_DROP_LINK:
            g_control_debug_disconnect_link_count++;
            break;

        case SERVICE_CONTROL_DROP_STATE:
            g_control_debug_disconnect_state_count++;
            break;

        case SERVICE_CONTROL_DROP_FEEDBACK:
            g_control_debug_disconnect_feedback_count++;
            break;

        case SERVICE_CONTROL_DROP_MOTOR:
            g_control_debug_disconnect_motor_count++;
            break;

        case SERVICE_CONTROL_DROP_PARAMETER:
        default:
            g_control_debug_disconnect_parameter_count++;
            break;
    }
}

static void service_control_debug_record_execute(
    const pid_auv_control_status_t status,
    const auv_control_command_t * const p_command,
    const bool link_active)
{
    bool command_armed = false;

    g_control_debug_execute_status = status;
    if (NULL != p_command)
    {
        command_armed =
            (0U != (p_command->flags & PID_AUV_CONTROL_FLAG_ARMED)) &&
            (0U == (p_command->flags & PID_AUV_CONTROL_FLAG_ESTOP));
    }

    if (!command_armed)
    {
        service_control_debug_record_drop(
            link_active ? SERVICE_CONTROL_DROP_STATE :
            SERVICE_CONTROL_DROP_LINK);
        if (!link_active &&
            (0U != (g_control_debug_command.flags &
                    PID_AUV_CONTROL_FLAG_ARMED)))
        {
            service_control_link_debug_fail(
                CONTROL_LINK_ERROR_COMMAND_TIMEOUT);
            return;
        }
        g_control_link_debug_error = CONTROL_LINK_ERROR_NONE;
        return;
    }

    if (PID_AUV_CONTROL_OK == status)
    {
        g_control_debug_running = true;
        service_control_link_debug_complete();
        return;
    }

    if (PID_AUV_CONTROL_ERROR_FEEDBACK == status)
    {
        service_control_debug_record_drop(SERVICE_CONTROL_DROP_FEEDBACK);
    }
    else if (PID_AUV_CONTROL_ERROR_MOTOR == status)
    {
        service_control_debug_record_drop(SERVICE_CONTROL_DROP_MOTOR);
    }
    else if (PID_AUV_CONTROL_ERROR_STATE == status)
    {
        service_control_debug_record_drop(SERVICE_CONTROL_DROP_STATE);
    }
    else
    {
        service_control_debug_record_drop(SERVICE_CONTROL_DROP_PARAMETER);
    }

    if ((CONTROL_LINK_ERROR_FEEDBACK_READ ==
         g_control_link_debug_error) ||
        (CONTROL_LINK_ERROR_MOTOR_ADAPTER ==
         g_control_link_debug_error))
    {
        return;
    }

    if (PID_AUV_CONTROL_ERROR_PARAMETER == status)
    {
        service_control_link_debug_fail(
            CONTROL_LINK_ERROR_EXECUTE_PARAMETER);
    }
    else if (PID_AUV_CONTROL_ERROR_STATE == status)
    {
        service_control_link_debug_fail(
            CONTROL_LINK_ERROR_EXECUTE_STATE);
    }
    else if (PID_AUV_CONTROL_ERROR_FEEDBACK == status)
    {
        service_control_link_debug_fail(
            CONTROL_LINK_ERROR_EXECUTE_FEEDBACK);
    }
    else if (PID_AUV_CONTROL_ERROR_MOTOR == status)
    {
        service_control_link_debug_fail(
            CONTROL_LINK_ERROR_EXECUTE_MOTOR);
    }
}

#endif

static bool service_control_estimator_update(void)
{
    auv_state_t state = {0};
    auv_state_estimator_input_t input = {0};

    if (!service_sensor_get_auv_state(&state) || !state.imu.valid ||
        (g_estimator_imu_timestamp_ms == state.imu.timestamp_ms))
    {
        return false;
    }
    input.acceleration_body_mps2.x = state.imu.acc_x;
    input.acceleration_body_mps2.y = state.imu.acc_y;
    input.acceleration_body_mps2.z = state.imu.acc_z;
    input.angular_rate_body_dps.x = state.imu.gyro_x;
    input.angular_rate_body_dps.y = state.imu.gyro_y;
    input.angular_rate_body_dps.z = state.imu.gyro_z;
    input.magnetic_field_body.x = state.imu.mag_x;
    input.magnetic_field_body.y = state.imu.mag_y;
    input.magnetic_field_body.z = state.imu.mag_z;
#ifdef SERVICE_CONTROL_LAND_TEST
    input.depth_m = (0 > state.temp_depth.depth)
        ? 0.0F
        : (float)state.temp_depth.depth * 0.001F;
#else
    input.depth_m = (float)state.temp_depth.depth * 0.001F;
#endif
    input.imu_timestamp_ms = state.imu.timestamp_ms;
    input.depth_timestamp_ms = state.temp_depth.timestamp_ms;
    input.imu_valid = state.imu.valid;
    input.depth_valid = state.temp_depth.valid;
    g_estimator_imu_timestamp_ms = state.imu.timestamp_ms;
    if (!auv_state_estimator_update(
            &g_state_estimator, &input, &g_state_estimator_output))
    {
        return false;
    }
    service_sensor_estimator_update(&g_state_estimator_output);
    return true;
}

/**
 * @brief Read the sensor feedback required by the whole control system
 *        读取整个控制系统所需的传感器反馈
 * @param[in] p_context Unused callback context
 * @param[out] p_feedback AUV control feedback output
 * @return true on success, otherwise false
 */
static bool service_control_feedback_read(
    void * const p_context,
    pid_auv_control_feedback_t * const p_feedback)
{
    auv_state_t state = {0};

    (void)p_context;
    if ((NULL == p_feedback) || !service_sensor_get_auv_state(&state))
    {
#ifdef CONTROL_LINK_DIAGNOSTIC_TEST
        g_control_debug_feedback_valid = false;
        service_control_link_debug_fail(
            CONTROL_LINK_ERROR_FEEDBACK_READ);
#endif
        return false;
    }

    p_feedback->acc_x_mps2 = state.ins.acc_x;
    p_feedback->acc_y_mps2 = state.ins.acc_y;
    p_feedback->acc_z_mps2 = state.ins.acc_z;
    p_feedback->gyro_x_dps = state.ahrs.body_rate_x;
    p_feedback->gyro_y_dps = state.ahrs.body_rate_y;
    p_feedback->gyro_z_dps = state.ahrs.body_rate_z;
    p_feedback->roll_deg = state.ahrs.roll;
    p_feedback->pitch_deg = state.ahrs.pitch;
    p_feedback->yaw_deg = state.ahrs.yaw;
    p_feedback->vertical_velocity_mps =
        state.navigation.vertical_velocity;
    p_feedback->vertical_acceleration_mps2 =
        state.navigation.vertical_acceleration;
#ifdef SERVICE_CONTROL_LAND_TEST
    p_feedback->depth_mm = (0 > state.temp_depth.depth)
        ? 0
        : state.temp_depth.depth;
#else
    p_feedback->depth_mm = state.temp_depth.depth;
#endif
    p_feedback->estimated_depth_m =
        (float)p_feedback->depth_mm * 0.001F;
    p_feedback->imu_timestamp_ms = state.ahrs.timestamp_ms;
    p_feedback->depth_timestamp_ms = state.temp_depth.timestamp_ms;
    p_feedback->imu_valid = state.ahrs.valid;
    p_feedback->depth_valid = state.temp_depth.valid;
    p_feedback->estimator_valid =
        state.ahrs.valid && state.navigation.valid;

#ifdef CONTROL_LINK_DIAGNOSTIC_TEST
    g_control_debug_imu_timestamp_ms = p_feedback->imu_timestamp_ms;
    g_control_debug_depth_timestamp_ms = p_feedback->depth_timestamp_ms;
    g_control_debug_feedback_valid = p_feedback->imu_valid &&
        p_feedback->depth_valid && p_feedback->estimator_valid;
    service_control_link_debug_mark(CONTROL_LINK_BIT_FEEDBACK_READ);
#endif

    return true;
}

/**
 * @brief Write one thruster output through the motor adapter
 *        通过电机适配层写入一个推进器输出
 * @param[in] p_context Unused callback context
 * @param[in] motor_index Thruster index
 * @param[in] output Thruster output
 * @return true on success, otherwise false
 */
static bool service_control_motor_write(
    void * const p_context,
    const uint8_t motor_index,
    const int16_t output)
{
    motor_status_t status = MOTOR_ERROR;

    (void)p_context;
    system_health_mark(SYSTEM_TASK_CONTROL,
        SYSTEM_STAGE_CONTROL_MOTOR,
        SYSTEM_TRACE_STAGE(SYSTEM_STAGE_CONTROL_MOTOR));
    if (PID_AUV_CONTROL_MOTOR_COUNT <= motor_index)
    {
#ifdef CONTROL_LINK_DIAGNOSTIC_TEST
        service_control_link_debug_fail(
            CONTROL_LINK_ERROR_MOTOR_ADAPTER);
#endif
        return false;
    }

#ifdef CONTROL_LINK_DIAGNOSTIC_TEST
    g_control_debug_motor_output[motor_index] = output;
    service_control_link_debug_mark(
        CONTROL_LINK_BIT_PID_MIXER_COMPLETE);
#endif

    status = drv_adapter_motor_set_speed(
        (motor_index_t)motor_index,
        output);
    if (MOTOR_OK != status)
    {
#ifdef CONTROL_LINK_DIAGNOSTIC_TEST
        service_control_link_debug_fail(
            CONTROL_LINK_ERROR_MOTOR_ADAPTER);
#endif
        return false;
    }
#ifdef CONTROL_LINK_DIAGNOSTIC_TEST
    service_control_link_debug_mark(
        (uint32_t)CONTROL_LINK_BIT_MOTOR_1 << motor_index);
#endif
    return true;
}

/**
 * @brief Stop all thrusters through the motor adapter
 *        通过电机适配层停止全部推进器
 * @param[in] p_context Unused callback context
 * @return None
 */
static void service_control_motor_stop_all(void * const p_context)
{
    (void)p_context;
    (void)drv_adapter_motor_stop_all();
}

/**
 * @brief Read the control system millisecond tick
 *        读取控制系统毫秒时基
 * @param[in] p_context Unused callback context
 * @return Current system tick in milliseconds
 */
static uint32_t service_control_tick_get_ms(void * const p_context)
{
    (void)p_context;
    return osKernelGetTickCount();
}

/**
 * @brief Clear one cached control command
 *        清空一份缓存控制指令
 * @param[out] p_command Control command to clear
 * @return None
 */
static void service_control_clear_command(
    auv_control_command_t * const p_command)
{
    if (NULL != p_command)
    {
        (void)memset(p_command, 0, sizeof(*p_command));
    }
}

/**
 * @brief Convert the UART control command to middleware input
 *        将串口控制指令转换为中间件输入
 * @param[in] p_source UART control command
 * @param[out] p_destination AUV PID middleware command
 * @return None
 */
static void service_control_convert_command(
    const auv_control_command_t * const p_source,
    pid_auv_control_command_t * const p_destination)
{
    if ((NULL == p_source) || (NULL == p_destination))
    {
        return;
    }

    p_destination->lx = p_source->lx;
    p_destination->ly = p_source->ly;
    p_destination->rx = p_source->rx;
    p_destination->ry = p_source->ry;
    p_destination->flags = p_source->flags;
    p_destination->gear = p_source->gear;
    p_destination->roll_setpoint = p_source->roll_setpoint;
    p_destination->pitch_setpoint = p_source->pitch_setpoint;
    p_destination->yaw_setpoint = p_source->yaw_setpoint;
    p_destination->depth_setpoint = p_source->depth_setpoint;
    p_destination->timestamp_ms = p_source->timestamp_ms;
}
