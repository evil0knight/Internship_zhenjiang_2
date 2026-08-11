# AUV PID 调参与 Ozone 观察说明

本文档对应当前 `FangZhou_AUV_V1.0.0` 工程。PID 共 9 环：深度 3 环，横滚 2 环，俯仰 2 环，偏航 2 环。

## 1. Ozone 中观察全部 PID 输出

全局控制实例定义位置：

```text
01_App/app/app_init/user_task_config/user_task_reso_config.c:42
```

在 Ozone 的 Watch 或 Data Graph 中逐项添加：

```c
g_pid_auv_control_instance.pid.depth_position.output
g_pid_auv_control_instance.pid.depth_velocity.output
g_pid_auv_control_instance.pid.depth_acceleration.output

g_pid_auv_control_instance.pid.roll_angle.output
g_pid_auv_control_instance.pid.roll_rate.output

g_pid_auv_control_instance.pid.pitch_angle.output
g_pid_auv_control_instance.pid.pitch_rate.output

g_pid_auv_control_instance.pid.yaw_angle.output
g_pid_auv_control_instance.pid.yaw_rate.output
```

若要判断 PID 抖动来自哪一项，可将任意环的 `output` 换成以下成员一起观察：

```c
.error
.setpoint
.measurement
.proportional_output
.integral_output
.derivative_output
.output
.initialized
```

这些运行变量的结构体定义位置：

```text
03_middle_wares/pid_auv_control/pid_controller.h:75
```

例如完整观察俯仰角速度内环：

```c
g_pid_auv_control_instance.pid.pitch_rate.error
g_pid_auv_control_instance.pid.pitch_rate.setpoint
g_pid_auv_control_instance.pid.pitch_rate.measurement
g_pid_auv_control_instance.pid.pitch_rate.proportional_output
g_pid_auv_control_instance.pid.pitch_rate.integral_output
g_pid_auv_control_instance.pid.pitch_rate.derivative_output
g_pid_auv_control_instance.pid.pitch_rate.output
```

## 2. 当前 9 环参数及最大输出

全部参数宏定义位置：

```text
03_middle_wares/pid_auv_control/pid_auv_control_config.h:76
```

| PID 环 | Kp | Ki | Kd | `output` 最大绝对值 | 输出含义 |
|---|---:|---:|---:|---:|---|
| 深度位置环 `depth_position` | 2.0 | 0.0 | 0.0 | 0.5 | 目标垂向速度，m/s |
| 深度速度环 `depth_velocity` | 5.0 | 0.2 | 0.0 | 2.0 | 目标垂向加速度，m/s² |
| 深度加速度环 `depth_acceleration` | 8.0 | 0.3 | 0.1 | 300 | 最终升沉混控量 |
| 横滚角度环 `roll_angle` | 2.0 | 0.0 | 0.0 | 60 | 目标横滚角速度，deg/s |
| 横滚角速度环 `roll_rate` | 2.0 | 0.0 | 0.0 | 600 | 最终横滚混控量 |
| 俯仰角度环 `pitch_angle` | 2.0 | 0.0 | 0.0 | 60 | 目标俯仰角速度，deg/s |
| 俯仰角速度环 `pitch_rate` | 2.0 | 0.0 | 0.0 | 600 | 最终俯仰混控量 |
| 偏航角度环 `yaw_angle` | 2.0 | 0.0 | 0.0 | 90 | 目标偏航角速度，deg/s |
| 偏航角速度环 `yaw_rate` | 2.0 | 0.0 | 0.0 | 600 | 最终偏航混控量 |

注意：外环的 `60`、`90` 不是电机输出，而是传给角速度内环的目标值。真正进入推进器混控的是 `depth_acceleration.output`、`roll_rate.output`、`pitch_rate.output` 和 `yaw_rate.output`。

## 3. 观察进入混控前的六轴输出

计算赋值位置：

```text
03_middle_wares/pid_auv_control/pid_auv_control.c:767
03_middle_wares/pid_auv_control/pid_auv_control.c:832
03_middle_wares/pid_auv_control/pid_auv_control.c:839
03_middle_wares/pid_auv_control/pid_auv_control.c:846
03_middle_wares/pid_auv_control/pid_auv_control.c:864
```

Ozone 中添加：

```c
g_pid_auv_control_instance.calculation.mixer.surge
g_pid_auv_control_instance.calculation.mixer.sway
g_pid_auv_control_instance.calculation.mixer.heave
g_pid_auv_control_instance.calculation.mixer.roll
g_pid_auv_control_instance.calculation.mixer.pitch
g_pid_auv_control_instance.calculation.mixer.yaw
```

含义分别是前后、左右、升沉、横滚、俯仰、偏航。前三个姿态量分别来自 `roll_rate.output`、`pitch_rate.output`、`yaw_rate.output`，升沉来自 `depth_acceleration.output`。

## 4. 最终电机最大输出和 PWM 范围

混控总限幅位置：

```text
03_middle_wares/pid_auv_control/pid_auv_control_config.h:216
```

```c
#define PID_AUV_CONTROL_MIXER_OUTPUT_LIMIT 1000.0F
```

Roll 与 Pitch 先合成，并将其对任一垂直电机的总修正限制为 `600`；Yaw
独立限制为 `600`。随后它们与平移、升沉分量相加，水平组和垂直组分别
等比例降饱和。因此每个推进器最终命令范围仍是 `-1000 ~ +1000`。
预算缩放与最终缩放的乘积反馈给对应姿态内环 anti-windup。混控计算位置：

```text
03_middle_wares/pid_auv_control/thruster_mixer.c:236
```

最终 `motor_output[8]` 是局部变量，位置：

```text
03_middle_wares/pid_auv_control/pid_auv_control.c:1017
```

要看它，在 `pid_auv_control.c:870` 的 `thruster_mixer_calculate()` 执行完成后暂停，再展开：

```c
motor_output[0]
motor_output[1]
motor_output[2]
motor_output[3]
motor_output[4]
motor_output[5]
motor_output[6]
motor_output[7]
```

电机命令到 PWM 的映射位置：

```text
03_bsp/motor/driver/src/bsp_motor_driver.c:45
03_bsp/motor/driver/inc/bsp_motor_driver.h:28
```

当前映射公式为：

```c
PWM_us = 1500 + motor_output / 2
```

对应关系：

| `motor_output` | PWM | 含义 |
|---:|---:|---|
| -1000 | 1000 us | 最大反向 |
| -200 | 1400 us | 约 20% 反向命令 |
| 0 | 1500 us | 中位停止 |
| +200 | 1600 us | 约 20% 正向命令 |
| +1000 | 2000 us | 最大正向 |

Roll 与 Pitch 同时输出时共享单电机 `600 command` 预算，对应 `300 us`；
Yaw 使用独立的 `600 command` 预算。定深 PID 的 Heave 最大为
`300 command`，手动升沉三挡为 `200/350/500 command`，三挡对应相对
中位 `250 us`。水平手柄三挡仍为
`400/700/1000 command`。

## 5. 当前死区与低速卡顿判断

死区配置位置：

```text
03_middle_wares/pid_auv_control/pid_auv_control_config.h:53
03_middle_wares/pid_auv_control/pid_auv_control_config.h:223
```

```c
#define PID_AUV_CONTROL_PID_DEAD_BAND       0.0F
#define PID_AUV_CONTROL_STICK_DEAD_BAND     0.05F
```

`PID_DEAD_BAND` 是全部 PID 环的误差死区，目前为 0。`STICK_DEAD_BAND` 只处理摇杆输入，不能消除姿态闭环的小输出抖动。

最终电机输出死区配置位置：

```text
03_bsp/motor/driver/inc/bsp_motor_driver.h:30
```

```c
#define MOTOR_SPEED_STOP_THRESHOLD  25
#define MOTOR_SPEED_START_THRESHOLD 45
#define MOTOR_SPEED_DEAD_BAND       65
```

停止态下，`|motor_output| <= 45` 保持中位 `1500 us`，超过 `45` 才启动；
运动态下，`|motor_output| >= 25` 保持运动，低于 `25` 才停止。运行命令
绝对值不足 `65` 时补偿到 `65 command`，即约 `1468/1532 us`。

判断方法：

1. 若 `pitch_rate.output` 或其他内环输出在 0 附近不断正负跳变，是 PID/传感器噪声问题，可以考虑单环误差死区或滤波。
2. 若 PID 输出方向稳定，但 `motor_output[]` 绝对值很小，推进器走走停停，是推进器低速启动区问题。
3. 电机驱动已有启停迟滞和最低有效命令补偿；若仍卡顿，应根据水中实测
   调整 `25/45/65`，不能只靠增大摇杆死区。
4. 调整任何最大输出前，先在水中确认推进器方向、姿态反馈符号和急停功能，避免闭环正反馈或瞬间大推力。

## 6. 建议的观察顺序

1. 先看对应角度外环的 `error` 和 `output`。
2. 再看对应角速度内环的 `setpoint`、`measurement`、`error` 和 `output`。
3. 看 `calculation.mixer` 中对应轴的输出。
4. 在混控完成后看 `motor_output[0..7]`。
5. 用示波器对照实际 PWM，确认软件命令与硬件输出一致。

每次只调整一个参数，并记录修改前后的最大误差、稳定时间、超调量、内环输出峰值和最终 `motor_output[]`。
