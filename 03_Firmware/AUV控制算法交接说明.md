# AUV 控制算法交接说明

## 1. 接手要求

新对话先阅读本文、`AUV控制算法待办.md` 和
`控制坐标系与推进器标定.md`，再检查当前源码。

- 保留用户已有修改和 Keil 生成文件，不清理脏工作区。
- 保持项目现有格式、注释风格和 80 列代码行宽。
- 每次只完成一个阶段，测试文件不得加入 Keil 工程。
- 不得猜测传感器符号、推进器方向或安全失效策略。

## 2. 分层约定

```text
03_bsp driver       原始器件协议、ESC/PWM
02_platform adapter 传感器安装转换、MCU 资源挂载
01_Service          统一状态存储和发布
03_middle_wares     坐标数学、估算、PID 和混控
```

JY901S 安装转换只能放在 platform adapter，不能在其他层重复交换轴或
翻转符号。

## 3. 坐标和 IMU 结论

控制算法采用 NED 世界坐标系和 FRD 机体坐标系：

```text
X/Surge 前，Y/Sway 右，Z/Heave/Depth 下
Roll+ 右侧下沉，Pitch+ 船头抬起，Yaw+ 俯视顺时针
```

用户提供的 JY901S 原始实测：

```text
水平：acc = [0.0239420, -0.081402, 9.8066501]
右侧下压：原始 Pitch+、Gyro_Y+
船头抬起：原始 Roll+、Gyro_X+
俯视顺时针：原始 Yaw-、Gyro_Z-
```

已实现的安装转换：

```text
Body X/Y/Z         = Sensor Y/X/-Z
Body Roll/Pitch/Yaw = Sensor Pitch/Roll/-Yaw
```

转换文件位于：

`02_platform/platform_bsp/motion/bsp_adapter_port_jy901s/`

水平静止时，控制中间件应收到 `acc_z` 约为 `-9.80665 m/s^2`。软件测试
已通过；2026-08-03 用户确认下载后四组 FRD 符号实机验证也已完成。

## 4. 推进器结论和风险

用户已确认：

```text
Roll+  : AT+MOTOR=5,-300,6,-300,7,300,8,-300
Pitch- : AT+MOTOR=5,300,6,-300,7,300,8,300
Yaw+   : AT+MOTOR=1,300,2,-300,3,300,4,300
Sway+  : AT+MOTOR=1,-300,2,300,3,300,4,300
```

以上方向已写入混控矩阵。Sway+ 由用户于 2026-08-03 岸上通过 AT 指令
确认，表示船体向右平移。8 号电机实际为 `PD15 / TIM4_CH4`。

仍需补齐推进器安装位置、正推力方向和最低启动命令记录，并完成水池复验。

## 5. 已完成的软件修改

- JY901S 安装坐标转换，并在发布到 service 前应用。
- 欧拉角目标速度转换为 FRD 机体系 `p/q/r`。
- 深度估算按水平 `acc_z=-g` 和向下为正修正。
- Roll/Pitch/Yaw 外层角度死区为 `1/1/2 deg`。
- Roll/Pitch/Yaw 角加速度限制为 `120/120/180 deg/s^2`。
- 偏航松杆先制动，低于 `3 deg/s` 连续 10 周期后锁定航向。
- 混控返回水平和垂直缩放比例，并反馈给最内层 PID anti-windup。
- 电机增加启停滞环，停止时超过 `45` 才启动，运行时低于 `25` 才停止，
  运行中的小输出补偿到物理死区 `65`，`motor_driver_stop()` 保持中位。

电机当前停止阈值为 `25`、启动阈值为 `45`，统一物理死区补偿为 `65`：

```text
停止状态：绝对值小于等于 45 -> 1500 us
运行状态：绝对值大于等于 25 -> 保持运行
运行时绝对值 25 至 65 -> 输出正负 65
+1000/-1000 -> 2000/1000 us
```

正反转分别保存运行状态；换向输入也必须超过启动阈值 `45`。启停阈值和
物理死区 `65` 仍需实测校准。

## 6. 主要代码位置

- `02_platform/platform_bsp/motion/bsp_adapter_port_jy901s/`
- `03_middle_wares/pid_auv_control/attitude_math.c`
- `03_middle_wares/pid_auv_control/depth_estimator.c`
- `03_middle_wares/pid_auv_control/pid_auv_control.c`
- `03_middle_wares/pid_auv_control/pid_auv_control_config.h`
- `03_middle_wares/pid_auv_control/pid_controller.c`
- `03_middle_wares/pid_auv_control/thruster_mixer.c`
- `03_bsp/motor/driver/src/bsp_motor_driver.c`

新增的 `jy901s_mount_transform.c` 和 `attitude_math.c` 已加入主 Keil 工程。

## 7. 验证状态

已完成：主机算法测试、假 PWM 死区测试、严格 GCC 编译、相关源码 80 列
检查和 Keil 工程 XML 解析。

已完成：2026-08-03 使用 Keil 对主工程执行全量重编译，结果为 0 错误、
0 警告，生成了最新 AXF 和 HEX。

已完成：2026-08-03 根据岸上 AT 实测修正 Sway+ 混控列，严格 GCC 主机
测试通过；随后再次全量重编译 Keil，结果为 0 错误、0 警告。

已完成：STM32 下载和 FRD Debug 确认。2026-08-03 已检测到 J-Link，用户
确认水平、右倾、抬头和俯视顺时针四组 FRD 符号均已完成实机验证。

未完成：推进器完整标定和水池测试。主机测试、Keil 编译及 FRD 上板验证
通过不能视为实船控制算法验证完成。

## 8. 下一步

详细任务和验收顺序以 `AUV控制算法待办.md` 为准。优先执行：

1. 下载包含已确认 Sway+ 混控的新固件并复验遥控右移方向。
2. 补齐单电机安装位置、推力方向和最低启动命令记录。
3. 校准或拆分死区参数。
4. 水池中调试深度估算、浮力前馈、深度三环和故障保护。

在前两项完成前，不得带桨启用姿态闭环，也不得猜测未确认的混控符号。
