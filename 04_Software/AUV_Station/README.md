# AUV 地面站遥控发送端

该程序沿用往届 2026ROV 的正式遥控链路：电脑读取 USB 手柄，以 25 Hz
持续发送控制帧。区别是发送协议已经替换为当前 AUV 固件使用的 V2 帧、
20 字节控制载荷和 CRC16。

## 0. 第一次使用，按这个顺序操作

当前电脑的 Python 已经会自动搜索
`E:\Toolchains\Python\Lib\site-packages`。先安装手柄和串口所需的两个包：

```powershell
python -m pip install --target "E:\Toolchains\Python\Lib\site-packages" -r "D:\work_place\zhenjiang_AUV\04_Software\AUV_Station\requirements.txt"
```

然后插入 USB 手柄，双击以下脚本启动图形地面站：

```powershell
start_auv_station.bat
```

在界面中选择串口和手柄，保持 `LOCKED`，推动摇杆观察两个矢量盘。右摇杆
向右时必须显示 `RX>0`。确认映射后点击“连接”，然后才能解锁。

连接成功后程序每 40 ms 发送一帧；Start 解锁，Back 锁定。安装 Python
包只解决软件依赖，电脑和主控之间仍然必须有 USB-UART 或 TCP/串口透传
模块。

## 1. 所需硬件

- USB 手柄，推荐支持 XInput 的 Xbox 或北通手柄。
- 当前联调可使用 USB 转 TTL 串口模块。
- 无线/网线遥控需要 TCP 转 TTL 串口透传模块。
- 透传模块必须支持 `3.3 V TTL` 和 `460800 baud, 8N1`。

主控通信口为 UART4：

| STM32 引脚 | 功能 | 连接 |
|---|---|---|
| PA0 | UART4_TX | 接模块 RX |
| PA1 | UART4_RX | 接模块 TX |
| GND | 信号地 | 与模块共地 |

不要将 RS-232 电平直接接入 STM32。若沿用往届网络配置，让透传模块作为
TCP Server，地址设为 `192.168.1.12:8887`，串口侧改为 `460800 8N1`。

## 2. 安装

```powershell
cd 04_Software\AUV_Station
python -m pip install -r requirements.txt
```

## 3. 先用现有 USB-UART 联调

推荐直接启动图形地面站，它会列出可用 COM 口：

```powershell
start_auv_station.bat
```

## 4. 使用 TCP 串口透传模块

在界面选择 `TCP`，默认地址就是往届配置 `192.168.1.12:8887`。

按键：

| 操作 | 功能 |
|---|---|
| Start | 解锁 |
| Back | 锁定并停止输出 |
| LB / RB | 降挡 / 升挡，范围 0 至 2 |
| Ctrl+C | 发送三帧锁定命令后退出 |

程序实时显示映射后的 `lx/ly/rx/ry`。当前固件规定：右摇杆向右时必须
显示 `rx>0`，此时进入 Sway+，即船体向右移动。

## 5. 手柄轴与按键映射

默认轴编号和反向设置按当前 Xbox 360 Controller 实测映射：

```text
LX=0, LY=1, RX=2, RY=3
invert LX=true, invert LY=true, invert RY=true
```

按键默认编号：

```text
START=7, BACK=6, LB=4, RB=5
```

不同驱动模式可能改变编号或符号。PS / 北通等 DInput 手柄的按键编号通常
与 Xbox 不同（例如 PS 手柄的 Options / Share 常在 9 / 8）。左上面板底部会
实时显示原始轴 `A0~A5` 的读数，先运行但保持锁定，逐个推杆/压扳机看哪根
轴在动，把动的那根编号填进“轴映射”对应的 spinbox（方向不对再勾“反向”）；
按键则点“TEST”后逐颗按下，日志会打印真实按键编号，再在“按键映射”里填入
对应编号。

轴编号、反向、按键编号和死区都会在改动后自动保存到
`joystick_config.json`，下次启动自动恢复，无需每次重设。

## 6. PID 参数查询与写入

连接后打开“PID 参数”页。上位机会自动循环读取 9 个 PID 环，也可以点击
“查询全部 9 环”或“查询选中环”手动读取。修改表格后，先保持控制器
`LOCKED`，再点击“写入选中环”；固件会校验参数，并在写入成功后回传实际
保存值。参数只在本次运行中有效，主控重启后恢复固件默认配置。

二进制参数请求类型为 `0x20`，应答类型为 `0x21`：

```text
帧：AA 55 | Version | Type | Sequence(u16 LE) | Length(u16 LE) |
    Payload | CRC16-CCITT(u16 LE)

查询 Payload：00 | Loop
写入 Payload：01 | Loop | 44 字节完整 PID 配置
应答 Payload：Status | Operation | Loop | 成功时的 44 字节当前配置
```

`Loop` 编号为：

```text
0 DEPTH_POSITION      1 DEPTH_VELOCITY      2 DEPTH_ACCELERATION
3 ROLL_ANGLE          4 ROLL_RATE           5 PITCH_ANGLE
6 PITCH_RATE          7 YAW_ANGLE           8 YAW_RATE
```

使用串口工具手动查询 9 环时，可依次发送以下十六进制帧：

```text
AA 55 02 20 00 00 02 00 00 00 06 3D
AA 55 02 20 01 00 02 00 00 01 87 68
AA 55 02 20 02 00 02 00 00 02 04 96
AA 55 02 20 03 00 02 00 00 03 85 C3
AA 55 02 20 04 00 02 00 00 04 23 7B
AA 55 02 20 05 00 02 00 00 05 A2 2E
AA 55 02 20 06 00 02 00 00 06 21 D0
AA 55 02 20 07 00 02 00 00 07 A0 85
AA 55 02 20 08 00 02 00 00 08 4C B1
```

配置字段的固定顺序是 `KP, KI, KD, MAX_OUTPUT, DEAD_BAND,
IMPROVEMENTS, INTEGRAL_LIMIT, COEFFICIENT_A, COEFFICIENT_B,
OUTPUT_LPF_RC, DERIVATIVE_LPF_RC`。除 `IMPROVEMENTS` 为 `uint32 LE`
外，其余字段均为 IEEE-754 `float32 LE`。

## 7. 协议测试

测试不需要连接手柄或主控：

```powershell
python -m unittest -v test_auv_protocol.py
```

控制帧每 40 ms 发送一次。当前固件超过 200 ms 未收到新控制帧会停止
输出，因此透传模块不能缓存数据或使用低于 5 Hz 的发送周期。
