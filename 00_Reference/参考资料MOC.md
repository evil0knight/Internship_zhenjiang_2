# 参考资料 MOC

[返回readme]()

---

## 资料清单

| # | 资料                       | 来源/路径                                                                                           | 关键信息                                    |
| - | -------------------------- | --------------------------------------------------------------------------------------------------- | ------------------------------------------- |
| 1 | **立创天空星开发板** | [OSHWHub](https://oshwhub.com/li-chuang-kai-fa-ban/li-chuang-liang-shan-pai-tian-kong-xing-kai-fa-ban) | STM32F407VGT6                               |
| 2 | **2026ROV 固件**     | `2026ROV/ROV/ROV/`                                                                                | STM32F407, FreeRTOS, LADRC, MS5837, 维特IMU |
| 3 | **2026ROV 上位机**   | `2026ROV/ROV/ROV Station/`                                                                        | PyQt5+pygame, TCP, 手柄控制, 调参界面       |
| 4 | **MS5837-30BA**      | `深度/f5980-main/`                                                                                | I2C, 0~30bar, 中英文手册+STM32驱动          |
| 5 | **IMU**              | [参考网址](https://wit-motion.yuque.com/wumwnr/ltst03/dqgi1m?singleDoc#)                               |                                             |
| 6 | AUV参考算法                | [github网址](https://github.com/ArduPilot/ardupilot)                                                   | 专门面向 ROV/AUV的算法                      |
| 7 | 往届控制算法               |                                                                                                     | LADRC                                       |
| 8 | **飞控算法_串级PID定深控制** | `飞控/飞控算法_串级PID定深控制.md` | 三级串级PID、C代码、AUV深度适配 |
| 9 | **飞控算法_ADRC自抗扰控制** | `飞控/飞控算法_ADRC自抗扰控制.md` | LADRC原理、C实现、RM实测经验 |
| 10 | **飞控算法_PX4/ArduPilot** | `飞控/飞控算法_PX4_ArduPilot架构参考.md` | 成熟飞控架构、开平方控制器、状态机 |
| 11 | **飞控算法_调参经验汇总** | `飞控/飞控算法_调参经验汇总.md` | RM论坛精华、调参流程、工程技巧 |

---

## 电调资料

[Flycolor 50A BLHeli_32 电调资料](电调/Flycolor_50A_BLHeli32电调.md)

记录候选型号、协议、PWM 模式、油门校准方法和 BSP 安全约束。

---

## 往届代码关键信息

- **作者**: Sky | **周期**: 2025.12 ~ 2026.01
- **MCU**: STM32F407 | **RTOS**: FreeRTOS | **算法**: LADRC（线性自抗扰）
- **控制模式**: 手动(X) / 自稳(Y) / 定深(B) | **通信**: TCP, PC端192.168.1.100, ROV端192.168.1.12:8887
- **已知问题**: 自稳有高频振荡、前进时下潜加深（结构耦合）、HMS安全系统未完整实现
- **原作者建议**: 加摄像头做视觉+IMU速度融合、完善看门狗

---
