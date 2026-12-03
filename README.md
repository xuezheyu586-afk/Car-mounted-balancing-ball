# Car-mounted-balancing-ball
基于德州仪器的MSP-G3507的开发板和stm32f103c8t6

2026 电赛 H 题｜视觉闭环球平衡与运动控制系统

Vision-Based Ball Balancing & Motion Control System
2026 电子设计竞赛 H 题参赛项目

本项目面向 2026 年电子设计竞赛 H 题，实现了一套基于 机器视觉 + STM32 + PID 闭环控制 的球位置稳定与运动控制系统。

视觉端实时识别小球位置，并通过串口向 STM32 发送位置偏差及运动信息；STM32 根据视觉反馈运行 PID 控制算法，驱动执行机构调整球的位置。

在赛前实际调试中，系统能够将小球稳定控制在目标中心附近，稳态位置误差约为 2 cm。

## 源码入口

| 子工程 | 可维护源码 | Keil 工程入口 |
| --- | --- | --- |
| STM32 云台双模式 | `firmware/stm32-gimbal/` | `firmware/stm32-gimbal/USER/MiniBalance.uvprojx` |
| MSPM0 小车第四题 | `firmware/mspm0-car/` | `firmware/mspm0-car/keil/empty_LP_MSPM0G3507_nortos_keil.uvprojx` |

两份工程分别来自仓库内的 ZIP 和 7z，原压缩包保留为历史快照；日常修改使用展开源码。导入时保留了源码、启动文件、工程配置和依赖，没有导入原编译输出或个人 IDE 会话。

STM32 工程记录的目标是 STM32F103C8、ARM Compiler 5.06 update 7；MSPM0 工程记录为 MSPM0G3507、ARM Compiler 6.18，并依赖本机 TI SDK。请按原开发环境配置相应工具链。

双模式云台的 USART1 为相机通道 PA9/PA10，USART2 为电机通道 PA2/PA3，USART3 为 VOFA+ 通道 PB10/PB11，初始化均为 115200 baud；PC13 为低电平有效的切换按键。实际接线仍以原实物为准。

## 维护验证

在仓库根目录运行 `python -m unittest discover -s tests -v`，需要 Python 3 和 C99 编译器（默认 `cc`，可通过 `CC` 指定）。测试使用实际函数及原 PID 实现，模拟按键、电机和串口，覆盖模式切换的 PID 状态清零及串口字符串边界。

本轮没有实测上述约 2 cm 指标，也未用 Keil 完整编译或烧录固件。具体修复和板测步骤见 [维护记录](docs/MAINTENANCE_2026-12-03.md)。


