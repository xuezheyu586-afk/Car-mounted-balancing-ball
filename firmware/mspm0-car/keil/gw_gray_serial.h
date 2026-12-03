#include "ti_msp_dl_config.h"
/**
 * @file    gw_gray_serial.h
 * @brief   感为8路灰度传感器 - 串行模式可移植驱动
 *
 * ============================ 快速配置指南 ============================
 *
 * 本驱动只需要 2 根 GPIO + 1 个微秒延时函数，可移植到任意 MCU。
 * 移植时只需修改本文件顶部的 3 个宏，无需改动 .c 文件。
 *
 * 一、硬件接线（传感器 4 根线 → MCU）
 *   ┌──────────┬──────────────┐
 *   │ 传感器   │ MCU           │
 *   ├──────────┼──────────────┤
 *   │ DAT      │ 任意 GPIO 输入 │
 *   │ CLK      │ 任意 GPIO 输出 │
 *   │ VCC      │ 3.3V / 5V     │
 *   │ GND      │ GND           │
 *   └──────────┴──────────────┘
 *
 * 二、移植步骤（只需 3 步）
 *
 *   Step 1: 修改下面 3 个宏，对接你的 MCU 的 GPIO 操作
 *   ─────────────────────────────────────────────
 *       CLK_HIGH()    →  CLK 引脚输出高电平
 *       CLK_LOW()     →  CLK 引脚输出低电平
 *       DAT_READ()    →  读取 DAT 引脚电平 (返回 0 或 1)
 *
 *   Step 2: 提供微秒延时函数
 *   ─────────────────────────────────────────────
 *       在本文件底部或你的 main.c 中实现:
 *           void delay_us(unsigned long us);
 *
 *   Step 3: 调用 API
 *   ─────────────────────────────────────────────
 *       #include "gw_gray_serial.h"
 *       uint8_t data = gw_gray_serial_read();  // bit0~bit7 = 第1~8路
 *
 * 三、各平台移植示例
 *
 *   【STM32 + HAL 库】
 *       #define CLK_HIGH()   HAL_GPIO_WritePin(GPIOB, GPIO_PIN_9, GPIO_PIN_SET)
 *       #define CLK_LOW()    HAL_GPIO_WritePin(GPIOB, GPIO_PIN_9, GPIO_PIN_RESET)
 *       #define DAT_READ()   HAL_GPIO_ReadPin(GPIOB, GPIO_PIN_8)
 *
 *   【MSPM0 + DriverLib】
 *       #define CLK_HIGH()   DL_GPIO_setPins(GPIOB, DL_GPIO_PIN_9)
 *       #define CLK_LOW()    DL_GPIO_clearPins(GPIOB, DL_GPIO_PIN_9)
 *       #define DAT_READ()   (DL_GPIO_readPins(GPIOB, DL_GPIO_PIN_8) ? 1 : 0)
 *
 *   【51 单片机 (STC)】
 *       sbit CLK = P1^1;
 *       sbit DAT = P1^0;
 *       #define CLK_HIGH()   (CLK = 1)
 *       #define CLK_LOW()    (CLK = 0)
 *       #define DAT_READ()   (DAT)
 *
 *   【Arduino】
 *       #define CLK_HIGH()   digitalWrite(9, HIGH)
 *       #define CLK_LOW()    digitalWrite(9, LOW)
 *       #define DAT_READ()   digitalRead(8)
 *
 *   【ESP32 + ESP-IDF】
 *       #define CLK_HIGH()   gpio_set_level(GPIO_NUM_9, 1)
 *       #define CLK_LOW()    gpio_set_level(GPIO_NUM_9, 0)
 *       #define DAT_READ()   gpio_get_level(GPIO_NUM_8)
 *
 * ====================================================================
 */

#ifndef GW_GRAY_SERIAL_H
#define GW_GRAY_SERIAL_H

#include <stdint.h>

/* ================================================================
 * 移植配置区 —— 只改这 3 个宏 + delay_us() 函数即可
 * ================================================================ */

/* ---------- GPIO 操作宏（替换为你的平台） ---------- */
#define CLK_HIGH()   DL_GPIO_setPins(GPIOB, DL_GPIO_PIN_9)      /**< CLK 输出高 */
#define CLK_LOW()    DL_GPIO_clearPins(GPIOB, DL_GPIO_PIN_9)    /**< CLK 输出低 */
#define DAT_READ()   (DL_GPIO_readPins(GPIOB, DL_GPIO_PIN_8) ? 1 : 0) /**< 读 DAT */

/* ---------- 微秒延时（由你在平台相关文件中实现） ---------- */
void delay_us(unsigned long us);

/* ---------- 时序参数（通常不需要改） ---------- */
#define GW_CLK_LOW_US   2   /**< CLK 低电平持续时间 (us)，最小 1us */
#define GW_CLK_HIGH_US  5   /**< CLK 高电平持续时间 (us)，建议 3~10us */
#define GW_CHANNEL_NUM  8   /**< 传感器通道数（固定 8 路） */

/* ================================================================
 * API 函数 —— 以下无需修改
 * ================================================================ */

#ifdef __cplusplus
extern "C" {
#endif

/**
 * @brief  读取 8 路灰度传感器的数字信号（串行协议）
 * @return 8 位数据，bit0 对应第 1 路，bit7 对应第 8 路
 *         - 1 = 白色/高灰度
 *         - 0 = 黑色/低灰度
 *
 * 时序说明：
 *   CLK 下降沿 → 传感器输出当前位数据
 *   CLK 上升沿 → 传感器准备下一位数据
 *   每次调用输出 8 个时钟脉冲，读取全部 8 路。
 */
void gw_gray_serial_init(void);
uint8_t gw_gray_serial_read(void);

#ifdef __cplusplus
}
#endif

#endif /* GW_GRAY_SERIAL_H */
