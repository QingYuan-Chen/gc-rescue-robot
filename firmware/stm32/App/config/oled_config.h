#ifndef ROBOT_OLED_CONFIG_H
#define ROBOT_OLED_CONFIG_H

#include "main.h"

/* 软件 I2C 引脚映射（接底板 CN5：CN5.3=PE0 SCL、CN5.2=PE1 SDA、CN5.1=3.3V、CN5.4=GND）。 */
#define OLED_I2C_PORT GPIOE
#define OLED_I2C_SCL_PIN GPIO_PIN_0
#define OLED_I2C_SDA_PIN GPIO_PIN_1
#define OLED_I2C_HALF_PERIOD_US 6U
#define OLED_I2C_SCL_TIMEOUT_MS 2U
#define OLED_I2C_RECOVERY_CLOCKS 9U

/* 模式切换按键（底板 SW1 接 PC1 与 GND，内部上拉，按下为低电平）。 */
#define OLED_MODE_KEY_PORT GPIOC
#define OLED_MODE_KEY_PIN GPIO_PIN_1

/* 上电等待、按键消抖、断屏重连、遥测刷新与任务轮询周期（单位：ms）。 */
#define OLED_POWER_UP_MS 100U
#define OLED_KEY_DEBOUNCE_MS 25U
#define OLED_RETRY_MS 250U
#define OLED_TELEMETRY_REFRESH_MS 100U
#define OLED_TASK_POLL_MS 10U

#endif
