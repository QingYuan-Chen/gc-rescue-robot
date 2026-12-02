#include "gimbal_key.h"

#include "main.h"

#include "FreeRTOS.h"
#include "task.h"

/* 云台俯仰切换按键（底板 SW4 接 PC2 与 GND，内部上拉，按下为低电平）。 */
#define GIMBAL_KEY_PORT GPIOC
#define GIMBAL_KEY_PIN GPIO_PIN_2

void gimbal_key_init(void)
{
    GPIO_InitTypeDef key = {
        .Pin = GIMBAL_KEY_PIN,
        .Mode = GPIO_MODE_INPUT,
        .Pull = GPIO_PULLUP,
    };
    /* 与 oled_task 中的 PC1 初始化共用 GPIOC 寄存器，进入临界区避免读改写竞争。 */
    taskENTER_CRITICAL();
    __HAL_RCC_GPIOC_CLK_ENABLE();
    HAL_GPIO_Init(GIMBAL_KEY_PORT, &key);
    taskEXIT_CRITICAL();
}

bool gimbal_key_pressed(void)
{
    return HAL_GPIO_ReadPin(GIMBAL_KEY_PORT, GIMBAL_KEY_PIN) == GPIO_PIN_RESET;
}
