#include "mode_key.h"

#include "config/oled_config.h"

#include "FreeRTOS.h"
#include "task.h"

void mode_key_init(void)
{
    GPIO_InitTypeDef key = {
        .Pin = OLED_MODE_KEY_PIN,
        .Mode = GPIO_MODE_INPUT,
        .Pull = GPIO_PULLUP,
    };
    /* 与 robot_task 中的 PC2 初始化共用 GPIOC 寄存器，进入临界区避免读改写竞争。 */
    taskENTER_CRITICAL();
    __HAL_RCC_GPIOC_CLK_ENABLE();
    HAL_GPIO_Init(OLED_MODE_KEY_PORT, &key);
    taskEXIT_CRITICAL();
}

bool mode_key_pressed(void)
{
    return HAL_GPIO_ReadPin(OLED_MODE_KEY_PORT, OLED_MODE_KEY_PIN) == GPIO_PIN_RESET;
}
