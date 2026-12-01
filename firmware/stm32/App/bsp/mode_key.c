#include "mode_key.h"

#include "config/oled_config.h"

void mode_key_init(void)
{
    __HAL_RCC_GPIOC_CLK_ENABLE();
    GPIO_InitTypeDef key = {
        .Pin = OLED_MODE_KEY_PIN,
        .Mode = GPIO_MODE_INPUT,
        .Pull = GPIO_PULLUP,
    };
    HAL_GPIO_Init(OLED_MODE_KEY_PORT, &key);
}

bool mode_key_pressed(void)
{
    return HAL_GPIO_ReadPin(OLED_MODE_KEY_PORT, OLED_MODE_KEY_PIN) == GPIO_PIN_RESET;
}
