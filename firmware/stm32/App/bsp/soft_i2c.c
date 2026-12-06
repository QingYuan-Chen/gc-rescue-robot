#include "soft_i2c.h"

#include "config/oled_config.h"

static void bit_delay(void)
{
    /* 使用内核 SysTick 计数器实现微秒半周期延时；任务被抢占时仅延长高/低电平保持，不影响 I2C 时序合法性。 */
    const uint32_t counts = SysTick->LOAD + 1U;
    const uint32_t period = (SystemCoreClock / 1000000U) * OLED_I2C_HALF_PERIOD_US;
    const uint32_t start = SysTick->VAL;
    uint32_t elapsed;
    do
    {
        const uint32_t now = SysTick->VAL;
        elapsed = (now <= start) ? (start - now) : (start + counts - now);
    } while (elapsed < period);
}

static bool raise_scl(void)
{
    const uint32_t started_ms = HAL_GetTick();
    HAL_GPIO_WritePin(OLED_I2C_PORT, OLED_I2C_SCL_PIN, GPIO_PIN_SET);
    while (HAL_GPIO_ReadPin(OLED_I2C_PORT, OLED_I2C_SCL_PIN) == GPIO_PIN_RESET)
    {
        if (HAL_GetTick() - started_ms >= OLED_I2C_SCL_TIMEOUT_MS)
        {
            return false;
        }
    }
    bit_delay();
    return true;
}

static bool send_stop(void)
{
    HAL_GPIO_WritePin(OLED_I2C_PORT, OLED_I2C_SCL_PIN | OLED_I2C_SDA_PIN, GPIO_PIN_RESET);
    bit_delay();
    const bool clock_released = raise_scl();
    HAL_GPIO_WritePin(OLED_I2C_PORT, OLED_I2C_SDA_PIN, GPIO_PIN_SET);
    bit_delay();
    return clock_released && (HAL_GPIO_ReadPin(OLED_I2C_PORT, OLED_I2C_SDA_PIN) == GPIO_PIN_SET);
}

static bool send_start(void)
{
    if (!raise_scl())
    {
        return false;
    }
    if (HAL_GPIO_ReadPin(OLED_I2C_PORT, OLED_I2C_SDA_PIN) == GPIO_PIN_RESET)
    {
        /* 主控若在传输中复位，补足时钟脉冲后发停止条件，释放从机拉低的 SDA。 */
        for (uint8_t pulse = 0U; pulse < OLED_I2C_RECOVERY_CLOCKS; pulse++)
        {
            HAL_GPIO_WritePin(OLED_I2C_PORT, OLED_I2C_SCL_PIN, GPIO_PIN_RESET);
            bit_delay();
            if (!raise_scl())
            {
                return false;
            }
            if (HAL_GPIO_ReadPin(OLED_I2C_PORT, OLED_I2C_SDA_PIN) == GPIO_PIN_SET)
            {
                break;
            }
        }
        if (!send_stop())
        {
            return false;
        }
    }

    HAL_GPIO_WritePin(OLED_I2C_PORT, OLED_I2C_SDA_PIN, GPIO_PIN_RESET);
    bit_delay();
    HAL_GPIO_WritePin(OLED_I2C_PORT, OLED_I2C_SCL_PIN, GPIO_PIN_RESET);
    return true;
}

static bool write_byte(uint8_t byte)
{
    for (uint8_t mask = 0x80U; mask != 0U; mask >>= 1U)
    {
        HAL_GPIO_WritePin(OLED_I2C_PORT, OLED_I2C_SDA_PIN,
                          (byte & mask) != 0U ? GPIO_PIN_SET : GPIO_PIN_RESET);
        bit_delay();
        if (!raise_scl())
        {
            return false;
        }
        HAL_GPIO_WritePin(OLED_I2C_PORT, OLED_I2C_SCL_PIN, GPIO_PIN_RESET);
    }

    HAL_GPIO_WritePin(OLED_I2C_PORT, OLED_I2C_SDA_PIN, GPIO_PIN_SET);
    bit_delay();
    const bool ack =
        raise_scl() && (HAL_GPIO_ReadPin(OLED_I2C_PORT, OLED_I2C_SDA_PIN) == GPIO_PIN_RESET);
    HAL_GPIO_WritePin(OLED_I2C_PORT, OLED_I2C_SCL_PIN, GPIO_PIN_RESET);
    return ack;
}

void soft_i2c_init(void)
{
    __HAL_RCC_GPIOE_CLK_ENABLE();
    GPIO_InitTypeDef gpio = {
        .Pin = OLED_I2C_SCL_PIN | OLED_I2C_SDA_PIN,
        .Mode = GPIO_MODE_OUTPUT_OD,
        .Pull = GPIO_NOPULL,
        .Speed = GPIO_SPEED_FREQ_LOW,
    };
    /* 先置高释放开漏线，避免初始化瞬间产生毛刺；关中断保护 GPIOE->MODER 防与舵机引脚竞争。 */
    const uint32_t primask = __get_PRIMASK();
    __disable_irq();
    HAL_GPIO_WritePin(OLED_I2C_PORT, (uint16_t)gpio.Pin, GPIO_PIN_SET);
    HAL_GPIO_Init(OLED_I2C_PORT, &gpio);
    if (primask == 0U)
    {
        __enable_irq();
    }
}

bool soft_i2c_write(uint8_t address_7bit, uint8_t control, const uint8_t *data, size_t size)
{
    if (!send_start())
    {
        return false;
    }
    bool ack = write_byte((uint8_t)(address_7bit << 1U)) && write_byte(control);
    for (size_t i = 0U; ack && i < size; i++)
    {
        ack = write_byte(data[i]);
    }
    return send_stop() && ack;
}
