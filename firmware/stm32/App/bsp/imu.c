#include "imu.h"

#include "FreeRTOS.h"
#include "cmsis_os2.h"
#include "task.h"
#include <string.h>

/* HWT101（维特 11 字节协议）当前配置为 230400 bps、200 Hz 回传（0x52 角速度 + 0x53 航向角）。 */
#define IMU_BAUD_RATE 230400U
#define IMU_FRAME_SIZE 11U
#define IMU_RECOVER_INTERVAL_MS 200U

static UART_HandleTypeDef imu_uart;
static uint8_t rx_byte, frame[IMU_FRAME_SIZE], frame_size;
static imu_status_t latest;
static bool imu_hw_initialized;
static uint32_t last_recover_ms;

static int16_t read_i16(const uint8_t *bytes)
{
    const uint16_t value = (uint16_t)bytes[0] | ((uint16_t)bytes[1] << 8);
    return (int16_t)value;
}

static void parse_byte(uint8_t byte)
{
    if (frame_size == 0U && byte != 0x55U) { return; }
    frame[frame_size++] = byte;
    if (frame_size < IMU_FRAME_SIZE) { return; }

    uint8_t checksum = 0U;
    for (unsigned i = 0; i < IMU_FRAME_SIZE - 1U; i++) { checksum += frame[i]; }
    if (checksum == frame[10])
    {
        int16_t *values = NULL;
        uint32_t *timestamp = NULL, *count = NULL;
        if (frame[1] == 0x51U)
        {
            values = latest.accel; timestamp = &latest.accel_ms; count = &latest.accel_frames;
        }
        else if (frame[1] == 0x52U)
        {
            values = latest.gyro; timestamp = &latest.gyro_ms; count = &latest.gyro_frames;
        }
        else if (frame[1] == 0x53U)
        {
            values = latest.angle; timestamp = &latest.angle_ms; count = &latest.angle_frames;
        }
        if (values != NULL)
        {
            for (unsigned i = 0; i < 3U; i++) { values[i] = read_i16(&frame[2U + 2U * i]); }
            *timestamp = HAL_GetTick();
            (*count)++;
        }
        frame_size = 0U;
        return;
    }

    latest.checksum_errors++;
    /* 校验失败时保留可能的下一帧头，逐字节重新同步。 */
    unsigned next = 1U;
    while (next < IMU_FRAME_SIZE && frame[next] != 0x55U) { next++; }
    frame_size = (uint8_t)(IMU_FRAME_SIZE - next);
    memmove(frame, &frame[next], frame_size);
}

bool imu_start(void)
{
    __HAL_RCC_GPIOD_CLK_ENABLE();
    __HAL_RCC_USART3_CLK_ENABLE();
    GPIO_InitTypeDef gpio = {0};
    gpio.Pin = GPIO_PIN_8 | GPIO_PIN_9;
    gpio.Mode = GPIO_MODE_AF_PP;
    gpio.Pull = GPIO_NOPULL;
    gpio.Speed = GPIO_SPEED_FREQ_LOW;
    gpio.Alternate = GPIO_AF7_USART3;
    taskENTER_CRITICAL();
    HAL_GPIO_Init(GPIOD, &gpio);
    taskEXIT_CRITICAL();

    imu_uart.Instance = USART3;
    imu_uart.Init.BaudRate = IMU_BAUD_RATE;
    imu_uart.Init.WordLength = UART_WORDLENGTH_8B;
    imu_uart.Init.StopBits = UART_STOPBITS_1;
    imu_uart.Init.Parity = UART_PARITY_NONE;
    imu_uart.Init.Mode = UART_MODE_TX_RX;
    imu_uart.Init.HwFlowCtl = UART_HWCONTROL_NONE;
    imu_uart.Init.OverSampling = UART_OVERSAMPLING_16;
    imu_uart.Init.OneBitSampling = UART_ONE_BIT_SAMPLE_DISABLE;
    imu_uart.Init.ClockPrescaler = UART_PRESCALER_DIV1;
    imu_uart.AdvancedInit.AdvFeatureInit = UART_ADVFEATURE_NO_INIT;
    if (HAL_UART_Init(&imu_uart) != HAL_OK ||
        HAL_UARTEx_DisableFifoMode(&imu_uart) != HAL_OK) { return false; }
    HAL_NVIC_SetPriority(USART3_IRQn, 7U, 0U);
    taskENTER_CRITICAL();
    imu_hw_initialized = true;
    frame_size = 0U;
    const bool rx_ok = HAL_UART_Receive_IT(&imu_uart, &rx_byte, 1U) == HAL_OK;
    latest.receiving = rx_ok;
    taskEXIT_CRITICAL();
    HAL_NVIC_EnableIRQ(USART3_IRQn);
    return rx_ok;
}

void imu_poll_recover(uint32_t now_ms)
{
    if (latest.receiving)
    {
        return;
    }
    if (last_recover_ms != 0U && now_ms - last_recover_ms < IMU_RECOVER_INTERVAL_MS)
    {
        return;
    }
    last_recover_ms = now_ms;
    if (!imu_hw_initialized)
    {
        (void)imu_start();
        return;
    }
    taskENTER_CRITICAL();
    if (!latest.receiving)
    {
        frame_size = 0U;
        HAL_UART_AbortReceive(&imu_uart);
        latest.receiving = HAL_UART_Receive_IT(&imu_uart, &rx_byte, 1U) == HAL_OK;
    }
    taskEXIT_CRITICAL();
}

static bool send_frame(uint8_t frame[5])
{
    return HAL_UART_Transmit(&imu_uart, frame, 5U, 100U) == HAL_OK;
}

bool imu_set_output_rate(uint16_t hz)
{
    if (!imu_hw_initialized)
    {
        return false;
    }
    /* JY61P RRATE：1=0.2、2=0.5、3=1、4=2、5=5、6=10、7=20、8=50、9=100 Hz。
     * 2026-11-16 实测确认 0x08=50 Hz、0x09=100 Hz。 */
    uint8_t rate;
    switch (hz)
    {
    case 0: rate = 2U; break;
    case 1: rate = 3U; break;
    case 2: rate = 4U; break;
    case 5: rate = 5U; break;
    case 10: rate = 6U; break;
    case 20: rate = 7U; break;
    case 50: rate = 8U; break;
    case 100: rate = 9U; break;
    case 200: rate = 10U; break;
    default: return false;
    }

    uint8_t unlock[5] = {0xFFU, 0xAAU, 0x69U, 0x88U, 0xB5U};
    uint8_t set_rate[5] = {0xFFU, 0xAAU, 0x03U, rate, 0x00U};
    uint8_t save[5] = {0xFFU, 0xAAU, 0x00U, 0x00U, 0x00U};
    if (!send_frame(unlock)) { return false; }
    osDelay(20U);
    if (!send_frame(set_rate)) { return false; }
    osDelay(20U);
    return send_frame(save);
}

void imu_get_status(imu_status_t *status)
{
    taskENTER_CRITICAL();
    *status = latest;
    taskEXIT_CRITICAL();
}

void imu_uart_irq(void) { HAL_UART_IRQHandler(&imu_uart); }

bool imu_uart_rx_callback(UART_HandleTypeDef *uart)
{
    if (uart != &imu_uart) { return false; }
    if (uart->ErrorCode != HAL_UART_ERROR_NONE) { return true; }
    parse_byte(rx_byte);
    if (HAL_UART_Receive_IT(uart, &rx_byte, 1U) != HAL_OK)
    {
        latest.uart_errors++;
        latest.receiving = false;
    }
    return true;
}

bool imu_uart_error_callback(UART_HandleTypeDef *uart)
{
    if (uart != &imu_uart) { return false; }
    latest.uart_errors++;
    frame_size = 0U;
    HAL_UART_AbortReceive(uart);
    latest.receiving = HAL_UART_Receive_IT(uart, &rx_byte, 1U) == HAL_OK;
    return true;
}
