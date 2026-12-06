#include "vision_uart.h"

#include "config/vision_config.h"
#include "perception/vision_obs.h"

#include "FreeRTOS.h"
#include "cmsis_os2.h"
#include "task.h"
#include <string.h>

#define VISION_UART_RX_FLAG 0x01U
#define VISION_UART_RING_MASK (VISION_UART_RX_RING_SIZE - 1U)
#define VISION_UART_DRAIN_CHUNK 64U
#define VISION_UART_RECOVER_INTERVAL_MS 200U

_Static_assert((VISION_UART_RX_RING_SIZE & VISION_UART_RING_MASK) == 0U,
               "VISION_UART_RX_RING_SIZE must be a power of 2");

static UART_HandleTypeDef vision_uart;
static osThreadId_t rx_thread;
static osMutexId_t tx_mutex;

/* 环形缓冲、流式解析器与单帧暂存均置静态 BSS，不占用 FreeRTOS 堆或任务栈。 */
static uint8_t rx_byte;
static uint8_t rx_ring[VISION_UART_RX_RING_SIZE];
static uint32_t ring_head;
static uint32_t ring_tail;
static uint16_t tx_seq;
static volatile bool hw_ready;
static vision_uart_status_t uart_status;
static vision_parser_t parser;
static vision_frame_t parsed_frame;

static bool vision_uart_hw_start(void)
{
    __HAL_RCC_GPIOB_CLK_ENABLE();
    __HAL_RCC_UART5_CLK_ENABLE();

    GPIO_InitTypeDef gpio = {0};
    /* PB13 = UART5_TX（CN4.2），PB12 = UART5_RX（CN4.3）；临界区保护 GPIOB->MODER 防与 M2_IN2(PB3) 竞争。 */
    taskENTER_CRITICAL();
    gpio.Pin = GPIO_PIN_13;
    gpio.Mode = GPIO_MODE_AF_PP;
    gpio.Pull = GPIO_NOPULL;
    gpio.Speed = GPIO_SPEED_FREQ_MEDIUM;
    gpio.Alternate = GPIO_AF14_UART5;
    HAL_GPIO_Init(GPIOB, &gpio);

    gpio.Pin = GPIO_PIN_12;
    gpio.Pull = GPIO_PULLUP;
    HAL_GPIO_Init(GPIOB, &gpio);
    taskEXIT_CRITICAL();

    vision_uart.Instance = UART5;
    vision_uart.Init.BaudRate = VISION_UART_BAUDRATE;
    vision_uart.Init.WordLength = UART_WORDLENGTH_8B;
    vision_uart.Init.StopBits = UART_STOPBITS_1;
    vision_uart.Init.Parity = UART_PARITY_NONE;
    vision_uart.Init.Mode = UART_MODE_TX_RX;
    vision_uart.Init.HwFlowCtl = UART_HWCONTROL_NONE;
    vision_uart.Init.OverSampling = UART_OVERSAMPLING_16;
    vision_uart.Init.OneBitSampling = UART_ONE_BIT_SAMPLE_DISABLE;
    vision_uart.Init.ClockPrescaler = UART_PRESCALER_DIV1;
    vision_uart.AdvancedInit.AdvFeatureInit = UART_ADVFEATURE_NO_INIT;

    if (HAL_UART_Init(&vision_uart) != HAL_OK ||
        HAL_UARTEx_SetTxFifoThreshold(&vision_uart, UART_TXFIFO_THRESHOLD_1_8) != HAL_OK ||
        HAL_UARTEx_SetRxFifoThreshold(&vision_uart, UART_RXFIFO_THRESHOLD_1_8) != HAL_OK ||
        HAL_UARTEx_EnableFifoMode(&vision_uart) != HAL_OK)
    {
        return false;
    }

    HAL_NVIC_SetPriority(UART5_IRQn, VISION_UART_IRQ_PRIORITY, 0U);
    taskENTER_CRITICAL();
    const bool rx_ok = HAL_UART_Receive_IT(&vision_uart, &rx_byte, 1U) == HAL_OK;
    uart_status.receiving = rx_ok;
    hw_ready = rx_ok;
    taskEXIT_CRITICAL();
    if (!rx_ok)
    {
        return false;
    }
    HAL_NVIC_EnableIRQ(UART5_IRQn);
    return true;
}

static size_t pop_ring_batch(uint8_t *dst, size_t max_len)
{
    size_t popped = 0U;
    taskENTER_CRITICAL();
    while (popped < max_len && ring_tail != ring_head)
    {
        dst[popped++] = rx_ring[ring_tail & VISION_UART_RING_MASK];
        ring_tail++;
    }
    taskEXIT_CRITICAL();
    return popped;
}

void vision_uart_task_run(void)
{
    vision_obs_init();
    vision_parser_init(&parser);
    rx_thread = osThreadGetId();
    /* 视觉串口启动失败时周期重试，绝不调用 Error_Handler 拖死底盘控制任务。 */
    while (tx_mutex == NULL)
    {
        tx_mutex = osMutexNew(NULL);
        if (tx_mutex == NULL)
        {
            osDelay(VISION_UART_RECOVER_INTERVAL_MS);
        }
    }
    while (!vision_uart_hw_start())
    {
        osDelay(VISION_UART_RECOVER_INTERVAL_MS);
    }

    uint32_t last_rx_recover_ms = HAL_GetTick();
    uint8_t chunk[VISION_UART_DRAIN_CHUNK];
    for (;;)
    {
        (void)osThreadFlagsWait(VISION_UART_RX_FLAG, osFlagsWaitAny, 50U);

        const uint32_t now_ms = HAL_GetTick();
        if (!uart_status.receiving && now_ms - last_rx_recover_ms >= VISION_UART_RECOVER_INTERVAL_MS)
        {
            last_rx_recover_ms = now_ms;
            taskENTER_CRITICAL();
            if (!uart_status.receiving)
            {
                HAL_UART_AbortReceive(&vision_uart);
                uart_status.receiving =
                    HAL_UART_Receive_IT(&vision_uart, &rx_byte, 1U) == HAL_OK;
            }
            taskEXIT_CRITICAL();
        }

        const uint32_t stack_free = osThreadGetStackSpace(rx_thread);
        taskENTER_CRITICAL();
        uart_status.task_stack_free_bytes = stack_free;
        taskEXIT_CRITICAL();

        for (;;)
        {
            const size_t count = pop_ring_batch(chunk, sizeof(chunk));
            if (count == 0U)
            {
                break;
            }
            for (size_t i = 0U; i < count; i++)
            {
                vision_parse_status_t status =
                    vision_parser_feed(&parser, chunk[i], &parsed_frame);
                while (status != VISION_PARSE_NONE)
                {
                    if (status == VISION_PARSE_OK)
                    {
                        (void)vision_obs_on_frame(HAL_GetTick(), &parsed_frame);
                    }
                    else
                    {
                        vision_obs_on_parse_error(status);
                    }
                    status = vision_parser_drain(&parser, &parsed_frame);
                }
            }
        }
    }
}

bool vision_uart_send_config(const vision_set_config_t *cfg, bool need_ack)
{
    if (cfg == NULL || tx_mutex == NULL || !hw_ready)
    {
        return false;
    }

    uint8_t frame_buf[VISION_HEADER_SIZE + VISION_SET_CONFIG_PAYLOAD_SIZE + VISION_CRC_SIZE];
    if (osMutexAcquire(tx_mutex, VISION_UART_TX_TIMEOUT_MS) != osOK)
    {
        taskENTER_CRITICAL();
        uart_status.tx_error_count++;
        taskEXIT_CRITICAL();
        return false;
    }

    const uint8_t flags = need_ack ? VISION_FLAG_NEED_ACK : VISION_FLAG_NONE;
    const size_t length = vision_encode_set_config(VISION_STM32_SESSION_ID, tx_seq, flags,
                                                   cfg, frame_buf, sizeof(frame_buf));
    bool sent = false;
    if (length > 0U)
    {
        tx_seq = (uint16_t)(tx_seq + 1U);
        sent = HAL_UART_Transmit(&vision_uart, frame_buf, (uint16_t)length,
                                 VISION_UART_TX_TIMEOUT_MS) == HAL_OK;
    }
    (void)osMutexRelease(tx_mutex);

    taskENTER_CRITICAL();
    if (sent)
    {
        uart_status.tx_frames++;
    }
    else
    {
        uart_status.tx_error_count++;
    }
    taskEXIT_CRITICAL();
    return sent;
}

void vision_uart_get_status(vision_uart_status_t *status)
{
    if (status == NULL)
    {
        return;
    }
    taskENTER_CRITICAL();
    *status = uart_status;
    taskEXIT_CRITICAL();
}

void vision_uart_irq(void)
{
    HAL_UART_IRQHandler(&vision_uart);
}

bool vision_uart_rx_callback(UART_HandleTypeDef *uart)
{
    if (uart != &vision_uart)
    {
        return false;
    }
    /* HAL 先回调 RxCplt 再回调 Error；存在硬件错误时交由 ErrorCallback 统一恢复。 */
    if (uart->ErrorCode != HAL_UART_ERROR_NONE)
    {
        return true;
    }

    uart_status.rx_bytes++;
    const uint32_t count = ring_head - ring_tail;
    if (count < VISION_UART_RX_RING_SIZE)
    {
        rx_ring[ring_head & VISION_UART_RING_MASK] = rx_byte;
        ring_head++;
        /* 仅在队列由空转非空或每 16 字节批次唤醒解析任务，降低中断通知开销。 */
        if (rx_thread != NULL && (count == 0U || (ring_head & 0x0FU) == 0U))
        {
            (void)osThreadFlagsSet(rx_thread, VISION_UART_RX_FLAG);
        }
    }
    else
    {
        uart_status.rx_overflow_count++;
    }

    if (HAL_UART_Receive_IT(uart, &rx_byte, 1U) != HAL_OK)
    {
        uart_status.rx_error_count++;
        uart_status.receiving = false;
    }
    return true;
}

bool vision_uart_error_callback(UART_HandleTypeDef *uart)
{
    if (uart != &vision_uart)
    {
        return false;
    }
    uart_status.rx_error_count++;
    HAL_UART_AbortReceive(uart);
    uart_status.receiving = HAL_UART_Receive_IT(uart, &rx_byte, 1U) == HAL_OK;
    return true;
}
