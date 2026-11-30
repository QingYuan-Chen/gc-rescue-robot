#ifndef ROBOT_VISION_UART_H
#define ROBOT_VISION_UART_H

#include "protocol/vision_protocol.h"

#include "main.h"
#include <stdbool.h>
#include <stdint.h>

typedef struct
{
    uint32_t rx_bytes;
    uint32_t rx_overflow_count;
    uint32_t rx_error_count;
    uint32_t tx_frames;
    uint32_t tx_error_count;
    uint32_t task_stack_free_bytes;
    bool receiving;
} vision_uart_status_t;

/* FreeRTOS vision_task 入口：初始化 UART5 并循环排空环形缓冲执行帧解析。 */
void vision_uart_task_run(void);

/* 经 UART5 向 MaixCAM 下发配置帧（MSG_SET_CONFIG）。 */
bool vision_uart_send_config(const vision_set_config_t *cfg, bool need_ack);

void vision_uart_get_status(vision_uart_status_t *status);
bool vision_uart_rx_callback(UART_HandleTypeDef *uart);
bool vision_uart_error_callback(UART_HandleTypeDef *uart);
void vision_uart_irq(void);

#endif
