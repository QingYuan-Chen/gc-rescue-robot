#ifndef ROBOT_IMU_H
#define ROBOT_IMU_H

#include "main.h"
#include <stdbool.h>
#include <stdint.h>

typedef struct
{
    int16_t accel[3];
    int16_t gyro[3];
    int16_t angle[3];
    uint32_t accel_ms, gyro_ms, angle_ms;
    uint32_t accel_frames, gyro_frames, angle_frames;
    uint32_t checksum_errors, uart_errors;
    bool receiving;
} imu_status_t;

bool imu_start(void);
/* 若初始化未完成或串口中断接收停止，按节流周期自动尝试恢复。 */
void imu_poll_recover(uint32_t now_ms);
/* 通过 USART3 发送维特智能寄存器命令，设置并保存输出频率。 */
bool imu_set_output_rate(uint16_t hz);
void imu_get_status(imu_status_t *status);
bool imu_uart_rx_callback(UART_HandleTypeDef *uart);
bool imu_uart_error_callback(UART_HandleTypeDef *uart);
void imu_uart_irq(void);

#endif
