#ifndef ROBOT_VISION_CONFIG_H
#define ROBOT_VISION_CONFIG_H

/* 视觉串口外设与通信参数（底板 CN4 / UART5：PB13 TX、PB12 RX，AF14）。
 * 当前实机联调使用 115200 bps；如提速至 460800U，需同步修改 MaixCAM config.py。 */
#define VISION_UART_BAUDRATE 115200U
#define VISION_UART_RX_RING_SIZE 1024U
#define VISION_UART_TX_TIMEOUT_MS 50U
#define VISION_UART_IRQ_PRIORITY 7U

/* 观测时效与链路超时门限（单位：ms）。 */
#define VISION_FRAME_TIMEOUT_MS 500U
#define VISION_OBS_MAX_AGE_MS 300U

/* 满载 24 目标帧（316 B）线上传输延迟保守上界估算（单位：ms）。 */
#if VISION_UART_BAUDRATE >= 460800U
#define VISION_UART_WIRE_DELAY_MS 7U
#elif VISION_UART_BAUDRATE >= 230400U
#define VISION_UART_WIRE_DELAY_MS 14U
#else
#define VISION_UART_WIRE_DELAY_MS 28U
#endif

/* STM32 侧主动发送配置帧时使用的固定会话 ID（与 MaixCAM 随机非零会话号独立）。 */
#define VISION_STM32_SESSION_ID 0x80U

#endif
