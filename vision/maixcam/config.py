#!/usr/bin/env python3
"""MaixCAM Pro 视觉部署单点配置文件。

修改串口接口或波特率时，仅需调整本文件顶部常量，无需改动推理与协议逻辑。
"""

from protocol import ALL_CLASSES_MASK, MAX_TARGETS, MODEL_VER_STAGE8_YOLO11N, POSE_UNKNOWN

# ---------------- 模型配置 ----------------
# 请将修正后的 stage8_yolo11n_640.mud 与 stage8_yolo11n_640.cvimodel 放在同一目录。
MODEL_PATH = "/root/models/gc/stage8_yolo11n_640.mud"
MODEL_VERSION = MODEL_VER_STAGE8_YOLO11N

# ---------------- 串口硬件配置 ----------------
# 支持两套板载串口预设：
# - "uart1"（推荐默认）：排针 A19(TX) / A18(RX) -> /dev/ttyS1，避开系统启动日志与 A16 启动脚限制；
# - "uart0"（适配官方 Type-C 串口转接小板）：A16(TX) / A17(RX) -> /dev/ttyS0，
#   注意开机瞬间不可将 A16 拉低，STM32 底板 CN4 的 PB12(RX) 已配置内部上拉且二进制帧头会自动滤除开机日志。
UART_PROFILES = {
    "uart1": {
        "device": "/dev/ttyS1",
        "tx_pin": "A19",
        "tx_func": "UART1_TX",
        "rx_pin": "A18",
        "rx_func": "UART1_RX",
    },
    "uart0": {
        "device": "/dev/ttyS0",
        "tx_pin": "A16",
        "tx_func": "UART0_TX",
        "rx_pin": "A17",
        "rx_func": "UART0_RX",
    },
}

UART_PROFILE = "uart1"

# 波特率须与 STM32 App/config/vision_config.h 中 VISION_UART_BAUDRATE 一致。
# 当前实机联调默认 115200 bps；如需更高帧率满载带宽，两端可同步提速至 460800。
UART_BAUDRATE = 115200

# ---------------- 相机与推理配置 ----------------
FRAME_WIDTH = 640
FRAME_HEIGHT = 480
FRAME_FPS = 30
CAMERA_SKIP_FRAMES = 10

DEFAULT_CONF_TH = 0.35
DEFAULT_IOU_TH = 0.45
DEFAULT_MAX_TARGETS = MAX_TARGETS  # 24
DEFAULT_POSE_ID = POSE_UNKNOWN
DEFAULT_CLASS_MASK = ALL_CLASSES_MASK  # 0x7F，全部 7 类开启
DEFAULT_HUD_ENABLED = True

# ---------------- 周期与交互配置 ----------------
HELLO_INTERVAL_MS = 2000
FAULT_REPORT_INTERVAL_MS = 200
EXIT_LONG_PRESS_MS = 3000

# 与 capture_burst.py 一致：MaixCAM Pro 的 USER 键可能映射为 431 或 KEY_OK。
USER_KEY_CODES = (431,)
