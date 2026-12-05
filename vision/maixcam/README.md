# MaixCAM Pro 视觉部署程序

本目录包含 **Stage 8 V2 `YOLO11n` 七类视觉推理推流程序**与**数据集连拍采集程序**。通信协议完整定义见 [MaixCAM与STM32串口通信协议](../../docs/MaixCAM与STM32串口通信协议.md)。

## 1. Stage 8 V2 `YOLO11n` 视觉推流程序（`main.py`）

### 文件组成
- `main.py`：加载 `stage8_yolo11n_640.mud` 在 `640×480` 原图实时推理，按 v1 二进制协议逐帧向 STM32 发送目标类别、置信度与像素坐标 `(cx, cy, w, h)`（单帧上限 `24` 个目标，零目标帧持续发送，`model_ver=8`），支持屏幕 HUD 实时显示与长按 USER 键 3 秒退出。
- `protocol.py`：纯标准库二进制帧编解码与 CRC-16/CCITT-FALSE 流式解析器（与 STM32 端 `App/protocol/vision_protocol.c` 比特级一致）。
- `config.py`：单点配置（模型路径、串口预设 `uart1`/`uart0`、波特率、置信度与目标上限）。

### 模型与代码拷贝路径
在 MaixCAM Pro 上准备以下文件（可通过 MaixVision、SCP 或 TF 卡拷贝）：

```text
/root/models/gc/
  stage8_yolo11n_640.mud
  stage8_yolo11n_640.cvimodel

/root/gc_vision/
  main.py
  protocol.py
  config.py
```

在设备终端运行：

```bash
python /root/gc_vision/main.py
```

### 硬件接线（MaixCAM Pro ↔ STM32 底板 `CN4 / UART5`）

> STM32 核心板 Type-C 口的 `PA11` 已被底板占作右轮电机 `M1_IN2` PWM，且无 USB 转串口芯片，**严禁将核心板 Type-C 直连摄像头**。

| 连接方案 | MaixCAM Pro 端 | STM32 底板 `CN4 (UART5)` | `config.py` 配置 |
| :--- | :--- | :--- | :--- |
| **推荐：排针 `UART1`** | `A19 (UART1_TX)` →<br>`A18 (UART1_RX)` ←<br>`GND` ↔ | `CN4.3 (PB12 / UART5_RX)`<br>`CN4.2 (PB13 / UART5_TX)`<br>`CN4.4 (GND)` | `UART_PROFILE = "uart1"`（默认） |
| **备选：Type-C 转接板 `UART0`** | 转接板 `TX (A16)` →<br>转接板 `RX (A17)` ←<br>`GND` ↔ | `CN4.3 (PB12 / UART5_RX)`<br>`CN4.2 (PB13 / UART5_TX)`<br>`CN4.4 (GND)` | `UART_PROFILE = "uart0"` |

- 当前实机联调波特率为 **`115200 bps`（8N1）**，须与 STM32 `firmware/stm32/App/config/vision_config.h` 中的 `VISION_UART_BAUDRATE` 一致（如需提速至 `460800`，两端各改 1 处常量即可）。
- 使用 `UART0` 时，开机瞬间切勿将 `A16` 拉低（STM32 `PB12` 已启用内部上拉，不会下拉 `A16`；二进制帧头 `0xAA 0x55` + CRC16 会自动滤除 Linux 开机打印日志）。
- 如舵机动作引起底板 `+5V` 瞬时跌落导致摄像头重启，请仅经 `CN4` 连接 `TX/RX/GND` 并给 MaixCAM Pro 独立 5V 供电。

### 与 STM32 联调确认
连上 STM32 `USART1` 调试串口（`PA9/PA10`，`P3`，`115200 8N1`）：
- 输入 `vision get`：查看链路状态（`TARGETS` / `EMPTY` / `TIMEOUT`）、观测年龄 `obs_age_ms` 与每个目标的类别、置信度及像素坐标 `(cx, cy, w, h)`。
- 输入 `vision stat`：查看收包、丢帧、CRC 错、重启次数与 `vision_task` 栈余量。
- 输入 `vision cfg 1 0x0F 400`：动态下发姿态 `P0`、仅上报前 4 类物料且置信度阈值 `0.40`，核对 MaixCAM 屏幕状态栏同步更新。

---

## 2. 数据集连拍采集程序（`capture_burst.py`）

用途：在 MaixCAM Pro 上采集数据集图片。短按板载 USER 键后，程序在 2 秒时间窗内连续拍摄 5 张照片并保存到 `/root/data/burst_capture/cap_YYYYmmdd_HHMMSS/`；长按 3 秒退出。
