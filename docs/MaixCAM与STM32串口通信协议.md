# MaixCAM Pro 与 STM32H750 串口通信协议（v1）

日期：2026-11-29。适用工程：`gc-rescue-robot`（STM32H750VBT6 + MaixCAM Pro SG2002，Stage 6 `YOLO11n` 七类检测模型）。

对应双端实现：
- MaixCAM Pro 端：`vision/maixcam/protocol.py`、`vision/maixcam/config.py`、`vision/maixcam/main.py`
- STM32 端：`firmware/stm32/App/config/vision_config.h`、`App/protocol/vision_protocol.{h,c}`、`App/perception/vision_obs.{h,c}`、`App/bsp/vision_uart.{h,c}`、`App/debug/vision_commands.{h,c}`

---

## 1. 硬件接线与物理层参数

### 1.1 串口选型与接线（底板 `CN4 / UART5`）

> 经核对 WeAct STM32H750 核心板原理图与机器人底板原理图，核心板 Type-C 口无 USB 转串口芯片、`SBU` 悬空且 `USB_DN = PA11` 已被底板占作右轮电机 `M1_IN2`（`TIM1_CH4` PWM），**禁止使用核心板 Type-C 通信**。视觉串口固定使用底板空闲 4P 串口座 **`CN4 / UART5`**。

| 端点 | 推荐方案：MaixCAM 排针 `UART1` | 备选方案：MaixCAM Type-C 串口转接小板 `UART0` | STM32 底板 `CN4 (UART5)` |
| :--- | :--- | :--- | :--- |
| 发送 | `A19 (UART1_TX)` | 转接小板 `TX (A16)` | `CN4.3 (PB12 / UART5_RX，内部上拉)` |
| 接收 | `A18 (UART1_RX)` | 转接小板 `RX (A17)` | `CN4.2 (PB13 / UART5_TX)` |
| 共地 | `GND` | `GND` | `CN4.4 (GND)` |
| 软件配置 | `config.py`: `UART_PROFILE = "uart1"` | `config.py`: `UART_PROFILE = "uart0"` | `App/config/vision_config.h` |

- **默认波特率**：`115200 bps`，`8N1`（无校验，无硬件流控，已实机打通）；如需更高满载带宽，两端同步将 `UART_BAUDRATE` / `VISION_UART_BAUDRATE` 提速至 `460800` 即可。
- **字节序**：所有多字节整型统一采用 **小端序（Little-Endian）**。
- **带宽与传输耗时**（按 `25 FPS` 测算）：
  - `460800 bps`：0 目标 `0.61 ms`、5 目标 `1.91 ms`、24 目标满载 `6.86 ms`（总线占比 `17.1%`）；
  - `115200 bps`：0 目标 `2.43 ms`、5 目标 `7.64 ms`、24 目标满载 `27.43 ms`（总线占比 `68.6%`）。

---

## 2. 通用帧封装格式（10B 头 + `N` B 载荷 + 2B CRC16）

| 偏移 | 字段名 | 类型 | 长度 | 说明 |
| :---: | :--- | :--- | :---: | :--- |
| `0` | `magic0` | `uint8_t` | 1 | 固定 `0xAA`（与旧协议 `0x55 0xAA` 反向，防止误同步） |
| `1` | `magic1` | `uint8_t` | 1 | 固定 `0x55` |
| `2` | `version` | `uint8_t` | 1 | 协议主版本号，固定 `0x01` |
| `3` | `msg_type` | `uint8_t` | 1 | `0x01`=HELLO、`0x02`=DETECTION、`0x10`=SET_CONFIG、`0x11`=ACK |
| `4` | `flags` | `uint8_t` | 1 | bit0：`NEED_ACK (0x01)`；bit1：`TRUNCATED (0x02)` 目标超 24 截断；其余置 0 |
| `5` | `session_id` | `uint8_t` | 1 | 会话 ID（MaixCAM 每次上电随机生成 `1..255`；STM32 下发固定 `0x80`） |
| `6..7` | `seq` | `uint16_t` | 2 | 递增帧序号（`0..65535` 回绕） |
| `8..9` | `payload_len` | `uint16_t` | 2 | 载荷字节数 `N`（协议硬上限 `320` B，整帧最大 `332` B） |
| `10 .. 10+N-1` | `payload` | `uint8_t[N]` | `N` | 消息载荷 |
| `10+N .. 11+N` | `crc16` | `uint16_t` | 2 | **CRC-16/CCITT-FALSE**（`poly=0x1021, init=0xFFFF, refin=false, refout=false, xorout=0x0000`，`"123456789" -> 0x29B1`），覆盖偏移 `2` 至 `10+N-1` |

---

## 3. 消息载荷定义

### 3.1 `MSG_HELLO`（`0x01`，12 字节，MaixCAM → STM32）

上电立即发送，随后每 `2000 ms` 周期发送。

| 偏移 | 字段 | 类型 | 说明 |
| :---: | :--- | :--- | :--- |
| `0` | `model_ver` | `uint8_t` | `6`（Stage 6 YOLO11n） |
| `1` | `num_classes` | `uint8_t` | `7` |
| `2` | `max_targets` | `uint8_t` | `24` |
| `3` | `calib_ver` | `uint8_t` | `0`（P3 仅像素坐标；后续米制标定后递增） |
| `4..5` | `img_w` | `uint16_t` | `640` |
| `6..7` | `img_h` | `uint16_t` | `480` |
| `8..11` | `uptime_ms` | `uint32_t` | MaixCAM 运行时长（ms） |

### 3.2 `MSG_DETECTION`（`0x02`，`16 + 12 × K` 字节，MaixCAM → STM32）

每完成一次推理必须发送一帧（**零目标帧同样持续发送**）；当检测目标超过 `24` 个时，按置信度降序取前 `24` 个并在帧头置位 `FLAG_TRUNCATED (0x02)`。

**16 字节固定头：**

| 偏移 | 字段 | 类型 | 说明 |
| :---: | :--- | :--- | :--- |
| `0..3` | `capture_ms` | `uint32_t` | MaixCAM 采图单调时间戳（ms） |
| `4..5` | `age_ms` | `uint16_t` | 发送相对采图延迟（`tx_ms - capture_ms`，含推理与后处理，单位 ms） |
| `6..7` | `img_w` | `uint16_t` | 坐标参考宽度（`640`） |
| `8..9` | `img_h` | `uint16_t` | 坐标参考高度（`480`） |
| `10` | `model_ver` | `uint8_t` | 模型版本（`6`） |
| `11` | `pose_id` | `uint8_t` | `0`=未知、`1`=P0 搜集物料 (`1300μs`)、`2`=P1 俯瞰夹取 (`1000μs`) |
| `12` | `status` | `uint8_t` | `0`=OK、`1`=CAMERA_ERR、`2`=INFER_ERR、`3`=NOT_READY |
| `13` | `target_count` | `uint8_t` | 目标数量 `K`（`0..24`） |
| `14..15` | `reserved` | `uint16_t` | 保留置 `0` |

**每个目标 12 字节（偏移 `16 + 12*i`）：**

| 项内偏移 | 字段 | 类型 | 合法范围与含义 |
| :---: | :--- | :--- | :--- |
| `0` | `class_id` | `uint8_t` | `0..6`（见第 4 节冻结类别表） |
| `1` | `track_id` | `uint8_t` | `0`=未启用跟踪；`1..255`=关联 ID（预留） |
| `2..3` | `score_permille` | `uint16_t` | `0..1000`（置信度千分比） |
| `4..5` | `cx` | `uint16_t` | `0 .. img_w - 1`（目标框中心像素 X，向右为正） |
| `6..7` | `cy` | `uint16_t` | `0 .. img_h - 1`（目标框中心像素 Y，向下为正） |
| `8..9` | `w` | `uint16_t` | `1 .. img_w`（目标框像素宽度） |
| `10..11` | `h` | `uint16_t` | `1 .. img_h`（目标框像素高度） |

### 3.3 `MSG_SET_CONFIG`（`0x10`，8 字节，STM32 → MaixCAM）与 `MSG_ACK`（`0x11`，4 字节）

- **`MSG_SET_CONFIG`**：`pose_id (u8, 0=不改/1=P0/2=P1)`、`class_mask (u8, 0=不改/0x01..0x7F)`、`conf_permille (u16, 0=不改/1..999)`、`opt_flags (u8, bit0=更新HUD标志, bit1=HUD使能)`、`reserved[3] (0)`。
- **`MSG_ACK`**：`acked_seq (u16)`、`acked_type (u8)`、`result_code (u8: 0=OK, 1=INVALID_ARG)`。

---

## 4. 冻结 7 类 ID 映射表

与 `stage6_yolo11n_640.mud` 中 `labels` 完全一致：

| `class_id` | 标签名 | 含义 | `class_mask` 掩码 |
| :---: | :--- | :--- | :---: |
| `0` | `green_cube` | 绿色立方体 | `0x01` |
| `1` | `blue_cube` | 蓝色立方体 | `0x02` |
| `2` | `orange_cube` | 橙色立方体 | `0x04` |
| `3` | `black_pyramid` | 黑色三棱锥 | `0x08` |
| `4` | `red_base` | 红色基地 | `0x10` |
| `5` | `blue_base` | 蓝色基地 | `0x20` |
| `6` | `base_divider` | 基地黑色隔板 | `0x40` |

---

## 5. 时效计算与 Golden Hex 测试向量

- **观测总年龄估算**：`obs_age_ms = frame.age_ms + VISION_UART_WIRE_DELAY_MS + (now_ms - rx_ms)`（`460800 bps` 时线上延迟保守取 `7 ms`，`115200 bps` 取 `28 ms`）。
- **链路状态门限**：`rx_elapsed_ms > 500 ms` 判为 `TIMEOUT`；`obs_age_ms <= 300 ms` 且 `status == OK` 判为 `fresh = true`。
- **Golden 向量 A（单目标 `MSG_DETECTION`，40 字节，CRC16 = `0xA800`）**：
  `AA 55 01 02 00 42 01 00 1C 00 10 27 00 00 20 00 80 02 E0 01 06 01 00 01 00 00 00 00 B1 03 40 01 04 01 40 00 3A 00 00 A8`
- **Golden 向量 B（零目标 `MSG_DETECTION`，28 字节，CRC16 = `0x5632`）**：
  `AA 55 01 02 00 42 02 00 10 00 38 27 00 00 1C 00 80 02 E0 01 06 01 00 00 00 00 32 56`
