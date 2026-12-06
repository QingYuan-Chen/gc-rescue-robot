#!/usr/bin/env python3
"""MaixCAM Pro Stage 8 V2 YOLO11n 视觉推理与 STM32 串口推流主程序。

功能：
1. 加载 Stage 8 V2 七类 YOLO11n (.cvimodel / .mud) 在 640x480 原图上实时检测；
2. 每帧按 v1 二进制协议打包全部可见目标（上限 24 个，零目标帧亦持续发送）经 UART 发给 STM32；
3. 周期发送 MSG_HELLO 心跳，非阻塞接收 STM32 下发的 MSG_SET_CONFIG（姿态/类别掩码/置信度/HUD）并回 ACK；
4. 屏幕实时叠加 7 类彩色框、中心像素坐标与 FPS / 推理延迟 / 帧序号状态栏；
5. 长按板载 USER 键 3 秒（或从 MaixVision 停止）安全退出。
"""

import os
import sys

from maix import app, camera, display, err, image, key, nn, pinmap, time, uart

import config
from protocol import (
    ACK_INVALID_ARG,
    ACK_OK,
    ALL_CLASSES_MASK,
    CLASS_COUNT,
    CLASS_NAMES,
    FLAG_NEED_ACK,
    FLAG_NONE,
    FLAG_TRUNCATED,
    MAX_TARGETS,
    MSG_SET_CONFIG,
    OPT_FLAG_HUD_ENABLE,
    OPT_FLAG_HUD_UPDATE,
    PARSE_OK,
    POSE_CLOSEUP,
    POSE_SEARCH,
    POSE_UNKNOWN,
    STATUS_CAMERA_ERR,
    STATUS_INFER_ERR,
    STATUS_OK,
    AckPayload,
    DetectionPayload,
    HelloPayload,
    SetConfigPayload,
    StreamParser,
    Target,
    encode_ack,
    encode_detection,
    encode_hello,
)

# 7 类区分色（RGB），便于在板载屏幕上肉眼核对分类是否正确。
CLASS_COLORS = (
    image.Color.from_rgb(0, 220, 80),    # 0: green_cube
    image.Color.from_rgb(60, 150, 255),  # 1: blue_cube
    image.Color.from_rgb(255, 140, 0),   # 2: orange_cube
    image.Color.from_rgb(220, 220, 220), # 3: black_pyramid
    image.Color.from_rgb(255, 60, 60),   # 4: red_base
    image.Color.from_rgb(0, 220, 255),   # 5: blue_base
    image.Color.from_rgb(255, 220, 0),   # 6: base_divider
)

POSE_NAMES = {
    POSE_UNKNOWN: "UNK",
    POSE_SEARCH: "P0",
    POSE_CLOSEUP: "P1",
}


def _new_session_id() -> int:
    """生成 1..255 的非零会话号，用于让 STM32 识别 MaixCAM 重启。"""
    try:
        raw = os.urandom(1)[0]
    except Exception:
        raw = int(time.ticks_ms()) & 0xFF
    return (raw % 255) + 1


def _clamp_int(val: int, lo: int, hi: int) -> int:
    if val < lo:
        return lo
    if val > hi:
        return hi
    return val


class VisionNode:
    """MaixCAM Pro 视觉推理与串口通信节点。"""

    def __init__(self) -> None:
        self._session_id = _new_session_id()
        self._tx_seq = 0
        self._start_ms = time.ticks_ms()
        self._last_hello_ms = 0
        self._exit_requested = False

        # 运行时可由 STM32 MSG_SET_CONFIG 动态更新的参数。
        self._pose_id = config.DEFAULT_POSE_ID
        self._class_mask = config.DEFAULT_CLASS_MASK
        self._conf_th = config.DEFAULT_CONF_TH
        self._iou_th = config.DEFAULT_IOU_TH
        self._hud_enabled = config.DEFAULT_HUD_ENABLED

        self._rx_parser = StreamParser()
        self._serial = self._init_uart()
        self._disp = display.Display()
        self._key = self._init_key()

        self._detector = None
        self._cam = None
        self._fault_status = STATUS_OK
        self._init_vision_pipeline()

        self._fps = 0.0
        self._fps_frames = 0
        self._fps_t0_ms = time.ticks_ms()

    def _init_uart(self):
        profile = config.UART_PROFILES[config.UART_PROFILE]
        err.check_raise(
            pinmap.set_pin_function(profile["tx_pin"], profile["tx_func"]),
            f"设置 {profile['tx_pin']} -> {profile['tx_func']} 失败",
        )
        err.check_raise(
            pinmap.set_pin_function(profile["rx_pin"], profile["rx_func"]),
            f"设置 {profile['rx_pin']} -> {profile['rx_func']} 失败",
        )
        serial = uart.UART(profile["device"], config.UART_BAUDRATE)
        print(
            f"[串口] 已打开 {config.UART_PROFILE} ({profile['device']} "
            f"TX={profile['tx_pin']} RX={profile['rx_pin']}) @ {config.UART_BAUDRATE} 8N1，"
            f"session_id={self._session_id}"
        )
        return serial

    def _init_key(self):
        trigger_codes = set(config.USER_KEY_CODES)
        trigger_codes.add(key.Keys.KEY_OK)

        def on_key(key_id, state) -> None:
            if state == key.State.KEY_LONG_PRESSED and key_id in trigger_codes:
                print(f"[按键] 长按 {config.EXIT_LONG_PRESS_MS} ms，准备退出")
                self._exit_requested = True

        return key.Key(on_key, long_press_time=config.EXIT_LONG_PRESS_MS)

    def _init_vision_pipeline(self) -> None:
        if not os.path.exists(config.MODEL_PATH):
            print(f"[错误] 找不到模型文件: {config.MODEL_PATH}")
            self._fault_status = STATUS_INFER_ERR
            return
        try:
            self._detector = nn.YOLO11(model=config.MODEL_PATH)
            print(
                f"[模型] 已加载 {config.MODEL_PATH} "
                f"(input={self._detector.input_width()}x{self._detector.input_height()})"
            )
        except Exception as exc:
            print(f"[错误] 加载 YOLO11 模型失败: {exc}")
            self._fault_status = STATUS_INFER_ERR
            return

        try:
            self._cam = camera.Camera(
                config.FRAME_WIDTH,
                config.FRAME_HEIGHT,
                image.Format.FMT_RGB888,
                fps=config.FRAME_FPS,
            )
            self._cam.skip_frames(config.CAMERA_SKIP_FRAMES)
            print(
                f"[相机] 已打开 {config.FRAME_WIDTH}x{config.FRAME_HEIGHT} RGB888 @ {config.FRAME_FPS}fps"
            )
        except Exception as exc:
            print(f"[错误] 打开相机失败: {exc}")
            self._fault_status = STATUS_CAMERA_ERR

    def _next_seq(self) -> int:
        seq = self._tx_seq
        self._tx_seq = (self._tx_seq + 1) & 0xFFFF
        return seq

    def _send_hello(self, now_ms: int) -> None:
        uptime_ms = (now_ms - self._start_ms) & 0xFFFFFFFF
        pkt = encode_hello(
            session_id=self._session_id,
            seq=self._next_seq(),
            hello=HelloPayload(
                model_ver=config.MODEL_VERSION,
                num_classes=CLASS_COUNT,
                max_targets=MAX_TARGETS,
                img_w=config.FRAME_WIDTH,
                img_h=config.FRAME_HEIGHT,
                uptime_ms=uptime_ms,
            ),
        )
        self._serial.write(pkt)
        self._last_hello_ms = now_ms

    def _poll_uart_rx(self) -> None:
        """非阻塞读取 STM32 下发的控制帧（MSG_SET_CONFIG）。"""
        data = self._serial.read()
        if not data:
            return
        frames, _errors = self._rx_parser.feed_bytes(data)
        for frame in frames:
            if frame.msg_type == MSG_SET_CONFIG and isinstance(frame.payload, SetConfigPayload):
                result = self._apply_config(frame.payload)
                if frame.flags & FLAG_NEED_ACK:
                    ack_pkt = encode_ack(
                        session_id=self._session_id,
                        seq=self._next_seq(),
                        ack=AckPayload(
                            acked_seq=frame.seq,
                            acked_type=frame.msg_type,
                            result_code=result,
                        ),
                    )
                    self._serial.write(ack_pkt)

    def _apply_config(self, cfg: SetConfigPayload) -> int:
        if cfg.pose_id > POSE_CLOSEUP or cfg.class_mask > ALL_CLASSES_MASK or cfg.conf_permille > 999:
            return ACK_INVALID_ARG
        if cfg.pose_id != 0:
            self._pose_id = cfg.pose_id
        if cfg.class_mask != 0:
            self._class_mask = cfg.class_mask
        if cfg.conf_permille != 0:
            self._conf_th = cfg.conf_permille / 1000.0
        if cfg.opt_flags & OPT_FLAG_HUD_UPDATE:
            self._hud_enabled = bool(cfg.opt_flags & OPT_FLAG_HUD_ENABLE)
        print(
            f"[配置] 已更新 pose={POSE_NAMES.get(self._pose_id, '?')} "
            f"mask=0x{self._class_mask:02X} conf={self._conf_th:.2f} hud={int(self._hud_enabled)}"
        )
        return ACK_OK

    def _collect_targets(self, objs, img_w: int, img_h: int) -> tuple:
        """过滤、坐标钳位并按置信度降序截断至 MAX_TARGETS (24)。"""
        candidates = []
        for obj in objs:
            cls_id = int(obj.class_id)
            if cls_id < 0 or cls_id >= CLASS_COUNT:
                continue
            if (self._class_mask & (1 << cls_id)) == 0:
                continue
            score = _clamp_int(int(round(float(obj.score) * 1000.0)), 0, 1000)

            # 统一将检测框钳位到原图边界内，确保满足 STM32 语义校验。
            x1 = _clamp_int(int(round(obj.x)), 0, img_w - 1)
            y1 = _clamp_int(int(round(obj.y)), 0, img_h - 1)
            x2 = _clamp_int(int(round(obj.x + obj.w)), x1 + 1, img_w)
            y2 = _clamp_int(int(round(obj.y + obj.h)), y1 + 1, img_h)
            w = _clamp_int(x2 - x1, 1, img_w)
            h = _clamp_int(y2 - y1, 1, img_h)
            cx = _clamp_int(x1 + w // 2, 0, img_w - 1)
            cy = _clamp_int(y1 + h // 2, 0, img_h - 1)

            candidates.append(
                Target(
                    class_id=cls_id,
                    cx=cx,
                    cy=cy,
                    w=w,
                    h=h,
                    score_permille=score,
                    track_id=0,
                )
            )

        candidates.sort(key=lambda t: t.score_permille, reverse=True)
        truncated = len(candidates) > config.DEFAULT_MAX_TARGETS
        if truncated:
            candidates = candidates[: config.DEFAULT_MAX_TARGETS]
        return candidates, truncated

    def _draw_hud(self, img, targets, age_ms: int, seq: int, truncated: bool) -> None:
        for tgt in targets:
            color = CLASS_COLORS[tgt.class_id % len(CLASS_COLORS)]
            x1 = max(0, tgt.cx - tgt.w // 2)
            y1 = max(0, tgt.cy - tgt.h // 2)
            img.draw_rect(x1, y1, tgt.w, tgt.h, color=color, thickness=2)
            img.draw_rect(max(0, tgt.cx - 2), max(0, tgt.cy - 2), 5, 5, color=color, thickness=-1)
            label = f"{CLASS_NAMES[tgt.class_id]} {tgt.score_permille / 1000.0:.2f}"
            img.draw_string(x1, max(0, y1 - 14), label, color=color, scale=1)
            img.draw_string(
                x1,
                min(img.height() - 12, y1 + 2),
                f"({tgt.cx},{tgt.cy})",
                color=image.Color.from_rgb(255, 255, 255),
                scale=1,
            )

        trunc_mark = "!" if truncated else ""
        bar = (
            f"Y11n-v2 {self._fps:4.1f}fps {age_ms}ms "
            f"N={len(targets)}{trunc_mark} #{seq} "
            f"{POSE_NAMES.get(self._pose_id, '?')} {config.UART_PROFILE}"
        )
        img.draw_rect(0, 0, img.width(), 18, color=image.Color.from_rgb(0, 0, 0), thickness=-1)
        img.draw_string(4, 2, bar, color=image.Color.from_rgb(0, 255, 0), scale=1)
        self._disp.show(img)

    def _update_fps(self, now_ms: int) -> None:
        self._fps_frames += 1
        elapsed = (now_ms - self._fps_t0_ms) & 0xFFFFFFFF
        if elapsed >= 500:
            self._fps = self._fps_frames * 1000.0 / elapsed
            self._fps_frames = 0
            self._fps_t0_ms = now_ms

    def run(self) -> None:
        self._send_hello(time.ticks_ms())
        try:
            while not app.need_exit() and not self._exit_requested:
                now_ms = time.ticks_ms()
                self._poll_uart_rx()

                if ((now_ms - self._last_hello_ms) & 0xFFFFFFFF) >= config.HELLO_INTERVAL_MS:
                    self._send_hello(now_ms)

                # 初始化失败时持续上报明确故障码，让 STM32 立即区分设备故障与串口断流。
                if self._fault_status != STATUS_OK or self._cam is None or self._detector is None:
                    pkt = encode_detection(
                        session_id=self._session_id,
                        seq=self._next_seq(),
                        det=DetectionPayload(
                            capture_ms=now_ms & 0xFFFFFFFF,
                            age_ms=0,
                            img_w=config.FRAME_WIDTH,
                            img_h=config.FRAME_HEIGHT,
                            model_ver=config.MODEL_VERSION,
                            pose_id=self._pose_id,
                            status=self._fault_status,
                            targets=[],
                        ),
                    )
                    self._serial.write(pkt)
                    time.sleep_ms(config.FAULT_REPORT_INTERVAL_MS)
                    continue

                # 在阻塞等待 cam.read() 返回后再采样 capture_ms，避免把帧间 VSYNC 阻塞时间误计入 age_ms。
                img = self._cam.read()
                capture_ms = time.ticks_ms()
                if img is None:
                    pkt = encode_detection(
                        session_id=self._session_id,
                        seq=self._next_seq(),
                        det=DetectionPayload(
                            capture_ms=capture_ms & 0xFFFFFFFF,
                            age_ms=0,
                            img_w=config.FRAME_WIDTH,
                            img_h=config.FRAME_HEIGHT,
                            model_ver=config.MODEL_VERSION,
                            pose_id=self._pose_id,
                            status=STATUS_CAMERA_ERR,
                            targets=[],
                        ),
                    )
                    self._serial.write(pkt)
                    time.sleep_ms(50)
                    continue

                img_w = img.width()
                img_h = img.height()
                objs = self._detector.detect(img, conf_th=self._conf_th, iou_th=self._iou_th)
                targets, truncated = self._collect_targets(objs, img_w, img_h)

                tx_ms = time.ticks_ms()
                age_ms = min(0xFFFF, (tx_ms - capture_ms) & 0xFFFFFFFF)
                seq = self._next_seq()
                flags = FLAG_TRUNCATED if truncated else FLAG_NONE
                pkt = encode_detection(
                    session_id=self._session_id,
                    seq=seq,
                    det=DetectionPayload(
                        capture_ms=capture_ms & 0xFFFFFFFF,
                        age_ms=age_ms,
                        img_w=img_w,
                        img_h=img_h,
                        model_ver=config.MODEL_VERSION,
                        pose_id=self._pose_id,
                        status=STATUS_OK,
                        targets=targets,
                    ),
                    flags=flags,
                )
                self._serial.write(pkt)

                self._update_fps(tx_ms)
                if self._hud_enabled:
                    self._draw_hud(img, targets, age_ms, seq, truncated)
        finally:
            try:
                self._key.close()
            except Exception:
                pass
            print(f"[退出] VisionNode 已停止，累计发送帧数={self._tx_seq}")


def main() -> None:
    try:
        VisionNode().run()
    except KeyboardInterrupt:
        print("[退出] 收到中断，程序结束")
    except Exception as exc:
        print(f"[致命错误] {exc}", file=sys.stderr)
        raise


if __name__ == "__main__":
    main()
