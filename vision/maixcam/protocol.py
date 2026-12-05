#!/usr/bin/env python3
"""MaixCAM Pro 与 STM32H750 二进制串口通信协议（v1，纯标准库实现）。

本模块同时用于：
1. MaixCAM Pro (MaixPy) 端推理结果打包发送与配置帧解析；
2. PC 端跨语言一致性单元测试与串口模拟发帧工具。

帧格式（全部多字节字段小端序 Little-Endian）：
  [0]      magic0       = 0xAA
  [1]      magic1       = 0x55
  [2]      version      = 0x01
  [3]      msg_type     = 0x01(HELLO) / 0x02(DETECTION) / 0x10(SET_CONFIG) / 0x11(ACK)
  [4]      flags        = bit0:NEED_ACK, bit1:TRUNCATED
  [5]      session_id   = 1..255（启动随机非零，用于识别重启）
  [6..7]   seq          = uint16 递增帧序号
  [8..9]   payload_len  = uint16 载荷字节数（0..320）
  [10..]   payload      = 载荷字节
  [尾2B]   crc16        = uint16 CRC-16/CCITT-FALSE，覆盖偏移 2 至载荷末字节
"""

from dataclasses import dataclass, field
import struct
from typing import List, Optional, Tuple

MAGIC0 = 0xAA
MAGIC1 = 0x55
MAGIC_BYTES = bytes((MAGIC0, MAGIC1))

PROTO_VERSION = 1
HEADER_SIZE = 10
CRC_SIZE = 2

MAX_TARGETS = 24
DETECTION_HEADER_SIZE = 16
TARGET_ENTRY_SIZE = 12
MAX_PAYLOAD_LEN = 320
MAX_WIRE_FRAME = HEADER_SIZE + MAX_PAYLOAD_LEN + CRC_SIZE

MSG_HELLO = 0x01
MSG_DETECTION = 0x02
MSG_SET_CONFIG = 0x10
MSG_ACK = 0x11
VALID_MSG_TYPES = (MSG_HELLO, MSG_DETECTION, MSG_SET_CONFIG, MSG_ACK)

HELLO_PAYLOAD_SIZE = 12
SET_CONFIG_PAYLOAD_SIZE = 8
ACK_PAYLOAD_SIZE = 4

FLAG_NONE = 0x00
FLAG_NEED_ACK = 0x01
FLAG_TRUNCATED = 0x02

POSE_UNKNOWN = 0
POSE_SEARCH = 1
POSE_CLOSEUP = 2

STATUS_OK = 0
STATUS_CAMERA_ERR = 1
STATUS_INFER_ERR = 2
STATUS_NOT_READY = 3

MODEL_VER_STAGE6_YOLO11N = 6
MODEL_VER_STAGE8_YOLO11N = 8
CALIB_VER_NONE = 0

ACK_OK = 0
ACK_INVALID_ARG = 1

OPT_FLAG_HUD_UPDATE = 0x01
OPT_FLAG_HUD_ENABLE = 0x02

# 与 stage8_yolo11n_640.mud / stage6_yolo11n_640.mud 中 labels 顺序严格一致，冻结不可随意重排。
CLASS_NAMES = (
    "green_cube",
    "blue_cube",
    "orange_cube",
    "black_pyramid",
    "red_base",
    "blue_base",
    "base_divider",
)
CLASS_COUNT = len(CLASS_NAMES)
ALL_CLASSES_MASK = (1 << CLASS_COUNT) - 1  # 0x7F

PARSE_NONE = 0
PARSE_OK = 1
PARSE_ERR_VERSION = 2
PARSE_ERR_MSG_TYPE = 3
PARSE_ERR_LENGTH = 4
PARSE_ERR_CRC = 5
PARSE_ERR_SEMANTIC = 6

_HEADER_BODY_FMT = "<BBBBHH"
_HELLO_FMT = "<BBBBHHI"
_DET_HDR_FMT = "<IHHHBBBBH"
_TARGET_FMT = "<BBHHHHH"
_SET_CFG_FMT = "<BBHBBBB"
_ACK_FMT = "<HBB"


def crc16_ccitt(data: bytes) -> int:
    """计算 CRC-16/CCITT-FALSE（poly=0x1021, init=0xFFFF, 无反转, 无异或）。"""
    crc = 0xFFFF
    for byte in data:
        crc ^= byte << 8
        for _ in range(8):
            if crc & 0x8000:
                crc = ((crc << 1) ^ 0x1021) & 0xFFFF
            else:
                crc = (crc << 1) & 0xFFFF
    return crc


@dataclass
class Target:
    """单个视觉目标（原图 640x480 像素坐标系）。"""

    class_id: int
    cx: int
    cy: int
    w: int
    h: int
    score_permille: int
    track_id: int = 0


@dataclass
class HelloPayload:
    """MSG_HELLO (0x01) 载荷。"""

    model_ver: int = MODEL_VER_STAGE6_YOLO11N
    num_classes: int = CLASS_COUNT
    max_targets: int = MAX_TARGETS
    calib_ver: int = CALIB_VER_NONE
    img_w: int = 640
    img_h: int = 480
    uptime_ms: int = 0


@dataclass
class DetectionPayload:
    """MSG_DETECTION (0x02) 载荷。"""

    capture_ms: int
    age_ms: int
    img_w: int
    img_h: int
    model_ver: int = MODEL_VER_STAGE6_YOLO11N
    pose_id: int = POSE_UNKNOWN
    status: int = STATUS_OK
    reserved: int = 0
    targets: List[Target] = field(default_factory=list)


@dataclass
class SetConfigPayload:
    """MSG_SET_CONFIG (0x10) 载荷。"""

    pose_id: int = 0
    class_mask: int = 0
    conf_permille: int = 0
    opt_flags: int = 0


@dataclass
class AckPayload:
    """MSG_ACK (0x11) 载荷。"""

    acked_seq: int
    acked_type: int
    result_code: int = ACK_OK


@dataclass
class Frame:
    """已通过帧头、CRC16 与语义校验的完整协议帧。"""

    version: int
    msg_type: int
    flags: int
    session_id: int
    seq: int
    payload: object


def pack_frame(
    msg_type: int,
    session_id: int,
    seq: int,
    payload: bytes,
    flags: int = FLAG_NONE,
) -> bytes:
    """按 v1 协议封装通用帧并附加小端 CRC16。"""
    if msg_type not in VALID_MSG_TYPES:
        raise ValueError(f"非法消息类型: {msg_type:#x}")
    if not (0 <= session_id <= 0xFF):
        raise ValueError(f"session_id 越界: {session_id}")
    if len(payload) > MAX_PAYLOAD_LEN:
        raise ValueError(f"载荷超限: {len(payload)} > {MAX_PAYLOAD_LEN}")

    body = (
        struct.pack(
            _HEADER_BODY_FMT,
            PROTO_VERSION,
            msg_type,
            flags & 0xFF,
            session_id & 0xFF,
            seq & 0xFFFF,
            len(payload),
        )
        + payload
    )
    crc = crc16_ccitt(body)
    return MAGIC_BYTES + body + struct.pack("<H", crc)


def encode_hello(
    session_id: int,
    seq: int,
    hello: HelloPayload,
    flags: int = FLAG_NONE,
) -> bytes:
    """编码 MSG_HELLO 帧。"""
    payload = struct.pack(
        _HELLO_FMT,
        hello.model_ver & 0xFF,
        hello.num_classes & 0xFF,
        hello.max_targets & 0xFF,
        hello.calib_ver & 0xFF,
        hello.img_w & 0xFFFF,
        hello.img_h & 0xFFFF,
        hello.uptime_ms & 0xFFFFFFFF,
    )
    return pack_frame(MSG_HELLO, session_id, seq, payload, flags)


def encode_detection(
    session_id: int,
    seq: int,
    det: DetectionPayload,
    flags: int = FLAG_NONE,
) -> bytes:
    """编码 MSG_DETECTION 帧（允许 0..24 个目标）。"""
    if len(det.targets) > MAX_TARGETS:
        raise ValueError(f"目标数超限: {len(det.targets)} > {MAX_TARGETS}")
    if det.img_w <= 0 or det.img_h <= 0:
        raise ValueError(f"非法图像尺寸: {det.img_w}x{det.img_h}")

    parts = [
        struct.pack(
            _DET_HDR_FMT,
            det.capture_ms & 0xFFFFFFFF,
            min(max(det.age_ms, 0), 0xFFFF),
            det.img_w & 0xFFFF,
            det.img_h & 0xFFFF,
            det.model_ver & 0xFF,
            det.pose_id & 0xFF,
            det.status & 0xFF,
            len(det.targets) & 0xFF,
            det.reserved & 0xFFFF,
        )
    ]
    for tgt in det.targets:
        if not (0 <= tgt.class_id < CLASS_COUNT):
            raise ValueError(f"非法类别 ID: {tgt.class_id}")
        if not (0 <= tgt.score_permille <= 1000):
            raise ValueError(f"非法置信度千分比: {tgt.score_permille}")
        if not (0 <= tgt.cx < det.img_w and 0 <= tgt.cy < det.img_h):
            raise ValueError(f"中心像素越界: ({tgt.cx}, {tgt.cy}) / {det.img_w}x{det.img_h}")
        if not (1 <= tgt.w <= det.img_w and 1 <= tgt.h <= det.img_h):
            raise ValueError(f"宽高像素越界: ({tgt.w}, {tgt.h}) / {det.img_w}x{det.img_h}")
        parts.append(
            struct.pack(
                _TARGET_FMT,
                tgt.class_id & 0xFF,
                tgt.track_id & 0xFF,
                tgt.score_permille & 0xFFFF,
                tgt.cx & 0xFFFF,
                tgt.cy & 0xFFFF,
                tgt.w & 0xFFFF,
                tgt.h & 0xFFFF,
            )
        )
    return pack_frame(MSG_DETECTION, session_id, seq, b"".join(parts), flags)


def encode_set_config(
    session_id: int,
    seq: int,
    cfg: SetConfigPayload,
    flags: int = FLAG_NONE,
) -> bytes:
    """编码 MSG_SET_CONFIG 帧。"""
    payload = struct.pack(
        _SET_CFG_FMT,
        cfg.pose_id & 0xFF,
        cfg.class_mask & 0xFF,
        cfg.conf_permille & 0xFFFF,
        cfg.opt_flags & 0xFF,
        0,
        0,
        0,
    )
    return pack_frame(MSG_SET_CONFIG, session_id, seq, payload, flags)


def encode_ack(
    session_id: int,
    seq: int,
    ack: AckPayload,
    flags: int = FLAG_NONE,
) -> bytes:
    """编码 MSG_ACK 帧。"""
    payload = struct.pack(
        _ACK_FMT,
        ack.acked_seq & 0xFFFF,
        ack.acked_type & 0xFF,
        ack.result_code & 0xFF,
    )
    return pack_frame(MSG_ACK, session_id, seq, payload, flags)


def _decode_payload(msg_type: int, payload: bytes) -> Optional[object]:
    """按消息类型解析并做完整语义范围检查；失败返回 None。"""
    if msg_type == MSG_HELLO:
        if len(payload) != HELLO_PAYLOAD_SIZE:
            return None
        model_ver, num_classes, max_targets, calib_ver, img_w, img_h, uptime_ms = (
            struct.unpack(_HELLO_FMT, payload)
        )
        if img_w == 0 or img_h == 0 or num_classes == 0 or max_targets == 0:
            return None
        return HelloPayload(
            model_ver=model_ver,
            num_classes=num_classes,
            max_targets=max_targets,
            calib_ver=calib_ver,
            img_w=img_w,
            img_h=img_h,
            uptime_ms=uptime_ms,
        )

    if msg_type == MSG_DETECTION:
        if len(payload) < DETECTION_HEADER_SIZE:
            return None
        (
            capture_ms,
            age_ms,
            img_w,
            img_h,
            model_ver,
            pose_id,
            status,
            target_count,
            reserved,
        ) = struct.unpack_from(_DET_HDR_FMT, payload, 0)
        if img_w == 0 or img_h == 0 or target_count > MAX_TARGETS:
            return None
        expected_len = DETECTION_HEADER_SIZE + target_count * TARGET_ENTRY_SIZE
        if len(payload) != expected_len:
            return None
        targets: List[Target] = []
        offset = DETECTION_HEADER_SIZE
        for _ in range(target_count):
            class_id, track_id, score, cx, cy, w, h = struct.unpack_from(
                _TARGET_FMT, payload, offset
            )
            offset += TARGET_ENTRY_SIZE
            if class_id >= CLASS_COUNT or score > 1000:
                return None
            if cx >= img_w or cy >= img_h or w == 0 or w > img_w or h == 0 or h > img_h:
                return None
            targets.append(
                Target(
                    class_id=class_id,
                    track_id=track_id,
                    score_permille=score,
                    cx=cx,
                    cy=cy,
                    w=w,
                    h=h,
                )
            )
        return DetectionPayload(
            capture_ms=capture_ms,
            age_ms=age_ms,
            img_w=img_w,
            img_h=img_h,
            model_ver=model_ver,
            pose_id=pose_id,
            status=status,
            reserved=reserved,
            targets=targets,
        )

    if msg_type == MSG_SET_CONFIG:
        if len(payload) != SET_CONFIG_PAYLOAD_SIZE:
            return None
        pose_id, class_mask, conf_permille, opt_flags, _, _, _ = struct.unpack(
            _SET_CFG_FMT, payload
        )
        if pose_id > POSE_CLOSEUP or class_mask > ALL_CLASSES_MASK or conf_permille > 1000:
            return None
        return SetConfigPayload(
            pose_id=pose_id,
            class_mask=class_mask,
            conf_permille=conf_permille,
            opt_flags=opt_flags,
        )

    if msg_type == MSG_ACK:
        if len(payload) != ACK_PAYLOAD_SIZE:
            return None
        acked_seq, acked_type, result_code = struct.unpack(_ACK_FMT, payload)
        return AckPayload(
            acked_seq=acked_seq,
            acked_type=acked_type,
            result_code=result_code,
        )

    return None


class StreamParser:
    """逐字节流式解析器，与 STM32 C 端保持完全一致的滑动重同步策略。"""

    def __init__(self) -> None:
        self._buf = bytearray()
        self._expected_total = 0

    def reset(self) -> None:
        self._buf.clear()
        self._expected_total = 0

    def feed_bytes(self, data: bytes) -> Tuple[List[Frame], List[int]]:
        """批量喂入字节流，返回 (解析出的帧列表, 错误码列表)。"""
        frames: List[Frame] = []
        errors: List[int] = []
        for byte in data:
            status, frame = self.feed(byte)
            if status == PARSE_OK and frame is not None:
                frames.append(frame)
            elif status != PARSE_NONE:
                errors.append(status)
        return frames, errors

    def feed(self, byte: int) -> Tuple[int, Optional[Frame]]:
        """喂入单字节，返回 (PARSE_* 状态码, 完整帧或 None)。"""
        byte &= 0xFF
        if not self._buf:
            if byte == MAGIC0:
                self._buf.append(byte)
            return PARSE_NONE, None

        if len(self._buf) == 1:
            if byte == MAGIC1:
                self._buf.append(byte)
            elif byte == MAGIC0:
                self._buf[0] = MAGIC0
            else:
                self._buf.clear()
            return PARSE_NONE, None

        self._buf.append(byte)

        if len(self._buf) == HEADER_SIZE:
            version, msg_type, _flags, _session, _seq, payload_len = struct.unpack_from(
                _HEADER_BODY_FMT, self._buf, 2
            )
            if version != PROTO_VERSION:
                self._resync_after_error()
                return PARSE_ERR_VERSION, None
            if msg_type not in VALID_MSG_TYPES:
                self._resync_after_error()
                return PARSE_ERR_MSG_TYPE, None
            if payload_len > MAX_PAYLOAD_LEN:
                self._resync_after_error()
                return PARSE_ERR_LENGTH, None
            self._expected_total = HEADER_SIZE + payload_len + CRC_SIZE
            return PARSE_NONE, None

        if len(self._buf) < HEADER_SIZE or len(self._buf) < self._expected_total:
            return PARSE_NONE, None

        # 收满整帧：先校验 CRC16，再做语义解析。
        raw = bytes(self._buf)
        body = raw[2 : self._expected_total - CRC_SIZE]
        rx_crc = struct.unpack_from("<H", raw, self._expected_total - CRC_SIZE)[0]
        if crc16_ccitt(body) != rx_crc:
            self._resync_after_error()
            return PARSE_ERR_CRC, None

        version, msg_type, flags, session_id, seq, payload_len = struct.unpack_from(
            _HEADER_BODY_FMT, raw, 2
        )
        payload_bytes = raw[HEADER_SIZE : HEADER_SIZE + payload_len]
        self.reset()

        decoded = _decode_payload(msg_type, payload_bytes)
        if decoded is None:
            return PARSE_ERR_SEMANTIC, None

        return (
            PARSE_OK,
            Frame(
                version=version,
                msg_type=msg_type,
                flags=flags,
                session_id=session_id,
                seq=seq,
                payload=decoded,
            ),
        )

    def _resync_after_error(self) -> None:
        """帧头非法或 CRC 错时从偏移 1 起寻找下一个 0xAA，防止吞掉紧邻的真实帧。"""
        tail = bytes(self._buf[1:])
        self.reset()
        idx = tail.find(MAGIC0)
        if idx < 0:
            return
        # 重放剩余尾部字节（其中长度必然 < HEADER_SIZE 或已校验不完整，仅恢复前缀状态）。
        for b in tail[idx:]:
            self._append_resync_byte(b)

    def _append_resync_byte(self, byte: int) -> None:
        """仅用于重同步期间把合法前缀装回缓冲区。"""
        if not self._buf:
            if byte == MAGIC0:
                self._buf.append(byte)
            return
        if len(self._buf) == 1:
            if byte == MAGIC1:
                self._buf.append(byte)
            elif byte == MAGIC0:
                self._buf[0] = MAGIC0
            else:
                self._buf.clear()
            return
        self._buf.append(byte)
        if len(self._buf) == HEADER_SIZE:
            version, msg_type, _flags, _session, _seq, payload_len = struct.unpack_from(
                _HEADER_BODY_FMT, self._buf, 2
            )
            if (
                version != PROTO_VERSION
                or msg_type not in VALID_MSG_TYPES
                or payload_len > MAX_PAYLOAD_LEN
            ):
                # 嵌套重同步：继续滑向下一个 0xAA。
                self._resync_after_error()
            else:
                self._expected_total = HEADER_SIZE + payload_len + CRC_SIZE
