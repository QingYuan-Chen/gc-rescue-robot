#!/usr/bin/env python3
"""MaixCAM Python 协议模块单元测试及与 STM32 C 端 Golden 向量比特一致性校验。"""

import os
import sys
import unittest

MAIXCAM_DIR = os.path.abspath(
    os.path.join(os.path.dirname(__file__), "..", "..", "vision", "maixcam")
)
if MAIXCAM_DIR not in sys.path:
    sys.path.insert(0, MAIXCAM_DIR)

import protocol as proto  # noqa: E402


GOLDEN_ONE_HEX = (
    "AA 55 01 02 00 42 01 00 1C 00 10 27 00 00 20 00 80 02 E0 01 "
    "06 01 00 01 00 00 00 00 B1 03 40 01 04 01 40 00 3A 00 00 A8"
)
GOLDEN_ZERO_HEX = (
    "AA 55 01 02 00 42 02 00 10 00 38 27 00 00 1C 00 80 02 E0 01 "
    "06 01 00 00 00 00 32 56"
)


class TestVisionProtocolParity(unittest.TestCase):
    def test_crc16_standard_vector(self) -> None:
        self.assertEqual(proto.crc16_ccitt(b"123456789"), 0x29B1)

    def test_golden_one_target_exact_bytes(self) -> None:
        det = proto.DetectionPayload(
            capture_ms=10000,
            age_ms=32,
            img_w=640,
            img_h=480,
            model_ver=6,
            pose_id=proto.POSE_SEARCH,
            status=proto.STATUS_OK,
            targets=[
                proto.Target(
                    class_id=0,
                    track_id=0,
                    score_permille=945,
                    cx=320,
                    cy=260,
                    w=64,
                    h=58,
                )
            ],
        )
        wire = proto.encode_detection(session_id=0x42, seq=1, det=det)
        expected = bytes.fromhex(GOLDEN_ONE_HEX)
        self.assertEqual(wire, expected)

        parser = proto.StreamParser()
        frames, errors = parser.feed_bytes(wire)
        self.assertEqual(errors, [])
        self.assertEqual(len(frames), 1)
        self.assertEqual(frames[0].session_id, 0x42)
        self.assertEqual(frames[0].seq, 1)
        self.assertEqual(frames[0].payload, det)

    def test_golden_zero_target_exact_bytes(self) -> None:
        det = proto.DetectionPayload(
            capture_ms=10040,
            age_ms=28,
            img_w=640,
            img_h=480,
            model_ver=6,
            pose_id=proto.POSE_SEARCH,
            status=proto.STATUS_OK,
            targets=[],
        )
        wire = proto.encode_detection(session_id=0x42, seq=2, det=det)
        self.assertEqual(wire, bytes.fromhex(GOLDEN_ZERO_HEX))

    def test_max_24_targets_fragmented_and_sticky(self) -> None:
        targets = [
            proto.Target(
                class_id=i % proto.CLASS_COUNT,
                track_id=i + 1,
                score_permille=990 - i * 10,
                cx=20 + i * 24,
                cy=30 + i * 15,
                w=32,
                h=28,
            )
            for i in range(proto.MAX_TARGETS)
        ]
        det = proto.DetectionPayload(
            capture_ms=54321,
            age_ms=41,
            img_w=640,
            img_h=480,
            pose_id=proto.POSE_CLOSEUP,
            targets=targets,
        )
        wire_det = proto.encode_detection(
            session_id=0x19,
            seq=65535,
            det=det,
            flags=proto.FLAG_TRUNCATED,
        )
        self.assertEqual(len(wire_det), 316)

        wire_hello = proto.encode_hello(
            session_id=0x19,
            seq=0,
            hello=proto.HelloPayload(uptime_ms=999),
        )
        self.assertEqual(len(wire_hello), 24)

        # 构造前导噪声 + 坏版本假帧头 + 粘包双帧，逐字节喂入验证不丢帧。
        stream = b"Linux boot log\r\n\xAA\x55\x99\x02\x00\x00" + wire_det + wire_hello
        parser = proto.StreamParser()
        frames, errors = parser.feed_bytes(stream)
        self.assertEqual(errors, [proto.PARSE_ERR_VERSION])
        self.assertEqual(len(frames), 2)
        self.assertEqual(frames[0].flags, proto.FLAG_TRUNCATED)
        self.assertEqual(len(frames[0].payload.targets), 24)
        self.assertEqual(frames[1].msg_type, proto.MSG_HELLO)
        self.assertEqual(frames[1].payload.max_targets, 24)

    def test_error_cases_and_config_ack_roundtrip(self) -> None:
        # 超 24 目标编码拒绝。
        with self.assertRaises(ValueError):
            proto.encode_detection(
                1,
                1,
                proto.DetectionPayload(
                    capture_ms=0,
                    age_ms=0,
                    img_w=640,
                    img_h=480,
                    targets=[proto.Target(0, 10, 10, 10, 10, 500)] * 25,
                ),
            )

        # 坏 CRC 拒绝。
        raw = bytearray(bytes.fromhex(GOLDEN_ZERO_HEX))
        raw[-1] ^= 0xFF
        parser = proto.StreamParser()
        frames, errors = parser.feed_bytes(bytes(raw))
        self.assertEqual(frames, [])
        self.assertEqual(errors, [proto.PARSE_ERR_CRC])

        # SET_CONFIG + ACK 编解码回环。
        cfg = proto.SetConfigPayload(
            pose_id=proto.POSE_SEARCH,
            class_mask=0x0F,
            conf_permille=400,
            opt_flags=proto.OPT_FLAG_HUD_UPDATE | proto.OPT_FLAG_HUD_ENABLE,
        )
        wire_cfg = proto.encode_set_config(0x80, 7, cfg, flags=proto.FLAG_NEED_ACK)
        wire_ack = proto.encode_ack(
            0x42, 99, proto.AckPayload(acked_seq=7, acked_type=proto.MSG_SET_CONFIG)
        )
        frames, errors = parser.feed_bytes(wire_cfg + wire_ack)
        self.assertEqual(errors, [])
        self.assertEqual(len(frames), 2)
        self.assertEqual(frames[0].payload, cfg)
        self.assertEqual(frames[1].payload.acked_seq, 7)


if __name__ == "__main__":
    unittest.main()
