# -*- coding: utf-8 -*-
"""
test_protocol.py —— 串口协议的单元测试（PC 上跑）

    python tests/test_protocol.py

对应的 C 版本是 tests/test_protocol_host.c，两边用**同一组测试向量**，
任何一边改了协议都会在两边同时炸出来。
"""

import os
import sys
import unittest

_HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(_HERE, os.pardir, "tools"))
sys.path.insert(0, os.path.join(_HERE, os.pardir, "vision"))

import protocol  # noqa: E402


class TestFrame(unittest.TestCase):

    def test_known_vectors(self):
        """和 C 端 test_protocol_host.c 里硬编码的字节完全一致。"""
        self.assertEqual(protocol.build_frame(125, 0x01),
                         bytes([0xAA, 0x55, 0x7D, 0x00, 0x01, 0x83]))
        self.assertEqual(protocol.build_frame(-100, 0x08),
                         bytes([0xAA, 0x55, 0x9C, 0xFF, 0x08, 0x94]))
        self.assertEqual(protocol.build_frame(0, 0x00),
                         bytes([0xAA, 0x55, 0x00, 0x00, 0x00, 0xFF]))
        self.assertEqual(protocol.build_frame(-32768, 0x1F),
                         bytes([0xAA, 0x55, 0x00, 0x80, 0x1F, 0x60]))
        self.assertEqual(protocol.build_frame(32767, 0x00),
                         bytes([0xAA, 0x55, 0xFF, 0x7F, 0x00, 0x7F]))

    def test_checksum_is_xor(self):
        f = protocol.build_frame(0, 0)
        self.assertEqual(protocol.frame_checksum(f), f[5])
        # AA ^ 55 ^ 00 ^ 00 ^ 00 = FF
        self.assertEqual(f[5], 0xFF)

    def test_roundtrip(self):
        angles = [-32768, -1000, -1, 0, 1, 999, 125, 32767]
        states = [0x00, 0x01, 0x02, 0x03, 0x04, 0x08, 0x10, 0x1F]
        for a in angles:
            for s in states:
                p = protocol.Parser()
                got = None
                for b in protocol.build_frame(a, s):
                    got = p.feed(b)
                self.assertEqual(got, (a, s), "angle=%d state=%d" % (a, s))
                self.assertEqual(p.frames_ok, 1)

    def test_byte_by_byte_only_last_returns(self):
        """一帧里只有最后一个字节才应该吐出结果。"""
        p = protocol.Parser()
        frame = protocol.build_frame(42, 0x04)
        out = [p.feed(b) for b in frame]
        self.assertEqual(out.count(None), 5)
        self.assertEqual(out[-1], (42, 0x04))


class TestResync(unittest.TestCase):

    def test_truncated_then_full(self):
        """上电时接到半包，最多丢一帧就要恢复。"""
        p = protocol.Parser()
        for b in (0xAA, 0x55, 0x7D):
            p.feed(b)

        frame = protocol.build_frame(-100, 0x08)
        got = []
        for _ in range(2):
            for b in frame:
                r = p.feed(b)
                if r:
                    got.append(r)
        self.assertEqual(len(got), 1)
        self.assertEqual(got[0], (-100, 0x08))

    def test_double_head(self):
        p = protocol.Parser()
        got = None
        for b in (0xAA, 0xAA, 0x55, 0x7D, 0x00, 0x01, 0x83):
            got = p.feed(b)
        self.assertEqual(got, (125, 0x01))

    def test_bad_checksum_counted(self):
        p = protocol.Parser()
        frame = bytearray(protocol.build_frame(10, 0))
        frame[5] ^= 0xFF
        for b in frame:
            p.feed(b)
        self.assertEqual(p.frames_bad, 1)
        self.assertEqual(p.frames_ok, 0)

    def test_garbage_no_frames(self):
        p = protocol.Parser()
        for i in range(2000):
            p.feed((i * 37 + 11) & 0xFF)
        self.assertLessEqual(p.frames_ok, 4)

    def test_resync_after_bad_checksum_with_head_tail(self):
        """坏帧的最后一个字节如果是 0xAA，要就地当新帧头用。"""
        p = protocol.Parser()
        bad = bytearray(protocol.build_frame(1, 0))
        bad[5] = 0xAA          # 把校验位改成 0xAA
        for b in bad:
            p.feed(b)
        self.assertEqual(p.frames_bad, 1)

        # 上一帧尾部那个 AA 已经被当成新头，这里补 55 就能接上
        got = None
        for b in protocol.build_frame(7, 0x00)[1:]:
            r = p.feed(b)
            if r:
                got = r
        self.assertEqual(got, (7, 0x00))


class TestLinkFrame(unittest.TestCase):
    """链路帧（前桥 → 后桥，8 字节）。向量和 C 端 test_link_frame() 一致。"""

    def test_known_vectors(self):
        self.assertEqual(protocol.build_link_frame(200, -150, 0x00),
                         bytes([0xAA, 0x55, 0xC8, 0x00, 0x6A, 0xFF, 0x00, 0xA2]))
        self.assertEqual(protocol.build_link_frame(500, -500, 0x04),
                         bytes([0xAA, 0x55, 0xF4, 0x01, 0x0C, 0xFE, 0x04, 0xFC]))

    def test_checksum_is_xor(self):
        f = protocol.build_link_frame(0, 0, 0)
        self.assertEqual(protocol.link_checksum(f), f[7])

    def test_roundtrip(self):
        for l, r in [(0, 0), (1, -1), (200, -150), (-32768, 32767), (499, -499)]:
            p = protocol.LinkParser()
            got = None
            for b in protocol.build_link_frame(l, r, 0x04):
                got = p.feed(b) or got
            self.assertEqual(got, (l, r, 0x04))

    def test_byte_by_byte_only_last_returns(self):
        p = protocol.LinkParser()
        frame = protocol.build_link_frame(300, 300, 0)
        results = [p.feed(b) for b in frame]
        self.assertEqual(results[:7], [None] * 7)
        self.assertIsNotNone(results[7])

    def test_bad_checksum_counted(self):
        p = protocol.LinkParser()
        bad = bytearray(protocol.build_link_frame(300, 300, 0))
        bad[7] ^= 0xFF
        got = [p.feed(b) for b in bad]
        self.assertFalse(any(got))
        self.assertEqual(p.frames_bad, 1)


class TestTeleopFrame(unittest.TestCase):
    """遥控帧（PC → 前桥，9 字节，AA 56）。向量和 C 端 test_teleop_frame() 一致。"""

    def test_known_vector(self):
        self.assertEqual(protocol.build_teleop_frame(200, -100, 90),
                         bytes([0xAA, 0x56, 0xC8, 0x00, 0x9C, 0xFF, 0x5A, 0x00, 0x0D]))

    def test_zero_frame(self):
        f = protocol.build_teleop_frame(0, 0, 0)
        self.assertEqual(len(f), 9)
        self.assertEqual(f[8], 0xAA ^ 0x56)

    def test_checksum_is_xor(self):
        f = protocol.build_teleop_frame(123, -456, 78)
        self.assertEqual(protocol.teleop_checksum(f), f[8])

    def test_roundtrip(self):
        cases = [(0, 0, 0), (300, 0, 0), (-300, 0, 0), (0, 200, 0),
                 (0, -200, 0), (0, 0, 90), (0, 0, -90), (200, 100, 45),
                 (-500, -300, -180)]
        for vx, vy, w in cases:
            p = protocol.TeleopParser()
            got = None
            for b in protocol.build_teleop_frame(vx, vy, w):
                got = p.feed(b) or got
            self.assertEqual(got, (vx, vy, w), "case %r" % ((vx, vy, w),))

    def test_vision_frame_does_not_leak_into_teleop(self):
        """同一路串口混着两种帧，两个解析器互不干扰。"""
        t = protocol.TeleopParser()
        v = protocol.Parser()
        for b in protocol.build_frame(125, 0x01):
            v.feed(b)
            self.assertIsNone(t.feed(b))
        for b in protocol.build_teleop_frame(300, 0, 0):
            t.feed(b)
            self.assertIsNone(v.feed(b))
        self.assertEqual(v.frames_bad, 0)
        self.assertEqual(t.frames_bad, 0)

    def test_bad_checksum_counted(self):
        p = protocol.TeleopParser()
        bad = bytearray(protocol.build_teleop_frame(300, 0, 0))
        bad[8] ^= 0xFF
        for b in bad:
            self.assertIsNone(p.feed(b))
        self.assertEqual(p.frames_bad, 1)


if __name__ == "__main__":
    unittest.main(verbosity=2)
