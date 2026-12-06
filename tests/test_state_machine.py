# -*- coding: utf-8 -*-
"""
test_state_machine.py —— 转角状态机的单元测试

    python tests/test_state_machine.py

状态机是纯 Python，所以这里可以「造」任意一段视角序列，
不用真车、不用摄像头就能验证「急弯会不会误判、出弯会不会卡住」。
"""

import os
import sys
import unittest

_HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(_HERE, os.pardir, "vision"))

import config                      # noqa: E402
import state_machine as sm         # noqa: E402


def feed(det, seq):
    """seq: [(angle, slope, lost, top_lost), ...] → 返回每帧的 state 字节。"""
    return [det.update(*s) for s in seq]


def straight(n, angle=0.0):
    return [(angle, 0, False, False)] * n


def turning(angle, n):
    return [(angle, 0, False, False)] * n


class TestStraight(unittest.TestCase):

    def test_straight_stays_quiet(self):
        det = sm.TurnDetector()
        for st in feed(det, straight(50)):
            self.assertEqual(st & sm.ST_DIR_MASK, sm.ST_DIR_STRAIGHT)
            self.assertFalse(st & sm.ST_TURN_AHEAD)
            self.assertFalse(st & sm.ST_LINE_LOST)

    def test_small_wobble_not_a_turn(self):
        """小抖动不该触发弯道降速。"""
        det = sm.TurnDetector()
        seq = []
        for i in range(60):
            seq.append((5.0 if i % 2 else -5.0, 0, False, False))
        for st in feed(det, seq):
            self.assertFalse(st & sm.ST_TURN_AHEAD)


class TestTurnEntry(unittest.TestCase):

    def test_needs_n_frames(self):
        det = sm.TurnDetector()
        n = config.ENTER_CONFIRM_N
        out = feed(det, turning(30.0, n))
        for st in out[:-1]:
            self.assertFalse(st & sm.ST_TURN_AHEAD, "第 %d 帧就报了弯" % out.index(st))
        self.assertTrue(out[-1] & sm.ST_TURN_AHEAD)

    def test_single_spike_ignored(self):
        """一帧噪声（比如一块黑斑）不该让车降速。"""
        det = sm.TurnDetector()
        seq = [(40.0, 0, False, False)] + straight(20)
        for st in feed(det, seq):
            self.assertFalse(st & sm.ST_TURN_AHEAD)

    def test_direction_bits(self):
        det = sm.TurnDetector()
        out = feed(det, turning(30.0, config.ENTER_CONFIRM_N))
        self.assertEqual(out[-1] & sm.ST_DIR_MASK, sm.ST_DIR_RIGHT)

        det = sm.TurnDetector()
        out = feed(det, turning(-30.0, config.ENTER_CONFIRM_N))
        self.assertEqual(out[-1] & sm.ST_DIR_MASK, sm.ST_DIR_LEFT)

    def test_slope_can_trigger(self):
        """偏角不大但斜率很陡，也算要进弯。"""
        det = sm.TurnDetector()
        seq = [(4.0, int(config.SLOPE_TURN_THRESHOLD) + 5, False, False)] \
            * config.ENTER_CONFIRM_N
        out = feed(det, seq)
        self.assertTrue(out[-1] & sm.ST_TURN_AHEAD)


class TestTurnExit(unittest.TestCase):

    def test_turn_done_once(self):
        det = sm.TurnDetector()
        feed(det, turning(30.0, config.ENTER_CONFIRM_N))
        out = feed(det, straight(config.EXIT_CONFIRM_M + 5))

        done_frames = [i for i, st in enumerate(out) if st & sm.ST_TURN_DONE]
        self.assertEqual(len(done_frames), config.DONE_HOLD_FRAMES,
                         "出弯标志应该只亮 DONE_HOLD_FRAMES 帧")

        last = out[-1]
        self.assertFalse(last & sm.ST_TURN_AHEAD)
        self.assertFalse(last & sm.ST_TURN_DONE)

    def test_no_exit_while_top_lost(self):
        """远处还看不见线，说明还在弯里，不能提前报出弯。"""
        det = sm.TurnDetector()
        feed(det, turning(30.0, config.ENTER_CONFIRM_N))
        seq = [(0.0, 0, False, True)] * (config.EXIT_CONFIRM_M + 10)
        for st in feed(det, seq):
            self.assertFalse(st & sm.ST_TURN_DONE)

    def test_cooldown_blocks_reentry(self):
        """刚出弯时的一两帧抖动不该立刻又被判成进弯。"""
        det = sm.TurnDetector()
        feed(det, turning(30.0, config.ENTER_CONFIRM_N))
        feed(det, straight(config.EXIT_CONFIRM_M))
        # 立刻再来一个尖峰
        out = feed(det, turning(30.0, 1))
        self.assertFalse(out[0] & sm.ST_TURN_AHEAD)


class TestLost(unittest.TestCase):

    def test_lost_reports_and_keeps_direction(self):
        det = sm.TurnDetector()
        feed(det, turning(30.0, config.ENTER_CONFIRM_N))   # 先右弯
        out = feed(det, [(0.0, 0, True, True)])
        self.assertTrue(out[0] & sm.ST_LINE_LOST)
        self.assertEqual(out[0] & sm.ST_DIR_MASK, sm.ST_DIR_RIGHT,
                         "丢线时要保留上一次转向，主控靠它盲转")

    def test_recover_needs_confirm(self):
        det = sm.TurnDetector()
        feed(det, [(0.0, 0, True, True)])
        # 只看到一帧线，仍然算丢线
        st = det.update(0.0, 0, False, False)
        self.assertTrue(st & sm.ST_LINE_LOST)
        # 连续 RECOVER_CONFIRM 帧后恢复
        for _ in range(config.RECOVER_CONFIRM):
            st = det.update(0.0, 0, False, False)
        self.assertFalse(st & sm.ST_LINE_LOST)


class TestFullLap(unittest.TestCase):
    """拼一段完整赛道：直道 → 右急弯 → 直道 → 左急弯 → 直道。"""

    def test_lap(self):
        det = sm.TurnDetector()
        seq = (straight(20) + turning(35.0, 8) + straight(12)
               + turning(-35.0, 8) + straight(20))

        states = feed(det, seq)

        turns = 0
        done = 0
        prev = 0
        for st in states:
            ahead = bool(st & sm.ST_TURN_AHEAD)
            if ahead and not prev:
                turns += 1
            if st & sm.ST_TURN_DONE:
                done += 1
            prev = ahead

        self.assertEqual(turns, 2, "两个弯都要被识别出来")
        self.assertEqual(done, 2, "两个弯都要报一次出弯")
        self.assertFalse(states[-1] & sm.ST_TURN_AHEAD, "跑完要回到直道")


if __name__ == "__main__":
    unittest.main(verbosity=2)
