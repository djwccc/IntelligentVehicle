# -*- coding: utf-8 -*-
"""
state_machine.py —— 转角状态机

只做一件事：把「每帧看到的线」翻译成 5 个状态位。

   直道 ──连续 N 帧要转──► 弯中 ──连续 M 帧稳了──► 直道(+完成标志)

为什么要状态机，而不是「偏角大就发左转」：
单帧的偏角噪声很大，一块黑斑、一帧过曝就能骗过阈值。状态机用
**连续帧数**换稳定度，N/M 就是「你愿意用多少反应时间换多少次误判」。

本文件是**纯 Python**，不 import sensor / image / pyb，
所以 PC 上可以直接 `python tests/test_state_machine.py` 跑单元测试，
车上和电脑上是同一份逻辑。
"""

import config

# ---- 状态位（必须和 firmware/inc/protocol.h 里的宏完全一致） ----
ST_DIR_MASK       = 0x03
ST_DIR_STRAIGHT   = 0x00
ST_DIR_LEFT       = 0x01
ST_DIR_RIGHT      = 0x02
ST_DIR_UNKNOWN    = 0x03

ST_TURN_AHEAD     = 0x04   # 正在弯里（主控据此降速）
ST_LINE_LOST      = 0x08   # 近处看不到线（主控据此盲转兜底）
ST_TURN_DONE      = 0x10   # 刚刚出弯，只保持几帧

# ---- 内部阶段 ----
PH_STRAIGHT = 0
PH_TURNING  = 1
PH_LOST     = 2

PHASE_NAMES = {PH_STRAIGHT: "STRAIGHT", PH_TURNING: "TURNING", PH_LOST: "LOST"}


def dir_bits(angle_deg):
    """角度 → 方向位。正角度 = 线在画面右侧 = 右弯。"""
    if angle_deg > config.ANGLE_DEADBAND:
        return ST_DIR_RIGHT
    if angle_deg < -config.ANGLE_DEADBAND:
        return ST_DIR_LEFT
    return ST_DIR_STRAIGHT


class TurnDetector(object):
    def __init__(self):
        self.reset()

    def reset(self):
        self.phase = PH_STRAIGHT
        self.enter_cnt = 0      # 连续「像要进弯」的帧数
        self.exit_cnt = 0       # 连续「像出弯了」的帧数
        self.recover_cnt = 0    # 丢线后连续看到线的帧数
        self.cooldown = 0       # 出弯后的冷却帧数
        self.done_hold = 0      # ST_TURN_DONE 还要保持几帧
        self.turn_dir = 0       # +1 右弯 / -1 左弯 / 0 未知
        self.frames = 0

    # ------------------------------------------------------------
    def update(self, angle_deg, slope, lost, top_lost):
        """
        angle_deg : 线相对画面中心的偏角（度），正 = 线在右
        slope     : 线的横向斜率，0.01 单位
        lost      : 近处 ROI 看不到线
        top_lost  : 远处 ROI 看不到线（急弯的典型征兆）

        返回 state 字节。
        """
        self.frames += 1

        if self.cooldown > 0:
            self.cooldown -= 1

        emit_done = False
        if self.done_hold > 0:
            self.done_hold -= 1
            emit_done = True

        # ---------- 丢线：最高优先级 ----------
        if self.phase == PH_LOST:
            if lost:
                return self._pack(ST_LINE_LOST, emit_done)
            self.recover_cnt += 1
            if self.recover_cnt < config.RECOVER_CONFIRM:
                return self._pack(ST_LINE_LOST, emit_done)
            # 连续几帧都看到了，才真的算恢复
            self.phase = PH_STRAIGHT
            self.turn_dir = 0
            self.enter_cnt = 0
        elif lost:
            self.phase = PH_LOST
            self.recover_cnt = 0
            self.enter_cnt = 0
            self.exit_cnt = 0
            return self._pack(ST_LINE_LOST, emit_done)

        # ---------- 该不该进弯 ----------
        want_turn = (abs(angle_deg) > config.TURN_ANGLE_DEG
                     or abs(slope) > config.SLOPE_TURN_THRESHOLD)

        # ---------- 直道 ----------
        if self.phase == PH_STRAIGHT:
            if want_turn and self.cooldown == 0:
                self.enter_cnt += 1
                if self.enter_cnt >= config.ENTER_CONFIRM_N:
                    self.phase = PH_TURNING
                    self.turn_dir = 1 if angle_deg > 0 else -1
                    self.exit_cnt = 0
                    return self._pack(ST_TURN_AHEAD, emit_done)
                return self._pack(0, emit_done)
            self.enter_cnt = 0
            return self._pack(0, emit_done)

        # ---------- 弯中 ----------
        # 出弯条件：偏角回到死区以内，并且远处能看到线（否则可能还在弯里）
        settled = (abs(angle_deg) < config.EXIT_ANGLE_DEG) and (not top_lost)

        if settled:
            self.exit_cnt += 1
            if self.exit_cnt >= config.EXIT_CONFIRM_M:
                self.phase = PH_STRAIGHT
                self.turn_dir = 0
                self.enter_cnt = 0
                self.exit_cnt = 0
                self.cooldown = config.COOLDOWN_FRAMES
                self.done_hold = config.DONE_HOLD_FRAMES - 1
                return self._pack(ST_TURN_DONE, True)
            return self._pack(ST_TURN_AHEAD, emit_done)

        self.exit_cnt = 0
        # 弯里方向持续更新：有时候先看到左偏，快出弯才明显
        if abs(angle_deg) > config.ANGLE_DEADBAND:
            self.turn_dir = 1 if angle_deg > 0 else -1
        return self._pack(ST_TURN_AHEAD, emit_done)

    # ------------------------------------------------------------
    def _pack(self, flags, emit_done):
        """拼方向位 + 标志位。"""
        if self.phase == PH_LOST:
            # 丢线时保留上一次的转向方向，主控要靠它盲转
            if self.turn_dir > 0:
                bits = ST_DIR_RIGHT
            elif self.turn_dir < 0:
                bits = ST_DIR_LEFT
            else:
                bits = ST_DIR_UNKNOWN
        elif self.turn_dir > 0:
            bits = ST_DIR_RIGHT
        elif self.turn_dir < 0:
            bits = ST_DIR_LEFT
        else:
            bits = ST_DIR_STRAIGHT

        out = bits | flags
        if emit_done and not (flags & ST_TURN_DONE):
            out |= ST_TURN_DONE
        return out

    # ------------------------------------------------------------
    def phase_name(self):
        return PHASE_NAMES.get(self.phase, "?")


def decode(state):
    """把 state 字节翻译成人话，调试打印用。"""
    d = state & ST_DIR_MASK
    name = {ST_DIR_STRAIGHT: "直道", ST_DIR_LEFT: "左", ST_DIR_RIGHT: "右",
            ST_DIR_UNKNOWN: "未知"}[d]
    flags = []
    if state & ST_TURN_AHEAD:
        flags.append("弯中")
    if state & ST_LINE_LOST:
        flags.append("丢线")
    if state & ST_TURN_DONE:
        flags.append("出弯")
    return name + ("+" + "/".join(flags) if flags else "")
