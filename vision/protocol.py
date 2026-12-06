# -*- coding: utf-8 -*-
"""
protocol.py —— 两种串口帧的编解码

这是**唯一**的 Python 实现：车上的 OpenMV 用这份，PC 上的工具
（tools/protocol.py）用 importlib 直接加载这份，保证两边不会写歪。

一、视觉帧（OpenMV → 前桥），6 字节，25Hz：

    +------+------+---------+---------+-------+----------+
    | 0xAA | 0x55 | angleL  | angleH  | state | checksum |
    +------+------+---------+---------+-------+----------+

    angle    : int16，单位 0.1 度，正 = 线在画面右侧（车要右转）
    state    : 状态位，见下面 ST_*
    checksum : 前 5 个字节逐字节异或

二、链路帧（前桥 → 后桥），8 字节，50Hz：

    +------+------+--------+--------+--------+--------+-------+----------+
    | 0xAA | 0x55 | tgtLL  | tgtLH  | tgtRL  | tgtRH  | state | checksum |
    +------+------+--------+--------+--------+--------+-------+----------+

    tgtL/tgtR : int16，mm/s，后桥两个轮子的目标线速度
    checksum  : 前 7 个字节逐字节异或

三、遥控帧（PC → 前桥），9 字节，20Hz：

    +------+------+------+------+------+------+------+------+----------+
    | 0xAA | 0x56 | vxL  | vxH  | vyL  | vyH  | wL   | wH   | checksum |
    +------+------+------+------+------+------+------+------+----------+

    vx : mm/s，正 = 前进
    vy : mm/s，正 = 向左平移
    w  : 度/秒，正 = 左转（逆时针）
    checksum : 前 8 个字节逐字节异或

    第二字节是 0x56 而不是 0x55，这样遥控帧和视觉帧能插在同一个串口上，
    解析器靠第二个字节区分（AA 55 = 视觉，AA 56 = 遥控）。

纯 Python 实现，不 import 任何东西，CPython / MicroPython 都能跑。
"""

FRAME_LEN = 6
LINK_LEN = 8
TELEOP_LEN = 9
HEAD0 = 0xAA
HEAD1 = 0x55
TELEOP_HEAD1 = 0x56


# ---- 状态位（必须和 firmware/inc/protocol.h 一致）----
ST_DIR_MASK      = 0x03
ST_DIR_STRAIGHT  = 0x00
ST_DIR_LEFT      = 0x01
ST_DIR_RIGHT     = 0x02
ST_DIR_UNKNOWN   = 0x03
ST_TURN_AHEAD    = 0x04
ST_LINE_LOST     = 0x08
ST_TURN_DONE     = 0x10


def build_frame(angle, state):
    """angle: 有符号整数（0.1 度），越界会被截断到 int16。"""
    a = angle & 0xFFFF
    f = bytearray(FRAME_LEN)
    f[0] = HEAD0
    f[1] = HEAD1
    f[2] = a & 0xFF
    f[3] = (a >> 8) & 0xFF
    f[4] = state & 0xFF
    f[5] = f[0] ^ f[1] ^ f[2] ^ f[3] ^ f[4]
    return bytes(f)


def frame_checksum(frame):
    """给测试用：算一帧前 5 字节的异或。"""
    c = 0
    for i in range(5):
        c ^= frame[i]
    return c


class Parser(object):
    """逐字节喂入，凑齐一帧且校验通过就吐出来。

    断包、错校验、垃圾数据都能自己重新同步：
    错帧时如果出错的那个字节恰好是 0xAA，就把它当成新帧头，否则从头再来。
    """

    def __init__(self):
        self.reset()

    def reset(self):
        self._buf = bytearray(FRAME_LEN)
        self._n = 0
        self.frames_ok = 0
        self.frames_bad = 0
        self.angle = 0
        self.state = 0

    def feed(self, byte):
        """返回 (angle, state) 或 None。"""
        if self._n == 0:
            if byte == HEAD0:
                self._buf[0] = byte
                self._n = 1
            return None

        if self._n == 1:
            if byte == HEAD1:
                self._buf[1] = byte
                self._n = 2
            elif byte != HEAD0:      # 0xAA 0xAA 0x55 也要能认出来
                self._n = 0
            return None

        self._buf[self._n] = byte
        self._n += 1
        if self._n < FRAME_LEN:
            return None

        self._n = 0
        cs = 0
        for i in range(5):
            cs ^= self._buf[i]

        if cs != self._buf[5]:
            self.frames_bad += 1
            if byte == HEAD0:        # 这一帧的尾巴可能是下一帧的头
                self._buf[0] = byte
                self._n = 1
            return None

        raw = self._buf[2] | (self._buf[3] << 8)
        if raw >= 32768:
            raw -= 65536
        self.angle = raw
        self.state = self._buf[4]
        self.frames_ok += 1
        return (raw, self.state)


# ----------------------------------------------------------------------
# 链路帧（前桥 → 后桥）
# ----------------------------------------------------------------------
def link_checksum(frame):
    """链路帧前 7 字节的异或。"""
    c = 0
    for i in range(7):
        c ^= frame[i]
    return c


def build_link_frame(tgt_l, tgt_r, state=0):
    """把后桥两个轮子的目标速度(mm/s)打包成 8 字节链路帧。"""
    l = tgt_l & 0xFFFF
    r = tgt_r & 0xFFFF
    f = bytearray(LINK_LEN)
    f[0] = HEAD0
    f[1] = HEAD1
    f[2] = l & 0xFF
    f[3] = (l >> 8) & 0xFF
    f[4] = r & 0xFF
    f[5] = (r >> 8) & 0xFF
    f[6] = state & 0xFF
    cs = 0
    for i in range(7):
        cs ^= f[i]
    f[7] = cs
    return bytes(f)


class LinkParser(object):
    """链路帧解析器。

    后桥用的是 C 代码，这个类是给 PC 端「用串口抓前桥→后桥那根线」用的，
    重同步规则和 C 版一致。
    """

    def __init__(self):
        self.reset()

    def reset(self):
        self._buf = bytearray(LINK_LEN)
        self._n = 0
        self.frames_ok = 0
        self.frames_bad = 0
        self.tgt_l = 0
        self.tgt_r = 0
        self.state = 0

    def feed(self, byte):
        """返回 (tgt_l, tgt_r, state) 或 None。"""
        if self._n == 0:
            if byte == HEAD0:
                self._buf[0] = byte
                self._n = 1
            return None

        if self._n == 1:
            if byte == HEAD1:
                self._buf[1] = byte
                self._n = 2
            elif byte != HEAD0:
                self._n = 0
            return None

        self._buf[self._n] = byte
        self._n += 1
        if self._n < LINK_LEN:
            return None

        self._n = 0
        cs = 0
        for i in range(7):
            cs ^= self._buf[i]

        if cs != self._buf[7]:
            self.frames_bad += 1
            if byte == HEAD0:
                self._buf[0] = byte
                self._n = 1
            return None

        l = self._buf[2] | (self._buf[3] << 8)
        if l >= 32768:
            l -= 65536
        r = self._buf[4] | (self._buf[5] << 8)
        if r >= 32768:
            r -= 65536

        self.tgt_l = l
        self.tgt_r = r
        self.state = self._buf[6]
        self.frames_ok += 1
        return (l, r, self.state)


# ----------------------------------------------------------------------
# 遥控帧（PC → 前桥）
# ----------------------------------------------------------------------
def teleop_checksum(frame):
    """遥控帧前 8 字节的异或。"""
    c = 0
    for i in range(8):
        c ^= frame[i]
    return c


def build_teleop_frame(vx, vy, w):
    """打包一帧遥控指令。vx/vy 单位 mm/s，w 单位 度/秒。"""
    a = vx & 0xFFFF
    b = vy & 0xFFFF
    c = w & 0xFFFF
    f = bytearray(TELEOP_LEN)
    f[0] = HEAD0
    f[1] = TELEOP_HEAD1
    f[2] = a & 0xFF
    f[3] = (a >> 8) & 0xFF
    f[4] = b & 0xFF
    f[5] = (b >> 8) & 0xFF
    f[6] = c & 0xFF
    f[7] = (c >> 8) & 0xFF
    cs = 0
    for i in range(8):
        cs ^= f[i]
    f[8] = cs
    return bytes(f)


class TeleopParser(object):
    """遥控帧解析器（PC 端自测 / 以后接手柄时用得上）。"""

    def __init__(self):
        self.reset()

    def reset(self):
        self._buf = bytearray(TELEOP_LEN)
        self._n = 0
        self.frames_ok = 0
        self.frames_bad = 0
        self.vx = 0
        self.vy = 0
        self.w = 0

    def feed(self, byte):
        """返回 (vx, vy, w) 或 None。"""
        if self._n == 0:
            if byte == HEAD0:
                self._buf[0] = byte
                self._n = 1
            return None

        if self._n == 1:
            if byte == TELEOP_HEAD1:
                self._buf[1] = byte
                self._n = 2
            elif byte != HEAD0:
                self._n = 0
            return None

        self._buf[self._n] = byte
        self._n += 1
        if self._n < TELEOP_LEN:
            return None

        self._n = 0
        cs = 0
        for i in range(8):
            cs ^= self._buf[i]

        if cs != self._buf[8]:
            self.frames_bad += 1
            if byte == HEAD0:
                self._buf[0] = byte
                self._n = 1
            return None

        def _i16(pos):
            v = self._buf[pos] | (self._buf[pos + 1] << 8)
            return v - 65536 if v >= 32768 else v

        self.vx = _i16(2)
        self.vy = _i16(4)
        self.w = _i16(6)
        self.frames_ok += 1
        return (self.vx, self.vy, self.w)
