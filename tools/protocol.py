# -*- coding: utf-8 -*-
"""
protocol.py（PC 端）—— 直接复用车上那份实现

协议只有一份实现：vision/protocol.py。
这里用 importlib 把它按路径加载进来再导出，PC 工具和 OpenMV 就不可能写歪。
"""

import importlib.util
import os

_HERE = os.path.dirname(os.path.abspath(__file__))
_SRC = os.path.join(_HERE, os.pardir, "vision", "protocol.py")

_spec = importlib.util.spec_from_file_location("_vehicle_protocol", _SRC)
_mod = importlib.util.module_from_spec(_spec)
_spec.loader.exec_module(_mod)

FRAME_LEN = _mod.FRAME_LEN
LINK_LEN = _mod.LINK_LEN
TELEOP_LEN = _mod.TELEOP_LEN
HEAD0 = _mod.HEAD0
HEAD1 = _mod.HEAD1
TELEOP_HEAD1 = _mod.TELEOP_HEAD1

ST_DIR_MASK = _mod.ST_DIR_MASK
ST_DIR_STRAIGHT = _mod.ST_DIR_STRAIGHT
ST_DIR_LEFT = _mod.ST_DIR_LEFT
ST_DIR_RIGHT = _mod.ST_DIR_RIGHT
ST_DIR_UNKNOWN = _mod.ST_DIR_UNKNOWN
ST_TURN_AHEAD = _mod.ST_TURN_AHEAD
ST_LINE_LOST = _mod.ST_LINE_LOST
ST_TURN_DONE = _mod.ST_TURN_DONE

build_frame = _mod.build_frame
frame_checksum = _mod.frame_checksum
Parser = _mod.Parser

build_link_frame = _mod.build_link_frame
link_checksum = _mod.link_checksum
LinkParser = _mod.LinkParser

build_teleop_frame = _mod.build_teleop_frame
teleop_checksum = _mod.teleop_checksum
TeleopParser = _mod.TeleopParser


def decode_state(state):
    """把 state 字节翻译成中文，打印用。"""
    d = state & ST_DIR_MASK
    name = {ST_DIR_STRAIGHT: "直道", ST_DIR_LEFT: "左弯",
            ST_DIR_RIGHT: "右弯", ST_DIR_UNKNOWN: "未知"}[d]
    flags = []
    if state & ST_TURN_AHEAD:
        flags.append("弯中")
    if state & ST_LINE_LOST:
        flags.append("丢线")
    if state & ST_TURN_DONE:
        flags.append("出弯")
    return name + (" " + "/".join(flags) if flags else "")
