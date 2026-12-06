# -*- coding: utf-8 -*-
"""
monitor.py —— 串口监视器 / 回放器

两种用法：

1) 看实时链路（主控的调试口 USART3，或直接用 USB-TTL 夹在 OpenMV 的 TX 上）
       python tools/monitor.py --port COM6

   它会告诉你三件最要命的事：
       - 帧率对不对（应该是 25Hz）
       - 有没有坏帧（接线松动/波特率不对会大量出现）
       - 有没有长时间收不到帧（超过 200ms 主控就会停车）

2) 回放一个 .bin（fake_sender.py --out 生成的）
       python tools/monitor.py --file lap.bin

判断标准：正常运行时 lost 应该偶尔出现、bad 应该一直是 0。
"""

import argparse
import os
import sys
import time

_HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, _HERE)

import protocol  # noqa: E402


def _utf8_stdout():
    try:
        sys.stdout.reconfigure(encoding="utf-8", errors="replace")
    except Exception:
        pass


class Stats(object):
    def __init__(self):
        self.ok = 0
        self.bad = 0
        self.lost = 0
        self.turn = 0
        self.start = None
        self.last = None
        self.max_gap = 0.0

    def add(self, t, state):
        if self.start is None:
            self.start = t
        if self.last is not None:
            gap = t - self.last
            if gap > self.max_gap:
                self.max_gap = gap
        self.last = t
        self.ok += 1
        if state & protocol.ST_LINE_LOST:
            self.lost += 1
        if state & protocol.ST_TURN_AHEAD:
            self.turn += 1

    def fps(self):
        if not self.start or self.last is None or self.last <= self.start:
            return 0.0
        return (self.ok - 1) / (self.last - self.start)


def show(t, angle, state, st):
    line = "[%7.1f°] %-10s %s" % (
        angle / 10.0, protocol.decode_state(state),
        " ".join("%02X" % b for b in protocol.build_frame(angle, state)))
    print(line)


def summary(st):
    print("-" * 56)
    print("好的帧 %d，坏的帧 %d，帧率 %.1f Hz，最大间隔 %.0f ms"
          % (st.ok, st.bad, st.fps(), st.max_gap * 1000.0))
    print("丢线帧 %d，弯中帧 %d" % (st.lost, st.turn))
    if st.max_gap > 0.2:
        print("!! 出现过超过 200ms 的断流，主控会因此停车")
    if st.bad:
        print("!! 有坏帧：检查波特率、共地、TX/RX 是否接反")


def main():
    _utf8_stdout()

    ap = argparse.ArgumentParser(description="看 OpenMV → 主控 的串口链路")
    ap.add_argument("--port", help="串口名，例如 COM6")
    ap.add_argument("--baud", type=int, default=115200)
    ap.add_argument("--file", help="回放 .bin 文件")
    ap.add_argument("--rate", type=float, default=25.0, help="回放速率 Hz")
    ap.add_argument("--verbose", action="store_true", help="每帧都打印")
    args = ap.parse_args()

    parser = protocol.Parser()
    st = Stats()

    # ---------------- 回放 ----------------
    if args.file:
        with open(args.file, "rb") as fh:
            data = fh.read()
        # 回放时用「名义 25Hz」的虚拟时间轴统计，这样帧率和间隔才有意义；
        # --rate 0 表示尽快跑完（不 sleep），但统计仍按 25Hz 算。
        simulate = args.rate > 0
        period = (1.0 / args.rate) if simulate else (1.0 / 25.0)
        t0 = time.perf_counter()
        n = 0
        for b in data:
            r = parser.feed(b)
            if r is None:
                continue
            n += 1
            t = t0 + n * period
            st.add(t, r[1])
            if args.verbose:
                show(t, r[0], r[1], st)
            if simulate:
                dt = t - time.perf_counter()
                if dt > 0:
                    time.sleep(dt)
        summary(st)
        return 0

    # ---------------- 实时 ----------------
    if not args.port:
        ap.error("要么给 --port，要么给 --file")
    from serial_port import open_port, PortError
    try:
        port = open_port(args.port, args.baud)
    except PortError as exc:
        print(exc)
        return 1
    print("监听 %s @ %d ......" % (args.port, args.baud))

    last_report = time.perf_counter()
    last_state = None
    try:
        while True:
            data = port.read(64)
            now = time.perf_counter()
            for b in data:
                # Python3 下 serial 给的是 int；老版本给的是 bytes
                if not isinstance(b, int):
                    b = ord(b)
                r = parser.feed(b)
                if r is None:
                    continue
                st.bad = parser.frames_bad
                st.add(now, r[1])
                if r[1] != last_state:
                    last_state = r[1]
                    print("状态变化 → %s" % protocol.decode_state(r[1]))
                if args.verbose:
                    show(now, r[0], r[1], st)

            if now - last_report >= 1.0:
                last_report = now
                print("%5.1f Hz  ok=%-6d bad=%-4d ang=%6.1f°  %s" % (
                    st.fps(), st.ok, st.bad, parser.angle / 10.0,
                    protocol.decode_state(parser.state)))
    except KeyboardInterrupt:
        pass
    finally:
        port.close()
        summary(st)
    return 0


if __name__ == "__main__":
    sys.exit(main())
