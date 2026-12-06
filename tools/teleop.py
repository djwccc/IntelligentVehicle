# -*- coding: utf-8 -*-
"""
teleop.py —— 用键盘直接开小车（遥控模式）

    python tools/teleop.py --port COM5

    W / S   前进 / 后退
    A / D   向左平移 / 向右平移（麦轮横着走）
    Q / E   原地左转 / 原地右转
    空格    立刻停
    + / -   加速 / 减速
    X       退出（退出前会发一帧停车）

为什么这个工具很重要：
    在视觉还没做好之前，靠它就能把机械、接线、方向、编码器全部验证一遍。
    车能听键盘走，说明串口、协议、逆解、PID、电机全通了，剩下的只有视觉。

安全：
    1. 按键是「锁存」的：按一下 W 就一直前进，直到你按空格或别的方向。
    2. 松手不松手都没关系——固件里遥控帧 200ms 收不到就自动停，
       所以哪怕这个脚本被你直接关掉、USB 被拔掉，车也会停。
    3. 退出时（X 或 Ctrl+C）会先发 5 帧停车再关串口。
"""

import argparse
import os
import sys
import time

_HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, _HERE)

# Windows 控制台默认是 GBK，中文经常变乱码，统一改成 UTF-8 输出
try:
    sys.stdout.reconfigure(encoding="utf-8")
except Exception:
    pass

import protocol  # noqa: E402  (同目录的 tools/protocol.py)

# ----------------------------------------------------------------------
# 键盘输入：Windows 用 msvcrt，Linux/Mac 用 termios，都没有就只能用 --dry-run
# ----------------------------------------------------------------------
class WindowsKeys(object):
    def __init__(self):
        import msvcrt
        self._msvcrt = msvcrt

    def get(self):
        """没有按键就返回 None。"""
        m = self._msvcrt
        if not m.kbhit():
            return None
        ch = m.getwch()
        # 方向键/功能键会返回 '\x00' 或 '\xe0' 前缀，后面还有一个字节，丢掉
        if ch in ("\x00", "\xe0"):
            m.getwch()
            return None
        return ch.lower()

    def close(self):
        pass


class PosixKeys(object):
    def __init__(self):
        import termios
        import tty
        self._termios = termios
        self._tty = tty
        self._fd = sys.stdin.fileno()
        self._old = termios.tcgetattr(self._fd)
        tty.setcbreak(self._fd)

    def get(self):
        import select
        r, _, _ = select.select([sys.stdin], [], [], 0)
        if not r:
            return None
        return sys.stdin.read(1).lower()

    def close(self):
        self._termios.tcsetattr(self._fd, self._termios.TCSADRAIN, self._old)


class NoKeys(object):
    """没有交互终端：只能用 --script 之类的模式，这里给个空实现。"""

    def get(self):
        return None

    def close(self):
        pass


def open_keys():
    if sys.platform.startswith("win"):
        try:
            return WindowsKeys()
        except Exception:
            return NoKeys()
    try:
        return PosixKeys()
    except Exception:
        return NoKeys()


# ----------------------------------------------------------------------
class Command(object):
    """当前要发给车的指令。单位：vx/vy = mm/s，w = 度/秒。"""

    def __init__(self, speed, strafe, turn, duty=False, step=25):
        self.vx = 0
        self.vy = 0
        self.w = 0
        self.speed = speed
        self.strafe = strafe
        self.turn = turn
        self.duty = duty        # True = 数字是千分比占空比，不是 mm/s
        self.step = step        # +/- 每次调整多少
        self.dir = ""          # 当前按着哪个方向键（w/s/a/d/q/e）
        self.notice = ""       # 需要单独提示一句话（比如调档结果）

    def stop(self):
        self.dir = ""
        self.vx = 0
        self.vy = 0
        self.w = 0

    def _apply(self):
        """按「当前方向 + 当前速度档」重新算一次 vx/vy/w。

        变速必须走这里：以前只改 speed 而不重算 vx，所以跑动中按 +/- 毫无反应，
        要松手再按一次方向键才生效。
        """
        self.vx = self.vy = self.w = 0
        if self.dir == "w":
            self.vx = self.speed
        elif self.dir == "s":
            self.vx = -self.speed
        elif self.dir == "a":
            self.vy = self.strafe
        elif self.dir == "d":
            self.vy = -self.strafe
        elif self.dir == "q":
            self.w = self.turn
        elif self.dir == "e":
            self.w = -self.turn

    def key(self, ch):
        """处理一个按键，返回 False 表示要退出。"""
        if ch == "w":
            self.dir = "w"
            self._apply()
        elif ch == "s":
            self.dir = "s"
            self._apply()
        elif ch == "a":
            self.dir = "a"
            self._apply()
        elif ch == "d":
            self.dir = "d"
            self._apply()
        elif ch == "q":
            self.dir = "q"
            self._apply()
        elif ch == "e":
            self.dir = "e"
            self._apply()
        elif ch == " ":
            self.stop()
        elif ch == "+" or ch == "=":
            self.speed = min(1000 if self.duty else 500, self.speed + self.step)
            self.strafe = min(1000 if self.duty else 300, self.strafe + self.step)
            self.turn = min(120, self.turn + max(1, self.step // 2))
            self._apply()
            self.notice = self._notice_text()
        elif ch == "-" or ch == "_":
            self.speed = max(self.step, self.speed - self.step)
            self.strafe = max(self.step, self.strafe - self.step)
            self.turn = max(10, self.turn - max(1, self.step // 2))
            self._apply()
            self.notice = self._notice_text()
        elif ch == "x":
            return False
        return True

    def frame(self):
        return protocol.build_teleop_frame(self.vx, self.vy, self.w)

    def _notice_text(self):
        if self.duty:
            return "占空比档 -> %d‰ = %.1f%%（横移 %d‰，转向 %d 度/秒）" % (
                self.speed, self.speed / 10.0, self.strafe, self.turn)
        return "速度档 -> %d mm/s（横移 %d，转向 %d 度/秒）" % (
            self.speed, self.strafe, self.turn)

    def describe(self):
        def arrow():
            if self.vx > 0:
                return "前进"
            if self.vx < 0:
                return "后退"
            if self.vy > 0:
                return "左移"
            if self.vy < 0:
                return "右移"
            if self.w > 0:
                return "左转"
            if self.w < 0:
                return "右转"
            return "停"

        if self.duty:
            return "%-4s 占空比 %5.1f%%  vx=%4d‰ vy=%4d‰ w=%4d (档 %d‰)" % (
                arrow(), self.speed / 10.0, self.vx, self.vy, self.w, self.speed)
        return "%-4s vx=%4d vy=%4d w=%4d (速度档 %d)" % (
            arrow(), self.vx, self.vy, self.w, self.speed)


# ----------------------------------------------------------------------
def main():
    ap = argparse.ArgumentParser(description="键盘遥控小车（发送 AA 56 帧）")
    ap.add_argument("--port", help="串口，例如 COM5 或 /dev/ttyUSB0")
    ap.add_argument("--baud", type=int, default=115200)
    ap.add_argument("--period-ms", type=int, default=50, help="发送周期，默认 50ms(20Hz)")
    ap.add_argument("--speed", type=int, default=None, help="速度档：闭环模式是 mm/s，开环模式是千分比")
    ap.add_argument("--strafe", type=int, default=None, help="横移档（同上）")
    ap.add_argument("--turn", type=int, default=25, help="转向角速度 度/秒，默认 25")
    ap.add_argument("--duty", action="store_true",
                    help="按「千分比占空比」解释数字（固件必须也设 TELEOP_DUTY_MODE=1）")
    ap.add_argument("--step", type=int, default=None,
                    help="每次按 +/- 调整多少（默认闭环 25mm/s，开环 1%%；想更细可给 5）")
    ap.add_argument("--stdout", action="store_true", help="不连串口，把帧打到屏幕上")
    ap.add_argument("--list", action="store_true", help="列出本机所有串口就退出")
    ap.add_argument("--frames", type=int, default=0, help="只发这么多帧就退出（自测用）")
    args = ap.parse_args()

    # 开环（占空比）模式下默认值换一套：数字是千分比，步长 1% 更细
    if args.duty:
        step = args.step if args.step else 10
        if args.speed is None:
            args.speed = 100         # 10%，桌面空载时这个值通常能明显转起来
        if args.strafe is None:
            args.strafe = 100
    else:
        step = args.step if args.step else 25
        if args.speed is None:
            args.speed = 60          # mm/s
        if args.strafe is None:
            args.strafe = 50

    if args.list:
        from serial_port import list_ports
        ports = list_ports()
        if not ports:
            print("这台电脑现在一个串口都没有。USB-TTL 插上了吗？")
        else:
            print("本机串口：", ", ".join(ports))
            print("插拔一次 USB-TTL，看哪个 COM 会消失又出现，那个就是它。")
        return 0

    if not args.port and not args.stdout:
        ap.error("要么 --port COMx，要么 --stdout 自测，要么 --list 看有哪些口")

    print("teleop 启动中……（如果这行之后就没动静，说明卡在打开串口上）",
          flush=True)

    ser = None
    if args.port:
        from serial_port import open_port, PortError
        try:
            ser = open_port(args.port, args.baud)
        except PortError as exc:
            print(exc)
            print("（只想看看帧长什么样，可以加 --stdout）")
            return 2
        print("已打开 %s @ %d" % (args.port, args.baud), flush=True)

    print(__doc__, flush=True)
    if args.stdout:
        print("自测模式：不连串口，只打印帧\n", flush=True)

    cmd = Command(args.speed, args.strafe, args.turn, duty=args.duty, step=step)
    keys = open_keys()
    period = max(args.period_ms, 10) / 1000.0
    next_tx = time.time()
    sent = 0
    last_line = ""

    try:
        while True:
            # ---- 收键盘 ----
            while True:
                ch = keys.get()
                if ch is None:
                    break
                if not cmd.key(ch):
                    raise KeyboardInterrupt
                if cmd.notice:
                    # 调档必须给反馈，否则用户根本不知道有没有按到
                    sys.stdout.write("\r" + cmd.notice + "            \n")
                    sys.stdout.flush()
                    cmd.notice = ""
                    last_line = ""      # 让下面那行状态重新打一遍

            # ---- 定时发 ----
            now = time.time()
            if now >= next_tx:
                next_tx += period
                if next_tx < now:          # 落后太多就重新对齐，别补发一串
                    next_tx = now + period

                frame = cmd.frame()
                if ser is not None:
                    ser.write(frame)
                else:
                    sys.stdout.write(" ".join("%02X" % b for b in frame) + "\n")
                sent += 1

                line = cmd.describe()
                if line != last_line and ser is not None:
                    last_line = line
                    sys.stdout.write("\r" + line + "          ")
                    sys.stdout.flush()

                if args.frames and sent >= args.frames:
                    break

            time.sleep(0.002)   # 别把 CPU 跑满，也保证键盘响应够快

    except KeyboardInterrupt:
        pass
    finally:
        # ---- 退出前连发几帧停车，别让车带着指令停在原地 ----
        if ser is not None:
            try:
                stop = protocol.build_teleop_frame(0, 0, 0)
                for _ in range(5):
                    ser.write(stop)
                    time.sleep(0.02)
                ser.close()
            except Exception:
                pass
        keys.close()
        print("\n已退出，共发送 %d 帧（最后已发停车帧）" % sent)

    return 0


if __name__ == "__main__":
    sys.exit(main())
