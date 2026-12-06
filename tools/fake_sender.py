# -*- coding: utf-8 -*-
"""
fake_sender.py —— PC 端假数据发生器（视觉B 的核心工具）

在 OpenMV 还没接上、甚至还没调好的时候，就能让控制手开始调车。
这台电脑可以假装是两种东西：

  --mode vision（默认）  假装是 OpenMV，按 25Hz 给**前桥**发 6 字节视觉帧
  --mode link            假装是前桥，按 50Hz 给**后桥**发 8 字节链路帧
                         （后桥单独上电测试时用这个，不用等前桥做好）
  --mode teleop          假装是键盘：按 20Hz 给**前桥**发 9 字节遥控帧，
                         让车前进/后退/横移/原地转，用来验证机械和接线

用法：
    # 前桥：假装 OpenMV
    python tools/fake_sender.py --port COM5 --scenario turn

    # 后桥：假装前桥（默认 20ms = 50Hz）
    python tools/fake_sender.py --port COM6 --mode link --scenario turn

    # 前桥：假装键盘，让车原地前后左右走一遍（不用手动按）
    python tools/fake_sender.py --port COM5 --mode teleop --scenario walk

    # 没装 pyserial / 没接硬件：只把帧打印出来看看
    python tools/fake_sender.py --stdout --frames 30

    # 存成文件，给 monitor.py 回放
    python tools/fake_sender.py --out lap.bin --scenario lap

可用场景：
    vision/link : straight / turn / left / lost / lap / all
    teleop      : walk / forward / strafe / spin / square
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

import protocol  # noqa: E402

# ---- 和 firmware/inc/config.h 保持一致的几个常数 ----
# 只影响「假数据长什么样」，调车时以固件里的值为准。
SPEED_MAX = 500.0          # SPEED_MAX_MM_S
SPEED_MIN = 80.0           # SPEED_MIN_MM_S
SPEED_SCALE_TURN = 0.55    # SPEED_SCALE_TURN
SPEED_SCALE_LOST = 0.35    # SPEED_SCALE_LOST
STEER_GAIN = 0.020         # STEER_GAIN
STEER_LIMIT = 2.2          # STEER_LIMIT
K_MM = 140.0               # BODY_HALF_LENGTH_MM + BODY_HALF_WIDTH_MM

# 每种场景 = 一串 (持续毫秒, angle, state)
# angle 单位 0.1 度；state 用 protocol 里的位
SCENARIOS = {
    # 直道：角度在 ±1.5 度内小抖
    "straight": [(3000, 0, 0), (200, 12, 0), (200, -12, 0),
                 (3000, 0, 0), (200, 8, 0), (200, -8, 0)],

    # 右急弯：偏角爬升 → 进弯（降速）→ 出弯
    "turn": [(1500, 0, 0), (200, 150, 0), (200, 260, 0),
             (1500, 320, protocol.ST_TURN_AHEAD | protocol.ST_DIR_RIGHT),
             (600, 200, protocol.ST_TURN_AHEAD | protocol.ST_DIR_RIGHT),
             (300, 0, protocol.ST_TURN_DONE),
             (2000, 0, 0)],

    # 左急弯
    "left": [(1500, 0, 0), (200, -150, 0), (200, -260, 0),
             (1500, -320, protocol.ST_TURN_AHEAD | protocol.ST_DIR_LEFT),
             (600, -200, protocol.ST_TURN_AHEAD | protocol.ST_DIR_LEFT),
             (300, 0, protocol.ST_TURN_DONE),
             (2000, 0, 0)],

    # 丢线：车应当按上次方向盲转，900ms 后停车
    "lost": [(1000, 0, 0),
             (400, 300, protocol.ST_TURN_AHEAD | protocol.ST_DIR_RIGHT),
             (2500, 300, protocol.ST_LINE_LOST | protocol.ST_DIR_RIGHT),
             (2000, 0, 0)],

    # 跑一圈：直道 → 右弯 → 直道 → 左弯 → 直道
    "lap": ([(2000, 0, 0)]
            + [(1500, 300, protocol.ST_TURN_AHEAD | protocol.ST_DIR_RIGHT)]
            + [(300, 0, protocol.ST_TURN_DONE)]
            + [(2000, 0, 0)]
            + [(1500, -300, protocol.ST_TURN_AHEAD | protocol.ST_DIR_LEFT)]
            + [(300, 0, protocol.ST_TURN_DONE)]
            + [(2000, 0, 0)]),
}


def wheel_targets(angle, state):
    angle_deg = angle / 10.0

    vx = SPEED_MAX
    if state & protocol.ST_TURN_AHEAD:
        vx *= SPEED_SCALE_TURN
    if state & protocol.ST_LINE_LOST:
        vx = SPEED_MIN * SPEED_SCALE_LOST

    omega = -STEER_GAIN * angle_deg
    if omega > STEER_LIMIT:
        omega = STEER_LIMIT
    elif omega < -STEER_LIMIT:
        omega = -STEER_LIMIT

    wk = K_MM * omega
    return int(round(vx - wk)), int(round(vx + wk))


# ----------------------------------------------------------------------
# 遥控场景：一串 (持续毫秒, vx, vy, w)，vx/vy 单位 mm/s，w 单位 度/秒
# ----------------------------------------------------------------------
TELEOP_SCENARIOS = {
    # 把六个方向都走一遍：前 → 停 → 后 → 停 → 左移 → 停 → 右移 → 停 → 左转 → 右转
    "walk": [
        (1500, 200, 0, 0), (600, 0, 0, 0),
        (1500, -200, 0, 0), (600, 0, 0, 0),
        (1200, 0, 150, 0), (600, 0, 0, 0),
        (1200, 0, -150, 0), (600, 0, 0, 0),
        (1000, 0, 0, 45), (600, 0, 0, 0),
        (1000, 0, 0, -45), (600, 0, 0, 0),
    ],
    "forward": [(2000, 200, 0, 0), (600, 0, 0, 0)],
    "strafe": [(1500, 0, 150, 0), (600, 0, 0, 0),
               (1500, 0, -150, 0), (600, 0, 0, 0)],
    "spin": [(1200, 0, 0, 60), (600, 0, 0, 0),
             (1200, 0, 0, -60), (600, 0, 0, 0)],
    # 走一个正方形：前进 1.2s，右转约 90°，停一下，四遍
    "square": [(1200, 200, 0, 0), (900, 0, 0, -90), (300, 0, 0, 0)] * 4,
}


def expand_teleop(scenario, period_ms, speed=60, turn=25):
    """把遥控场景摊平成逐帧的 9 字节帧。

    speed / turn 是「基准值」，场景表里写的是 200mm/s 与 45度/秒 的量级，
    实际发出去会按 speed/200 与 turn/45 等比缩放，这样整套动作的快慢能一起调，
    动作之间的比例关系保持不变。
    """
    kv = float(speed) / 200.0
    kw = float(turn) / 45.0
    frames = []
    for (dur_ms, vx, vy, w) in TELEOP_SCENARIOS[scenario]:
        n = max(1, int(round(float(dur_ms) / period_ms)))
        vx2 = int(round(vx * kv))
        vy2 = int(round(vy * kv))
        w2 = int(round(w * kw))
        f = protocol.build_teleop_frame(vx2, vy2, w2)
        frames.extend([f] * n)
    return frames


def to_asc_frame(angle, state):
    """把本仓库的 (angle 0.1度, state) 转成视觉A的 ASCII 文本帧。

    视觉A的格式：<ang,off,flag>\\n
        ang  度，正 = 车头偏右（需要往左打）
        off  像素，正 = 车偏赛道左侧（需要往右修正）
        flag 0 直道 / 1 左锐角 / 2 右锐角 / 3 左直角 / 4 右直角 / 99 丢线

    注意符号相反：我们 angle 为正表示「线在右边，要往右打」，
    他们 ang 为正表示「车头偏右，要往左打」，所以这里要取反。
    """
    ang = int(round(-angle / 10.0))
    off = 0

    if state & protocol.ST_LINE_LOST:
        flag = 99
    elif state & protocol.ST_TURN_AHEAD:
        d = state & protocol.ST_DIR_MASK
        if d == protocol.ST_DIR_LEFT:
            flag = 1
        elif d == protocol.ST_DIR_RIGHT:
            flag = 2
        else:
            flag = 0
    else:
        flag = 0

    return ("<%d,%d,%d>\n" % (ang, off, flag)).encode("ascii")


def expand(scenario, period_ms, mode):
    """把 [(时长, angle, state)] 摊平成逐帧的帧列表。"""
    frames = []
    for (dur_ms, angle, state) in SCENARIOS[scenario]:
        n = max(1, int(round(float(dur_ms) / period_ms)))
        for _ in range(n):
            if mode == "link":
                l, r = wheel_targets(angle, state)
                frames.append(protocol.build_link_frame(l, r, state))
            elif mode == "ascii":
                frames.append(to_asc_frame(angle, state))
            else:
                frames.append(protocol.build_frame(angle, state))
    return frames


def main():
    ap = argparse.ArgumentParser(description="给智能小车某一块板发假帧")
    ap.add_argument("--port", help="串口名，例如 COM5 或 /dev/ttyUSB0")
    ap.add_argument("--baud", type=int, default=115200)
    ap.add_argument("--mode", default="vision", choices=["vision", "link", "teleop", "ascii"],
                    help="vision=假装OpenMV发给前桥(二进制)；link=假装前桥发给后桥；"
                         "teleop=假装键盘发给前桥；ascii=假装视觉A的OpenMV发文本帧")
    ap.add_argument("--scenario", default=None,
                    help="vision/link: straight turn left lost lap all；"
                         "teleop: walk forward strafe spin square all")
    ap.add_argument("--period-ms", type=int, default=None,
                    help="发帧周期；默认 vision 40ms(25Hz) / link 20ms(50Hz)")
    ap.add_argument("--repeat", type=int, default=1, help="整套场景重复几遍，0=无限")
    ap.add_argument("--speed", type=int, default=60,
                    help="teleop 场景的基准速度 mm/s，默认 60（原 200；想更慢填 30）")
    ap.add_argument("--turn", type=int, default=25,
                    help="teleop 场景的基准转向角速度 度/秒，默认 25（原 45）")
    ap.add_argument("--frames", type=int, default=0, help="只发多少帧，0=直到场景发完")
    ap.add_argument("--stdout", action="store_true", help="不串口，只 hex 打印")
    ap.add_argument("--out", help="把帧写到文件（给 monitor.py 回放）")
    args = ap.parse_args()

    if args.period_ms is None:
        if args.mode == "teleop":
            args.period_ms = 50
        elif args.mode in ("link", "ascii"):
            args.period_ms = 20       # 视觉A的 OpenMV 是 50Hz
        else:
            args.period_ms = 40

    period = args.period_ms / 1000.0

    # ---- 组帧 ----
    if args.mode == "teleop":
        if args.scenario is None:
            args.scenario = "walk"
        if args.scenario == "all":
            frames = []
            for k in ("walk", "forward", "strafe", "spin", "square"):
                frames += expand_teleop(k, args.period_ms, args.speed, args.turn)
        elif args.scenario in TELEOP_SCENARIOS:
            frames = expand_teleop(args.scenario, args.period_ms, args.speed, args.turn)
        else:
            ap.error("teleop 模式不认识场景 '%s'，可选：%s all"
                     % (args.scenario, " ".join(sorted(TELEOP_SCENARIOS))))
    else:
        if args.scenario is None:
            args.scenario = "lap"
        if args.scenario != "all" and args.scenario not in SCENARIOS:
            ap.error("不认识场景 '%s'，可选：%s all"
                     % (args.scenario, " ".join(sorted(SCENARIOS))))
        if args.scenario == "all":
            frames = []
            for k in sorted(SCENARIOS):
                frames += expand(k, args.period_ms, args.mode)
        else:
            frames = expand(args.scenario, args.period_ms, args.mode)

    if args.frames:
        frames = (frames * (args.frames // len(frames) + 1))[:args.frames]
    if args.repeat and args.repeat > 1:
        frames = frames * args.repeat

    head = {"link": "链路帧(→后桥)", "teleop": "遥控帧(→前桥)",
            "ascii": "ASCII 视觉帧(→前桥)"}.get(args.mode, "视觉帧(→前桥)")

    # ---- 只打印 ----
    if args.stdout:
        for f in frames:
            if args.mode == "ascii":
                print(f.decode("ascii").strip())
            else:
                print(" ".join("%02X" % b for b in f))
        print("# %d 帧%s，约 %.1f 秒" % (len(frames), head, len(frames) * period))
        return 0

    # ---- 写文件 ----
    if args.out:
        parent = os.path.dirname(os.path.abspath(args.out))
        if parent and not os.path.isdir(parent):
            os.makedirs(parent)
        with open(args.out, "wb") as fh:
            for f in frames:
                fh.write(f)
        print("已写入 %s：%d 帧%s，约 %.1f 秒"
              % (args.out, len(frames), head, len(frames) * period))
        return 0

    # ---- 真串口 ----
    if not args.port:
        ap.error("要么给 --port，要么用 --stdout / --out")
    from serial_port import open_port, PortError
    try:
        port = open_port(args.port, args.baud)
    except PortError as exc:
        print(exc)
        print("或者用 --stdout 只打印帧，用 --out 存文件。")
        return 1
    print("端口 %s 已打开，发%s，%d 帧 @ %dHz，Ctrl+C 停止"
          % (args.port, head, len(frames), int(round(1000.0 / args.period_ms))))

    n = 0
    t_next = time.perf_counter()
    try:
        while True:
            for f in frames:
                port.write(f)
                n += 1
                t_next += period
                dt = t_next - time.perf_counter()
                if dt > 0:
                    time.sleep(dt)
                elif dt < -0.5:      # 落后太多就重新对齐，别疯狂追帧
                    t_next = time.perf_counter()
                if n % 25 == 0:
                    print("\r已发 %d 帧  %s" % (
                        n, " ".join("%02X" % b for b in f)), end="")
            if args.repeat == 1:
                break
    except KeyboardInterrupt:
        pass
    finally:
        port.close()
        print("\n共发 %d 帧" % n)
    return 0


if __name__ == "__main__":
    sys.exit(main())
