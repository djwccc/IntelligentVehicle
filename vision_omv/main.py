# -*- coding: utf-8 -*-
# =====================================================================
#  视觉A 的巡线脚本 —— OpenMV 5.0.0 兼容版
#
#  原始文件：test.end.2 - 副本(1).py（为老固件写的）
#  本文件只做「适配 5.0.0」，算法、参数、协议一律没改：
#    - get_regression() 不再接受 robust= 参数
#    - get_regression() 的返回值可能不是 line 对象（5.0 返回元组）
#    - 补了关自动曝光（否则换灯就丢线）
#    - 修了 send_str 未定义的小 bug
#
#  输出协议不变：<ang,off,flag>\n  50Hz，115200，P4(TX)
#    ang  正 = 车头偏右（需要往左打）
#    off  正 = 车偏赛道左侧（需要往右修正）
#    flag 0直道 1左锐角 2右锐角 3左直角 4右直角 99丢线
# =====================================================================

import sensor, image, time, math
from pyb import UART

# ================= 1. 摄像头初始化 =================
sensor.reset()
sensor.set_pixformat(sensor.GRAYSCALE)  # 灰度图
sensor.set_framesize(sensor.QQVGA)      # 160x120

# ================= 摄像头倒装时打开 =================
# 两块都要开（水平镜像 + 垂直翻转 = 旋转 180°），只开一个会让画面左右反，
# 线的左右判断全错，车会往反方向打。
# 硬件装正了就改成 False。
FLIP_180 = True
if FLIP_180:
    sensor.set_hmirror(True)
    sensor.set_vflip(True)

sensor.skip_frames(time=2000)           # 等稳定
sensor.set_auto_gain(False)             # 锁定增益
sensor.set_auto_whitebal(False)         # 锁定白平衡

# 关自动曝光：不关的话，车进阴影画面整体变黑，阈值 (0,60) 会整片判黑
try:
    sensor.set_auto_exposure(False, exposure_us=12000)
except Exception as e:
    print("set_auto_exposure 不支持，跳过：", e)

# ================= 2. 串口初始化 =================
# P4 = TX（接前桥 PA3），P5 = RX
uart = UART(3, 115200)

# ================= 3. 核心参数配置区 =================
BLACK_THRESHOLD = (0, 60)
ROI_LEFT = (0, 90, 80, 30)
ROI_RIGHT = (80, 90, 80, 30)

VIRTUAL_HALF_WIDTH = 37     # 一定要填你实测的值

FLAG_STRAIGHT = 0
FLAG_ACUTE_L = 1
FLAG_ACUTE_R = 2
FLAG_RIGHT_L = 3
FLAG_RIGHT_R = 4
FLAG_LOST = 99

ANGLE_PRE_WARN_THRESH = 25
LOST_COUNT_THRESH = 3

# 采样高度：ROI 是 y=90..120，取中间算中心
SAMPLE_Y = 105


# ================= 4. 兼容层（5.0 的关键） =================
# 老固件：line 对象，theta()/x1()/x2()/line() 都是「方法」，要加括号
# 5.0   ：名字一样，但变成了「属性」，加括号就报 'int' object isn't callable
# 所以这里统一用 _attr() 取：是方法就调用，是值就直接用。
def _attr(obj, name):
    v = getattr(obj, name, None)
    if v is None:
        return None
    if callable(v):
        try:
            return v()
        except TypeError:
            return None
    return v


def _num(v):
    return isinstance(v, (int, float))


def _theta(obj):
    """线的角度（0~180，0=水平）"""
    v = _attr(obj, "theta")
    if _num(v):
        return float(v)
    if isinstance(obj, (tuple, list)):
        if len(obj) == 4:                      # (x1,y1,x2,y2)
            x1, y1, x2, y2 = obj[0], obj[1], obj[2], obj[3]
            if x2 == x1:
                return 90.0
            t = math.degrees(math.atan2(y2 - y1, x2 - x1))
            return t + 180.0 if t < 0 else t
        if len(obj) >= 2:                      # (theta, rho)
            return float(obj[0])
    return 0.0


def _xmid(obj):
    """线在 SAMPLE_Y 高度处的横坐标"""
    # 1) (theta, rho) 元组
    if isinstance(obj, (tuple, list)) and len(obj) == 2:
        t = math.radians(float(obj[0]))
        rho = float(obj[1])
        c = math.cos(t)
        if abs(c) > 1e-6:
            return (rho - SAMPLE_Y * math.sin(t)) / c
        return 80.0

    # 2) 有 x1/x2（对象属性或 4 元组）
    x1 = _attr(obj, "x1")
    x2 = _attr(obj, "x2")
    y1 = _attr(obj, "y1")
    y2 = _attr(obj, "y2")
    if isinstance(obj, (tuple, list)) and len(obj) == 4:
        x1, y1, x2, y2 = obj[0], obj[1], obj[2], obj[3]

    if _num(x1) and _num(x2):
        if _num(y1) and _num(y2) and y2 != y1:
            k = float(SAMPLE_Y - y1) / float(y2 - y1)
            return x1 + k * (x2 - x1)
        return (x1 + x2) / 2.0

    # 3) 退化为 theta/rho 属性
    t = math.radians(_theta(obj))
    rho = _attr(obj, "rho")
    if _num(rho):
        c = math.cos(t)
        if abs(c) > 1e-6:
            return (rho - SAMPLE_Y * math.sin(t)) / c
    return 80.0


def _seg(obj):
    """变成 draw_line 要的 (x1,y1,x2,y2)"""
    v = _attr(obj, "line")
    if isinstance(v, (tuple, list)) and len(v) == 4:
        return (int(v[0]), int(v[1]), int(v[2]), int(v[3]))

    x1 = _attr(obj, "x1")
    y1 = _attr(obj, "y1")
    x2 = _attr(obj, "x2")
    y2 = _attr(obj, "y2")
    if _num(x1) and _num(x2) and _num(y1) and _num(y2):
        return (int(x1), int(y1), int(x2), int(y2))

    if isinstance(obj, (tuple, list)) and len(obj) == 4:
        return (int(obj[0]), int(obj[1]), int(obj[2]), int(obj[3]))

    # 实在取不到就画一条横线，绝不崩
    return (2, 92, 158, 118)


def _xmid_y(obj, y):
    t = math.radians(_theta(obj))
    rho = _attr(obj, "rho")
    if not _num(rho):
        return _xmid(obj)
    c = math.cos(t)
    if abs(c) < 1e-6:
        return 80.0
    return (rho - y * math.sin(t)) / c


def normalize_theta(t):
    if t < 0:
        t += 180
    return t


def draw_text(img, x, y, s, color=255):
    try:
        img.draw_string(x, y, s, color=color, scale=1)
        return
    except TypeError:
        pass
    try:
        img.draw_string((x, y), s, color=color, scale=1)
        return
    except TypeError:
        pass
    try:
        img.draw_string(x, y, s)
    except TypeError:
        pass


def draw_cross_at(img, x, y, color=150, size=5):
    """5.0 的 draw_cross 要求第一个参数是 (x, y) 元组，老固件是两个整数。"""
    try:
        img.draw_cross((int(x), int(y)), color=color, size=size)
        return
    except TypeError:
        pass
    try:
        img.draw_cross(int(x), int(y), color=color, size=size)
    except TypeError:
        pass


def get_state_str(flag):
    if flag == 0:
        return "STRAIGHT"
    if flag == 1:
        return "ACUTE LEFT"
    if flag == 2:
        return "ACUTE RIGHT"
    if flag == 3:
        return "RIGHT ANGLE L"
    if flag == 4:
        return "RIGHT ANGLE R"
    if flag == 99:
        return "LOST!"
    return "UNKNOWN"


# ================= 5. 变量初始化 =================
clock = time.clock()
frame_count = 0
lost_count = 0
last_angle = 0.0
last_center = 0.0
last_send_time = 0
send_str = "<0,0,0>\n"      # 修 bug：原来只在发送分支里定义
reported_type = False

# ================= 6. 主循环 =================
while (True):
    clock.tick()
    img = sensor.snapshot()

    img.draw_rectangle(ROI_LEFT, color=80)
    img.draw_rectangle(ROI_RIGHT, color=80)

    # 找线（去掉了 robust 参数）
    line_left = img.get_regression([BLACK_THRESHOLD], roi=ROI_LEFT)
    line_right = img.get_regression([BLACK_THRESHOLD], roi=ROI_RIGHT)

    # 第一次拿到结果时，把类型和内容打印出来，方便排错
    if not reported_type and (line_left or line_right):
        sample = line_left if line_left else line_right
        try:
            print("regression sample =", sample, "| len =", len(sample))
        except Exception:
            print("regression sample =", sample)
        reported_type = True

    raw_angle = 0.0
    raw_center = 0.0
    turn_flag = FLAG_STRAIGHT

    # 情况一：双线都在
    if line_left and line_right:
        t_l = normalize_theta(_theta(line_left))
        t_r = normalize_theta(_theta(line_right))
        raw_angle = 90 - (t_l + t_r) / 2.0

        x_l = _xmid(line_left)
        x_r = _xmid(line_right)
        raw_center = (x_l + x_r) / 2.0 - 80

        # 刚出弯突然看到双线：重置滤波历史，防止拖尾
        if lost_count > 0:
            last_angle = raw_angle
            last_center = raw_center

        lost_count = 0
        turn_flag = FLAG_STRAIGHT

        img.draw_line(_seg(line_left), color=255, thickness=2)
        img.draw_line(_seg(line_right), color=255, thickness=2)
        draw_cross_at(img, (x_l + x_r) / 2, SAMPLE_Y, color=255)

        if abs(raw_angle) > ANGLE_PRE_WARN_THRESH:
            turn_flag = FLAG_ACUTE_R if raw_angle > 0 else FLAG_ACUTE_L

    # 情况二：只有左线（右转，丢右线）
    elif line_left and not line_right:
        lost_count += 1
        img.draw_line(_seg(line_left), color=255, thickness=2)

        t_l = normalize_theta(_theta(line_left))
        raw_angle = 90 - t_l
        x_l = _xmid(line_left)
        raw_center = (x_l + VIRTUAL_HALF_WIDTH) - 80
        draw_cross_at(img, x_l + VIRTUAL_HALF_WIDTH, SAMPLE_Y, color=150)

        if t_l < 10:
            turn_flag = FLAG_RIGHT_R
        elif lost_count > LOST_COUNT_THRESH:
            turn_flag = FLAG_ACUTE_R

    # 情况三：只有右线（左转，丢左线）
    elif line_right and not line_left:
        lost_count += 1
        img.draw_line(_seg(line_right), color=255, thickness=2)

        t_r = normalize_theta(_theta(line_right))
        raw_angle = 90 - t_r
        x_r = _xmid(line_right)
        raw_center = (x_r - VIRTUAL_HALF_WIDTH) - 80
        draw_cross_at(img, x_r - VIRTUAL_HALF_WIDTH, SAMPLE_Y, color=150)

        if t_r > 170:
            turn_flag = FLAG_RIGHT_L
        elif lost_count > LOST_COUNT_THRESH:
            turn_flag = FLAG_ACUTE_L

    # 情况四：全丢线
    else:
        lost_count += 1
        turn_flag = FLAG_LOST
        raw_angle = 0
        raw_center = 0

    # ================= 滤波与限幅 =================
    error_angle = 0.7 * last_angle + 0.3 * raw_angle
    error_center = 0.7 * last_center + 0.3 * raw_center
    last_angle = error_angle
    last_center = error_center

    error_angle = max(min(error_angle, 45), -45)
    error_center = max(min(error_center, 60), -60)

    # ================= 串口定时发送 (50Hz) =================
    current_time = time.ticks_ms()
    if time.ticks_diff(current_time, last_send_time) >= 20:
        send_str = "<{},{},{}\n".format(int(error_angle), int(error_center), turn_flag)
        uart.write(send_str)
        last_send_time = current_time

    # ================= 屏幕显示（出错也不影响发送） =================
    try:
        draw_text(img, 2, 2, "S:" + get_state_str(turn_flag))
        draw_text(img, 2, 12, "Ang:{:>3}".format(int(error_angle)))
        draw_text(img, 60, 12, "Off:{:>3}".format(int(error_center)))
        draw_text(img, 2, 22, "Lost:{}".format(lost_count))
    except Exception as e:
        print("draw_text 失败（不影响串口）：", e)

    # ================= 终端打印 =================
    frame_count += 1
    if frame_count % 30 == 0:
        print("Sent: {} | FPS: {:.1f}".format(send_str.strip(), clock.fps()))
