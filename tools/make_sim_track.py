#!/usr/bin/env python3
"""生成「模拟赛道」图片：拿摄像头对着屏幕当赛道用。

三个原则（按现场反馈改过几轮）：
  * **宽**：车道底部占满画面绝大部分，接近真车 50cm 车道贴近看的效果；
  * **直**：边线是笔直的（只有轻微透视收窄，没有圆弧、没有弯折）；
  * **单一变量**：每张图只表达一件事——居中 / 偏了 / 该拐了。

所有图 1600x1200（4:3，正好是 QQVGA 160x120 的 10 倍放大）。

用法：
    python tools/make_sim_track.py
输出（tools/sim/）：
    straight.png      正中直道
    offset_left.png   车道偏左（车偏在赛道右边，该往左修）
    offset_right.png  车道偏右
    turn_left.png     该往左拐（整条车道左倾 16°）
    turn_right.png    该往右拐
"""

import math
import os

from PIL import Image, ImageDraw

W, H = 1600, 1200
HW_BOTTOM = 720.0       # 底部半宽（越大越"宽"）
HW_TOP = 720.0          # 顶部半宽（只轻微收窄，保持"直"）
BORDER = 64             # 黑边宽度
BG = (236, 236, 236)
BLACK = (0, 0, 0)
OUT = os.path.join(os.path.dirname(os.path.abspath(__file__)), "sim")


def lane_points(angle_deg=0.0, offset=0.0, hw_bottom=HW_BOTTOM, hw_top=HW_TOP):
    """梯形车道中心线；offset 让近处平移、远处仍收敛到画面中心。

    这样"车偏在赛道一侧"才能体现在边线的倾斜上（真实透视也是这样）。
    """
    pts = []
    n = 60
    for i in range(n + 1):
        u = i / n                                   # 0 = 最近处，1 = 最远处
        y = (H + 120.0) - (H + 200.0) * u
        hw = hw_bottom + (hw_top - hw_bottom) * u
        cx = (W / 2 + offset) * (1.0 - u) + (W / 2) * u
        pts.append((cx, y, hw))

    if angle_deg:
        th = math.radians(angle_deg)
        ca, sa = math.cos(th), math.sin(th)
        px, py = W / 2, H
        rot = []
        for x, y, hw in pts:
            dx, dy = x - px, y - py
            rot.append((px + dx * ca - dy * sa, py + dx * sa + dy * ca, hw))
        pts = rot
    return pts


def _draw_lane(draw, pts):
    n = len(pts)
    nrm = []
    for i, (x, y, _hw) in enumerate(pts):
        if i == 0:
            ddx, ddy = pts[1][0] - x, pts[1][1] - y
        elif i == n - 1:
            ddx, ddy = x - pts[i - 1][0], y - pts[i - 1][1]
        else:
            ddx, ddy = pts[i + 1][0] - pts[i - 1][0], pts[i + 1][1] - pts[i - 1][1]
        ln = math.hypot(ddx, ddy) or 1.0
        nrm.append((-ddy / ln, ddx / ln))

    left, right = [], []
    for (x, y, hw), (nx, ny) in zip(pts, nrm):
        left.append((x + nx * hw, y + ny * hw))
        right.append((x - nx * hw, y - ny * hw))

    for edge, sgn in ((left, 1.0), (right, -1.0)):
        outer = []
        for (x, y), (nx, ny) in zip(edge, nrm):
            outer.append((x + sgn * nx * BORDER, y + sgn * ny * BORDER))
        draw.polygon(outer + edge[::-1], fill=BLACK)

    draw.polygon(left + right[::-1], fill=BG)


def render(pts, name):
    img = Image.new("RGB", (W, H), BG)
    _draw_lane(ImageDraw.Draw(img), pts)
    path = os.path.join(OUT, name)
    img.save(path)
    print("saved", path)


def main():
    os.makedirs(OUT, exist_ok=True)
    render(lane_points(), "straight.png")
    render(lane_points(offset=-80.0, hw_bottom=660.0, hw_top=660.0), "offset_left.png")
    render(lane_points(offset=+80.0, hw_bottom=660.0, hw_top=660.0), "offset_right.png")
    render(lane_points(angle_deg=-14.0, hw_bottom=690.0, hw_top=690.0), "turn_left.png")
    render(lane_points(angle_deg=+14.0, hw_bottom=690.0, hw_top=690.0), "turn_right.png")


if __name__ == "__main__":
    main()
