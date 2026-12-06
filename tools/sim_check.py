#!/usr/bin/env python3
"""离线预演：把 tools/sim/*.png 当成 OpenMV 拍到的画面，算一遍
视觉端会输出什么角度、固件会把两个轮子给成多少速度。

目的：不用上车就能知道「这张图应该让车往哪边打方向」，
      免得拿着图在屏幕前猜。

注意：这里是对 vision_omv/main.py 的**近似复现**（get_regression
      用 PCA 主轴代替），真实数值以 OpenMV 串口打印的
      <ang,off,flag> 为准。用来对齐方向与量级，不用来标定。
"""

import glob
import os

import numpy as np
from PIL import Image

FRAME = (160, 120)
BLACK = 60                      # 视觉端 BLACK_THRESHOLD = (0, 60)
ROI_LEFT = (0, 90, 80, 30)      # x, y, w, h
ROI_RIGHT = (80, 90, 80, 30)
MIN_PIXELS = 50
ANGLE_PRE_WARN = 25.0

BASE_SPEED = 250.0              # config.h: STEER_BASE_SPEED = SPEED_MAX_MM_S
DIFF_PER_DEG = 2.0
DIFF_MAX = 100.0
DIFF_MIN_DEG = 1.5


def fit_roi(img, roi):
    """在 ROI 里拟合一条黑线，返回 (theta_deg 0~180, 中点x)；找不到返回 None。"""
    x, y, w, h = roi
    crop = np.asarray(img)[y:y + h, x:x + w].astype(np.int32)
    ys, xs = np.nonzero(crop < BLACK)
    if xs.size < MIN_PIXELS:
        return None
    pts = np.stack([xs.astype(float), ys.astype(float)], axis=1)
    pts -= pts.mean(axis=0)
    cov = np.cov(pts.T)
    evals, evecs = np.linalg.eigh(cov)
    d = evecs[:, int(np.argmax(evals))]
    theta = float(np.degrees(np.arctan2(d[1], d[0])) % 180.0)
    cx = float(xs.mean()) + x
    return theta, cx


def analyse(path):
    img = Image.open(path).convert("L").resize(FRAME, Image.BILINEAR)
    left = fit_roi(img, ROI_LEFT)
    right = fit_roi(img, ROI_RIGHT)

    raw_angle, flag = 0.0, 0
    if left and right:
        raw_angle = 90.0 - (left[0] + right[0]) / 2.0
        if abs(raw_angle) > ANGLE_PRE_WARN:
            flag = 2 if raw_angle > 0 else 1
    elif left:
        raw_angle = 90.0 - left[0]
        flag = 2
    elif right:
        raw_angle = 90.0 - right[0]
        flag = 1
    else:
        flag = 99

    ang = max(min(raw_angle, 45.0), -45.0)
    ang_out = int(ang * 0.7 + ang * 0.3)     # 静止时滤波器输出不变

    delta = max(min(DIFF_PER_DEG * ang_out, DIFF_MAX), -DIFF_MAX)
    if abs(ang_out) < DIFF_MIN_DEG:
        delta = 0.0
    # 固件里 omega = -delta/k，逆解 left = vx + delta、right = vx - delta
    return ang_out, flag, BASE_SPEED + delta, BASE_SPEED - delta


def main():
    here = os.path.dirname(os.path.abspath(__file__))
    files = sorted(glob.glob(os.path.join(here, "sim", "*.png")))
    if not files:
        print("没有图片，先跑 tools/make_sim_track.py")
        return
    print(f"{'图片':<18}{'ang':>6}{'flag':>6}{'左轮':>8}{'右轮':>8}   预期动作")
    print("-" * 62)
    for f in files:
        ang, flag, lw, rw = analyse(f)
        name = os.path.basename(f)
        if flag == 99:
            note = "丢线→盲转"
        elif ang > 1:
            note = "向右修正"
        elif ang < -1:
            note = "向左修正"
        else:
            note = "直行"
        print(f"{name:<18}{ang:>6}{flag:>6}{lw:>8.0f}{rw:>8.0f}   {note}")


if __name__ == "__main__":
    main()
