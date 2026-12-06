# -*- coding: utf-8 -*-
"""
line_follow.py —— 从一帧灰度图里提取「线在哪」

做法是最朴素也最抗造的那种：三条横带 + 找最大的黑块 + 加权求中心。

    顶部  ┌──────────────┐   ← 远处：急弯时线先从这里消失
          │   ▓▓         │
    中部  │     ▓▓▓      │   ← 中间：过渡
          │       ▓▓▓    │
    底部  │        ▓▓▓▓  │   ← 近处：权重最大，决定车往哪打
          └──────────────┘
              中心线

不用边缘提取、不用霍夫变换的原因：50cm 宽的黑边、5cm 的黑块，
二值化之后每帧只有几百个黑像素，找色块比找边缘稳得多，也算得动。

只在 OpenMV 上跑（用了 image / sensor）。
"""

import sensor
import config


class LineSensor(object):
    def __init__(self):
        self.w = sensor.width()
        self.h = sensor.height()
        self.cx = self.w * 0.5

        # 比例 ROI → 像素 ROI（只算一次）
        self.rois = []
        for (rx, ry, rw, rh) in config.ROI_BANDS:
            self.rois.append((int(rx * self.w), int(ry * self.h),
                              int(rw * self.w), int(rh * self.h)))

        # 上一帧的结果，丢线时用来保持
        self.angle_deg = 0.0
        self.width_px = 0
        self.slope = 0
        self.lost = True
        self.top_lost = True
        self.dbg_centers = []      # [(cx, cy)]，IDE 里画图用

    # ------------------------------------------------------------
    def _band_center(self, img, roi):
        """在一条横带里找最大的黑块，返回 (cx, cy, w, pixels) 或 None。"""
        blobs = img.find_blobs([config.BLACK_THRESHOLD], roi=roi,
                               x_stride=2, y_stride=1,
                               pixels_threshold=config.MIN_BLOB_PIXELS,
                               area_threshold=config.MIN_BLOB_PIXELS,
                               merge=True, margin=6)
        if not blobs:
            return None
        best = blobs[0]
        for b in blobs:
            if b.pixels() > best.pixels():
                best = b
        return (best.cx(), best.cy(), best.w(), best.pixels())

    # ------------------------------------------------------------
    def update(self, img):
        """核心：输入一帧，输出特征字典。"""
        near = self._band_center(img, self.rois[0])
        mid = self._band_center(img, self.rois[1])
        far = self._band_center(img, self.rois[2])

        self.dbg_centers = [b[:2] for b in (near, mid, far) if b]

        # ---- 丢线判断：近处没线就是真丢了 ----
        self.lost = (near is None)
        self.top_lost = (far is None)

        if self.lost:
            # 保持上一帧的角度，别让角度突然归零（车会猛地回正）
            return self._result()

        # ---- 加权求横向中心 ----
        det = (near, mid, far)
        num = 0.0
        den = 0.0
        for b, wgt in zip(det, config.BAND_WEIGHTS):
            if b is None:
                continue
            num += (b[0] - self.cx) * wgt
            den += wgt
        offset_px = (num / den) if den > 0 else 0.0

        angle = offset_px * config.ANGLE_GAIN - config.ANGLE_OFFSET_DEG
        if abs(angle) < config.ANGLE_DEADBAND:
            angle = 0.0
        self.angle_deg = angle

        # ---- 线宽（近处黑块的像素宽），用来判断是不是路口/断线 ----
        self.width_px = near[2]

        # ---- 斜率：远处中心 - 近处中心的横向变化率 ----
        if (far is not None) and (mid is not None) and (near is not None):
            dy = near[1] - far[1]
            dx = far[0] - near[0]
            if dy > 4:
                self.slope = int(dx * 100.0 / dy)
            else:
                self.slope = 0
        else:
            # 远处看不见时，斜率无定义；用偏角的方向粗估，让状态机能判弯
            self.slope = int(angle * 120.0)

        return self._result()

    # ------------------------------------------------------------
    def _result(self):
        return {
            "angle": self.angle_deg,
            "width": self.width_px,
            "slope": self.slope,
            "lost": self.lost,
            "top_lost": self.top_lost,
        }

    # ------------------------------------------------------------
    def draw(self, img):
        """在帧上画调试信息（只在 IDE 里看，不影响识别）。"""
        for roi in self.rois:
            img.draw_rectangle(roi, color=128)
        img.draw_line((int(self.cx), 0, int(self.cx), self.h), color=128)
        for (cx, cy) in self.dbg_centers:
            img.draw_cross(cx, cy, color=255, size=4)
        img.draw_string(2, 2, "a=%d" % int(self.angle_deg), color=255, scale=1)
