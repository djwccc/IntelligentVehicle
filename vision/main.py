# -*- coding: utf-8 -*-
"""
main.py —— OpenMV 端主程序（在 OpenMV IDE 里直接运行这个文件）

流程：
    sensor.snapshot()
        └─► LineSensor.update()      找线，出 (angle, width, slope, lost)
                └─► TurnDetector.update()    状态机，出 state 字节
                        └─► protocol.build_frame()   6 字节
                                └─► UART3 每 40ms 发一次

接线（OpenMV → STM32）：
    OpenMV P4 (UART3 TX) → STM32 PA3 (USART2 RX)
    OpenMV P5 (UART3 RX) → STM32 PA2 (USART2 TX)   ← 现在用不到，先接着
    OpenMV GND           → STM32 GND               ← 必须共地，否则乱码
"""

import sensor
import time
from pyb import UART, LED

import config
import protocol
from line_follow import LineSensor
from state_machine import TurnDetector, decode


def setup_sensor():
    sensor.reset()
    sensor.set_pixformat(getattr(sensor, config.PIXFORMAT))
    sensor.set_framesize(getattr(sensor, config.FRAMESIZE))
    sensor.skip_frames(time=1500)          # 等自动曝光稳定

    # 手动曝光：一旦锁定，阈值就是常量，调好的参数不会因为车进阴影就失效
    if not config.AUTO_EXPOSURE:
        sensor.set_auto_exposure(False, exposure_us=config.EXPOSURE_US)
    if not config.AUTO_GAIN:
        sensor.set_auto_gain(False)
    if not config.AUTO_WHITEBAL:
        sensor.set_auto_whitebal(False)


def main():
    setup_sensor()

    uart = UART(config.UART_ID, config.UART_BAUDRATE)
    ls = LineSensor()
    det = TurnDetector()
    led = LED(1)

    # 上电闪三下：不用连电脑也知道程序跑起来了
    for _ in range(3):
        led.on()
        time.sleep_ms(80)
        led.off()
        time.sleep_ms(80)

    clock = time.clock()
    last_tx = time.ticks_ms()
    last_dbg = last_tx
    sent = 0

    while True:
        clock.tick()
        img = sensor.snapshot()

        feat = ls.update(img)
        state = det.update(feat["angle"], feat["slope"],
                           feat["lost"], feat["top_lost"])

        now = time.ticks_ms()

        # ---- 固定周期发送：25Hz ----
        if time.ticks_diff(now, last_tx) >= config.SEND_PERIOD_MS:
            last_tx = now
            frame = protocol.build_frame(int(feat["angle"] * 10.0), state)
            try:
                uart.write(frame)
                sent += 1
            except OSError:
                pass          # 串口偶尔写失败不要紧，下一帧继续

        # ---- 调试打印 ----
        if config.DEBUG_PRINT_PERIOD_MS:
            if time.ticks_diff(now, last_dbg) >= config.DEBUG_PRINT_PERIOD_MS:
                last_dbg = now
                print("a=%6.1f s=%5d w=%3d fps=%2d sent=%5d %s [%s]" % (
                    feat["angle"], feat["slope"], feat["width"],
                    clock.fps(), sent, decode(state), det.phase_name()))
                ls.draw(img)
                img.draw_string(2, 100, "fps %d" % clock.fps(),
                                color=255, scale=1)


# OpenMV IDE 的「运行」按钮会执行这里
main()
