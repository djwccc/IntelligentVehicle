/**
 * @file    spd_test.c
 * @brief   只测转速：给一个固定占空比，把两个轮子的实测速度打到调试口
 *
 * 用来回答一个问题：同一个占空比下，左轮和右轮到底差多少？
 *
 * 这块固件里没有协议、没有 PID、没有链路，唯一的作用是「让轮子以固定
 * 电压转起来，然后老老实实报告编码器读到多少」。所以看到的速度差异，
 * 只可能来自电机、减速箱、编码器或轮子，不可能是控制逻辑。
 *
 * 用法：
 *   两块板都烧同一个 hex（build/spdtest/spd_test.hex）。
 *   USB-TTL 接调试口：TX 不用接，RX 接板子 PB6(TX)，GND 共地。
 *   XCOM：115200 / 8N1 / 不勾十六进制显示。
 *
 * 输出长这样（每 200ms 一行）：
 *   [spd] t=1200 L=21c 324mm/s  R=18c 278mm/s  rj=0,0
 *           └ 时刻  └左轮计数  └左轮速度  └右轮…      └干扰计数
 *
 * 判读：
 *   - 两个轮子的 mm/s 差 10% 以内：正常，电机个体差异而已。
 *   - 差一倍甚至一个 0 一个几百：机械卡滞、编码器没接好，或者编码器
 *     接在了另一个轮子的引脚上（左右反了）。
 *   - rj 一直涨：编码器线在拾取干扰，或者编码器没供电。
 *   - 两边都是 0 但轮子在转：编码器没接 / 没供电 / 引脚接错。
 */
#include <stdint.h>

#include "board.h"
#include "config.h"
#include "encoder.h"
#include "motor.h"
#include "uart.h"

/** 测试占空比（千分比）：400 = 40% */
#define SPD_DUTY        400
/** 1 = 自己转起来；0 = 电机不动，只报告编码器（用手转轮子用） */
#ifndef SPD_DRIVE
#define SPD_DRIVE       1
#endif
/** 转多久 */
#define SPD_ON_MS       3000U
/** 停多久 */
#define SPD_OFF_MS      1200U
/** 打印间隔 */
#define SPD_PRINT_MS    200U

/** 每 10ms 的计数增量 -> mm/s */
static long cnt_to_mm_s(int32_t cnt)
{
    float v = (float) cnt * MM_PER_CNT * (1000.0f / (float) CONTROL_PERIOD_MS);

    if (v >= 0.0f) {
        return (long) (v + 0.5f);
    }
    return (long) (v - 0.5f);
}

int main(void)
{
    uint32_t t_next  = 0U;
    uint32_t t_print = 0U;
    uint32_t t_start;
    int32_t  dl = 0;
    int32_t  dr = 0;

    board_clock_init();
    board_gpio_init();
    board_systick_init();

    motor_init();       /* 先把电机停住 */
    encoder_init();
    uart_init();

    dbg_printf("\r\n[spd] wheel speed test: duty=%d/1000, on=%lums, off=%lums\r\n",
               SPD_DUTY,
               (unsigned long) SPD_ON_MS,
               (unsigned long) SPD_OFF_MS);
    dbg_printf("[spd] PB6 is TX at 115200. Compare L and R below.\r\n");

    t_start = millis();
    t_next  = t_start;
    t_print = t_start;

    for (;;) {
        uint32_t now = millis();

        if ((int32_t) (now - t_next) < 0) {
            continue;
        }
        t_next = now + CONTROL_PERIOD_MS;

        /* 转 3 秒、停 1.2 秒，循环——停下来那一下正好能看清读数 */
#if SPD_DRIVE
        if (((now - t_start) % (SPD_ON_MS + SPD_OFF_MS)) < SPD_ON_MS) {
            motor_set(0, SPD_DUTY);
            motor_set(1, SPD_DUTY);
            led_write(1);
        } else {
            motor_set(0, 0);
            motor_set(1, 0);
            led_write(0);
        }
#else
        /* 手转模式：电机完全断电，只读编码器 */
        motor_set(0, 0);
        motor_set(1, 0);
        led_write((((now - t_start) / 500U) & 1U) ? 1 : 0);
#endif

        /* 每 10ms 必须读一次：encoder_delta 是「自上次调用以来」的增量 */
        dl = encoder_delta(0);
        dr = encoder_delta(1);

        if ((int32_t) (now - t_print) >= (int32_t) SPD_PRINT_MS) {
            t_print = now;
            dbg_printf("[spd] t=%lu L=%ldc %ldmm/s  R=%ldc %ldmm/s  rj=%lu,%lu\r\n",
                       (unsigned long) now,
                       (long) dl, cnt_to_mm_s(dl),
                       (long) dr, cnt_to_mm_s(dr),
                       (unsigned long) encoder_rejected(0),
                       (unsigned long) encoder_rejected(1));
        }
    }
}
