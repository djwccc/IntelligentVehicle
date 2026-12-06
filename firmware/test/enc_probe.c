/**
 * @file    enc_probe.c
 * @brief   只读四个编码器引脚的电平，不启用任何定时器
 *
 * 用来分清两种完全不同的故障：
 *   (A) 编码器根本没信号到板子上（没接、没供电、接错脚）
 *   (B) 信号到板子了，但 TIM2/TIM3 的编码器模式没数到
 *
 * 这个固件把 PA0 / PA1 / PA6 / PA7 配成**普通 GPIO 输入上拉**，
 * 每 1ms 采一次电平，统计跳变次数，绝不碰 TIM2/TIM3。
 * 所以它看到的就是「引脚上真实发生了什么」。
 *
 * 用法：
 *   1. make encprobe
 *   2. 烧 build/encprobe/enc_probe.hex
 *   3. XCOM 接 PB6（TX）、GND，115200，不要勾十六进制显示
 *   4. **用手慢慢转轮子**，看数字变不变
 *
 * 输出：
 *   [enc] A0/L=1 B0/L=0 A1/R=1 B1/R=1  eL=0 eR=0
 *          └左轮A  └左轮B  └右轮A  └右轮B  └跳变次数
 *
 * 判读：
 *   - 手转左轮，A0/B0 在 0/1 之间变、eL 涨 → 左编码器信号到了板子，
 *     问题在定时器配置（那就是代码问题，我来改）。
 *   - 手转左轮，A0/B0 一直是 1 或一直是 0、eL=0 → 信号根本没到，
 *     问题在接线/供电/引脚号。
 */
#include <stdint.h>

#include "board.h"
#include "config.h"
#include "stm32f103_regs.h"
#include "uart.h"

#define ENC_PIN_LA  0U
#define ENC_PIN_LB  1U
#define ENC_PIN_RA  6U
#define ENC_PIN_RB  7U

#define PROBE_PRINT_MS  200U

/** 四个脚配成普通输入 + 内部上拉（MODE=00, CNF=10） */
static void probe_gpio_init(void)
{
    static const uint8_t pins[4] = { ENC_PIN_LA, ENC_PIN_LB, ENC_PIN_RA, ENC_PIN_RB };
    uint32_t crl;
    uint32_t pull = 0U;
    int i;

    RCC->APB2ENR |= RCC_APB2ENR_IOPAEN | RCC_APB2ENR_AFIOEN;
    (void) RCC->APB2ENR;

    crl = GPIOA->CRL;
    for (i = 0; i < 4; i++) {
        crl &= ~(0xFUL << (pins[i] * 4U));
        crl |=  (0x8UL << (pins[i] * 4U));   /* MODE=00 输入, CNF=10 上下拉 */
        pull |= (1UL << pins[i]);
    }
    GPIOA->CRL = crl;
    GPIOA->BSRR = pull;                      /* ODR=1 -> 上拉 */
}

static int pin_level(uint32_t pin)
{
    return (GPIOA->IDR & (1UL << pin)) ? 1 : 0;
}

int main(void)
{
    uint32_t t_next = 0U;
    uint32_t t_print;
    uint32_t e_l = 0U;
    uint32_t e_r = 0U;
    int      p_la, p_lb, p_ra, p_rb;

    board_clock_init();
    board_gpio_init();
    board_systick_init();
    uart_init();
    probe_gpio_init();

    p_la = pin_level(ENC_PIN_LA);
    p_lb = pin_level(ENC_PIN_LB);
    p_ra = pin_level(ENC_PIN_RA);
    p_rb = pin_level(ENC_PIN_RB);

    dbg_printf("\r\n[enc] raw pin probe (no timer, no motor)\r\n");
    dbg_printf("[enc] PA0=leftA PA1=leftB PA6=rightA PA7=rightB, turn a wheel by hand\r\n");

    t_print = millis();
    t_next  = t_print;

    for (;;) {
        uint32_t now = millis();
        int la, lb, ra, rb;

        if ((int32_t) (now - t_next) < 0) {
            continue;
        }
        t_next = now + 1U;                   /* 1ms 采样 */

        la = pin_level(ENC_PIN_LA);
        lb = pin_level(ENC_PIN_LB);
        ra = pin_level(ENC_PIN_RA);
        rb = pin_level(ENC_PIN_RB);

        if (la != p_la) { e_l++; p_la = la; }
        if (lb != p_lb) { e_l++; p_lb = lb; }
        if (ra != p_ra) { e_r++; p_ra = ra; }
        if (rb != p_rb) { e_r++; p_rb = rb; }

        if ((int32_t) (now - t_print) >= (int32_t) PROBE_PRINT_MS) {
            t_print = now;
            dbg_printf("[enc] t=%lu L=%d%d R=%d%d  eL=%lu eR=%lu\r\n",
                       (unsigned long) now,
                       la, lb, ra, rb,
                       (unsigned long) e_l, (unsigned long) e_r);
            e_l = 0U;
            e_r = 0U;
        }
    }
}
