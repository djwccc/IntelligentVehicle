/**
 * @file    stage_main.c
 * @brief   用轮子当指示灯的分阶段自检（第二版，7 个断点）
 *
 * 上一版只报到「时钟」就停了，说明问题在 board_gpio_init() 里面。
 * 这一版把 gpio 初始化拆成 4 段，每段结束都「哒」一下，这样能直接
 * 指到具体是哪几行。
 *
 * 上电后请数「哒」了几声（每声之间会停一下，方便数）：
 *
 *   1 声  裸 PWM 通了（程序在跑，PA8/PA9 + TIM1 没问题）
 *   2 声  board_clock_init() 返回了（晶振坏了会退回 8MHz，照样返回）
 *   3 声  APB2 端口时钟 + AFIO 重映射做完了
 *   4 声  PWM 脚 / 方向脚 / STBY 配完了
 *   5 声  编码器脚 / 串口脚 配完了
 *   6 声  LED / PWR / BKP 解锁做完了（board_gpio_init 的最后一步）
 *   7 声  SysTick 初始化完，而且 millis() 会涨
 *
 * 7 声之后：持续正转 3 秒 → 停 0.5 秒 → 持续反转 3 秒 → 停 → 循环
 *
 * 编译：make stage     产物：build/stage/stage.hex
 * 烧录：make flash-stage
 */
#include <stdint.h>
#include "stm32f103_regs.h"
#include "board.h"

/* 一声「哒」：转多久 / 停多久（用忙等，精确度无所谓） */
#define T_ON   2500000UL
#define T_OFF  4000000UL

static void loops(volatile uint32_t n)
{
    for (volatile uint32_t i = 0; i < n; i++) { }
}

/** 最原始的 PWM：不依赖 pwm.c，按 HSI 8MHz 算 ARR */
static void raw_pwm_init(void)
{
    RCC->APB2ENR |= RCC_APB2ENR_IOPAEN | RCC_APB2ENR_IOPBEN | RCC_APB2ENR_TIM1EN;

    GPIOA->CRH = (GPIOA->CRH & ~0x000000FFUL) | 0x000000BBUL;   /* PA8/PA9 AF 推挽 */
    GPIOB->CRH = (GPIOB->CRH & ~0xFFFF0000UL) | 0x22220000UL;   /* PB12~15 输出 */
    GPIOB->CRL = (GPIOB->CRL & ~0x00000F00UL) | 0x00000200UL;   /* PB2 输出 */
    GPIOB->BSRR = (1UL << 2);                                   /* STBY 拉高 */

    TIM1->CR1   = 0;
    TIM1->PSC   = 0;
    TIM1->ARR   = 399;
    TIM1->RCR   = 0;
    TIM1->CCMR1 = TIM_CCMR1_OC1M_PWM1 | TIM_CCMR1_OC1PE |
                  TIM_CCMR1_OC2M_PWM1 | TIM_CCMR1_OC2PE;
    TIM1->CCER  = TIM_CCER_CC1E | TIM_CCER_CC2E;
    TIM1->BDTR  = TIM_BDTR_MOE;
    TIM1->CCR1  = 0;
    TIM1->CCR2  = 0;
    TIM1->EGR   = TIM_EGR_UG;
    TIM1->CR1   = TIM_CR1_ARPE | TIM_CR1_CEN;
}

static void dir_forward(void)
{
    GPIOB->BSRR = (1UL << 12) | (1UL << 14);
    GPIOB->BRR  = (1UL << 13) | (1UL << 15);
}

static void dir_reverse(void)
{
    GPIOB->BSRR = (1UL << 13) | (1UL << 15);
    GPIOB->BRR  = (1UL << 12) | (1UL << 14);
}

static void raw_duty(uint16_t d)
{
    TIM1->CCR1 = d;
    TIM1->CCR2 = d;
}

/** 短促转一下 */
static void tick_once(void)
{
    dir_forward();
    raw_duty(240);
    loops(T_ON);
    raw_duty(0);
    loops(T_OFF);
}

/* 本地版 gpio 配置（和 board.c 里同一个做法，但拆开加断点）
 * 引脚编码：port_base | 引脚号(0~15) */
static void cfg_pin(uint32_t pin, uint32_t cnf, uint32_t mode)
{
    GPIO_TypeDef *port = (GPIO_TypeDef *) (pin & 0xFFFFFFF0UL);
    uint32_t idx = (uint32_t) (pin & 0xFUL);
    uint32_t cfg = ((cnf << 2) | mode) & 0xFUL;

    if (idx < 8) {
        port->CRL = (port->CRL & ~(0xFUL << (4 * idx))) | (cfg << (4 * idx));
    } else {
        port->CRH = (port->CRH & ~(0xFUL << (4 * (idx - 8)))) | (cfg << (4 * (idx - 8)));
    }
}

int main(void)
{
    /* ---------- 1. 裸 PWM ---------- */
    raw_pwm_init();
    tick_once();                                    /* 哒（1） */

    /* ---------- 2. 时钟 ---------- */
    board_clock_init();
    tick_once();                                    /* 哒（2） */

    /* ---------- 3. 端口时钟 + AFIO 重映射 ---------- */
    RCC->APB2ENR |= RCC_APB2ENR_AFIOEN | RCC_APB2ENR_IOPAEN |
                    RCC_APB2ENR_IOPBEN | RCC_APB2ENR_IOPCEN;
    {
        uint32_t mapr = AFIO->MAPR;
        mapr &= ~(0x7UL << 24);
        mapr |=  (0x2UL << 24);        /* 关 JTAG，留 SWD */
        mapr |=  (1UL << 2);           /* USART1 → PB6/PB7 */
        AFIO->MAPR = mapr;
    }
    tick_once();                                    /* 哒（3） */

    /* ---------- 4. PWM 脚 / 方向脚 / STBY ---------- */
    cfg_pin(0x40010800UL | 8UL, 0x2UL, 0x3UL);      /* PA8  AF 推挽 50M */
    cfg_pin(0x40010800UL | 9UL, 0x2UL, 0x3UL);      /* PA9  AF 推挽 50M */
    cfg_pin(0x40010C00UL | 12UL, 0x0UL, 0x2UL);     /* PB12 输出 2M */
    cfg_pin(0x40010C00UL | 13UL, 0x0UL, 0x2UL);     /* PB13 */
    cfg_pin(0x40010C00UL | 14UL, 0x0UL, 0x2UL);     /* PB14 */
    cfg_pin(0x40010C00UL | 15UL, 0x0UL, 0x2UL);     /* PB15 */
    cfg_pin(0x40010C00UL | 2UL, 0x0UL, 0x2UL);      /* PB2  */
    GPIOB->BSRR = (1UL << 2);
    tick_once();                                    /* 哒（4） */

    /* ---------- 5. 编码器脚 / 串口脚 ---------- */
    cfg_pin(0x40010800UL | 0UL, 0x2UL, 0x0UL);      /* PA0  上拉输入 */
    cfg_pin(0x40010800UL | 1UL, 0x2UL, 0x0UL);      /* PA1  */
    cfg_pin(0x40010800UL | 6UL, 0x2UL, 0x0UL);      /* PA6  */
    cfg_pin(0x40010800UL | 7UL, 0x2UL, 0x0UL);      /* PA7  */
    GPIOA->BSRR = 0x00C3UL;                         /* 拉高 ODR = 开上拉 */
    cfg_pin(0x40010800UL | 2UL, 0x2UL, 0x3UL);      /* PA2  AF 推挽 */
    cfg_pin(0x40010800UL | 3UL, 0x1UL, 0x0UL);      /* PA3  浮空输入 */
    cfg_pin(0x40010C00UL | 10UL, 0x2UL, 0x3UL);     /* PB10 AF 推挽 */
    cfg_pin(0x40010C00UL | 11UL, 0x1UL, 0x0UL);     /* PB11 浮空输入 */
    cfg_pin(0x40010C00UL | 6UL, 0x2UL, 0x3UL);      /* PB6  AF 推挽 */
    cfg_pin(0x40010C00UL | 7UL, 0x1UL, 0x0UL);      /* PB7  浮空输入 */
    tick_once();                                    /* 哒（5） */

    /* ---------- 6. LED / PWR / BKP ---------- */
    RCC->APB2ENR |= RCC_APB2ENR_IOPCEN;
    RCC->APB1ENR |= RCC_APB1ENR_PWREN | RCC_APB1ENR_BKPEN;
    PWR->CR |= PWR_CR_DBP;
    BKP->CR &= ~BKP_CR_TPE;
    cfg_pin(0x40011000UL | 13UL, 0x0UL, 0x2UL);     /* PC13 输出 */
    GPIOC->BSRR = (1UL << 13);                      /* 熄灭 */
    tick_once();                                    /* 哒（6） */

    /* ---------- 7. SysTick ---------- */
    board_systick_init();
    {
        uint32_t t0 = millis();
        loops(3000000UL);
        uint32_t t1 = millis();
        if (t1 <= t0) {
            /* millis 不涨：改成长鸣，和「哒」区分开 */
            dir_forward();
            raw_duty(240);
            for (;;) { }
        }
    }
    tick_once();                                    /* 哒（7） */

    /* ---------- 全部通过：正 3 秒 / 停 0.5 秒 / 反 3 秒 ---------- */
    for (;;) {
        dir_forward();
        raw_duty(240);
        delay_ms(3000);
        raw_duty(0);
        delay_ms(500);

        dir_reverse();
        raw_duty(240);
        delay_ms(3000);
        raw_duty(0);
        delay_ms(500);
    }
}
