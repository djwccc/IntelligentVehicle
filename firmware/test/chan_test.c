/**
 * @file    chan_test.c
 * @brief   单个通道测试：A 通道转一下，B 通道转一下，轮流来
 *
 * 用途：当「只有一个轮子不转」时，分清到底是哪个通道坏了。
 *
 * 和 motor_test.c 一样，这个固件故意写得笨：
 *   - 不切 PLL，直接用复位后的 HSI 8MHz
 *   - 不开中断、不用编码器、不用 PID、不初始化串口
 *   - 全部直接写寄存器
 *
 * 时序（一轮 10 秒，循环）：
 *   0.0s  LED 闪 3 下            —— 已上电
 *   3.0s  A 通道（右轮）转 2.5s  —— LED 亮
 *   5.5s  停 2.0s                —— LED 灭
 *   7.5s  B 通道（左轮）转 2.5s  —— LED 灭（靠时间区分）
 *  10.0s  停 2.0s                —— LED 灭
 *
 * 判断方法：
 *   A 段转、B 段不转  -> B 通道有问题（PA8 / PB12 / PB13 / BO1 BO2）
 *   B 段转、A 段不转  -> A 通道有问题（PA9 / PB14 / PB15 / AO1 AO2）
 *   两段都转          -> 硬件没问题，问题在上层固件
 *   两段都不转        -> 公共部分：VM 电源、GND、STBY、或者根本没烧进去
 */
#include <stdint.h>
#include "stm32f103_regs.h"

/* A 通道（右轮）：PWM=PA9，方向=PB14/PB15
 * B 通道（左轮）：PWM=PA8，方向=PB12/PB13
 * LED：PC13，低电平点亮
 */
#define DIR_R_FWD()   do { GPIOB->BSRR = (1UL << 14); GPIOB->BRR = (1UL << 15); } while (0)
#define DIR_L_FWD()   do { GPIOB->BSRR = (1UL << 12); GPIOB->BRR = (1UL << 13); } while (0)
#define LED_ON()      do { GPIOC->BRR  = (1UL << 13); } while (0)
#define LED_OFF()     do { GPIOC->BSRR = (1UL << 13); } while (0)

static void delay_loops(volatile uint32_t n)
{
    for (volatile uint32_t i = 0; i < n; i++) { }
}

/* HSI 8MHz 下大约 1 秒（保守值，快慢不影响判断） */
static void delay_1s(void)
{
    delay_loops(3000000UL);
}

int main(void)
{
    RCC->APB2ENR |= RCC_APB2ENR_IOPAEN | RCC_APB2ENR_IOPBEN |
                    RCC_APB2ENR_IOPCEN | RCC_APB2ENR_TIM1EN;

    /* PA8 / PA9：复用推挽 50MHz（TIM1_CH1 / CH2） */
    GPIOA->CRH = (GPIOA->CRH & ~0x000000FFUL) | 0x000000BBUL;

    /* PB12~PB15：推挽输出 2MHz（两个通道的方向脚） */
    GPIOB->CRH = (GPIOB->CRH & ~0xFFFF0000UL) | 0x22220000UL;

    /* PB2：推挽输出并拉高（万一 STBY 接在 PB2 上也能打开） */
    GPIOB->CRL = (GPIOB->CRL & ~0x00000F00UL) | 0x00000200UL;
    GPIOB->BSRR = (1UL << 2);

    /* PC13：推挽输出 2MHz（LED，低电平亮） */
    GPIOC->CRH = (GPIOC->CRH & ~0x00F00000UL) | 0x00200000UL;
    LED_OFF();

    /* 两个方向脚先都设成「正转」 */
    DIR_L_FWD();
    DIR_R_FWD();

    /* TIM1：20kHz PWM（8MHz / 400） */
    TIM1->CR1   = 0;
    TIM1->PSC   = 0;
    TIM1->ARR   = 399;
    TIM1->RCR   = 0;
    TIM1->CCMR1 = TIM_CCMR1_OC1M_PWM1 | TIM_CCMR1_OC1PE |
                  TIM_CCMR1_OC2M_PWM1 | TIM_CCMR1_OC2PE;
    TIM1->CCER  = TIM_CCER_CC1E | TIM_CCER_CC2E;
    TIM1->BDTR  = TIM_BDTR_MOE;         /* 高级定时器必须开 MOE */
    TIM1->CCR1  = 0;                    /* CH1 → PA8 → 左轮 */
    TIM1->CCR2  = 0;                    /* CH2 → PA9 → 右轮 */
    TIM1->EGR   = TIM_EGR_UG;
    TIM1->CR1   = TIM_CR1_ARPE | TIM_CR1_CEN;

    const uint16_t duty = 240;          /* 240/400 = 60% */

    /* 上电先闪 LED 三下，确认程序在跑 */
    for (int i = 0; i < 3; i++) {
        LED_ON();
        delay_loops(400000UL);
        LED_OFF();
        delay_loops(400000UL);
    }

    for (;;) {
        /* --- 停顿 1 秒，让观察者准备好 --- */
        TIM1->CCR1 = 0;
        TIM1->CCR2 = 0;
        delay_1s();

        /* --- A 通道（右轮）单独转 2.5 秒，LED 亮 --- */
        LED_ON();
        TIM1->CCR2 = duty;
        delay_loops(7500000UL);
        TIM1->CCR2 = 0;
        LED_OFF();

        /* --- 停 2 秒 --- */
        delay_loops(6000000UL);

        /* --- B 通道（左轮）单独转 2.5 秒，LED 灭 --- */
        TIM1->CCR1 = duty;
        delay_loops(7500000UL);
        TIM1->CCR1 = 0;

        /* --- 停 2 秒 --- */
        delay_loops(6000000UL);
    }
}
