/**
 * @file    motor_test.c
 * @brief   最粗暴的电机测试：不配时钟、不开中断、不用编码器、不用 PID
 *
 * 这个固件故意写得「笨」：
 *   - 不切 PLL，直接用复位后的 HSI 8MHz（晶振坏了也能跑）
 *   - 不开 SysTick、不初始化串口、不碰编码器和 PID
 *   - 全部直接写寄存器，只有几十行
 *
 * 它做的事：上电后让左右两个轮子以 60% 占空比一直前进，转 3 秒、停 1 秒、
 * 再转，如此循环。方向脚固定为「正转」。
 *
 * 判断方法：
 *   轮子转了        -> 电机、TB6612、PWM 引脚全都没问题，问题在上层代码
 *   不转但 PA8 有电压 -> 驱动或电机的问题（不是程序）
 *   不转且 PA8 是 0V -> 芯片根本没在跑这个程序（BOOT0 / 烧错文件 / 没供电）
 */
#include <stdint.h>
#include "stm32f103_regs.h"

/* 粗略延时：HSI 8MHz 下，一千万次大约 3 秒（保守值，快慢无所谓） */
static void delay_loops(volatile uint32_t n)
{
    for (volatile uint32_t i = 0; i < n; i++) { }
}

int main(void)
{
    /* --- 1. 开时钟：GPIOA、GPIOB、TIM1 全在 APB2 上 --- */
    RCC->APB2ENR |= RCC_APB2ENR_IOPAEN | RCC_APB2ENR_IOPBEN | RCC_APB2ENR_TIM1EN;

    /* --- 2. PA8 / PA9 配成复用推挽 50MHz（TIM1_CH1 / CH2 的默认引脚）--- */
    GPIOA->CRH = (GPIOA->CRH & ~0x000000FFUL) | 0x000000BBUL;

    /* --- 3. PB12~PB15 配成推挽输出 2MHz（两台电机的方向脚）--- */
    GPIOB->CRH = (GPIOB->CRH & ~0xFFFF0000UL) | 0x22220000UL;

    /* --- 4. PB2 拉高：万一 STBY 接在 PB2 上，也能把驱动打开 --- */
    GPIOB->CRL = (GPIOB->CRL & ~0x00000F00UL) | 0x00000200UL;
    GPIOB->BSRR = (1UL << 2);

    /* --- 5. 方向：两个轮子都设成「正转」---
     *   左轮 = B 通道：BIN1(PB12)=1, BIN2(PB13)=0
     *   右轮 = A 通道：AIN1(PB14)=1, AIN2(PB15)=0
     */
    GPIOB->BSRR = (1UL << 12) | (1UL << 14);          /* 置高 */
    GPIOB->BRR  = (1UL << 13) | (1UL << 15);          /* 置低 */

    /* --- 6. TIM1 输出 20kHz PWM --- *
     *   8MHz / (399 + 1) = 20kHz
     */
    TIM1->CR1   = 0;
    TIM1->PSC   = 0;
    TIM1->ARR   = 399;
    TIM1->RCR   = 0;

    /* CH1/CH2：PWM 模式 1 + 预装载 */
    TIM1->CCMR1 = TIM_CCMR1_OC1M_PWM1 | TIM_CCMR1_OC1PE |
                  TIM_CCMR1_OC2M_PWM1 | TIM_CCMR1_OC2PE;

    TIM1->CCER  = TIM_CCER_CC1E | TIM_CCER_CC2E;

    /* TIM1 是高级定时器：不开 MOE 引脚不出波形，这是最常见的坑 */
    TIM1->BDTR  = TIM_BDTR_MOE;

    TIM1->CCR1  = 0;
    TIM1->CCR2  = 0;

    TIM1->EGR   = TIM_EGR_UG;                          /* 装载预分频/重装载值 */
    TIM1->CR1   = TIM_CR1_ARPE | TIM_CR1_CEN;          /* 启动计数 */

    /* --- 7. 死循环：转 3 秒，停 1 秒 --- */
    const uint32_t duty_on = 240;                      /* 240/400 = 60% */
    for (;;) {
        TIM1->CCR1 = (uint16_t) duty_on;               /* 右轮 */
        TIM1->CCR2 = (uint16_t) duty_on;               /* 左轮 */
        delay_loops(10000000UL);

        TIM1->CCR1 = 0;
        TIM1->CCR2 = 0;
        delay_loops(3000000UL);
    }
}
