/**
 * @file    pwm.c
 * @brief   TIM1 输出 20kHz PWM（本板只用 CH1/CH2，即两个轮子）
 *
 * TIM1 是高级定时器，除了开 CEN 还必须置 BDTR.MOE，否则引脚不出波形。
 * 这是新手最常踩的坑。
 *
 * 这里仍然把 4 个通道都使能了：board.c 只把 PA8/PA9 配成复用推挽，
 * CH3/CH4 的引脚没配，所以它们就算使能也不会往外输出。留着是为了
 * 以后想加舵机/第三个电机时不用改驱动层。
 *
 * 占空比对外统一用 0~PWM_MAX(1000)，内部按 ARR 换算成 CCR，
 * 这样主频从 72MHz 掉到 8MHz（晶振不起振）时，占空比的含义不变。
 */
#include "pwm.h"
#include "board.h"
#include "config.h"
#include "stm32f103_regs.h"

/** ARR + 1，换算 CCR 时用 */
static uint32_t s_period = PWM_ARR + 1UL;

void pwm_init(void)
{
    RCC->APB2ENR |= RCC_APB2ENR_TIM1EN;

    /* ARR 按实际主频算 20kHz：
     *   72MHz → 3599，晶振没起来退回 8MHz 时 → 399
     * 这样即使时钟降级，电机仍然工作在同样的 PWM 频率上。 */
    uint32_t arr = g_sysclk_hz / 20000UL;
    if (arr == 0) {
        arr = 1;
    }
    arr -= 1;
    s_period = arr + 1UL;

    TIM1->CR1 = 0;
    TIM1->PSC = 0;                          /* 不分频 */
    TIM1->ARR = (uint16_t) arr;
    TIM1->RCR = 0;

    /* CH1/CH2：PWM 模式 1 + 预装载 */
    TIM1->CCMR1 = TIM_CCMR1_OC1M_PWM1 | TIM_CCMR1_OC1PE |
                  TIM_CCMR1_OC2M_PWM1 | TIM_CCMR1_OC2PE;
    /* CH3/CH4：同上 */
    TIM1->CCMR2 = TIM_CCMR2_OC3M_PWM1 | TIM_CCMR2_OC3PE |
                  TIM_CCMR2_OC4M_PWM1 | TIM_CCMR2_OC4PE;

    TIM1->CCER = TIM_CCER_CC1E | TIM_CCER_CC2E | TIM_CCER_CC3E | TIM_CCER_CC4E;

    TIM1->BDTR = TIM_BDTR_MOE;              /* 关键：主输出使能 */

    TIM1->CCR1 = 0;
    TIM1->CCR2 = 0;
    TIM1->CCR3 = 0;
    TIM1->CCR4 = 0;

    TIM1->EGR = TIM_EGR_UG;                 /* 立刻把预装载值搬进影子寄存器 */
    TIM1->CR1 = TIM_CR1_ARPE | TIM_CR1_CEN;
}

/** 把 0~PWM_MAX 的占空比换算成当前 ARR 下的 CCR 值 */
static uint16_t duty_to_ccr(uint16_t duty)
{
    if (duty > PWM_MAX) {
        duty = PWM_MAX;
    }
    return (uint16_t) (((uint32_t) duty * s_period) / (PWM_MAX + 1UL));
}

void pwm_set(uint8_t ch, uint16_t duty)
{
    uint16_t ccr = duty_to_ccr(duty);

    switch (ch) {
    case 0: TIM1->CCR1 = ccr; break;
    case 1: TIM1->CCR2 = ccr; break;
    case 2: TIM1->CCR3 = ccr; break;
    case 3: TIM1->CCR4 = ccr; break;
    default: break;
    }
}

void pwm_all_off(void)
{
    TIM1->CCR1 = 0;
    TIM1->CCR2 = 0;
    TIM1->CCR3 = 0;
    TIM1->CCR4 = 0;
}
