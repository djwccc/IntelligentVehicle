/**
 * @file    walk_main.c
 * @brief   保证能跑的「走一圈」固件：纯寄存器，不碰任何库代码
 *
 * 背景：motor_test 证明「轮子能转」，但 demo / stage 都在初始化中途停住。
 * 所以这个固件把依赖降到和 motor_test 一样低：
 *
 *   - 不切 PLL（保持复位后的 HSI 8MHz）
 *   - 不开 SysTick、不开任何中断
 *   - 不初始化串口、不碰编码器、不用 PID
 *   - 不调用 board.c / motor.c / pwm.c 里的任何函数
 *
 * 全部动作都用忙等计时，所以就算上层代码有毛病，它也一定能跑。
 *
 * 上电后的动作（循环）：
 *   前进 2 秒 → 停 0.4 秒 → 后退 2 秒 → 停 0.4 秒
 *   → 原地左转 1.5 秒 → 停 0.4 秒 → 原地右转 1.5 秒 → 停 0.8 秒 → 再来
 *
 * 编译：make walk          产物：build/walk/walk.hex
 * 烧录：make flash-walk
 */
#include <stdint.h>
#include "stm32f103_regs.h"

/* 忙等：HSI 8MHz 下 1e6 次大约 0.3 秒，只用来看得见 */
static void delay_loops(volatile uint32_t n)
{
    for (volatile uint32_t i = 0; i < n; i++) { }
}

#define D_100MS   340000UL
#define D_400MS   (4UL * D_100MS)
#define D_800MS   (8UL * D_100MS)
#define D_1500MS  (15UL * D_100MS)
#define D_2000MS  (20UL * D_100MS)

/* 占空比：ARR = 399，比较值 ÷ 400 就是占空比
 *   240 → 60%（默认，推力足）
 *   120 → 30%
 *    40 → 10%（很弱，多半推不动车，只适合架空看） */
#define DUTY 240

/** 初始化：和 motor_test 完全一样的顺序，只是把方向单独拎出来 */
static void hw_init(void)
{
    RCC->APB2ENR |= RCC_APB2ENR_IOPAEN | RCC_APB2ENR_IOPBEN | RCC_APB2ENR_TIM1EN;

    /* PA8 / PA9 = 复用推挽 50MHz（TIM1_CH1 / CH2） */
    GPIOA->CRH = (GPIOA->CRH & ~0x000000FFUL) | 0x000000BBUL;

    /* PB12~PB15 = 推挽输出 2MHz（方向脚） */
    GPIOB->CRH = (GPIOB->CRH & ~0xFFFF0000UL) | 0x22220000UL;

    /* PB2 = 推挽输出，拉高（万一 STBY 接在 PB2） */
    GPIOB->CRL = (GPIOB->CRL & ~0x00000F00UL) | 0x00000200UL;
    GPIOB->BSRR = (1UL << 2);

    /* TIM1：20kHz */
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

/**
 * 设定左右轮方向
 *   lf/rf: 1 = 该轮正转，-1 = 反转，0 = 停（IN1=IN2=0，滑行）
 *   左轮 = B 通道：BIN1=PB12 BIN2=PB13
 *   右轮 = A 通道：AIN1=PB14 AIN2=PB15
 */
static void set_dir(int lf, int rf)
{
    /* 先全部清零（滑行） */
    GPIOB->BRR = (1UL << 12) | (1UL << 13) | (1UL << 14) | (1UL << 15);

    if (lf > 0) {
        GPIOB->BSRR = (1UL << 12);
    } else if (lf < 0) {
        GPIOB->BSRR = (1UL << 13);
    }

    if (rf > 0) {
        GPIOB->BSRR = (1UL << 14);
    } else if (rf < 0) {
        GPIOB->BSRR = (1UL << 15);
    }
}

static void duty(uint16_t d)
{
    TIM1->CCR1 = d;
    TIM1->CCR2 = d;
}

/** 走一段：方向和占空比给好，等 ms 毫秒，然后停 */
static void run(int lf, int rf, uint32_t loops)
{
    set_dir(lf, rf);
    duty(DUTY);
    delay_loops(loops);
    duty(0);
    set_dir(0, 0);
    delay_loops(D_400MS);
}

int main(void)
{
    hw_init();

    /* 上电先安静 1 秒，方便把车放好 */
    delay_loops(D_100MS * 10);

    for (;;) {
        run(+1, +1, D_2000MS);      /* 前进 */
        run(-1, -1, D_2000MS);      /* 后退 */
        run(-1, +1, D_1500MS);      /* 原地左转 */
        run(+1, -1, D_1500MS);      /* 原地右转 */
        delay_loops(D_800MS);       /* 歇一下再来 */
    }
}
