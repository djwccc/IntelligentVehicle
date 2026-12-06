/**
 * @file    encoder.c
 * @brief   TIM2 / TIM3 硬件编码器模式
 */
#include "encoder.h"
#include "config.h"
#include "stm32f103_regs.h"
#include "board.h"

static const int8_t k_dir_sign[ENC_COUNT] = {
    ENC_DIR_SIGN_L, ENC_DIR_SIGN_R
};

static const TIM_TypeDef *k_tim[ENC_COUNT] = { TIM2, TIM3 };

/* 上一次的 CNT，用来算增量 */
static uint16_t s_last_cnt[ENC_COUNT];
static int32_t  s_total[ENC_COUNT];
static uint32_t s_rejected[ENC_COUNT];   /* 被当成噪声丢掉/截断的次数 */

static void tim_encoder_mode(TIM_TypeDef *tim)
{
    tim->CR1 = 0;
    tim->PSC = 0;
    tim->ARR = 0xFFFF;
    /* CC1S=01 把 CH1 映射到 TI1，CC2S=01 映射到 TI2 */
    tim->CCMR1 = TIM_CCMR1_CC1S_TI1 | TIM_CCMR1_CC2S_TI2;
    /* 输入滤波 0xF：电机干扰大时提高这个值 */
    tim->CCMR1 |= (0xFUL << 4) | (0xFUL << 12);
    tim->CCER = 0;                       /* 编码器模式内部会数双边沿 */
    tim->SMCR = TIM_SMCR_SMS_ENC3;       /* 编码器模式 3 = 4 倍频 */
    tim->CNT = 0;
    tim->CR1 = TIM_CR1_CEN;
}

void encoder_init(void)
{
    RCC->APB1ENR |= RCC_APB1ENR_TIM2EN | RCC_APB1ENR_TIM3EN;

    tim_encoder_mode(TIM2);
    tim_encoder_mode(TIM3);

    s_last_cnt[0] = (uint16_t) TIM2->CNT;
    s_last_cnt[1] = (uint16_t) TIM3->CNT;
    s_total[0] = 0;
    s_total[1] = 0;
}

int32_t encoder_delta(uint8_t idx)
{
    if (idx >= ENC_COUNT) {
        return 0;
    }

    uint16_t cnt = (uint16_t) k_tim[idx]->CNT;
    /* 16 位定时器会回绕，用有符号减法自动处理 */
    int32_t d = (int32_t) (int16_t) (cnt - s_last_cnt[idx]);
    s_last_cnt[idx] = cnt;

    /* 物理上不可能这么大的增量 → 一定是干扰（或编码器没供电、在数噪声）。
     * 截断并计数，别让一个假读数把 PID 打到满输出。 */
    if (d > ENC_DELTA_MAX) {
        d = ENC_DELTA_MAX;
        s_rejected[idx]++;
    } else if (d < -ENC_DELTA_MAX) {
        d = -ENC_DELTA_MAX;
        s_rejected[idx]++;
    }

    d *= k_dir_sign[idx];
    s_total[idx] += d;
    return d;
}

uint32_t encoder_rejected(uint8_t idx)
{
    return (idx < ENC_COUNT) ? s_rejected[idx] : 0;
}

int32_t encoder_total(uint8_t idx)
{
    return (idx < ENC_COUNT) ? s_total[idx] : 0;
}

float encoder_speed_mm_s(uint8_t idx)
{
    int32_t d = encoder_delta(idx);
    /* counts / 周期 → mm/s */
    float counts_per_s = (float) d * (1000.0f / (float) CONTROL_PERIOD_MS);
    return counts_per_s * MM_PER_CNT;
}
