/**
 * @file    encoder.h
 * @brief   两路编码器：TIM2=左轮，TIM3=右轮，硬件四倍频
 *
 * 每块板只驱动两个轮子，所以不再需要「第 4 路用 EXTI 软件解码」那套东西了
 * —— 那是单板四轮的临时方案。
 */
#ifndef ENCODER_H
#define ENCODER_H

#include <stdint.h>

#define ENC_COUNT   2       /* 0 = 左轮，1 = 右轮 */

void encoder_init(void);

/**
 * @brief  读取自上次调用以来的计数增量
 * @param  idx  0=左 1=右
 * @return 增量（已乘方向符号）
 */
int32_t encoder_delta(uint8_t idx);

/** 累计计数（上电以来） */
int32_t encoder_total(uint8_t idx);

/** 把增量换算成 mm/s（假设每次控制周期调用一次） */
float encoder_speed_mm_s(uint8_t idx);

/**
 * @brief 被判定为干扰而截断的次数（上电以来累计）
 *
 * 正常电机在 500mm/s 以内，10ms 最多 30 多个计数；
 * 这个数一直涨，说明编码器线在拾取干扰，或者编码器根本没供电。
 */
uint32_t encoder_rejected(uint8_t idx);

#endif /* ENCODER_H */
