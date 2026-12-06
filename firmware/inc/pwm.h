/**
 * @file    pwm.h
 * @brief   TIM1 四路 PWM（20kHz，占空比 0~1000）
 */
#ifndef PWM_H
#define PWM_H

#include <stdint.h>

void pwm_init(void);

/** ch: 0~3 对应 M1~M4，duty: 0~1000 */
void pwm_set(uint8_t ch, uint16_t duty);

/** 四路一起关掉（急停用） */
void pwm_all_off(void);

#endif /* PWM_H */
