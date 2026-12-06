/**
 * @file    motor.c
 * @brief   TB6612 驱动（每块板一片，两个通道）
 *
 * 真值表（TB6612）：
 *   IN1=1 IN2=0  → 正转
 *   IN1=0 IN2=1  → 反转
 *   IN1=0 IN2=0  → 停止（滑行）
 *   IN1=1 IN2=1  → 刹车（短接）
 */
#include "motor.h"
#include "config.h"
#include "pwm.h"
#include "stm32f103_regs.h"

typedef struct {
    uint32_t in1;
    uint32_t in2;
    int8_t   sign;      /* 安装方向修正 */
} motor_cfg_t;

static const motor_cfg_t k_motors[MOTOR_COUNT] = {
    { PIN_L_IN1, PIN_L_IN2, MOTOR_DIR_SIGN_L },
    { PIN_R_IN1, PIN_R_IN2, MOTOR_DIR_SIGN_R },
};

void motor_init(void)
{
    pwm_init();
    motor_stop_all();
}

void motor_set(uint8_t idx, int16_t duty)
{
    if (idx >= MOTOR_COUNT) {
        return;
    }

    const motor_cfg_t *m = &k_motors[idx];
    int32_t d = (int32_t) duty * m->sign;

    if (d > PWM_MAX) {
        d = PWM_MAX;
    } else if (d < -PWM_MAX) {
        d = -PWM_MAX;
    }

    if (d > 0) {
        gpio_set(m->in1);
        gpio_reset(m->in2);
        pwm_set(idx, (uint16_t) d);
    } else if (d < 0) {
        gpio_reset(m->in1);
        gpio_set(m->in2);
        pwm_set(idx, (uint16_t) (-d));
    } else {
        gpio_reset(m->in1);
        gpio_reset(m->in2);
        pwm_set(idx, 0);
    }
}

void motor_stop_all(void)
{
    for (uint8_t i = 0; i < MOTOR_COUNT; i++) {
        gpio_reset(k_motors[i].in1);
        gpio_reset(k_motors[i].in2);
        pwm_set(i, 0);
    }
}

void motor_brake(uint8_t idx)
{
    if (idx >= MOTOR_COUNT) {
        return;
    }
    /* IN1=IN2=1：TB6612 把电机两端短接，转子和线圈形成制动回路。
     * 这才是「急停」，比滑行(IN1=IN2=0)停得快得多。 */
    gpio_set(k_motors[idx].in1);
    gpio_set(k_motors[idx].in2);
    pwm_set(idx, 0);
}

void motor_brake_all(void)
{
    for (uint8_t i = 0; i < MOTOR_COUNT; i++) {
        gpio_set(k_motors[i].in1);
        gpio_set(k_motors[i].in2);
        pwm_set(i, 0);
    }
}
