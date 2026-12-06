/**
 * @file    demo_main.c
 * @brief   自走的演示固件：一接电就按固定动作表走，不接串口、不接视觉
 *
 * 用途：比赛前期最需要确认的一件事是「电机转不转、方向对不对、编码器和
 * PID 有没有闭起来」。这些跟串口、跟视觉、跟 PC13 都没关系，所以这里
 * 干脆全部不要：上电 → 等 1 秒 → 前进 → 停 → 后退 → 停 → 左转 → 停 →
 * 右转 → 停 → 再来一遍。
 *
 * 它跑的是和正式固件同样的 PID + 编码器闭环，只是目标速度是写死的。
 * 所以这个固件能走对，正式固件的底盘部分就等于验完了。
 *
 * 编译：make demo        产物：build/demo/demo.hex
 * 烧录：make flash-demo   （用 CubeProgrammer）
 */
#include "board.h"
#include "motor.h"
#include "encoder.h"
#include "pid.h"
#include "config.h"

/* 一帧动作：左右轮目标速度（mm/s，正数前进） + 持续毫秒数 */
typedef struct {
    int16_t left;
    int16_t right;
    uint16_t ms;
} step_t;

static const step_t k_steps[] = {
    /* 上电先停 1 秒：留出放车、架车的时间 */
    {    0,    0, 1000 },

    /* 前进 2.5 秒 */
    { DEMO_SPEED_MM_S, DEMO_SPEED_MM_S, 2500 },

    /* 停 0.6 秒（刹车，不是滑行，免得靠惯性继续跑） */
    {    0,    0,  600 },

    /* 后退 2.5 秒（速度绝对值小一些，后退不需要那么快） */
    { -DEMO_SPEED_MM_S * 3 / 4, -DEMO_SPEED_MM_S * 3 / 4, 2500 },

    {    0,    0,  600 },

    /* 原地左转：左轮后退、右轮前进（逆时针） */
    { -DEMO_SPEED_MM_S, DEMO_SPEED_MM_S, 1500 },

    {    0,    0,  600 },

    /* 原地右转：左轮前进、右轮后退（顺时针） */
    { DEMO_SPEED_MM_S, -DEMO_SPEED_MM_S, 1500 },

    /* 停 1 秒，然后从头再来 */
    {    0,    0, 1000 },
};

#define STEP_COUNT  ((int) (sizeof(k_steps) / sizeof(k_steps[0])))

static float clampf(float v, float lo, float hi)
{
    if (v < lo) return lo;
    if (v > hi) return hi;
    return v;
}

int main(void)
{
    /* --- 初始化：和正式固件同一条路，只是不开串口 --- */
    board_clock_init();
    board_gpio_init();
    board_systick_init();

    motor_init();          /* 先把电机配成停住 */
    encoder_init();

    /* 两路速度环。低速演示用 DEMO_PID_KI（比正式固件大，
     * 否则 20mm/s 这种目标要靠积分憋好几秒才推得动） */
    pid_t pid[2];
    pid_init(&pid[0], PID_KP, DEMO_PID_KI, PID_KD, PID_OUT_LIMIT);
    pid_init(&pid[1], PID_KP, DEMO_PID_KI, PID_KD, PID_OUT_LIMIT);

    int step = 0;
    uint32_t step_start = millis();
    uint32_t next_tick = millis();

    for (;;) {
        uint32_t now = millis();

        /* --- 换动作 --- */
        if ((uint32_t) (now - step_start) >= k_steps[step].ms) {
            step = (step + 1) % STEP_COUNT;
            step_start = now;

            /* 换动作时把 PID 的历史清掉，
             * 否则上一个动作的积分会带着车往前多冲一段 */
            pid_reset(&pid[0], 0.0f);
            pid_reset(&pid[1], 0.0f);

            if (k_steps[step].left == 0 && k_steps[step].right == 0) {
                motor_brake_all();      /* 停：短接刹车 */
            }
        }

        /* --- 10ms 控制周期 --- */
        if ((int32_t) (now - next_tick) >= 0) {
            next_tick += CONTROL_PERIOD_MS;
            if ((int32_t) (now - next_tick) > 0) {
                next_tick = now + CONTROL_PERIOD_MS;   /* 落后太多就重新对齐 */
            }

            /* 编码器测速（内部会清掉增量，所以每个周期只能调一次） */
            float v_left  = encoder_speed_mm_s(0);
            float v_right = encoder_speed_mm_s(1);

            if (k_steps[step].left == 0 && k_steps[step].right == 0) {
                /* 停车段：不跑 PID，保持短接刹车，免得闭环把刹车顶开 */
                motor_brake_all();
                pid_reset(&pid[0], 0.0f);
                pid_reset(&pid[1], 0.0f);
                (void) v_left;
                (void) v_right;
                continue;
            }

            float d_left  = pid_update(&pid[0], (float) k_steps[step].left,  v_left);
            float d_right = pid_update(&pid[1], (float) k_steps[step].right, v_right);

            motor_set(0, (int16_t) clampf(d_left,  -PWM_MAX, PWM_MAX));
            motor_set(1, (int16_t) clampf(d_right, -PWM_MAX, PWM_MAX));
        }
    }
}
