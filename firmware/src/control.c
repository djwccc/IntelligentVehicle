/**
 * @file    control.c
 * @brief   控制层（重写版）：只看 OpenMV 发来的 <ang,off,flag>，决定两个轮子怎么转
 *
 * ==========================================================================
 *  整件事只有三种情况：
 *
 *    ① flag = 0        直道        → 左右轮同速
 *    ② flag = 1/2/3/4  看到弯      → 先直行 444ms，再按弯的方向转
 *    ③ 上面都不是      线丢了/没数据 → 停车
 *
 *  第 ② 种里有偏角的时候，用这个公式：
 *
 *      差速 = 偏角 × DIFF_PER_DEG      （偏角大→差速大）
 *      差速最大不超过 DIFF_MAX
 *      偏角小于 ANGLE_DEAD 度就不修正（防止直道上左右乱抖）
 *
 *      左轮 = 速度 - 差速
 *      右轮 = 速度 + 差速
 *
 *  → 车头偏右（ang 为正）时左轮慢、右轮快，车就往左修正回来。
 *
 *  前桥做上面这些判断，然后把**两个后轮的目标速度**通过 PB10 发给后桥；
 *  后桥的代码一模一样，只是它收的是「已经算好的轮速」，照着执行。
 * ==========================================================================
 *
 *  想改行为，只改下面这 6 个数字，别的地方不用动。
 */
#include "control.h"
#include "config.h"
#include "protocol.h"
#include "motor.h"
#include "encoder.h"
#include "board.h"
#include "uart.h"
#include "pid.h"

/* ============ 你要调的都在这一节（单位全部是 mm/s） ============ */

/* 直道目标速度（毫米/秒）：200 ≈ 每秒 20cm。
 * 编码器分辨率决定了下限，低于约 15mm/s 就没法稳。 */
#define SPEED_STRAIGHT   200.0f

/* 转弯时：外侧轮快、内侧轮慢（mm/s） */
#define SPEED_TURN_OUT   260.0f
#define SPEED_TURN_IN    120.0f

/* 差速公式：每 1 度偏角，两轮速度差多少 mm/s */
#define DIFF_PER_DEG     2.0f

/* 差速上限（mm/s）：慢轮目标 = 直道速度 - 这个值。
 * 120 表示偏角很大时慢轮最慢到 80mm/s，不会停。 */
#define DIFF_MAX         120.0f

/* 安全上限：任何情况下不带超过这个速度（mm/s） */
#define SPEED_MAX_MM_S   600.0f

/* 偏角小于这个度数就当作直道，不修正（抖动抑制） */
#define ANGLE_DEAD       2

/* 看到弯之后先直行多少毫秒，再开始转（摄像头装在车头，需要等车头到弯口） */
#define TURN_WAIT_MS     444

/* 转弯动作最多持续多少毫秒。超过就认为转丢了，停车（防止原地转圈）。
 * 90° 弯大约 1.5 秒转完，留点余量。 */
#define TURN_RUN_MS      2500

/* ================================================================ */

#define SPEED_MAX_CMD    1000   /* 占空比上限，别改 */

/* 视觉帧超时：超过这么久没收到有效帧就当看不见，停车 */
#define VISION_WAIT_MS   200

/* 内部状态 */
static float   s_target[2];             /* 本桥两个轮子的目标速度（mm/s） */
static int16_t s_speed[2];              /* 实测速度（mm/s），既上报也参与 PID */
static int16_t s_duty[2];               /* PID 算出来的占空比，只用于上报 */
static uint8_t s_input_ok;
static pid_t   s_pid[2];                /* 每个轮子一个速度环 */

#if CAR_IS_MASTER
static asc_t    s_asc;                  /* 视觉A 的文本帧解析器 */
static uint32_t s_turn_start_ms;        /* 看到弯的时刻，0 = 还没看到 */
static int8_t   s_turn_dir;             /* +1 = 左弯，-1 = 右弯 */
static uint32_t s_last_link_ms;
#else
static link_t   s_link;                 /* 后桥收前桥发来的轮速 */
#endif

/* ------------------------------------------------------------------ */
#if CAR_IS_MASTER
static float f_clamp(float v, float lo, float hi)
{
    if (v > hi) return hi;
    if (v < lo) return lo;
    return v;
}
#endif

static float f_abs(float v)
{
    return (v < 0.0f) ? -v : v;
}

#if CAR_IS_MASTER
static int32_t i_abs(int32_t v)
{
    return (v < 0) ? -v : v;
}
#endif

/* ------------------------------------------------------------------ */
/* 收字节：前桥认视觉帧，后桥认链路帧                                    */
/* ------------------------------------------------------------------ */
void control_feed_byte(uint8_t byte, uint32_t now_ms)
{
#if CAR_IS_MASTER
    (void) asc_feed(&s_asc, byte, now_ms);
#else
    (void) link_feed(&s_link, byte, now_ms);
#endif
}

/* ------------------------------------------------------------------ */
/* 前桥：把这一帧视觉数据变成左右两个轮子的速度                          */
/* ------------------------------------------------------------------ */
#if CAR_IS_MASTER
static void think(uint32_t now_ms, float *left, float *right)
{
    const uint8_t flag = s_asc.flag;
    int32_t ang = s_asc.ang;

    /* 视觉A 的约定：ang 为正 = 车头偏右 = 要往左打。
     * 如果实测方向反了，把 config.h 里的 ASC_INVERT_SIGN 改一下。 */
    if (ASC_INVERT_SIGN) {
        ang = -ang;
    }

    /* ---------- ① 直道 ---------- */
    if (flag == 0) {
        s_turn_start_ms = 0;

        if (i_abs(ang) <= ANGLE_DEAD) {
            *left  = SPEED_STRAIGHT;
            *right = SPEED_STRAIGHT;
            return;
        }

        float diff = (float) i_abs(ang) * DIFF_PER_DEG;
        if (diff > DIFF_MAX) {
            diff = DIFF_MAX;
        }

        if (ang > 0) {                 /* 车头偏右：左轮慢、右轮快 → 向左修正 */
            *left  = f_clamp(SPEED_STRAIGHT - diff, 0.0f, SPEED_MAX_MM_S);
            *right = f_clamp(SPEED_STRAIGHT + diff, 0.0f, SPEED_MAX_MM_S);
        } else {                       /* 车头偏左：右轮慢、左轮快 → 向右修正 */
            *left  = f_clamp(SPEED_STRAIGHT + diff, 0.0f, SPEED_MAX_MM_S);
            *right = f_clamp(SPEED_STRAIGHT - diff, 0.0f, SPEED_MAX_MM_S);
        }
        return;
    }

    /* ---------- ② 看到弯（1/2 锐角，3/4 直角） ---------- *
     *
     * 分三段：
     *   0 ~ 444ms           直走（等车头开到弯口）—— 期间即使线丢了也继续直走
     *   444ms ~ +TURN_RUN   打方向转弯
     *   超过 TURN_RUN       放弃转弯，停车（防止一直转圈）
     */
    if (s_turn_start_ms != 0) {
        const uint32_t elapsed = now_ms - s_turn_start_ms;

        if (elapsed < TURN_WAIT_MS) {
            *left  = SPEED_STRAIGHT;    /* 保持直行，不许停 */
            *right = SPEED_STRAIGHT;
            return;
        }

        if (elapsed < TURN_WAIT_MS + TURN_RUN_MS) {
            if (s_turn_dir > 0) {       /* 左弯：右轮快 */
                *left  = SPEED_TURN_IN;
                *right = SPEED_TURN_OUT;
            } else {                    /* 右弯：左轮快 */
                *left  = SPEED_TURN_OUT;
                *right = SPEED_TURN_IN;
            }
            return;
        }

        s_turn_start_ms = 0;            /* 转太久：放弃 */
        *left  = 0;
        *right = 0;
        return;
    }

    if (flag == 1 || flag == 2 || flag == 3 || flag == 4) {
        s_turn_start_ms = now_ms;       /* 开始计时 */
        s_turn_dir      = (flag == 1 || flag == 3) ? +1 : -1;   /* +1 左弯 */

        *left  = SPEED_STRAIGHT;        /* 第一帧先直走 */
        *right = SPEED_STRAIGHT;
        return;
    }

    /* ---------- ③ 线丢了 / 数据不对 ---------- */
    *left  = 0;
    *right = 0;
}
#endif

/* ------------------------------------------------------------------ */
/* 执行：速度闭环。目标 mm/s → PID → 占空比 → 电机                      */
/* ------------------------------------------------------------------ */
static void drive(uint8_t i)
{
    const float t = s_target[i];

    /* 目标为 0：短接制动，并且把 PID 清零，
     * 免得下次起步时它还记着上一次的积分，猛地一冲 */
    if (f_abs(t) < 0.5f) {
        pid_reset(&s_pid[i], 0.0f);
        s_duty[i] = 0;
        motor_brake(i);
        return;
    }

    /* 实测速度是「这一拍的增量」换算来的，直接用 */
    const float duty = pid_update(&s_pid[i], t, (float) s_speed[i]);

    s_duty[i] = (int16_t) duty;
    motor_set(i, (int16_t) duty);
}

/* ------------------------------------------------------------------ */
void control_init(void)
{
#if CAR_IS_MASTER
    asc_init(&s_asc);
    s_turn_start_ms = 0;
    s_turn_dir      = 0;
    s_last_link_ms  = 0;
#else
    link_init(&s_link);
#endif

    s_input_ok = 0;
    for (uint8_t i = 0; i < 2; i++) {
        s_target[i] = 0.0f;
        s_speed[i]  = 0;
        s_duty[i]   = 0;
        pid_init(&s_pid[i], PID_KP, PID_KI, PID_KD, PID_OUT_LIMIT);
        motor_set(i, 0);
    }
}

void control_step(uint32_t now_ms)
{
    float left  = 0.0f;
    float right = 0.0f;

    /* 先测速：编码器在这一拍走了多少 */
    for (uint8_t i = 0; i < 2; i++) {
        s_speed[i] = (int16_t) encoder_speed_mm_s(i);
    }

#if CAR_IS_MASTER
    /* 200ms 没收到一帧合法视觉数据 → 停车，不猜 */
    if (asc_is_timed_out(&s_asc, now_ms, VISION_WAIT_MS)) {
        s_input_ok = 0;
        left = right = 0.0f;
    } else {
        s_input_ok = 1;
        think(now_ms, &left, &right);
    }

    s_target[0] = left;
    s_target[1] = right;

    /* 50Hz 把后桥两个轮子的目标发过去（两块板判断逻辑一样，
     * 这里发的是「算好的轮速 mm/s」，后桥照着执行） */
    if ((uint32_t) (now_ms - s_last_link_ms) >= LINK_PERIOD_MS) {
        uint8_t f[LINK_FRAME_LEN];

        s_last_link_ms = now_ms;
        link_build(f, (int16_t) left, (int16_t) right, 0);
        uart_link_write(f, LINK_FRAME_LEN);
    }
#else
    (void) left;
    (void) right;

    /* 后桥：60ms 没收到前桥的链路帧就停，绝不自作主张 */
    if (link_is_timed_out(&s_link, now_ms, LINK_TIMEOUT_MS)) {
        s_input_ok  = 0;
        s_target[0] = 0.0f;
        s_target[1] = 0.0f;
    } else {
        s_input_ok  = 1;
        s_target[0] = (float) s_link.tgt_l;
        s_target[1] = (float) s_link.tgt_r;
    }
#endif

    for (uint8_t i = 0; i < 2; i++) {
        drive(i);
    }
}

void control_get_status(control_status_t *out)
{
#if CAR_IS_MASTER
    out->angle      = s_asc.ang;
    out->state      = s_asc.flag;
    out->frames_ok  = s_asc.frames_ok;
    out->frames_bad = s_asc.frames_bad;
    out->vx         = (float) s_target[0];
    out->omega      = (float) s_target[1];
#else
    out->angle      = s_link.state;
    out->state      = s_link.state;
    out->frames_ok  = s_link.frames_ok;
    out->frames_bad = s_link.frames_bad;
    out->vx         = (float) s_target[0];
    out->omega      = (float) s_target[1];
#endif
    out->vy        = 0.0f;
    out->mode      = s_input_ok ? 1U : 0U;
    out->input_ok  = s_input_ok;
    out->is_master = (uint8_t) CAR_IS_MASTER;

    for (uint8_t i = 0; i < CONTROL_WHEELS; i++) {
        out->speed_mm_s[i]  = (float) s_speed[i];
        out->target_mm_s[i] = (float) s_target[i];
        out->duty[i]        = s_duty[i];
    }
}
