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

/* ============ 你要调的都在这一节（7 个数字，DIFF_MAX 是自动算的） ============ */

/* 直道时左右轮的速度。0~1000，1000 = 全速。
 *
 * 350 你实测太快，200 又贴着死区（差速只能为 0）。
 * 折中取 300：比 350 慢 14%，还能拿出 50 的差速做修正。
 * 嫌快就 280（差速自动变 30），嫌慢就 320（差速 70）。 */
#define SPEED_STRAIGHT   300

/* 电机开始转的最低占空比。占空比低于它，轮子不转，写在代码里也没用。
 * 你实测出来是多少就填多少（1%~20% 都不转的话，填 250）。 */
#define SPEED_MIN_RUN    250

/* 转弯时：外侧轮快、内侧轮慢（千分比占空比）
 * 内侧 250 = 刚好在死区线上，再低就不转了 */
#define SPEED_TURN_OUT   500
#define SPEED_TURN_IN    250

/* 差速公式：每 1 度偏角，两轮差多少（千分比）
 * 2 表示偏 25 度就到顶（300 基准下顶是 50）。偏角小时修正更柔和。 */
#define DIFF_PER_DEG     2

/* 差速上限：慢轮不能低于 SPEED_MIN_RUN，否则那个轮子直接停转。
 * 这里跟着 SPEED_STRAIGHT 自动算，不用手改：
 *   350 → 100（慢轮最低 250，还在转）
 *   300 →  50
 *   200 →   0（无法修正，只能直走） */
#define DIFF_MAX         ((SPEED_STRAIGHT) > (SPEED_MIN_RUN) ? \
                          ((SPEED_STRAIGHT) - (SPEED_MIN_RUN)) : 0)

/* 偏角小于这个度数就当作直道，不修正（抖动抑制） */
#define ANGLE_DEAD       2

/* 看到弯之后先直行多少毫秒，再开始转（摄像头装在车头，需要等车头到弯口） */
#define TURN_WAIT_MS     444

/* ================================================================ */

#define SPEED_MAX_CMD    1000   /* 占空比上限，别改 */

/* 视觉帧超时：超过这么久没收到有效帧就当看不见，停车 */
#define VISION_WAIT_MS   200

/* 内部状态 */
static int16_t s_target[2];             /* 本桥两个轮子的目标（千分比） */
static int16_t s_speed[2];              /* 实测速度，只用来上报，不参与控制 */
static int16_t s_duty[2];
static uint8_t s_input_ok;

#if CAR_IS_MASTER
static asc_t    s_asc;                  /* 视觉A 的文本帧解析器 */
static uint32_t s_turn_start_ms;        /* 看到弯的时刻，0 = 还没看到 */
static int8_t   s_turn_dir;             /* +1 = 左弯，-1 = 右弯 */
static uint32_t s_last_link_ms;
#else
static link_t   s_link;                 /* 后桥收前桥发来的轮速 */
#endif

/* ------------------------------------------------------------------ */
static int16_t limit(int32_t v)
{
    if (v >  SPEED_MAX_CMD) return  SPEED_MAX_CMD;
    if (v < -SPEED_MAX_CMD) return -SPEED_MAX_CMD;
    return (int16_t) v;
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
static void think(uint32_t now_ms, int16_t *left, int16_t *right)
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

        int32_t diff = i_abs(ang) * DIFF_PER_DEG;
        if (diff > DIFF_MAX) {
            diff = DIFF_MAX;
        }

        if (ang > 0) {                 /* 车头偏右：左轮慢、右轮快 → 向左修正 */
            *left  = limit(SPEED_STRAIGHT - diff);
            *right = limit(SPEED_STRAIGHT + diff);
        } else {                       /* 车头偏左：右轮慢、左轮快 → 向右修正 */
            *left  = limit(SPEED_STRAIGHT + diff);
            *right = limit(SPEED_STRAIGHT - diff);
        }
        return;
    }

    /* ---------- ② 看到弯（1/2 锐角，3/4 直角） ---------- */
    if (flag == 1 || flag == 2 || flag == 3 || flag == 4) {
        const int8_t dir = (flag == 1 || flag == 3) ? +1 : -1;   /* +1 左弯 */

        if (s_turn_start_ms == 0) {    /* 刚看到弯：开始计时 */
            s_turn_start_ms = now_ms;
            s_turn_dir      = dir;
        }

        if ((uint32_t) (now_ms - s_turn_start_ms) < TURN_WAIT_MS) {
            /* 还在等：保持直行，让车头开到弯口 */
            *left  = SPEED_STRAIGHT;
            *right = SPEED_STRAIGHT;
            return;
        }

        /* 等够了：按弯的方向转 */
        if (s_turn_dir > 0) {          /* 左弯：右轮快 */
            *left  = SPEED_TURN_IN;
            *right = SPEED_TURN_OUT;
        } else {                       /* 右弯：左轮快 */
            *left  = SPEED_TURN_OUT;
            *right = SPEED_TURN_IN;
        }
        return;
    }

    /* ---------- ③ 线丢了 / 数据不对 ---------- */
    *left  = 0;
    *right = 0;
}
#endif

/* ------------------------------------------------------------------ */
/* 执行：把一个目标值交给电机                                          */
/* ------------------------------------------------------------------ */
static void drive(uint8_t i)
{
    const int16_t t = s_target[i];

    s_duty[i] = t;

    if (t == 0) {
        motor_brake(i);        /* 短接制动，别让车自己滑 */
    } else {
        motor_set(i, t);
    }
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
        s_target[i] = 0;
        s_speed[i]  = 0;
        s_duty[i]   = 0;
        motor_set(i, 0);
    }
}

void control_step(uint32_t now_ms)
{
    int16_t left  = 0;
    int16_t right = 0;

    for (uint8_t i = 0; i < 2; i++) {
        s_speed[i] = (int16_t) encoder_speed_mm_s(i);
    }

#if CAR_IS_MASTER
    /* 200ms 没收到一帧合法视觉数据 → 停车，不猜 */
    if (asc_is_timed_out(&s_asc, now_ms, VISION_WAIT_MS)) {
        s_input_ok = 0;
        left = right = 0;
    } else {
        s_input_ok = 1;
        think(now_ms, &left, &right);
    }

    s_target[0] = limit(left);
    s_target[1] = limit(right);

    /* 50Hz 把后桥两个轮子的目标发过去（两块板判断逻辑一样，
     * 这里发的就是「算好的轮速」，后桥照着执行） */
    if ((uint32_t) (now_ms - s_last_link_ms) >= LINK_PERIOD_MS) {
        uint8_t f[LINK_FRAME_LEN];

        s_last_link_ms = now_ms;
        link_build(f, left, right, 0);
        uart_link_write(f, LINK_FRAME_LEN);
    }
#else
    (void) left;
    (void) right;

    /* 后桥：60ms 没收到前桥的链路帧就停，绝不自作主张 */
    if (link_is_timed_out(&s_link, now_ms, LINK_TIMEOUT_MS)) {
        s_input_ok  = 0;
        s_target[0] = 0;
        s_target[1] = 0;
    } else {
        s_input_ok  = 1;
        s_target[0] = limit(s_link.tgt_l);
        s_target[1] = limit(s_link.tgt_r);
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
