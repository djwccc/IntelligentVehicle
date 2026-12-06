/**
 * @file    control.h
 * @brief   本板控制：两块板共用一套接口，内部按角色分岔
 *
 *   master（前桥）：视觉帧 → 目标 (vx, ω) → 逆解出**四个**轮速
 *                   → 自己两个轮子闭环，另外两个通过 USART3 发给 slave
 *   slave （后桥）：链路帧 → 自己两个轮子的目标轮速 → 闭环
 */
#ifndef CONTROL_H
#define CONTROL_H

#include <stdint.h>

#define CONTROL_WHEELS 2        /* 每块板只管两个轮子 */

typedef struct {
    int16_t  angle;             /* master: 视觉角度（0.1°）；slave: 0 */
    uint8_t  state;             /* 最近一帧的 state（slave 为转发的值） */
    uint8_t  input_ok;          /* master = 有数据源在发；slave = 链路正常 */
    uint8_t  is_master;
    uint8_t  mode;              /* MODE_xxx：当前被谁在控制 */
    float    speed_mm_s[CONTROL_WHEELS];
    float    target_mm_s[CONTROL_WHEELS];
    int16_t  duty[CONTROL_WHEELS];
    float    vx;                /* master 才有意义 */
    float    vy;                /* master 才有意义 */
    float    omega;             /* master 才有意义 */
    uint32_t frames_ok;
    uint32_t frames_bad;
} control_status_t;

/* control_status_t.mode 的取值 */
#define MODE_IDLE       0u      /* 没有任何数据源，车停着 */
#define MODE_VISION     1u      /* 视觉巡线（AA 55 帧） */
#define MODE_TELEOP     2u      /* 键盘遥控（AA 56 帧） */

void control_init(void);

/** 收到一个串口字节，主循环里调用 */
void control_feed_byte(uint8_t byte, uint32_t now_ms);

/** 每 CONTROL_PERIOD_MS 调一次，执行一次完整闭环 */
void control_step(uint32_t now_ms);

void control_get_status(control_status_t *out);

#endif /* CONTROL_H */
