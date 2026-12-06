/**
 * @file    main.c
 * @brief   主程序（两块板共用）
 *
 * 主循环只做三件事：
 *   1. 把输入串口收到的字节喂给协议解析器
 *   2. 每到 10ms 跑一次控制闭环
 *   3. 每 200ms 往调试口吐一行状态，顺便让 LED 表示输入链路状态
 *
 * 两块板的差别只在 control.c 里（#if CAR_IS_MASTER），main 只负责调度。
 *
 * 注意：控制计算放在主循环而不是定时器中断里。
 * 10ms 的周期对 F103 来说很宽松，中断里只做计数，避免中断嵌套出问题。
 */
#include "board.h"
#include "uart.h"
#include "motor.h"
#include "encoder.h"
#include "control.h"
#include "protocol.h"
#include "config.h"

int main(void)
{
    /* --- 0. 最先点亮 LED：这一步之前不能有任何会卡住的代码 --- */
    board_early_heartbeat();    /* 上电长闪一下，表示程序真的跑起来了 */

    /* --- 1. 基础环境 --- */
    board_clock_init();         /* 72MHz */
    board_gpio_init();          /* 引脚模式（含 USART1 重映射到 PB6/PB7） */
    board_systick_init();       /* 1ms 心跳 */
    board_boot_indicate();      /* 前桥常亮 1.2s / 后桥全暗 1.2s */

    /* --- 2. 外设 --- */
    motor_init();               /* PWM + 方向脚，先确保电机停着 */
    encoder_init();             /* 两路编码器 */
    uart_init();                /* 输入口 + 链路口 + 调试口 */
    control_init();

    uart_dbg_str("\r\n");
    uart_dbg_str("[car] boot ok, build " __DATE__ " " __TIME__ "\r\n");
#if CAR_IS_MASTER
    uart_dbg_str("[car] role = MASTER (front axle)\r\n");
    uart_dbg_str("[car] mode: AA 55 = vision (auto), AA 56 = teleop (keyboard)\r\n");
#else
    uart_dbg_str("[car] role = SLAVE (rear axle, link in)\r\n");
    uart_dbg_str("[car] waiting for link frames from master...\r\n");
#endif

    uint32_t last_dbg_ms = 0;
    uint32_t last_led_ms = 0;
    uint8_t  led_on = 0;
    uint32_t last_bytes = 0;
    uint32_t last_byte_ms = 0;
    bool     seen_bytes = false;

    for (;;) {
        uint32_t now = millis();

        /* --- 收字节 --- */
        int c;
        while ((c = uart_input_getc()) >= 0) {
            control_feed_byte((uint8_t) c, now);
        }

        /* --- 10ms 控制周期 --- */
        if (control_period_elapsed()) {
            control_step(millis());
        }

        /* --- 状态输出 + 链路指示 ---
         * 灯的三档含义（不用接调试串口就能看出问题在哪）：
         *   每 100ms 翻一次（很快）   = 一个字节都没收到 → 线没接 / TX 接错脚 / 对端没发
         *   每 250ms 翻一次（中等）   = 收到字节了，但没有一帧通过校验
         *                              → 波特率不一致 / XCOM 没勾 HEX / 帧格式不对
         *   每 500ms 翻一次（慢）     = 帧正常，正在收指令
         */
        control_status_t st;
        control_get_status(&st);

        uint32_t bytes = uart_input_bytes();
        if (bytes != last_bytes) {
            last_bytes = bytes;
            last_byte_ms = now;
        }
        seen_bytes = ((uint32_t) (now - last_byte_ms) < 1000U);

        uint32_t led_period;
        if (st.input_ok) {
            led_period = 500U;
        } else if (seen_bytes) {
            led_period = 250U;
        } else {
            led_period = 100U;
        }
        if ((uint32_t) (now - last_led_ms) >= led_period) {
            last_led_ms = now;
            led_on = (uint8_t) !led_on;
            led_write(led_on);
        }

        if ((uint32_t) (now - last_dbg_ms) >= DBG_PERIOD_MS) {
            last_dbg_ms = now;
#if CAR_IS_MASTER
            dbg_printf("t=%lu m=%s a=%d s=%02X vx=%d vy=%d w=%d v=%d,%d d=%d,%d rx=%lu ok=%lu bad=%lu eb=%lu,%lu bl=[%s]\r\n",
                       (unsigned long) now,
                       (st.mode == MODE_TELEOP) ? "TEL" :
                       (st.mode == MODE_VISION) ? "VIS" : "IDL",
                       (int) st.angle,
                       (unsigned) st.state,
                       (int) st.vx,
                       (int) st.vy,
                       (int) st.omega,
                       (int) st.speed_mm_s[0],
                       (int) st.speed_mm_s[1],
                       (int) st.duty[0],
                       (int) st.duty[1],
                       (unsigned long) uart_input_bytes(),
                       (unsigned long) st.frames_ok,
                       (unsigned long) st.frames_bad,
                       (unsigned long) encoder_rejected(0),
                       (unsigned long) encoder_rejected(1),
                       asc_last_bad());
#else
            dbg_printf("t=%lu s=%02X tgt=%d,%d v=%d,%d ok=%lu bad=%lu\r\n",
                       (unsigned long) now,
                       (unsigned) st.state,
                       (int) st.target_mm_s[0],
                       (int) st.target_mm_s[1],
                       (int) st.speed_mm_s[0],
                       (int) st.speed_mm_s[1],
                       (unsigned long) st.frames_ok,
                       (unsigned long) st.frames_bad);
#endif
        }
    }
}
