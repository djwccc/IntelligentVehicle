/**
 * @file    board.h
 * @brief   板级初始化：时钟、GPIO、SysTick
 */
#ifndef BOARD_H
#define BOARD_H

#include <stdint.h>
#include <stdbool.h>

/**
 * 最早期的 LED 心跳：必须在 board_clock_init() 之前调用。
 *
 * 它只依赖 GPIO 时钟（HSI 就能跑），连 SysTick 都不要，
 * 所以「上电闪 3 下」是判断“程序到底有没有起来”的第一盏灯：
 *   - 3 下都不闪：板子没供电 / 没烧进去 / 芯片没跑
 *   - 闪 3 下之后停住：卡在时钟或之后的初始化
 */
void board_early_heartbeat(void);

/** 系统时钟初始化：HSE 8MHz → PLL ×9 → 72MHz。
 *  晶振不起振时自动退回内部 HSI 8MHz（不会卡住）。 */
void board_clock_init(void);

/** 当前实际系统时钟频率（Hz）。board_clock_init() 之后才有效。 */
extern uint32_t g_sysclk_hz;

/** 所有 GPIO 的工作模式在这里一次配完 */
void board_gpio_init(void);

/** SysTick 1ms 中断 */
void board_systick_init(void);

/** 开机自检：LED 闪一下，表示程序活着 */
void board_boot_indicate(void);

uint32_t millis(void);
void delay_ms(uint32_t ms);

/** 控制周期到了吗（每 CONTROL_PERIOD_MS 返回一次 true） */
bool control_period_elapsed(void);

/** 调试 LED：0=灭 1=亮 */
void led_write(int on);
void led_toggle(void);

/** 致命错误：关中断、LED 狂闪。参数用于调试时定位，可用调试器看调用栈 */
void board_hw_assert_failed(const char *file, int line);

#endif /* BOARD_H */
