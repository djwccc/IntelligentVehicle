/* ============================================================
 *  reg.h —— 寄存器地址表
 *
 *  STM32 的「寄存器」就是内存里的几个固定地址。往这些地址写数字，
 *  就是在配置芯片。地址是芯片手册规定的，不需要背，照抄即可。
 *
 *  写法说明：
 *      (*(volatile uint32_t *)0x40021018)
 *      意思是：把 0x40021018 这个地址，当成一个 32 位的变量来用。
 *      volatile 是告诉编译器「这个值随时会被硬件改变，别优化它」。
 * ============================================================ */
#ifndef REG_H
#define REG_H

#include <stdint.h>

/* ---------- 系统时钟（RCC）---------- */
#define RCC_APB2ENR  (*(volatile uint32_t *)0x40021018u)  /* 外设时钟开关 2 */
#define RCC_APB1ENR  (*(volatile uint32_t *)0x4002101Cu)  /* 外设时钟开关 1 */

/* ---------- 低功耗/备份域（点灯要用）---------- */
#define PWR_CR       (*(volatile uint32_t *)0x40007000u)
#define BKP_CR       (*(volatile uint32_t *)0x40006C00u)

/* ---------- GPIO C 口（板载蓝灯接在 PC13）---------- */
#define GPIOC_CRH    (*(volatile uint32_t *)0x40011004u)  /* 引脚 8~15 的配置 */
#define GPIOC_BSRR   (*(volatile uint32_t *)0x40011010u)  /* 置高/置低 */

#endif /* REG_H */
