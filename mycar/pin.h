/* ============================================================
 *  pin.h —— 引脚表（全项目唯一的一份接线说明书）
 *
 *  改了接线，只改这个文件，别的代码一行都不用动。
 *
 *  说明：
 *    PA8  表示「GPIO A 口的第 8 号引脚」，下面的 _BIT 就是这个 8。
 *    第 1 课只用到 LED，其余是后面几课要用的，先放在这里当总表。
 * ============================================================ */
#ifndef PIN_H
#define PIN_H

/* ---------- 板载蓝灯 ---------- */
#define LED_BIT        13u      /* PC13，低电平点亮 */

/* ---------- 左轮电机（TB6612 的 A 通道）---------- */
#define L_PWM_BIT       8u      /* PA8  = TIM1_CH1，调速用 */
#define L_IN1_BIT      12u      /* PB12 = 方向 1 */
#define L_IN2_BIT      13u      /* PB13 = 方向 2 */

/* ---------- 右轮电机（TB6612 的 B 通道）---------- */
#define R_PWM_BIT       9u      /* PA9  = TIM1_CH2，调速用 */
#define R_IN1_BIT      14u      /* PB14 = 方向 1 */
#define R_IN2_BIT      15u      /* PB15 = 方向 2 */

/* ---------- 电机驱动的待机脚（拉高才工作）---------- */
#define STBY_BIT        2u      /* PB2 */

/* ---------- 编码器（读轮子转了多少）---------- */
#define ENC_L_A_BIT     0u      /* PA0 = TIM2_CH1 */
#define ENC_L_B_BIT     1u      /* PA1 = TIM2_CH2 */
#define ENC_R_A_BIT     6u      /* PA6 = TIM3_CH1 */
#define ENC_R_B_BIT     7u      /* PA7 = TIM3_CH2 */

/* ---------- 串口 ---------- */
#define UART_IN_TX_BIT  2u      /* PA2 = USART2_TX（发给 OpenMV，可不用） */
#define UART_IN_RX_BIT  3u      /* PA3 = USART2_RX（收 OpenMV 的帧） */
#define UART_LINK_TX_BIT 10u    /* PB10 = USART3_TX（发给后桥） */
#define UART_LINK_RX_BIT 11u    /* PB11 = USART3_RX */
#define UART_DBG_TX_BIT  6u     /* PB6 = USART1_TX（重映射，接电脑看打印） */
#define UART_DBG_RX_BIT  7u     /* PB7 = USART1_RX */

#endif /* PIN_H */
