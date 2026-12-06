/**
 * @file    uart.h
 * @brief   三个串口，各管一件事
 *
 *   USART1（PB6/PB7，重映射）  → 调试口，接 USB-TTL，只发不收
 *   USART2（PA2/PA3）           → 本板的输入口
 *                                 master：接 OpenMV，收视觉帧
 *                                 slave ：接前桥 USART3，收目标速度
 *   USART3（PB10/PB11）         → 只有 master 用，往前桥→后桥送目标速度
 */
#ifndef UART_H
#define UART_H

#include <stdint.h>
#include <stdbool.h>

void uart_init(void);

/** 从输入口(USART2)取一个字节，没有数据返回 -1 */
int uart_input_getc(void);

/** 输入环形缓冲里还剩几个字节 */
uint16_t uart_input_pending(void);

/** 输入口上电以来累计收到的字节数（不管是不是合法帧）。
 *  用途：诊断「线根本没通」还是「通了但帧不对」。 */
uint32_t uart_input_bytes(void);

/** 往链路口(USART3)发数据，master 专用 */
void uart_link_write(const uint8_t *data, uint32_t len);

/** 调试口输出 */
void uart_dbg_write(const uint8_t *data, uint32_t len);
void uart_dbg_str(const char *s);
void dbg_printf(const char *fmt, ...);

#endif /* UART_H */
