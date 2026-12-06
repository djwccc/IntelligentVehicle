/**
 * @file    uart.c
 * @brief   USART1(调试) + USART2(输入) + USART3(前桥→后桥)
 *
 * 接收统一走「中断 + 环形缓冲」：中断里只把字节塞进缓冲，主循环慢慢消费。
 * 这样即使主循环正忙着算 PID，也不会丢字节。
 */
#include "uart.h"
#include "board.h"      /* g_sysclk_hz：波特率要跟着实际主频算 */
#include "config.h"
#include "stm32f103_regs.h"

#include <stdarg.h>
#include <stdio.h>

#define RING_SIZE   256U     /* 必须是 2 的幂 */
#define RING_MASK   (RING_SIZE - 1U)

typedef struct {
    volatile uint16_t head;   /* 写入位置（中断里改） */
    volatile uint16_t tail;   /* 读出位置（主循环里改） */
    uint8_t buf[RING_SIZE];
} ring_t;

static ring_t s_in_rx;        /* USART2 收到的字节 */
static ring_t s_dbg_rx;       /* 调试口目前只收不用，留着方便以后加命令 */
static volatile uint32_t s_in_rx_bytes;   /* 输入口累计收到的字节数（含非法帧） */

static inline void ring_reset(ring_t *r)
{
    r->head = 0;
    r->tail = 0;
}

static inline void ring_push(ring_t *r, uint8_t b)
{
    uint16_t next = (uint16_t) ((r->head + 1U) & RING_MASK);
    if (next != r->tail) {          /* 满了就丢最新的，不覆盖旧数据 */
        r->buf[r->head] = b;
        r->head = next;
    }
}

static inline int ring_pop(ring_t *r)
{
    if (r->head == r->tail) {
        return -1;
    }
    uint8_t b = r->buf[r->tail];
    r->tail = (uint16_t) ((r->tail + 1U) & RING_MASK);
    return (int) b;
}

static inline uint16_t ring_used(const ring_t *r)
{
    return (uint16_t) ((r->head - r->tail) & RING_MASK);
}

/* ------------------------------------------------------------------ */
/* 初始化                                                              */
/* ------------------------------------------------------------------ */
static void usart_setup(USART_TypeDef *u, uint32_t fck, uint32_t baud)
{
    u->CR1 = 0;
    u->BRR = (fck + baud / 2U) / baud;     /* 16 倍过采样下的 BRR */
    u->CR2 = 0;
    u->CR3 = 0;
    u->CR1 = USART_CR1_UE | USART_CR1_TE | USART_CR1_RE;
}

void uart_init(void)
{
    ring_reset(&s_in_rx);
    ring_reset(&s_dbg_rx);

    RCC->APB2ENR |= RCC_APB2ENR_USART1EN;
    RCC->APB1ENR |= RCC_APB1ENR_USART2EN | RCC_APB1ENR_USART3EN;

    /* APB1 = 主频/2，APB2 = 主频。必须跟着实际主频走：
     * 晶振不起振退回 8MHz 时，如果还按 36MHz 算 BRR，波特率会差 4.5 倍，
     * 收到的全是乱码 —— 表现就是「灯一直快闪，帧一个也解析不出来」。 */
    const uint32_t pclk1 = g_sysclk_hz / 2U;
    const uint32_t pclk2 = g_sysclk_hz;

    /* USART1：调试口（引脚已经重映射到 PB6/PB7），只发不收 */
    usart_setup(USART1, pclk2, DBG_BAUDRATE);

    /* USART2：输入口，开接收中断 */
    usart_setup(USART2, pclk1, LINK_BAUDRATE);
    USART2->CR1 |= USART_CR1_RXNEIE;
    nvic_set_priority(USART2_IRQn, 1);
    nvic_enable_irq(USART2_IRQn);

    /* USART3：链路输出口（只有 master 会真的发东西） */
    usart_setup(USART3, pclk1, LINK_BAUDRATE);
}

/* ------------------------------------------------------------------ */
/* 中断                                                                */
/* ------------------------------------------------------------------ */
void USART2_IRQHandler(void)
{
    uint32_t sr = USART2->SR;
    if (sr & (USART_SR_RXNE | USART_SR_ORE)) {
        /* 读 DR 会自动清 RXNE；ORE 也要读一次 DR 才能清 */
        uint8_t b = (uint8_t) USART2->DR;
        if (sr & USART_SR_RXNE) {
            ring_push(&s_in_rx, b);
            s_in_rx_bytes++;        /* 不管是不是合法帧，先记「线是通的」 */
        }
    }
}

/* ------------------------------------------------------------------ */
/* 收发                                                                */
/* ------------------------------------------------------------------ */
int uart_input_getc(void)
{
    return ring_pop(&s_in_rx);
}

uint16_t uart_input_pending(void)
{
    return ring_used(&s_in_rx);
}

uint32_t uart_input_bytes(void)
{
    return s_in_rx_bytes;
}

static void usart_write_blocking(USART_TypeDef *u, const uint8_t *data, uint32_t len)
{
    for (uint32_t i = 0; i < len; i++) {
        uint32_t guard = 200000;
        while (!(u->SR & USART_SR_TXE)) {
            if (--guard == 0) {
                return;             /* 卡住就放弃，绝不在这死等 */
            }
        }
        u->DR = data[i];
    }
}

void uart_link_write(const uint8_t *data, uint32_t len)
{
    usart_write_blocking(USART3, data, len);
}

void uart_dbg_write(const uint8_t *data, uint32_t len)
{
    usart_write_blocking(USART1, data, len);
}

void uart_dbg_str(const char *s)
{
    uint32_t n = 0;
    while (s[n]) {
        n++;
    }
    usart_write_blocking(USART1, (const uint8_t *) s, n);
}

void dbg_printf(const char *fmt, ...)
{
    char buf[128];
    va_list ap;
    va_start(ap, fmt);
    int n = vsnprintf(buf, sizeof(buf), fmt, ap);
    va_end(ap);

    if (n > 0) {
        uint32_t len = (uint32_t) n;
        if (len > sizeof(buf) - 1U) {
            len = sizeof(buf) - 1U;
        }
        usart_write_blocking(USART1, (const uint8_t *) buf, len);
    }
}
