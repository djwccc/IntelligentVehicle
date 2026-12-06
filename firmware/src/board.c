/**
 * @file    board.c
 * @brief   时钟、GPIO、SysTick
 *
 * 两块板硬件完全一样，所以这里没有任何 #if CAR_IS_MASTER：
 * 都是「2 路 PWM + 2 路编码器 + 3 个串口 + 1 个 LED」。
 */
#include "board.h"
#include "config.h"
#include "stm32f103_regs.h"

/* ------------------------------------------------------------------ */
/* 时钟                                                                */
/* ------------------------------------------------------------------ */
#define HSE_FREQ_HZ         8000000UL
#define SYS_FREQ_HZ         72000000UL

volatile uint32_t g_ms_ticks = 0;
static volatile uint32_t s_ctrl_ticks = 0;

/** 当前实际系统时钟（Hz）。正常走晶振是 72MHz，
 *  晶振不起振时退回 HSI 8MHz，SysTick 和 PWM 都按这个值算，功能不受影响。 */
uint32_t g_sysclk_hz = 72000000UL;

/* ------------------------------------------------------------------ */
/* 最早期 LED —— 不依赖时钟配置、不依赖 SysTick                        */
/*                                                                     */
/* 为什么要有这一段：时钟初始化里任何一个死等（晶振不起振、PLL 不锁定）*/
/* 都会让程序停在 LED 还没被配置的时刻，现象就是“上电什么都不亮”，根本 */
/* 分不清是没供电、没烧进去，还是卡在时钟。先点亮 LED，后面卡在哪一步  */
/* 都能看出来。                                                        */
/* ------------------------------------------------------------------ */

/** 把 LED 脚强制配成推挽输出（打开始终有效），并先熄灭 */
static void led_force_output(void)
{
    RCC->APB2ENR |= RCC_APB2ENR_IOPCEN;
    GPIO_TypeDef *g = (GPIO_TypeDef *) (PIN_PORT(PIN_LED));
    uint32_t n = PIN_IDX(PIN_LED);
    uint32_t shift = 4 * (n & 7UL);
    if (n < 8) {
        g->CRL = (g->CRL & ~(0xFUL << shift)) | (0x2UL << shift); /* 推挽 2MHz */
    } else {
        g->CRH = (g->CRH & ~(0xFUL << shift)) | (0x2UL << shift);
    }
    g->ODR |= (1UL << n);        /* LED 低电平亮，先置高 = 灭 */
}

static void led_toggle_raw(void)
{
    GPIO_TypeDef *g = (GPIO_TypeDef *) (PIN_PORT(PIN_LED));
    uint32_t n = PIN_IDX(PIN_LED);
    g->ODR ^= (1UL << n);
}

/** 粗略延时（HSI 8MHz 下的忙等，约 0.3 s @ 8MHz×400k 次） */
static void crude_delay(void)
{
    for (volatile uint32_t i = 0; i < 400000; i++) { }
}

void board_early_heartbeat(void)
{
    /* 一次长闪（约 0.4 秒）。
     *
     * 早期版本这里是闪 3 下，结果和「前桥身份闪 3 下」撞车了：
     * 两块板上电都会先闪 3 下，根本分不出谁是前桥。现在改成一次长闪，
     * 只表示「芯片在跑」，身份由后面的 board_boot_indicate() 单独表示。 */
    led_force_output();
    led_toggle_raw();        /* 亮 */
    crude_delay();
    led_toggle_raw();        /* 灭 */
    crude_delay();
    /* 退出时 LED 是灭的 */
}

void board_clock_init(void)
{
    /* 1. 打开 HSE，等它稳定。
     *
     *    注意这里**不再死等**：便宜的 Blue Pill 克隆板经常晶振不起振
     *    （或者根本没焊），死等的后果是程序停在 main 里，电机永远不转，
     *    而 LED 又是坏的，看起来就像「什么都没发生」。
     *    所以起不来就退回内部 HSI 8MHz 继续跑，速度慢点但车能动。
     */
    RCC->CR |= RCC_CR_HSEON;
    uint32_t guard = 0x200000;
    bool hse_ok = true;
    while (!(RCC->CR & RCC_CR_HSERDY)) {
        if (--guard == 0) {
            hse_ok = false;
            break;
        }
    }

    if (!hse_ok) {
        /* 晶振不可用：关掉 HSE，直接用 HSI 8MHz。
         * SysTick 和 PWM 的周期都从 g_sysclk_hz 算，所以功能仍然正常，
         * 只是最高速度会掉一些（8MHz 下控制周期还是 10ms，够用）。 */
        RCC->CR &= ~RCC_CR_HSEON;
        g_sysclk_hz = 8000000UL;
        return;
    }
    (void) HSE_FREQ_HZ;

    /* 2. Flash 等待周期：72MHz 必须 2 个 wait state，并开预取 */
    FLASH->ACR = FLASH_ACR_LATENCY_2 | FLASH_ACR_PRFTBE;

    /* 3. 总线分频：AHB=72M, APB1=36M, APB2=72M；PLL = HSE × 9 */
    RCC->CFGR = RCC_CFGR_HPRE_DIV1 | RCC_CFGR_PPRE1_DIV2 |
                RCC_CFGR_PPRE2_DIV1 | RCC_CFGR_PLLSRC_HSE | RCC_CFGR_PLLMUL_9;

    /* 4. 启动 PLL，等待锁定（同样要有超时） */
    RCC->CR |= RCC_CR_PLLON;
    guard = 0x200000;
    while (!(RCC->CR & RCC_CR_PLLRDY)) {
        if (--guard == 0) {
            /* PLL 不锁：同样退回 HSI，不让程序卡死 */
            RCC->CR &= ~RCC_CR_PLLON;
            g_sysclk_hz = 8000000UL;
            return;
        }
    }

    /* 5. 切换系统时钟到 PLL */
    RCC->CFGR = (RCC->CFGR & ~0x3UL) | RCC_CFGR_SW_PLL;
    guard = 0x200000;
    while ((RCC->CFGR & RCC_CFGR_SWS_MASK) != RCC_CFGR_SWS_PLL) {
        if (--guard == 0) {
            g_sysclk_hz = 8000000UL;   /* 切换失败也算 HSI */
            return;
        }
    }

    g_sysclk_hz = SYS_FREQ_HZ;         /* 72000000 */
}

/* ------------------------------------------------------------------ */
/* GPIO 小工具                                                         */
/* ------------------------------------------------------------------ */
static void gpio_config(uint32_t pin, uint32_t cnf, uint32_t mode)
{
    GPIO_TypeDef *port = PIN_PORT(pin);
    uint32_t idx = PIN_IDX(pin);
    uint32_t cfg = ((cnf << 2) | mode) & 0xFUL;

    if (idx < 8) {
        uint32_t shift = 4 * idx;
        port->CRL = (port->CRL & ~(0xFUL << shift)) | (cfg << shift);
    } else {
        uint32_t shift = 4 * (idx - 8);
        port->CRH = (port->CRH & ~(0xFUL << shift)) | (cfg << shift);
    }
}

void board_gpio_init(void)
{
    /* 打开所有用到的端口时钟 */
    RCC->APB2ENR |= RCC_APB2ENR_AFIOEN | RCC_APB2ENR_IOPAEN |
                    RCC_APB2ENR_IOPBEN | RCC_APB2ENR_IOPCEN;

    /* AFIO 一次配完：
     *   - 关 JTAG、保留 SWD（省出 PB3/PB4/PA15，本项目暂未用）
     *   - USART1 重映射到 PB6/PB7：因为 PA9 要出 PWM，不能占着 USART1_TX
     */
    {
        uint32_t mapr = AFIO->MAPR;
        mapr &= ~(0x7UL << 24);          /* SWJ_CFG 清零 */
        mapr |=  (0x2UL << 24);          /* 0010 = 关 JTAG，留 SWD */
        mapr |=  (1UL << 2);             /* USART1_REMAP = 1 → PB6/PB7 */
        AFIO->MAPR = mapr;
    }

    /* --- PWM 输出脚：复用推挽 50MHz --- */
    gpio_config(PIN_PWM_L, GPIO_CNF_AF_PP, GPIO_MODE_OUT_50MHZ);
    gpio_config(PIN_PWM_R, GPIO_CNF_AF_PP, GPIO_MODE_OUT_50MHZ);

    /* --- 方向脚：推挽 2MHz --- */
    gpio_config(PIN_L_IN1, GPIO_CNF_OUT_PP, GPIO_MODE_OUT_2MHZ);
    gpio_config(PIN_L_IN2, GPIO_CNF_OUT_PP, GPIO_MODE_OUT_2MHZ);
    gpio_config(PIN_R_IN1, GPIO_CNF_OUT_PP, GPIO_MODE_OUT_2MHZ);
    gpio_config(PIN_R_IN2, GPIO_CNF_OUT_PP, GPIO_MODE_OUT_2MHZ);

    /* --- TB6612 STBY：输出高电平使能 --- */
    gpio_config(PIN_TB_STBY, GPIO_CNF_OUT_PP, GPIO_MODE_OUT_2MHZ);
    gpio_set(PIN_TB_STBY);

    /* --- 编码器 A/B：上拉输入。
     * JGA25-370 的霍尔编码器多数是开漏输出，浮空输入会读不到；
     * 内部上拉约 40kΩ，线不长时够用，不够就外接 10k。 --- */
    gpio_config(PIN_ENC_L_A, GPIO_CNF_IN_PUPD, GPIO_MODE_INPUT);
    gpio_config(PIN_ENC_L_B, GPIO_CNF_IN_PUPD, GPIO_MODE_INPUT);
    gpio_config(PIN_ENC_R_A, GPIO_CNF_IN_PUPD, GPIO_MODE_INPUT);
    gpio_config(PIN_ENC_R_B, GPIO_CNF_IN_PUPD, GPIO_MODE_INPUT);
    gpio_set(PIN_ENC_L_A);
    gpio_set(PIN_ENC_L_B);
    gpio_set(PIN_ENC_R_A);
    gpio_set(PIN_ENC_R_B);

    /* --- 串口：TX 复用推挽，RX 浮空输入 --- */
    gpio_config(PIN_UART_IN_TX,  GPIO_CNF_AF_PP,      GPIO_MODE_OUT_50MHZ);
    gpio_config(PIN_UART_IN_RX,  GPIO_CNF_IN_PUPD,    GPIO_MODE_INPUT);
    gpio_config(PIN_UART_LINK_TX, GPIO_CNF_AF_PP,     GPIO_MODE_OUT_50MHZ);
    gpio_config(PIN_UART_LINK_RX, GPIO_CNF_IN_PUPD,   GPIO_MODE_INPUT);
    gpio_config(PIN_UART_DBG_TX, GPIO_CNF_AF_PP,      GPIO_MODE_OUT_50MHZ);
    gpio_config(PIN_UART_DBG_RX, GPIO_CNF_IN_PUPD,    GPIO_MODE_INPUT);
    /* 上拉：ODR 置高即启用内部上拉。RX 脚悬空时不会拾取噪声乱码，
     * 否则解析器可能偶尔拼出一个「合法帧」，让电机自己抖一下。 */
    PIN_PORT(PIN_UART_IN_RX)->BSRR   = PIN_MASK(PIN_UART_IN_RX);
    PIN_PORT(PIN_UART_LINK_RX)->BSRR = PIN_MASK(PIN_UART_LINK_RX);
    PIN_PORT(PIN_UART_DBG_RX)->BSRR  = PIN_MASK(PIN_UART_DBG_RX);

    /* --- LED：PC13，低电平点亮；需要先解锁备份域并关掉 TAMPER --- */
    RCC->APB1ENR |= RCC_APB1ENR_PWREN | RCC_APB1ENR_BKPEN;
    PWR->CR |= PWR_CR_DBP;
    BKP->CR &= ~BKP_CR_TPE;
    gpio_config(PIN_LED, GPIO_CNF_OUT_PP, GPIO_MODE_OUT_2MHZ);
    gpio_set(PIN_LED);      /* 先熄灭 */
}

/* ------------------------------------------------------------------ */
/* SysTick                                                             */
/* ------------------------------------------------------------------ */
void board_systick_init(void)
{
    /* 按实际主频算，晶振没起来（8MHz）时 1ms 仍然是 1ms */
    SYSTICK->LOAD = (g_sysclk_hz / 1000UL) - 1UL;
    SYSTICK->VAL = 0;
    SYSTICK->CTRL = SYSTICK_CTRL_CLKSOURCE | SYSTICK_CTRL_TICKINT | SYSTICK_CTRL_ENABLE;
}

void SysTick_Handler(void)
{
    g_ms_ticks++;
    if ((g_ms_ticks % CONTROL_PERIOD_MS) == 0) {
        s_ctrl_ticks++;
    }
}

uint32_t millis(void)
{
    return g_ms_ticks;
}

void delay_ms(uint32_t ms)
{
    uint32_t start = g_ms_ticks;
    while ((g_ms_ticks - start) < ms) { }
}

bool control_period_elapsed(void)
{
    if (s_ctrl_ticks) {
        s_ctrl_ticks = 0;
        return true;
    }
    return false;
}

/* ------------------------------------------------------------------ */
/* LED                                                                 */
/* ------------------------------------------------------------------ */
void led_write(int on)
{
    (void) on;
    /* 板载 LED 是低电平点亮 */
    if (on) {
        gpio_reset(PIN_LED);
    } else {
        gpio_set(PIN_LED);
    }
}

void led_toggle(void)
{
    PIN_PORT(PIN_LED)->ODR ^= PIN_MASK(PIN_LED);
}

void board_boot_indicate(void)
{
    /* 用「常亮 / 全暗」表示身份，而不是闪几下。
     *
     * 原因：数闪几下太容易数错，而且紧跟着就是状态灯（快闪/慢闪），
     * 两者会连成一片。常亮和全暗没有歧义，隔着一米也看得出来。
     *
     *   前桥（master）：上电后 LED 常亮 1.2 秒
     *   后桥（slave）： 上电后 LED 全暗 1.2 秒
     */
#if CAR_IS_MASTER
    led_write(1);            /* 亮 */
    delay_ms(1200);
    led_write(0);            /* 灭 */
#else
    led_write(0);            /* 保持不亮 */
    delay_ms(1200);
#endif
    delay_ms(400);           /* 空一拍，再开始状态闪烁 */
}

void board_hw_assert_failed(const char *file, int line)
{
    (void) file;
    (void) line;
    __disable_irq();
    for (;;) {
        PIN_PORT(PIN_LED)->ODR ^= PIN_MASK(PIN_LED);
        for (volatile uint32_t i = 0; i < 200000; i++) { }
    }
}
