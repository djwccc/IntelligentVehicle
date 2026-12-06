/**
 * @file    stm32f103_regs.h
 * @brief   STM32F103C8T6 最小寄存器定义（自包含，不依赖 CMSIS / HAL / 任何 SDK）
 *
 * 只收录本项目用到的外设与位。这样整个工程 clone 下来就能编译，
 * 不需要装 CubeMX、不需要拷 Standard Peripheral Library。
 */
#ifndef STM32F103_REGS_H
#define STM32F103_REGS_H

#include <stdint.h>

#define __IO volatile

/* ------------------------------------------------------------------ */
/* 基础工具                                                            */
/* ------------------------------------------------------------------ */
#define BIT(n)              (1UL << (n))
#define SET_BITS(reg, msk)  ((reg) |= (msk))
#define CLR_BITS(reg, msk)  ((reg) &= ~(msk))
#define MOD_BITS(reg, msk, v) ((reg) = ((reg) & ~(msk)) | ((v) & (msk)))

static inline void __disable_irq(void) { __asm volatile ("cpsid i" ::: "memory"); }
static inline void __enable_irq(void)  { __asm volatile ("cpsie i" ::: "memory"); }
static inline void __dsb(void)         { __asm volatile ("dsb 0xF" ::: "memory"); }
static inline void __wfi(void)         { __asm volatile ("wfi"); }

/* ------------------------------------------------------------------ */
/* FLASH                                                               */
/* ------------------------------------------------------------------ */
typedef struct {
    __IO uint32_t ACR;
    __IO uint32_t KEYR;
    __IO uint32_t OPTKEYR;
    __IO uint32_t SR;
    __IO uint32_t CR;
    __IO uint32_t AR;
    __IO uint32_t RESERVED;
    __IO uint32_t OBR;
    __IO uint32_t WRPR;
} FLASH_TypeDef;

#define FLASH               ((FLASH_TypeDef *) 0x40022000UL)
#define FLASH_ACR_LATENCY_2 BIT(1)
#define FLASH_ACR_PRFTBE    BIT(4)

/* ------------------------------------------------------------------ */
/* RCC                                                                 */
/* ------------------------------------------------------------------ */
typedef struct {
    __IO uint32_t CR;
    __IO uint32_t CFGR;
    __IO uint32_t CIR;
    __IO uint32_t APB2RSTR;
    __IO uint32_t APB1RSTR;
    __IO uint32_t AHBENR;
    __IO uint32_t APB2ENR;
    __IO uint32_t APB1ENR;
    __IO uint32_t BDCR;
    __IO uint32_t CSR;
} RCC_TypeDef;

#define RCC                 ((RCC_TypeDef *) 0x40021000UL)

/* CR */
#define RCC_CR_HSION        BIT(0)
#define RCC_CR_HSIRDY       BIT(1)
#define RCC_CR_HSEON        BIT(16)
#define RCC_CR_HSERDY       BIT(17)
#define RCC_CR_PLLON        BIT(24)
#define RCC_CR_PLLRDY       BIT(25)
/* CFGR */
#define RCC_CFGR_SW_PLL     0x2UL
#define RCC_CFGR_SWS_MASK   0xCU
#define RCC_CFGR_SWS_PLL    0x8UL
#define RCC_CFGR_HPRE_DIV1  (0x0UL << 4)
#define RCC_CFGR_PPRE1_DIV2 (0x4UL << 8)
#define RCC_CFGR_PPRE2_DIV1 (0x0UL << 11)
#define RCC_CFGR_PLLSRC_HSE BIT(16)
#define RCC_CFGR_PLLMUL_9   (0x7UL << 18)
/* APB2ENR */
#define RCC_APB2ENR_AFIOEN  BIT(0)
#define RCC_APB2ENR_IOPAEN  BIT(2)
#define RCC_APB2ENR_IOPBEN  BIT(3)
#define RCC_APB2ENR_IOPCEN  BIT(4)
#define RCC_APB2ENR_TIM1EN  BIT(11)
#define RCC_APB2ENR_USART1EN BIT(14)
/* APB1ENR */
#define RCC_APB1ENR_TIM2EN  BIT(0)
#define RCC_APB1ENR_TIM3EN  BIT(1)
#define RCC_APB1ENR_TIM4EN  BIT(2)
#define RCC_APB1ENR_USART2EN BIT(17)
#define RCC_APB1ENR_USART3EN BIT(18)

/* ------------------------------------------------------------------ */
/* GPIO                                                                */
/* ------------------------------------------------------------------ */
typedef struct {
    __IO uint32_t CRL;
    __IO uint32_t CRH;
    __IO uint32_t IDR;
    __IO uint32_t ODR;
    __IO uint32_t BSRR;
    __IO uint32_t BRR;
    __IO uint32_t LCKR;
} GPIO_TypeDef;

#define GPIOA               ((GPIO_TypeDef *) 0x40010800UL)
#define GPIOB               ((GPIO_TypeDef *) 0x40010C00UL)
#define GPIOC               ((GPIO_TypeDef *) 0x40011000UL)

/* CRL/CRH 里每个引脚 4 bit：[3:2]=CNF, [1:0]=MODE */
#define GPIO_MODE_INPUT     0x0UL
#define GPIO_MODE_OUT_2MHZ  0x2UL
#define GPIO_MODE_OUT_50MHZ 0x3UL
#define GPIO_CNF_IN_ANALOG  0x0UL  /* 00 */
#define GPIO_CNF_IN_FLOAT   0x1UL  /* 01，CNF=01 MODE=00 → 0x4 */
#define GPIO_CNF_IN_PUPD    0x2UL  /* 10，CNF=10 MODE=00 → 0x8 */
#define GPIO_CNF_OUT_PP     0x0UL  /* 00，CNF=00 MODE=10 → 0x2 */
#define GPIO_CNF_OUT_OD     0x1UL
#define GPIO_CNF_AF_PP      0x2UL  /* 10，CNF=10 MODE=11 → 0xB */

#define GPIO_PIN_CFG(cnt, cnf, mode) ((uint32_t)((cnf) << 2 | (mode)) << (4 * (cnt)))

/* 引脚编码 = 端口基地址 | 引脚号(0~15)，见 config.h 里的 PIN() 宏。
 * 低 4 位是引脚号，所以掩码要现算：1 << (p & 0xF)。 */
#define PIN_PORT_OF(base_pin)   ((GPIO_TypeDef *) ((base_pin) & 0xFFFFFFF0UL))
#define PIN_BIT_OF(base_pin)    (1UL << ((base_pin) & 0xFUL))

static inline void gpio_set(uint32_t base_pin)
{
    PIN_PORT_OF(base_pin)->BSRR = PIN_BIT_OF(base_pin);
}
static inline void gpio_reset(uint32_t base_pin)
{
    PIN_PORT_OF(base_pin)->BRR = PIN_BIT_OF(base_pin);
}

/* ------------------------------------------------------------------ */
/* AFIO / EXTI                                                         */
/* ------------------------------------------------------------------ */
typedef struct {
    __IO uint32_t EVCR;
    __IO uint32_t MAPR;
    __IO uint32_t EXTICR[4];
} AFIO_TypeDef;

#define AFIO                ((AFIO_TypeDef *) 0x40010000UL)

typedef struct {
    __IO uint32_t IMR;
    __IO uint32_t EMR;
    __IO uint32_t RTSR;
    __IO uint32_t FTSR;
    __IO uint32_t SWIER;
    __IO uint32_t PR;
} EXTI_TypeDef;

#define EXTI                ((EXTI_TypeDef *) 0x40010400UL)

/* ------------------------------------------------------------------ */
/* TIM                                                                 */
/* ------------------------------------------------------------------ */
typedef struct {
    __IO uint32_t CR1;
    __IO uint32_t CR2;
    __IO uint32_t SMCR;
    __IO uint32_t DIER;
    __IO uint32_t SR;
    __IO uint32_t EGR;
    __IO uint32_t CCMR1;
    __IO uint32_t CCMR2;
    __IO uint32_t CCER;
    __IO uint32_t CNT;
    __IO uint32_t PSC;
    __IO uint32_t ARR;
    __IO uint32_t RCR;      /* 仅 TIM1 有效，其他定时器保留 */
    __IO uint32_t CCR1;
    __IO uint32_t CCR2;
    __IO uint32_t CCR3;
    __IO uint32_t CCR4;
    __IO uint32_t BDTR;     /* 仅 TIM1 有效 */
    __IO uint32_t DCR;
    __IO uint32_t DMAR;
} TIM_TypeDef;

#define TIM1                ((TIM_TypeDef *) 0x40012C00UL)
#define TIM2                ((TIM_TypeDef *) 0x40000000UL)
#define TIM3                ((TIM_TypeDef *) 0x40000400UL)
#define TIM4                ((TIM_TypeDef *) 0x40000800UL)

#define TIM_CR1_CEN         BIT(0)
#define TIM_CR1_ARPE        BIT(7)
#define TIM_EGR_UG          BIT(0)
#define TIM_SMCR_SMS_ENC3   (0x3UL << 0)   /* 编码器模式 3：TI1/TI2 双边沿 = 4 倍频 */
#define TIM_CCMR1_CC1S_TI1  (0x1UL << 0)
#define TIM_CCMR1_CC2S_TI2  (0x1UL << 8)
#define TIM_CCMR1_OC1M_PWM1 (0x6UL << 4)
#define TIM_CCMR1_OC1PE     BIT(3)
#define TIM_CCMR1_OC2M_PWM1 (0x6UL << 12)
#define TIM_CCMR1_OC2PE     BIT(11)
#define TIM_CCMR2_OC3M_PWM1 (0x6UL << 4)
#define TIM_CCMR2_OC3PE     BIT(3)
#define TIM_CCMR2_OC4M_PWM1 (0x6UL << 12)
#define TIM_CCMR2_OC4PE     BIT(11)
#define TIM_CCER_CC1E       BIT(0)
#define TIM_CCER_CC2E       BIT(4)
#define TIM_CCER_CC3E       BIT(8)
#define TIM_CCER_CC4E       BIT(12)
#define TIM_BDTR_MOE        BIT(15)

/* ------------------------------------------------------------------ */
/* USART                                                               */
/* ------------------------------------------------------------------ */
typedef struct {
    __IO uint32_t SR;
    __IO uint32_t DR;
    __IO uint32_t BRR;
    __IO uint32_t CR1;
    __IO uint32_t CR2;
    __IO uint32_t CR3;
    __IO uint32_t GTPR;
} USART_TypeDef;

#define USART1              ((USART_TypeDef *) 0x40013800UL)
#define USART2              ((USART_TypeDef *) 0x40004400UL)
#define USART3              ((USART_TypeDef *) 0x40004800UL)

#define USART_SR_TXE        BIT(7)
#define USART_SR_RXNE       BIT(5)
#define USART_SR_ORE        BIT(3)
#define USART_CR1_RE        BIT(2)
#define USART_CR1_TE        BIT(3)
#define USART_CR1_RXNEIE    BIT(5)
#define USART_CR1_UE        BIT(13)

/* ------------------------------------------------------------------ */
/* PWR / BKP（只为把 PC13 当普通 IO 用，Blue Pill 的 LED 在这）           */
/* ------------------------------------------------------------------ */
typedef struct {
    __IO uint32_t CR;
    __IO uint32_t CSR;
} PWR_TypeDef;

#define PWR                 ((PWR_TypeDef *) 0x40007000UL)
#define PWR_CR_DBP          BIT(8)

typedef struct {
    __IO uint32_t RESERVED0;
    __IO uint16_t DR1;
    uint16_t RESERVED1;
    __IO uint16_t DR2;
    uint16_t RESERVED2;
    __IO uint16_t DR3;
    uint16_t RESERVED3;
    __IO uint16_t DR4;
    uint16_t RESERVED4;
    __IO uint16_t DR5;
    uint16_t RESERVED5;
    __IO uint16_t DR6;
    uint16_t RESERVED6;
    __IO uint16_t DR7;
    uint16_t RESERVED7;
    __IO uint16_t DR8;
    uint16_t RESERVED8;
    __IO uint16_t DR9;
    uint16_t RESERVED9;
    __IO uint16_t DR10;
    uint16_t RESERVED10;
    __IO uint16_t RTCCR;
    uint16_t RESERVED11;
    __IO uint16_t CR;
    uint16_t RESERVED12;
    __IO uint16_t CSR;
} BKP_TypeDef;

#define BKP                 ((BKP_TypeDef *) 0x40006C00UL)
#define BKP_CR_TPE          BIT(1)

#define RCC_APB1ENR_BKPEN   BIT(27)
#define RCC_APB1ENR_PWREN   BIT(28)

/* ------------------------------------------------------------------ */
/* SysTick / NVIC / SCB                                                */
/* ------------------------------------------------------------------ */
typedef struct {
    __IO uint32_t CTRL;
    __IO uint32_t LOAD;
    __IO uint32_t VAL;
    __IO uint32_t CALIB;
} SysTick_Type;

#define SYSTICK             ((SysTick_Type *) 0xE000E010UL)
#define SYSTICK_CTRL_ENABLE BIT(0)
#define SYSTICK_CTRL_TICKINT BIT(1)
#define SYSTICK_CTRL_CLKSOURCE BIT(2)

typedef struct {
    __IO uint32_t ISER[8];
    uint32_t RESERVED0[24];
    __IO uint32_t ICER[8];
} NVIC_Type;

#define NVIC                ((NVIC_Type *) 0xE000E100UL)
#define NVIC_IPR            ((volatile uint8_t *) 0xE000E400UL)

static inline void nvic_enable_irq(uint32_t irq)
{
    NVIC->ISER[irq >> 5] = (uint32_t) (1UL << (irq & 0x1FUL));
}
static inline void nvic_set_priority(uint32_t irq, uint8_t prio)
{
    NVIC_IPR[irq] = (uint8_t) (prio << 4);
}

/* 中断号（与本工程相关部分） */
#define EXTI9_5_IRQn        23
#define TIM2_IRQn           28
#define USART2_IRQn         38
#define USART3_IRQn         39
#define EXTI15_10_IRQn      40

typedef struct {
    __IO uint32_t CPUID;
    __IO uint32_t ICSR;
    __IO uint32_t VTOR;
    __IO uint32_t AIRCR;
    __IO uint32_t SCR;
    __IO uint32_t CCR;
    __IO uint32_t SHPR[3];
    __IO uint32_t SHCSR;
} SCB_Type;

#define SCB                 ((SCB_Type *) 0xE000ED00UL)

static inline void system_reset(void)
{
    SCB->AIRCR = 0x05FA0004UL;
    for (;;) { }
}

#endif /* STM32F103_REGS_H */
