/**
 * @file    config.h
 * @brief   硬件参数表（改接线/换电机才需要动这个文件）
 *
 * 真正「控制行为」的 6 个数字不在这里，在 src/control.c 的最上面。
 * 这个文件只管：哪根线接哪个脚、电机方向正不正、串口怎么配。
 *
 * 两块板烧同一份代码，靠两个编译开关区分：
 *   -DCAR_AXLE=0/1       这一板是前桥(0)还是后桥(1)
 *   -DCAR_IS_MASTER=1/0  这一板接不接 OpenMV（接 = 前桥，做决策）
 * `make front` / `make rear` 就是在改这两个宏。
 */
#ifndef CONFIG_H
#define CONFIG_H

#include <stdint.h>
/* 主机端单元测试不能包含寄存器定义（64 位指针会被截断），所以这里跳过 */
#ifndef UNIT_TEST_HOST
#include "stm32f103_regs.h"
#endif

/* ================================================================== */
/* 0. 板子角色                                                         */
/* ================================================================== */
#define CAR_FRONT_AXLE      0
#define CAR_REAR_AXLE       1

#ifndef CAR_AXLE
#define CAR_AXLE            CAR_FRONT_AXLE
#endif

#ifndef CAR_IS_MASTER
#define CAR_IS_MASTER       1
#endif

#if (CAR_AXLE != CAR_FRONT_AXLE) && (CAR_AXLE != CAR_REAR_AXLE)
#error "CAR_AXLE 只能是 CAR_FRONT_AXLE 或 CAR_REAR_AXLE"
#endif

/* ================================================================== */
/* 1. 引脚分配（两块板完全一样）                                        */
/* ================================================================== */
#define GPIOA_BASE          0x40010800UL
#define GPIOB_BASE          0x40010C00UL

/** 把「端口基地址 + 引脚号」压成一个 32 位数，低 4 位是引脚号 0~15 */
#define PIN(base, n)        ((uint32_t)(base) | (uint32_t)(n))
#define PIN_PORT(p)         ((GPIO_TypeDef *)((p) & 0xFFFFFFF0UL))
#define PIN_IDX(p)          ((uint32_t)((p) & 0xFUL))
#define PIN_MASK(p)         ((uint32_t)(1UL << PIN_IDX(p)))

/* 电机 PWM：每块板两个轮子，用 TIM1 的 CH1/CH2 */
#define PIN_PWM_L           PIN(GPIOA_BASE, 8)    /* PA8  TIM1_CH1 → 左轮 */
#define PIN_PWM_R           PIN(GPIOA_BASE, 9)    /* PA9  TIM1_CH2 → 右轮 */

/* 电机方向：每个电机两个脚 */
#define PIN_L_IN1           PIN(GPIOB_BASE, 12)
#define PIN_L_IN2           PIN(GPIOB_BASE, 13)
#define PIN_R_IN1           PIN(GPIOB_BASE, 14)
#define PIN_R_IN2           PIN(GPIOB_BASE, 15)

/* TB6612 待机脚（接 3.3V 也可以） */
#define PIN_TB_STBY         PIN(GPIOB_BASE, 2)

/* 编码器：TIM2 = 左轮，TIM3 = 右轮 */
#define PIN_ENC_L_A         PIN(GPIOA_BASE, 0)    /* TIM2_CH1 */
#define PIN_ENC_L_B         PIN(GPIOA_BASE, 1)    /* TIM2_CH2 */
#define PIN_ENC_R_A         PIN(GPIOA_BASE, 6)    /* TIM3_CH1 */
#define PIN_ENC_R_B         PIN(GPIOA_BASE, 7)    /* TIM3_CH2 */

/* USART2：本板的输入口（前桥接 OpenMV，后桥接前桥） */
#define PIN_UART_IN_TX      PIN(GPIOA_BASE, 2)
#define PIN_UART_IN_RX      PIN(GPIOA_BASE, 3)

/* USART3：前桥往后桥发轮速 */
#define PIN_UART_LINK_TX    PIN(GPIOB_BASE, 10)
#define PIN_UART_LINK_RX    PIN(GPIOB_BASE, 11)

/* USART1：调试打印（重映射到 PB6/PB7，因为 PA9 被 PWM 占了） */
#define PIN_UART_DBG_TX     PIN(GPIOB_BASE, 6)
#define PIN_UART_DBG_RX     PIN(GPIOB_BASE, 7)

/* 板载 LED：PC13，低电平点亮 */
#define PIN_LED             PIN(0x40011000UL, 13)

/* ================================================================== */
/* 2. 机械参数（换轮子/换电机才改）                                     */
/* ================================================================== */
#define WHEEL_DIAMETER_MM   65.0f     /* 轮径 */
#define ENCODER_PPR         11.0f     /* 编码器每转脉冲数 */
#define GEAR_RATIO          30.0f     /* 减速比 */
#define QUADRATURE          4.0f      /* 四倍频 */

/** 轮子转一圈的计数 = 11 × 4 × 30 = 1320 */
#define ENC_CNT_PER_REV     (ENCODER_PPR * QUADRATURE * GEAR_RATIO)
/** 每个计数走多远（mm） */
#define MM_PER_CNT          (3.14159265f * WHEEL_DIAMETER_MM / ENC_CNT_PER_REV)
/** 一个 10ms 周期内单个编码器最多能数到多少。超过说明在数干扰，直接截断。 */
#define ENC_DELTA_MAX       200

/* ================================================================== */
/* 3. 节拍与 PWM                                                       */
/* ================================================================== */
#define CONTROL_PERIOD_MS   10          /* 控制周期 10ms = 100Hz */
#define PWM_ARR             3599        /* 72MHz / 3600 = 20kHz */
#define PWM_MAX             1000        /* 占空比分辨率 0~1000 */

/* ================================================================== */
/* 4. 单轮速度闭环 PID（只有 demo 固件用；主固件是开环占空比）           */
/* ================================================================== */
/* 这组增益来自控制手在实车上调好的值，只换算了单位：
 *   他的单位：每 10ms 的编码器计数
 *   本工程：  mm/s
 *   1 计数/10ms ≈ 15.47 mm/s
 * 要跟他同步，只改 PID_*_CNT 三个数。 */
#define CNT_PER_PERIOD_TO_MM_S  (MM_PER_CNT * (1000.0f / (float) CONTROL_PERIOD_MS))

#define PID_KP_CNT          10.0f
#define PID_KI_CNT          0.5f
#define PID_KD_CNT          0.5f

#define PID_KP              (PID_KP_CNT / CNT_PER_PERIOD_TO_MM_S)
#define PID_KI              (PID_KI_CNT / CNT_PER_PERIOD_TO_MM_S)
#define PID_KD              (PID_KD_CNT / CNT_PER_PERIOD_TO_MM_S)
#define PID_OUT_LIMIT       1000.0f

/* ================================================================== */
/* 5. 通信                                                             */
/* ================================================================== */
#define LINK_BAUDRATE       115200      /* 前桥 → 后桥 */
#define DBG_BAUDRATE        115200      /* 调试口 PB6/PB7 */
#define DBG_PERIOD_MS       200         /* 调试打印周期 5Hz */

#define LINK_PERIOD_MS      20          /* 前桥每 20ms 给后桥发一次 */
#define LINK_TIMEOUT_MS     60          /* 后桥 60ms 收不到 → 停 */

/* 视觉A 的 OpenMV 发 <ang,off,flag>，他们的 ang 正负与我们对「往哪打」的
 * 约定相反与否，全靠这一个开关。实测车往偏的方向拐，就 0 → 1。 */
#define ASC_INVERT_SIGN     0

/* ================================================================== */
/* 6. 电机方向（装反了才改）                                            */
/* ================================================================== */
/* 改这里只改「电的方向」。编码器焊在电机屁股上，电机反向它的读数也反向，
 * 两者依然配套，所以下面的 ENC_DIR_SIGN 一般不用动。 */
#if CAR_AXLE == CAR_FRONT_AXLE
#define MOTOR_DIR_SIGN_L    (-1)
#define MOTOR_DIR_SIGN_R    (-1)
#else
#define MOTOR_DIR_SIGN_L    (-1)
#define MOTOR_DIR_SIGN_R    (+1)
#endif

#define ENC_DIR_SIGN_L      (+1)
#define ENC_DIR_SIGN_R      (+1)

/* ================================================================== */
/* 7. 自走演示固件 demo（只有 test/demo_main.c 用）                     */
/* ================================================================== */
#define DEMO_SPEED_MM_S     20          /* 演示目标速度 mm/s */
#define DEMO_PID_KI         (PID_KI * 20.0f)   /* 低速时积分要放大才动得起来 */

#endif /* CONFIG_H */
