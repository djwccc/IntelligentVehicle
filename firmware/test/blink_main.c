/**
 * @file    blink_main.c
 * @brief   最小固件：只让 PC13 的 LED 闪，别的什么都不做
 *
 * 用途：当「烧录成功但板子没反应」时，用这个排除一切软件因素。
 *
 *   上电后 LED 每约 1 秒亮灭一次（约 0.5 秒亮、0.5 秒灭）。
 *
 * 它故意做了这些取舍：
 *   - 不配时钟，用复位后的 HSI 8MHz 跑（晶振坏了也能闪）
 *   - 不配 SysTick、不配串口、不初始化任何外设
 *   - 只有一个死循环翻转 PC13
 *
 * 所以：
 *   能闪  -> 芯片、供电、烧录、BOOT0 全都没问题，问题在完整固件里
 *   不闪  -> 不是软件问题（没供电 / BOOT0=1 / LED 坏了 / 芯片锁了）
 */
#include <stdint.h>
#include "config.h"
#include "stm32f103_regs.h"

int main(void)
{
    RCC->APB2ENR |= RCC_APB2ENR_IOPCEN;

    GPIO_TypeDef *g = (GPIO_TypeDef *) (PIN_PORT(PIN_LED));
    uint32_t n = PIN_IDX(PIN_LED);
    uint32_t shift = 4 * (n & 7UL);

    /* 推挽输出 2MHz */
    if (n < 8) {
        g->CRL = (g->CRL & ~(0xFUL << shift)) | (0x2UL << shift);
    } else {
        g->CRH = (g->CRH & ~(0xFUL << shift)) | (0x2UL << shift);
    }

    for (;;) {
        g->ODR &= ~(1UL << n);                     /* LED 低电平亮 */
        for (volatile uint32_t i = 0; i < 500000; i++) { }
        g->ODR |= (1UL << n);
        for (volatile uint32_t i = 0; i < 500000; i++) { }
    }
}
