/**
 * @file    motor.h
 * @brief   直流电机驱动（TB6612），每块板两个轮子
 */
#ifndef MOTOR_H
#define MOTOR_H

#include <stdint.h>

#define MOTOR_COUNT 2       /* 0 = 左轮，1 = 右轮 */

void motor_init(void);

/**
 * @brief  设置某个电机的输出
 * @param  idx   0=左 1=右
 * @param  duty  -1000~1000，正数前进，负数后退，0 滑行
 */
void motor_set(uint8_t idx, int16_t duty);

void motor_stop_all(void);    /* 全部滑行 */
void motor_brake_all(void);   /* 全部短接刹车 */
void motor_brake(uint8_t idx);/* 单个轮子短接刹车（急停用） */

#endif /* MOTOR_H */
