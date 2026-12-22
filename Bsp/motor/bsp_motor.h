#ifndef BSP_MOTOR_H
#define BSP_MOTOR_H

#include <stdint.h>

#define MOTOR_NUM   3                          // 电机数量：M1~M3

/* 初始化三路电机引脚及脉冲定时器。 */
void Motor_Init(void);
/* 设置指定电机运行方向：id 0~2，dir 1 正转、-1 反转、0 停止。 */
void Motor_SetRun(uint8_t id, int8_t dir);
/* 读取指定电机当前方向：1 正转、-1 反转、0 停止。 */
int8_t Motor_GetState(uint8_t id);
/* 每次主循环调用，KEY1/KEY2 点动控制 M1 正反转（松手停按键启动项、双键同按停机，不打断触摸保持运行），20次循环消抖。 */
void Motor_KeyScan(void);

#endif
