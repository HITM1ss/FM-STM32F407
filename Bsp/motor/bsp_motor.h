#ifndef BSP_MOTOR_H
#define BSP_MOTOR_H

#include <stdint.h>

#define MOTOR_NUM              3U              // 电机数量：M1~M3
#define MOTOR_FREQ_MIN_HZ      1U              // 各轴最小运行频率 1Hz
#define MOTOR_FREQ_MAX_HZ      20000U          // 各轴安全频率上限 20kHz（超限时固件自动钳位）
#define MOTOR_FREQ_DEFAULT_HZ  10000U          // 上电及退出 USB 接管后恢复的默认频率 10kHz

/* 初始化三路电机引脚及脉冲定时器。 */
void Motor_Init(void);
/* 设置指定电机运行方向：id 0~2，dir 1 正转、-1 反转、0 停止（使用该轴当前频率）。 */
void Motor_SetRun(uint8_t id, int8_t dir);
/* 三轴同步设置带符号脉冲频率（单位 1Hz：>0 正转、<0 反转、0 停止）；
 * 超出 ±MOTOR_FREQ_MAX_HZ 自动钳位并返回 1，未触发钳位返回 0。 */
uint8_t Motor_SetSpeedAll(const int32_t speedsHz[MOTOR_NUM]);
/* 停止三轴并将各轴频率复位为默认 10kHz（用于超时退出 USB 接管）。 */
void Motor_StopAndResetFreq(void);
/* 读取指定电机当前方向：1 正转、-1 反转、0 停止。 */
int8_t Motor_GetState(uint8_t id);
/* 读取指定电机最新目标配置频率（Hz）。 */
uint32_t Motor_GetFreq(uint8_t id);
/* 读取指定电机已装载的带符号频率配置（Hz，停止返回 0；非电机实测速度）。 */
int32_t Motor_GetSignedSpeed(uint8_t id);
/* 每次主循环调用，KEY1/KEY2 点动控制 M1 正反转（松手停按键启动项、双键同按停机，不打断触摸保持运行），20次循环消抖。 */
void Motor_KeyScan(void);
/* USB 独占接管开关：active=1 时本地按键与屏幕触摸按钮失效；active=0 恢复本地控制。 */
void Motor_SetRemoteMode(uint8_t active);
/* 读取当前是否处于 USB 独占接管。 */
uint8_t Motor_IsRemoteMode(void);

#endif
