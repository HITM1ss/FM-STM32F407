#ifndef __USB_LINK_H
#define __USB_LINK_H

#include <stdint.h>

#define USB_LINK_VERSION          1U
#define USB_LINK_SOF0             0xA5U
#define USB_LINK_SOF1             0x5AU
#define USB_LINK_MAX_PAYLOAD     256U
#define USB_LINK_FRAME_OVERHEAD  10U

#define USB_LINK_TYPE_PING        0x01U
#define USB_LINK_TYPE_PONG        0x81U
#define USB_LINK_TYPE_MOTOR_SET   0x10U   /* 主机 -> STM32：实时三轴速度控制，payload 13 字节 [axis_count(1), speed_hz[3](i32 LE)] */
#define USB_LINK_TYPE_MOTOR_GET   0x11U   /* 主机 -> STM32：查询实时状态，payload 长度 0 */
#define USB_LINK_TYPE_MOTOR_STATE 0x91U   /* STM32 -> 主机：payload 15 字节 [takeover(1), flags(1), axis_count(1), speed_hz[3](i32 LE)] */

#define USB_LINK_MOTOR_SET_LEN      13U   /* 1 + 3*4：axis_count(=3) + M1~M3 有符号频率 int32 LE（单位 1Hz） */
#define USB_LINK_MOTOR_STATE_LEN    15U   /* 3 + 3*4：takeover + flags + axis_count(=3) + 实际生效有符号频率 int32 LE */
#define USB_LINK_MOTOR_FLAG_CLAMPED 0x01U /* flags bit0：最近一次 MOTOR_SET 有轴超 ±20kHz 并被固件钳位 */
#define USB_LINK_MOTOR_TIMEOUT_MS  500U   /* 合法 SET 完整收帧起计；到期停三轴、恢复本地控制并复位默认 10kHz */

/* 帧格式（多字节小端）：A5 5A | ver(1) | type(1) | seq(2) | len(2) | payload(N) | CRC16(2)
 * CRC16-Modbus（初值 0xFFFF，多项式 0xA001），校验范围从 ver 到 payload 末尾。
 * MOTOR_SET payload（13 字节）：
 *   [0]      axis_count（uint8，当前固件必须为 3，预留后续扩展 6 轴）
 *   [1..12]  M1~M3 目标有符号脉冲频率（3 × int32 小端，单位 1Hz：>0 正转、<0 反转、0 停止）
 *   超出 ±20000Hz 时固件自动钳位至 ±20000Hz，并在回包 flags bit0 置位 CLAMPED。
 * MOTOR_STATE payload（15 字节）：
 *   [0]      takeover（0=本地控制，1=USB 独占接管）
 *   [1]      flags（bit0=CLAMPED，其余保留 0）
 *   [2]      axis_count（当前为 3）
 *   [3..14]  M1~M3 当前实际生效的有符号频率（3 × int32 小端，停止为 0）
 * 合法 MOTOR_SET 以串口接收中断记录的最后一字节 tick 为完整收帧时刻，起计 500ms；
 * 执行前已到期的帧整帧忽略，不接管、不执行、不刷新期限。
 * 未到期 SET 进入 USB 独占接管，期限仍从收帧时刻起计，而非处理/执行时刻。
 * PING / MOTOR_GET 不刷新超时也不改变接管状态。 */

/* USB here means the board USB-to-TTL bridge feeding USART1. */
void USBLink_Init(void);
void USBLink_Task(void);

#endif
