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
#define USB_LINK_TYPE_MOTOR_SET   0x10U   /* 主机 -> STM32：三轴同步设置，payload 9 字节（状态3 + 频率6） */
#define USB_LINK_TYPE_MOTOR_GET   0x11U   /* 主机 -> STM32：查询三轴状态，payload 长度 0 */
#define USB_LINK_TYPE_MOTOR_STATE 0x91U   /* STM32 -> 主机：payload 4 字节 [独占标志,M1,M2,M3] */

#define USB_LINK_MOTOR_SET_LEN    9U      /* [M1状态,M2状态,M3状态, M1频率u16, M2频率u16, M3频率u16] */
#define USB_LINK_MOTOR_STOP       0x00U   /* 停止 */
#define USB_LINK_MOTOR_FWD        0x01U   /* 正转 */
#define USB_LINK_MOTOR_REV        0x02U   /* 反转 */
#define USB_LINK_MOTOR_FREQ_UNIT_HZ 10U   /* 频率字段 1 个 LSB = 0.01kHz = 10Hz */
#define USB_LINK_MOTOR_TIMEOUT_MS 500U    /* 仅三轴控制帧刷新，超时自动停三轴并恢复本地控制 */

/* 帧格式（多字节小端）：A5 5A | ver(1) | type(1) | seq(2) | len(2) | payload(N) | CRC16(2)
 * CRC16-Modbus（初值 0xFFFF，多项式 0xA001），校验范围从 ver 到 payload 末尾。
 * MOTOR_SET payload（9 字节）：状态 [M1,M2,M3] 各 1 字节（00停/01正转/02反转），
 *   后跟各轴频率各 2 字节 uint16 小端：整数 0~65535 对应 0.00~655.35kHz（每 1 = 0.01kHz = 10Hz）。
 *   停止轴频率填 0 表示保持该轴原频率；运行轴频率填 0（0Hz）则整帧忽略。
 * 收到合法 MOTOR_SET 帧后自动进入 USB 独占接管；仅 MOTOR_SET 刷新超时，
 * PING / MOTOR_GET 不维持电机运行；MOTOR_STATE 回复仅含状态不含频率。 */

/* USB here means the board USB-to-TTL bridge feeding USART1. */
void USBLink_Init(void);
void USBLink_Task(void);

#endif
