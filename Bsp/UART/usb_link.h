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

/* USB here means the board USB-to-TTL bridge feeding USART1. */
void USBLink_Init(void);
void USBLink_Task(void);

#endif
