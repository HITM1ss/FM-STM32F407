#include "usb_link.h"
#include "bsp_UART.h"
#include "bsp_motor.h"
#include "stm32f4xx_hal.h"

#define USB_LINK_HEADER_SIZE   8U
#define USB_LINK_RX_CHUNK_SIZE 64U

static uint8_t  usbLinkRxFrame[USB_LINK_FRAME_OVERHEAD + USB_LINK_MAX_PAYLOAD];
static uint8_t  usbLinkTxFrame[USB_LINK_FRAME_OVERHEAD + USB_LINK_MAX_PAYLOAD];
static uint16_t usbLinkFrameLength = 0;

static uint8_t  usbLinkTakeover = 0U;                 // 1 = 当前处于 USB 独占接管
static uint8_t  usbLinkClamped = 0U;                  // 1 = 最近一次 MOTOR_SET 有轴触发 ±20kHz 钳位
static uint32_t usbLinkLastMotorTick = 0U;            // 最近一次已接受 MOTOR_SET 的完整收帧 tick

static int32_t USBLink_ReadI32LE(const uint8_t *buf)
{
    uint32_t u = ((uint32_t)buf[0]) |
                 ((uint32_t)buf[1] << 8) |
                 ((uint32_t)buf[2] << 16) |
                 ((uint32_t)buf[3] << 24);
    return (int32_t)u;
}

static void USBLink_WriteI32LE(uint8_t *buf, int32_t value)
{
    uint32_t u = (uint32_t)value;

    buf[0] = (uint8_t)(u & 0xFFU);
    buf[1] = (uint8_t)((u >> 8) & 0xFFU);
    buf[2] = (uint8_t)((u >> 16) & 0xFFU);
    buf[3] = (uint8_t)((u >> 24) & 0xFFU);
}

static uint16_t USBLink_Crc16(const uint8_t *data, uint16_t length)
{
    uint16_t crc = 0xFFFFU;

    while (length-- > 0U)
    {
        crc ^= *data++;
        for (uint8_t bit = 0U; bit < 8U; bit++)
        {
            if ((crc & 0x0001U) != 0U)
                crc = (uint16_t)((crc >> 1) ^ 0xA001U);
            else
                crc >>= 1;
        }
    }
    return crc;
}

static void USBLink_ResetParser(void)
{
    usbLinkFrameLength = 0U;
}

static void USBLink_KeepPossibleStart(uint8_t byte)
{
    if (byte == USB_LINK_SOF0)
    {
        usbLinkRxFrame[0] = byte;
        usbLinkFrameLength = 1U;
    }
    else
    {
        usbLinkFrameLength = 0U;
    }
}

static uint8_t USBLink_SendFrame(uint8_t type, uint16_t sequence,
                              const uint8_t *payload, uint16_t payloadLength)
{
    uint16_t crc;
    uint16_t totalLength;

    if (payloadLength > USB_LINK_MAX_PAYLOAD)
        return 0U;

    usbLinkTxFrame[0] = USB_LINK_SOF0;
    usbLinkTxFrame[1] = USB_LINK_SOF1;
    usbLinkTxFrame[2] = USB_LINK_VERSION;
    usbLinkTxFrame[3] = type;
    usbLinkTxFrame[4] = (uint8_t)(sequence & 0xFFU);
    usbLinkTxFrame[5] = (uint8_t)(sequence >> 8);
    usbLinkTxFrame[6] = (uint8_t)(payloadLength & 0xFFU);
    usbLinkTxFrame[7] = (uint8_t)(payloadLength >> 8);

    for (uint16_t i = 0U; i < payloadLength; i++)
        usbLinkTxFrame[USB_LINK_HEADER_SIZE + i] = payload[i];

    crc = USBLink_Crc16(&usbLinkTxFrame[2], (uint16_t)(6U + payloadLength));
    usbLinkTxFrame[USB_LINK_HEADER_SIZE + payloadLength] = (uint8_t)(crc & 0xFFU);
    usbLinkTxFrame[USB_LINK_HEADER_SIZE + payloadLength + 1U] = (uint8_t)(crc >> 8);
    totalLength = (uint16_t)(USB_LINK_FRAME_OVERHEAD + payloadLength);
    return UART1_SendData(usbLinkTxFrame, totalLength);  // 容量不足时整帧拒绝，不覆盖旧帧、不自动重试
}

static uint8_t USBLink_SendMotorState(uint16_t sequence)
{
    uint8_t payload[USB_LINK_MOTOR_STATE_LEN];

    payload[0] = usbLinkTakeover;
    payload[1] = (usbLinkClamped != 0U) ? USB_LINK_MOTOR_FLAG_CLAMPED : 0U;
    payload[2] = (uint8_t)MOTOR_NUM;
    for (uint8_t i = 0U; i < MOTOR_NUM; i++)
        USBLink_WriteI32LE(&payload[3U + i * 4U], Motor_GetSignedSpeed(i));

    return USBLink_SendFrame(USB_LINK_TYPE_MOTOR_STATE, sequence, payload, USB_LINK_MOTOR_STATE_LEN);
}

static void USBLink_HandleMotorSet(const uint8_t *payload, uint16_t sequence, uint32_t receivedTick)
{
    int32_t speedsHz[MOTOR_NUM];

    if (payload[0] != (uint8_t)MOTOR_NUM)
        return;                                       // 轴数不匹配：整帧忽略，不刷新超时
    if ((uint32_t)(HAL_GetTick() - receivedTick) >= USB_LINK_MOTOR_TIMEOUT_MS)
        return;                                       // 完整收帧起计：超期帧不接管、不执行、不刷新期限

    for (uint8_t i = 0U; i < MOTOR_NUM; i++)
        speedsHz[i] = USBLink_ReadI32LE(&payload[1U + i * 4U]);

    if (usbLinkTakeover == 0U)
    {
        usbLinkTakeover = 1U;
        Motor_SetRemoteMode(1U);                      // 锁定本地按键与触摸，进入 USB 独占接管
    }

    usbLinkClamped = Motor_SetSpeedAll(speedsHz);     // 三轴同步更新有符号速度（超 ±20kHz 自动钳位）
    usbLinkLastMotorTick = receivedTick;
    USBLink_SendMotorState(sequence);
}

static void USBLink_HandleFrame(uint32_t receivedTick)
{
    uint16_t payloadLength;
    uint16_t sequence;
    uint16_t receivedCrc;
    uint16_t calculatedCrc;

    if (usbLinkFrameLength < USB_LINK_FRAME_OVERHEAD)
        return;
    if (usbLinkRxFrame[2] != USB_LINK_VERSION)
        return;

    payloadLength = (uint16_t)usbLinkRxFrame[6] |
                    (uint16_t)((uint16_t)usbLinkRxFrame[7] << 8);
    if (payloadLength > USB_LINK_MAX_PAYLOAD)
        return;
    if (usbLinkFrameLength != (uint16_t)(USB_LINK_FRAME_OVERHEAD + payloadLength))
        return;

    receivedCrc = (uint16_t)usbLinkRxFrame[USB_LINK_HEADER_SIZE + payloadLength] |
                  (uint16_t)((uint16_t)usbLinkRxFrame[USB_LINK_HEADER_SIZE + payloadLength + 1U] << 8);
    calculatedCrc = USBLink_Crc16(&usbLinkRxFrame[2], (uint16_t)(6U + payloadLength));
    if (receivedCrc != calculatedCrc)
        return;

    sequence = (uint16_t)usbLinkRxFrame[4] |
               (uint16_t)((uint16_t)usbLinkRxFrame[5] << 8);

    if ((usbLinkRxFrame[3] == USB_LINK_TYPE_PING) && (payloadLength == 0U))
    {
        uint32_t uptime = HAL_GetTick();
        uint8_t payload[4];

        payload[0] = (uint8_t)(uptime & 0xFFU);
        payload[1] = (uint8_t)((uptime >> 8) & 0xFFU);
        payload[2] = (uint8_t)((uptime >> 16) & 0xFFU);
        payload[3] = (uint8_t)((uptime >> 24) & 0xFFU);
        USBLink_SendFrame(USB_LINK_TYPE_PONG, sequence, payload, 4U);
    }
    else if (usbLinkRxFrame[3] == USB_LINK_TYPE_MOTOR_SET)
    {
        if (payloadLength == USB_LINK_MOTOR_SET_LEN)
            USBLink_HandleMotorSet(&usbLinkRxFrame[USB_LINK_HEADER_SIZE], sequence, receivedTick);
    }
    else if ((usbLinkRxFrame[3] == USB_LINK_TYPE_MOTOR_GET) && (payloadLength == 0U))
    {
        USBLink_SendMotorState(sequence);             // 查询不刷新超时、不改变接管状态
    }
}

static void USBLink_ProcessByte(uint8_t byte, uint32_t receivedTick)
{
    uint16_t payloadLength;
    uint16_t expectedLength;

    if (usbLinkFrameLength == 0U)
    {
        USBLink_KeepPossibleStart(byte);
        return;
    }

    if (usbLinkFrameLength == 1U)
    {
        if (byte == USB_LINK_SOF1)
        {
            usbLinkRxFrame[usbLinkFrameLength++] = byte;
        }
        else
        {
            USBLink_KeepPossibleStart(byte);
        }
        return;
    }

    if (usbLinkFrameLength >= sizeof(usbLinkRxFrame))
    {
        USBLink_KeepPossibleStart(byte);
        return;
    }

    usbLinkRxFrame[usbLinkFrameLength++] = byte;

    if (usbLinkFrameLength == USB_LINK_HEADER_SIZE)
    {
        payloadLength = (uint16_t)usbLinkRxFrame[6] |
                        (uint16_t)((uint16_t)usbLinkRxFrame[7] << 8);
        if (payloadLength > USB_LINK_MAX_PAYLOAD)
        {
            USBLink_ResetParser();
            return;
        }
    }

    if (usbLinkFrameLength >= USB_LINK_HEADER_SIZE)
    {
        payloadLength = (uint16_t)usbLinkRxFrame[6] |
                        (uint16_t)((uint16_t)usbLinkRxFrame[7] << 8);
        expectedLength = (uint16_t)(USB_LINK_FRAME_OVERHEAD + payloadLength);
        if (usbLinkFrameLength == expectedLength)
        {
            USBLink_HandleFrame(receivedTick);          // 此字节补齐整帧，使用它的接收 tick
            USBLink_ResetParser();
        }
        else if (usbLinkFrameLength > expectedLength)
        {
            USBLink_ResetParser();
        }
    }
}

static void USBLink_ProcessBytes(const uint8_t *data, const uint32_t *receivedTicks, uint16_t length)
{
    while (length-- > 0U)
        USBLink_ProcessByte(*data++, *receivedTicks++);
}

void USBLink_Init(void)
{
    USBLink_ResetParser();
    UART1_SetTextOutputEnabled(0U);
    UART1_ClearRx();
    UART1_ResetRxStream();
    usbLinkTakeover = 0U;
    usbLinkClamped = 0U;
    usbLinkLastMotorTick = 0U;
    Motor_SetRemoteMode(0U);
}

void USBLink_Task(void)
{
    uint8_t  rxChunk[USB_LINK_RX_CHUNK_SIZE];
    uint32_t rxTicks[USB_LINK_RX_CHUNK_SIZE];
    uint16_t drained = 0U;

    while (drained < UART1_RX_BUF_SIZE)
    {
        uint16_t receivedLength = UART1_ReadRxStreamTimed(rxChunk, rxTicks, (uint16_t)sizeof(rxChunk));
        if (receivedLength == 0U)
            break;
        USBLink_ProcessBytes(rxChunk, rxTicks, receivedLength);
        drained = (uint16_t)(drained + receivedLength);
    }

    if ((usbLinkTakeover != 0U) &&
        ((uint32_t)(HAL_GetTick() - usbLinkLastMotorTick) >= USB_LINK_MOTOR_TIMEOUT_MS))
    {
        Motor_StopAndResetFreq();                     // 500ms 无合法 MOTOR_SET：停三轴并复位默认 10kHz
        usbLinkTakeover = 0U;
        usbLinkClamped = 0U;
        Motor_SetRemoteMode(0U);                      // 超时自动退回本地按键/触摸控制
    }
}
