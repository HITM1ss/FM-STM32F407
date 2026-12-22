#include "usb_link.h"
#include "bsp_UART.h"
#include "bsp_motor.h"
#include "stm32f4xx_hal.h"

#define USB_LINK_HEADER_SIZE 8U

static uint8_t  usbLinkFrame[USB_LINK_FRAME_OVERHEAD + USB_LINK_MAX_PAYLOAD];
static uint16_t usbLinkFrameLength = 0;

static uint8_t  usbLinkTakeover = 0U;                 // 1 = 当前处于 USB 独占接管
static uint32_t usbLinkLastMotorTick = 0U;            // 最近一次收到合法 MOTOR_SET 的 HAL tick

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
        usbLinkFrame[0] = byte;
        usbLinkFrameLength = 1U;
    }
    else
    {
        usbLinkFrameLength = 0U;
    }
}

static void USBLink_SendFrame(uint8_t type, uint16_t sequence,
                              const uint8_t *payload, uint16_t payloadLength)
{
    uint16_t crc;
    uint16_t totalLength;

    if (payloadLength > USB_LINK_MAX_PAYLOAD)
        return;

    usbLinkFrame[0] = USB_LINK_SOF0;
    usbLinkFrame[1] = USB_LINK_SOF1;
    usbLinkFrame[2] = USB_LINK_VERSION;
    usbLinkFrame[3] = type;
    usbLinkFrame[4] = (uint8_t)(sequence & 0xFFU);
    usbLinkFrame[5] = (uint8_t)(sequence >> 8);
    usbLinkFrame[6] = (uint8_t)(payloadLength & 0xFFU);
    usbLinkFrame[7] = (uint8_t)(payloadLength >> 8);

    for (uint16_t i = 0U; i < payloadLength; i++)
        usbLinkFrame[USB_LINK_HEADER_SIZE + i] = payload[i];

    crc = USBLink_Crc16(&usbLinkFrame[2], (uint16_t)(6U + payloadLength));
    usbLinkFrame[USB_LINK_HEADER_SIZE + payloadLength] = (uint8_t)(crc & 0xFFU);
    usbLinkFrame[USB_LINK_HEADER_SIZE + payloadLength + 1U] = (uint8_t)(crc >> 8);
    totalLength = (uint16_t)(USB_LINK_FRAME_OVERHEAD + payloadLength);
    UART1_SendData(usbLinkFrame, totalLength);
}

static uint8_t USBLink_MotorCode(int8_t dir)
{
    if (dir > 0) return USB_LINK_MOTOR_FWD;
    if (dir < 0) return USB_LINK_MOTOR_REV;
    return USB_LINK_MOTOR_STOP;
}

static void USBLink_SendMotorState(uint16_t sequence)
{
    uint8_t payload[4];

    payload[0] = usbLinkTakeover;
    payload[1] = USBLink_MotorCode(Motor_GetState(0));
    payload[2] = USBLink_MotorCode(Motor_GetState(1));
    payload[3] = USBLink_MotorCode(Motor_GetState(2));
    USBLink_SendFrame(USB_LINK_TYPE_MOTOR_STATE, sequence, payload, 4U);
}

static void USBLink_HandleMotorSet(const uint8_t *payload, uint16_t sequence)
{
    int8_t   dirs[MOTOR_NUM];
    uint32_t freqsHz[MOTOR_NUM];

    for (uint8_t i = 0; i < MOTOR_NUM; i++)
    {
        uint8_t state = payload[i];
        uint16_t rawFreq;

        if (state == USB_LINK_MOTOR_STOP)      dirs[i] = 0;
        else if (state == USB_LINK_MOTOR_FWD)  dirs[i] = 1;
        else if (state == USB_LINK_MOTOR_REV)  dirs[i] = -1;
        else return;                                  // 有非法状态值：整帧忽略，不刷新超时

        rawFreq = (uint16_t)payload[3U + i * 2U] |
                  (uint16_t)((uint16_t)payload[4U + i * 2U] << 8);      // 整数 0~65535 = 0.00~655.35kHz
        if ((dirs[i] != 0) && (rawFreq == 0U))
            return;                                   // 运行轴频率为 0：整帧忽略，不刷新超时
        freqsHz[i] = (uint32_t)rawFreq * USB_LINK_MOTOR_FREQ_UNIT_HZ;   // 1 LSB = 0.01kHz = 10Hz
    }

    if (usbLinkTakeover == 0U)
    {
        usbLinkTakeover = 1U;
        Motor_SetRemoteMode(1U);                      // 锁定本地按键与触摸，进入 USB 独占接管
    }

    Motor_SetAll(dirs, freqsHz);                      // 解析出的三轴动作/频率 -> 电机 BSP 输出脉冲
    usbLinkLastMotorTick = HAL_GetTick();
    USBLink_SendMotorState(sequence);
}

static void USBLink_HandleFrame(void)
{
    uint16_t payloadLength;
    uint16_t sequence;
    uint16_t receivedCrc;
    uint16_t calculatedCrc;

    if (usbLinkFrameLength < USB_LINK_FRAME_OVERHEAD)
        return;
    if (usbLinkFrame[2] != USB_LINK_VERSION)
        return;

    payloadLength = (uint16_t)usbLinkFrame[6] |
                    (uint16_t)((uint16_t)usbLinkFrame[7] << 8);
    if (payloadLength > USB_LINK_MAX_PAYLOAD)
        return;
    if (usbLinkFrameLength != (uint16_t)(USB_LINK_FRAME_OVERHEAD + payloadLength))
        return;

    receivedCrc = (uint16_t)usbLinkFrame[USB_LINK_HEADER_SIZE + payloadLength] |
                  (uint16_t)((uint16_t)usbLinkFrame[USB_LINK_HEADER_SIZE + payloadLength + 1U] << 8);
    calculatedCrc = USBLink_Crc16(&usbLinkFrame[2], (uint16_t)(6U + payloadLength));
    if (receivedCrc != calculatedCrc)
        return;

    sequence = (uint16_t)usbLinkFrame[4] |
               (uint16_t)((uint16_t)usbLinkFrame[5] << 8);

    if ((usbLinkFrame[3] == USB_LINK_TYPE_PING) && (payloadLength == 0U))
    {
        uint32_t uptime = HAL_GetTick();
        uint8_t payload[4];

        payload[0] = (uint8_t)(uptime & 0xFFU);
        payload[1] = (uint8_t)((uptime >> 8) & 0xFFU);
        payload[2] = (uint8_t)((uptime >> 16) & 0xFFU);
        payload[3] = (uint8_t)((uptime >> 24) & 0xFFU);
        USBLink_SendFrame(USB_LINK_TYPE_PONG, sequence, payload, 4U);
    }
    else if (usbLinkFrame[3] == USB_LINK_TYPE_MOTOR_SET)
    {
        if (payloadLength == USB_LINK_MOTOR_SET_LEN)
            USBLink_HandleMotorSet(&usbLinkFrame[USB_LINK_HEADER_SIZE], sequence);
    }
    else if ((usbLinkFrame[3] == USB_LINK_TYPE_MOTOR_GET) && (payloadLength == 0U))
    {
        USBLink_SendMotorState(sequence);             // 查询不刷新超时、不改变接管状态
    }
}

static void USBLink_ProcessByte(uint8_t byte)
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
            usbLinkFrame[usbLinkFrameLength++] = byte;
        }
        else
        {
            USBLink_KeepPossibleStart(byte);
        }
        return;
    }

    if (usbLinkFrameLength >= sizeof(usbLinkFrame))
    {
        USBLink_KeepPossibleStart(byte);
        return;
    }

    usbLinkFrame[usbLinkFrameLength++] = byte;

    if (usbLinkFrameLength == USB_LINK_HEADER_SIZE)
    {
        payloadLength = (uint16_t)usbLinkFrame[6] |
                        (uint16_t)((uint16_t)usbLinkFrame[7] << 8);
        if (payloadLength > USB_LINK_MAX_PAYLOAD)
        {
            USBLink_ResetParser();
            return;
        }
    }

    if (usbLinkFrameLength >= USB_LINK_HEADER_SIZE)
    {
        payloadLength = (uint16_t)usbLinkFrame[6] |
                        (uint16_t)((uint16_t)usbLinkFrame[7] << 8);
        expectedLength = (uint16_t)(USB_LINK_FRAME_OVERHEAD + payloadLength);
        if (usbLinkFrameLength == expectedLength)
        {
            USBLink_HandleFrame();
            USBLink_ResetParser();
        }
        else if (usbLinkFrameLength > expectedLength)
        {
            USBLink_ResetParser();
        }
    }
}

static void USBLink_ProcessBytes(const uint8_t *data, uint16_t length)
{
    while (length-- > 0U)
        USBLink_ProcessByte(*data++);
}

void USBLink_Init(void)
{
    USBLink_ResetParser();
    UART1_SetTextOutputEnabled(0U);
    UART1_ClearRx();
    usbLinkTakeover = 0U;
    usbLinkLastMotorTick = 0U;
    Motor_SetRemoteMode(0U);
}

void USBLink_Task(void)
{
    uint16_t receivedLength = UART1_GetRxNum();

    if (receivedLength != 0U)
    {
        USBLink_ProcessBytes(UART1_GetRxData(), receivedLength);
        UART1_ClearRx();
    }

    if ((usbLinkTakeover != 0U) &&
        ((uint32_t)(HAL_GetTick() - usbLinkLastMotorTick) >= USB_LINK_MOTOR_TIMEOUT_MS))
    {
        static const int8_t stopDirs[MOTOR_NUM] = {0, 0, 0};

        Motor_SetAll(stopDirs, 0);                    // 500ms 无合法三轴控制帧：停转三轴（保持频率状态）
        usbLinkTakeover = 0U;
        Motor_SetRemoteMode(0U);                      // 超时自动退回本地按键/触摸控制
    }
}
