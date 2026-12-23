#!/usr/bin/env python3
"""编译真实 usb_link.c，验证完整收帧起计的 500ms 规则；不是 ARM 或设备测试。"""

import pathlib
import shutil
import subprocess
import tempfile
import unittest


ROOT = pathlib.Path(__file__).resolve().parents[1]
HAL_STUB = """#ifndef FM_FRESHNESS_HAL_H
#define FM_FRESHNESS_HAL_H
#include <stdint.h>
uint32_t HAL_GetTick(void);
#endif
"""

MODEL = r'''
#include <assert.h>
#include <stdint.h>
#include <stdlib.h>
#include <string.h>
#include "usb_link.h"
#include "bsp_UART.h"
#include "bsp_motor.h"

static uint32_t nowTick, setterDelay;
static uint8_t rxBytes[UART1_RX_BUF_SIZE];
static uint32_t rxTicks[UART1_RX_BUF_SIZE];
static uint16_t rxLength, rxPosition;
static unsigned sets, stops, takeovers, replies;
static uint8_t remoteMode;
static int32_t speeds[MOTOR_NUM];
static uint8_t lastReply[USB_LINK_FRAME_OVERHEAD + USB_LINK_MAX_PAYLOAD];
static uint16_t lastReplyLength;

uint32_t HAL_GetTick(void) { return nowTick; }
void UART1_SetTextOutputEnabled(uint8_t enabled) { assert(enabled == 0U); }
void UART1_ClearRx(void) {}
void UART1_ResetRxStream(void) { rxLength = rxPosition = 0U; }
uint16_t UART1_ReadRxStreamTimed(uint8_t *out, uint32_t *ticks, uint16_t maxLength)
{
    uint16_t count = 0U;
    while (count < maxLength && rxPosition < rxLength)
    {
        out[count] = rxBytes[rxPosition];
        ticks[count] = rxTicks[rxPosition];
        ++count;
        ++rxPosition;
    }
    return count;
}
uint8_t UART1_SendData(const uint8_t *data, uint16_t length)
{
    assert(length <= sizeof(lastReply));
    memcpy(lastReply, data, length);
    lastReplyLength = length;
    ++replies;
    return 1U;
}
void Motor_SetRemoteMode(uint8_t enabled)
{
    if (enabled != 0U) ++takeovers;
    remoteMode = enabled;
}
uint8_t Motor_SetSpeedAll(const int32_t *targets)
{
    uint8_t clamped = 0U;
    ++sets;
    for (uint8_t i = 0U; i < MOTOR_NUM; ++i)
    {
        speeds[i] = targets[i];
        if (speeds[i] > (int32_t)MOTOR_FREQ_MAX_HZ)
        {
            speeds[i] = (int32_t)MOTOR_FREQ_MAX_HZ;
            clamped = 1U;
        }
        if (speeds[i] < -(int32_t)MOTOR_FREQ_MAX_HZ)
        {
            speeds[i] = -(int32_t)MOTOR_FREQ_MAX_HZ;
            clamped = 1U;
        }
    }
    nowTick += setterDelay;
    return clamped;
}
int32_t Motor_GetSignedSpeed(uint8_t id) { return speeds[id]; }
void Motor_StopAndResetFreq(void)
{
    ++stops;
    memset(speeds, 0, sizeof(speeds));
}

typedef struct {
    uint8_t data[USB_LINK_FRAME_OVERHEAD + USB_LINK_MAX_PAYLOAD];
    uint16_t length;
} Frame;

static uint16_t frameCrc(const uint8_t *data, uint16_t length)
{
    uint16_t crc = 0xFFFFU;
    for (uint16_t i = 0U; i < length; ++i)
    {
        crc ^= data[i];
        for (uint8_t bit = 0U; bit < 8U; ++bit)
            crc = (uint16_t)((crc >> 1) ^ ((crc & 1U) ? 0xA001U : 0U));
    }
    return crc;
}
static Frame makeFrame(uint8_t type, uint16_t seq, const uint8_t *payload, uint16_t length)
{
    Frame frame = {{USB_LINK_SOF0, USB_LINK_SOF1, USB_LINK_VERSION}, 0U};
    uint16_t crc;
    frame.data[3] = type;
    frame.data[4] = (uint8_t)seq;
    frame.data[5] = (uint8_t)(seq >> 8);
    frame.data[6] = (uint8_t)length;
    frame.data[7] = (uint8_t)(length >> 8);
    if (length != 0U) memcpy(&frame.data[8], payload, length);
    crc = frameCrc(&frame.data[2], (uint16_t)(6U + length));
    frame.data[8U + length] = (uint8_t)crc;
    frame.data[9U + length] = (uint8_t)(crc >> 8);
    frame.length = (uint16_t)(USB_LINK_FRAME_OVERHEAD + length);
    return frame;
}
static Frame makeSet(uint16_t seq, int32_t hz, uint8_t axisCount)
{
    uint8_t payload[USB_LINK_MOTOR_SET_LEN] = {0};
    uint32_t value = (uint32_t)hz;
    payload[0] = axisCount;
    for (uint8_t i = 0U; i < 4U; ++i) payload[1U + i] = (uint8_t)(value >> (8U * i));
    return makeFrame(USB_LINK_TYPE_MOTOR_SET, seq, payload, sizeof(payload));
}
static void queuePart(const Frame *frame, uint16_t start, uint16_t length, uint32_t tick)
{
    if (rxPosition == rxLength) rxPosition = rxLength = 0U;
    assert(start + length <= frame->length);
    assert(rxLength + length <= sizeof(rxBytes));
    for (uint16_t i = 0U; i < length; ++i)
    {
        rxBytes[rxLength] = frame->data[start + i];
        rxTicks[rxLength++] = tick;
    }
}
static void queueFrame(const Frame *frame, uint32_t tick)
{
    queuePart(frame, 0U, frame->length, tick);
}
static void runAt(uint32_t tick) { nowTick = tick; USBLink_Task(); }
static void init(void) { USBLink_Init(); }
static void assertState(uint16_t seq, uint8_t takeover, uint8_t flags)
{
    uint16_t crc;
    assert(lastReplyLength == USB_LINK_FRAME_OVERHEAD + USB_LINK_MOTOR_STATE_LEN);
    assert(lastReply[3] == USB_LINK_TYPE_MOTOR_STATE);
    assert(lastReply[4] == (uint8_t)seq && lastReply[5] == (uint8_t)(seq >> 8));
    assert(lastReply[8] == takeover && lastReply[9] == flags && lastReply[10] == MOTOR_NUM);
    crc = frameCrc(&lastReply[2], (uint16_t)(lastReplyLength - 4U));
    assert(lastReply[lastReplyLength - 2U] == (uint8_t)crc);
    assert(lastReply[lastReplyLength - 1U] == (uint8_t)(crc >> 8));
}

static void startupStale(void)
{
    Frame frame = makeSet(1U, 1000, MOTOR_NUM);
    queueFrame(&frame, 3U);
    runAt(671U);
    assert(sets == 0U && takeovers == 0U && replies == 0U && stops == 0U);
    assert(remoteMode == 0U && speeds[0] == 0);
    runAt(1171U);
    assert(sets == 0U && stops == 0U);
}
static void acceptedAt499(void)
{
    Frame frame = makeSet(2U, 1000, MOTOR_NUM);
    queueFrame(&frame, 100U);
    runAt(599U);
    assert(sets == 1U && takeovers == 1U && remoteMode == 1U && stops == 0U);
    assertState(2U, 1U, 0U);
    runAt(600U);
    assert(stops == 1U && remoteMode == 0U && speeds[0] == 0);
    runAt(1099U);
    assert(stops == 1U);
}
static void rejectedAt500(void)
{
    Frame frame = makeSet(3U, 1000, MOTOR_NUM);
    queueFrame(&frame, 100U);
    runAt(600U);
    assert(sets == 0U && takeovers == 0U && replies == 0U && stops == 0U);
}
static void finalByteAcrossTasks(void)
{
    Frame frame = makeSet(4U, 1000, MOTOR_NUM);
    queuePart(&frame, 0U, (uint16_t)(frame.length - 1U), 0U);
    runAt(700U);
    assert(sets == 0U && takeovers == 0U);
    queuePart(&frame, (uint16_t)(frame.length - 1U), 1U, 800U);
    runAt(1100U);
    assert(sets == 1U && remoteMode == 1U);
    runAt(1299U);
    assert(stops == 0U);
    runAt(1300U);
    assert(stops == 1U && remoteMode == 0U);
}
static void mixedFramesAcrossChunks(void)
{
    Frame stale = makeSet(5U, 1000, MOTOR_NUM);
    Frame fresh = makeSet(6U, -2000, MOTOR_NUM);
    Frame stop = makeSet(7U, 0, MOTOR_NUM);
    queueFrame(&stale, 3U);
    queueFrame(&fresh, 650U);
    queueFrame(&stop, 3U);
    runAt(700U);  /* 三帧 69B，跨真实 Task 的 64B chunk。 */
    assert(sets == 1U && replies == 1U && speeds[0] == -2000 && remoteMode == 1U);
    assertState(6U, 1U, 0U);
    runAt(1149U);
    assert(stops == 0U);
    runAt(1150U);
    assert(stops == 1U && remoteMode == 0U);
}
static void staleDoesNotRefreshOrChangeState(void)
{
    Frame fresh = makeSet(8U, 30000, MOTOR_NUM);
    Frame stale = makeSet(9U, 0, MOTOR_NUM);
    Frame get = makeFrame(USB_LINK_TYPE_MOTOR_GET, 10U, NULL, 0U);
    queueFrame(&fresh, 100U);
    runAt(100U);
    assertState(8U, 1U, USB_LINK_MOTOR_FLAG_CLAMPED);
    queueFrame(&stale, 0U);
    runAt(550U);
    assert(sets == 1U && replies == 1U && speeds[0] == 20000 && stops == 0U);
    queueFrame(&get, 0U);
    runAt(599U);
    assertState(10U, 1U, USB_LINK_MOTOR_FLAG_CLAMPED);
    runAt(600U);
    assert(stops == 1U && remoteMode == 0U);
}
static void tickWrap(void)
{
    Frame fresh = makeSet(11U, 1000, MOTOR_NUM);
    queueFrame(&fresh, UINT32_MAX - 100U);
    runAt(200U);  /* 无符号差为 301ms。 */
    assert(sets == 1U && stops == 0U);
    runAt(398U);
    assert(stops == 0U);
    runAt(399U);
    assert(stops == 1U && remoteMode == 0U);
    queueFrame(&fresh, UINT32_MAX - 100U);
    runAt(400U);
    assert(sets == 1U && takeovers == 1U && remoteMode == 0U);
}
static void invalidAndQueriesDoNotRefresh(void)
{
    Frame fresh = makeSet(12U, 1000, MOTOR_NUM);
    Frame invalidAxis = makeSet(13U, 2000, MOTOR_NUM + 1U);
    Frame invalidCrc = makeSet(14U, 2000, MOTOR_NUM);
    Frame invalidVersion = makeSet(15U, 2000, MOTOR_NUM);
    Frame invalidLength = makeFrame(USB_LINK_TYPE_MOTOR_SET, 16U, NULL, 0U);
    Frame ping = makeFrame(USB_LINK_TYPE_PING, 17U, NULL, 0U);
    Frame get = makeFrame(USB_LINK_TYPE_MOTOR_GET, 18U, NULL, 0U);
    queueFrame(&fresh, 100U);
    runAt(100U);
    invalidCrc.data[invalidCrc.length - 1U] ^= 1U;
    invalidVersion.data[2] = (uint8_t)(USB_LINK_VERSION + 1U);
    queueFrame(&invalidAxis, 599U);
    queueFrame(&invalidCrc, 599U);
    queueFrame(&invalidVersion, 599U);
    queueFrame(&invalidLength, 599U);
    queueFrame(&ping, 0U);
    queueFrame(&get, 0U);
    runAt(599U);
    assert(sets == 1U && takeovers == 1U && replies == 3U && speeds[0] == 1000);
    assertState(18U, 1U, 0U);
    runAt(600U);
    assert(stops == 1U && remoteMode == 0U);
}
static void executionDoesNotRenew(void)
{
    Frame frame = makeSet(19U, 1000, MOTOR_NUM);
    setterDelay = 2U;
    queueFrame(&frame, 100U);
    runAt(598U);
    assert(nowTick == 600U && sets == 1U && stops == 1U && remoteMode == 0U);
}
int main(int argc, char **argv)
{
    assert(argc == 2);
    init();
    switch (atoi(argv[1]))
    {
        case 0: startupStale(); break;
        case 1: acceptedAt499(); break;
        case 2: rejectedAt500(); break;
        case 3: finalByteAcrossTasks(); break;
        case 4: mixedFramesAcrossChunks(); break;
        case 5: staleDoesNotRefreshOrChangeState(); break;
        case 6: tickWrap(); break;
        case 7: invalidAndQueriesDoNotRefresh(); break;
        case 8: executionDoesNotRenew(); break;
        default: return 2;
    }
    return 0;
}
'''


class UsbLinkFreshness(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        compiler = shutil.which("clang")
        if compiler is None:
            raise RuntimeError("本测试需要主机 clang（macOS Command Line Tools）")
        temporary = tempfile.TemporaryDirectory(prefix="usb-freshness-host-")
        cls.addClassCleanup(temporary.cleanup)
        directory = pathlib.Path(temporary.name)
        (directory / "stm32f4xx_hal.h").write_text(HAL_STUB, encoding="utf-8")
        model = directory / "model.c"
        model.write_text(MODEL, encoding="utf-8")
        cls.executable = directory / "model"
        result = subprocess.run([
            compiler, "-std=c99", "-O2", "-Wall", "-Wextra", "-Werror", "-DUSE_HAL_DRIVER",
            "-I" + str(directory), "-I" + str(ROOT / "Bsp/UART"),
            "-I" + str(ROOT / "Bsp/motor"), str(ROOT / "Bsp/UART/usb_link.c"),
            str(model), "-o", str(cls.executable)
        ], stdout=subprocess.PIPE, stderr=subprocess.PIPE,
            universal_newlines=True, timeout=60)
        if result.returncode:
            raise RuntimeError("主机 C99 模型编译失败\n" + result.stdout + result.stderr)

    def run_case(self, number):
        result = subprocess.run([str(self.executable), str(number)],
                                stdout=subprocess.PIPE, stderr=subprocess.PIPE,
                                universal_newlines=True, timeout=20)
        self.assertEqual(result.returncode, 0, result.stdout + result.stderr)

    def test_startup_668ms_backlog_never_starts(self):
        self.run_case(0)

    def test_499ms_accepts_with_only_one_ms_left(self):
        self.run_case(1)

    def test_500ms_is_expired(self):
        self.run_case(2)

    def test_fragmented_frame_uses_final_byte_tick(self):
        self.run_case(3)

    def test_mixed_ticks_and_chunk_boundary(self):
        self.run_case(4)

    def test_stale_set_preserves_live_speed_flags_and_deadline(self):
        self.run_case(5)

    def test_uint32_tick_wrap(self):
        self.run_case(6)

    def test_invalid_frames_and_queries_do_not_refresh(self):
        self.run_case(7)

    def test_setter_execution_time_does_not_renew_deadline(self):
        self.run_case(8)


if __name__ == "__main__":
    unittest.main(verbosity=2)
