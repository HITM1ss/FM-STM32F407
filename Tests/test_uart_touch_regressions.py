"""UART1/触摸修复的针对性回归：依赖主机 clang++，不需要 ARM 工具链。

运行时提取生产函数原文，临时目录自动清理。寄存器注入与有限离散负载
仅验证 host 模型的代码分支，不代表硬件时序、吞吐量或 500Hz 支持能力。
"""
import pathlib
import re
import shutil
import subprocess
import tempfile
import unittest


ROOT = pathlib.Path(__file__).resolve().parents[1]


def read_source(relative):
    return (ROOT / relative).read_text(encoding="utf-8-sig")


def extract_function(source, name):
    # 屏蔽注释/字符串后定位括号，返回原文，不复制改写被测算法。
    masked = re.sub(r'/\*.*?\*/|//[^\n]*|"(?:\\.|[^"\\])*"',
                    lambda match: " " * len(match.group()), source, flags=re.S)
    match = re.search(r"^[ \t]*(?:static\s+)?(?:void|uint8_t|uint16_t)\s+" +
                      re.escape(name) + r"\s*\([^;{}]*\)\s*\{", masked, re.M)
    if not match:
        raise ValueError("未找到生产函数 " + name)
    depth = 1
    end = match.end()
    while depth:
        depth += (masked[end] == "{") - (masked[end] == "}")
        end += 1
    return source[match.start():end]


MOCKS = r'''
#include <cassert>
#include <cstdint>
#include <cstring>
#include <cstdlib>
#include <vector>
#include <algorithm>
constexpr uint32_t IDLE = 1U << 4, RXNE = 1U << 5;
constexpr uint32_t TXE = 1U << 7, ORE = 1U << 3;
static uint32_t srValue, cr1Value, primask;
static uint8_t rxValue;
static bool srRead, injectOnTx, txPublishing;
static uint32_t rxTickMs;
uint32_t HAL_GetTick() { return rxTickMs; }
static unsigned drReads, disables, enables, barriers;
static std::vector<uint8_t> wire;
struct StatusRegister {
    operator uint32_t() { srRead = true; return srValue; }
};
struct DataRegister {
    operator uint32_t() {
        ++drReads;
        uint8_t value = rxValue;
        srValue &= ~RXNE;
        if (srRead) srValue &= ~(IDLE | ORE);
        srRead = false;
        return value;
    }
    void operator=(uint32_t value) {
        wire.push_back(static_cast<uint8_t>(value));
        if (injectOnTx) {
            injectOnTx = false;
            rxValue = 0xA5;
            srValue |= RXNE;
        }
    }
};
struct Registers { StatusRegister SR; DataRegister DR; uint32_t &CR1 = cr1Value; };
static Registers regs;
#define USART1 (&regs)
uint32_t __get_PRIMASK() { return primask; }
void __disable_irq() { ++disables; primask = 1; }
void __enable_irq() { ++enables; primask = 0; }
void __DMB();
static bool pressed, remote;
static uint16_t touchX, touchY;
struct Action { uint8_t motor; int direction; };
static std::vector<Action> actions;
uint8_t XPT2046_IsPressed() { return pressed; }
uint16_t XPT2046_GetX() { return touchX; }
uint16_t XPT2046_GetY() { return touchY; }
uint8_t Motor_IsRemoteMode() { return remote; }
void Motor_SetRun(uint8_t motor, int direction) { actions.push_back({motor, direction}); }
void MotorUI_Update() {}
'''


CASES = r'''
// DMB 回调检查：复制完成时队头尚未发布，且中断仍屏蔽。
static uint16_t unpublishedHead;
static std::vector<uint8_t> pending;
void __DMB() {
    ++barriers;
    if (!txPublishing) {
        assert(uaUART1RxRing[uart1RxRingHead] == rxValue);
        assert(uaUART1RxTicks[uart1RxRingHead] == rxTickMs);
        return;
    }
    assert(primask == 1);
    assert(xUART1.usTxFiFoData == unpublishedHead);
    for (size_t i = 0; i < pending.size(); ++i)
        assert(uaUART1TxFiFoData[(unpublishedHead + i) % UART1_TX_BUF_SIZE] == pending[i]);
}
void init() {
    xUART1.puRxData = uaUART1RxData;
    xUART1.puTxFiFoData = uaUART1TxFiFoData;
    cr1Value = IDLE | RXNE;
}
uint8_t send(const std::vector<uint8_t> &data) {
    unpublishedHead = xUART1.usTxFiFoData;
    pending = data;
    txPublishing = true;
    uint8_t accepted = UART1_SendData(data.data(), static_cast<uint16_t>(data.size()));
    txPublishing = false;
    return accepted;
}
void txTick() {
    srValue = TXE;
    if (cr1Value & TXE) USART1_IRQHandler();
}
void drain() {
    unsigned steps = 0;
    while (cr1Value & TXE) {
        assert(++steps <= UART1_TX_BUF_SIZE);
        txTick();
    }
}
void receive(uint8_t value, uint32_t extra = 0, uint32_t tick = 0) {
    rxValue = value;
    rxTickMs = tick;
    srValue = RXNE | extra;
    USART1_IRQHandler();
}
std::vector<uint8_t> readStream() {
    std::vector<uint8_t> data(UART1_RX_BUF_SIZE);
    data.resize(UART1_ReadRxStream(data.data(), static_cast<uint16_t>(data.size())));
    return data;
}
void touch(bool down, bool controlled, uint16_t x = 10, uint16_t y = UI_Y0) {
    pressed = down; remote = controlled; touchX = x; touchY = y;
    MotorUI_Touch();
}
void caseTxIdleArrival() {
    assert(send({0x42}) == 1);
    srValue = TXE | IDLE;
    injectOnTx = true;
    USART1_IRQHandler();
    assert(wire == std::vector<uint8_t>({0x42}));
    assert(drReads == 0 && (srValue & RXNE) && !(cr1Value & IDLE));
    assert(readStream().empty());
    USART1_IRQHandler();
    assert(drReads == 1 && (cr1Value & IDLE));
    assert(readStream() == std::vector<uint8_t>({0xA5}));
    // masked 的旧 IDLE 不得把新字节提前发布到旧版整帧缓存。
    assert(xUART1.usRxNum == 0);
    assert(!(srValue & (RXNE | IDLE)));
}
void casePureIdleZero() {
    receive(0x11);
    assert(readStream() == std::vector<uint8_t>({0x11}));
    srValue = IDLE;
    unsigned before = drReads;
    USART1_IRQHandler();
    assert(drReads == before && !(cr1Value & IDLE));
    assert(xUART1.usRxNum == 1 && uaUART1RxData[0] == 0x11);
    for (int i = 0; i < 20; ++i) {
        // 此时没有使能的 IRQ 源；额外强制调用也不得读取 DR。
        assert((srValue & cr1Value & (RXNE | IDLE | TXE)) == 0);
        USART1_IRQHandler();
    }
    assert(drReads == before);
    receive(0x00, IDLE);
    assert(drReads == before + 1 && (cr1Value & IDLE));
    assert(readStream() == std::vector<uint8_t>({0x00}));
    assert(xUART1.usRxNum == 1 && uaUART1RxData[0] == 0x11);
    srValue = IDLE;
    USART1_IRQHandler();
    assert(xUART1.usRxNum == 1 && uaUART1RxData[0] == 0x00);
}
void caseCombinedFlags() {
    receive(0xA5, IDLE);
    assert(drReads == 1 && xUART1.usRxNum == 1);
    assert(uaUART1RxData[0] == 0xA5);
    receive(0x00, ORE);
    receive(0x5A, IDLE | ORE);
    assert(drReads == 3);
    assert(readStream() == std::vector<uint8_t>({0xA5, 0x00, 0x5A}));
    assert(readStream().empty());
    assert(!(srValue & (RXNE | IDLE | ORE)));
    assert(xUART1.usRxNum == 2);
    assert(uaUART1RxData[0] == 0 && uaUART1RxData[1] == 0x5A);
}
void caseTxCapacity() {
    assert(UART1_SendData(nullptr, 0) == 1);
    assert(UART1_SendData(nullptr, 1) == 0);
    std::vector<uint8_t> tooLarge(UART1_TX_BUF_SIZE, 0xEE);
    assert(send(tooLarge) == 0);
    assert(disables == 0 && !(cr1Value & TXE));
    std::vector<uint8_t> full(UART1_TX_BUF_SIZE - 1);
    for (size_t i = 0; i < full.size(); ++i) full[i] = static_cast<uint8_t>(i);
    assert(send(full) == 1 && primask == 0 && enables == 1);
    std::vector<uint8_t> snapshot(uaUART1TxFiFoData, uaUART1TxFiFoData + UART1_TX_BUF_SIZE);
    uint16_t oldHead = xUART1.usTxFiFoData, oldTail = xUART1.usTxFiFoTail;
    unsigned oldBarriers = barriers;
    assert(send({0xEE}) == 0);
    assert(xUART1.usTxFiFoData == oldHead && xUART1.usTxFiFoTail == oldTail);
    assert(std::equal(snapshot.begin(), snapshot.end(), uaUART1TxFiFoData));
    assert(barriers == oldBarriers && primask == 0);
    // 仅剩一个空位时拒绝两字节整帧，不能部分写入。
    txTick();
    assert(send({0xEE, 0xFF}) == 0);
    assert(std::equal(snapshot.begin(), snapshot.end(), uaUART1TxFiFoData));
    assert(xUART1.usTxFiFoData == oldHead && xUART1.usTxFiFoTail == 1);
    drain();
    assert(wire == full);
    // 从 N-1 跨零写入；原 PRIMASK=1，成功/队满都必须保持。
    primask = 1;
    unsigned oldEnables = enables;
    assert(send({0xA5, 0x00, 0x5A}) == 1);
    assert(xUART1.usTxFiFoData == 2 && primask == 1 && enables == oldEnables);
    std::vector<uint8_t> fill(UART1_TX_BUF_SIZE - 4, 0x7B);
    assert(send(fill) == 1);
    assert(send({0xCC}) == 0 && primask == 1 && enables == oldEnables);
    drain();
    full.insert(full.end(), {0xA5, 0x00, 0x5A});
    full.insert(full.end(), fill.begin(), fill.end());
    assert(wire == full);
    size_t count = wire.size();
    cr1Value |= TXE;  // 空队列误使能 TXE 也不能发送垃圾。
    txTick();
    assert(wire.size() == count && !(cr1Value & TXE));
}
void caseFiniteLoad() {
    std::vector<uint8_t> accepted;
    unsigned rejected = 0, acceptedFrames = 0, credit = 0;
    // 10 秒、1ms 步长：每 2ms 产生 25B，每秒最多消费 11520B。
    for (unsigned ms = 0; ms < 10000; ++ms) {
        if (ms % 2 == 0) {
            unsigned sequence = ms / 2;
            std::vector<uint8_t> frame(25);
            frame[0] = 0xA5; frame[1] = 0x5A;
            frame[2] = static_cast<uint8_t>(sequence);
            frame[3] = static_cast<uint8_t>(sequence >> 8);
            for (unsigned j = 4; j < 25; ++j) frame[j] = static_cast<uint8_t>(sequence + j);
            uint16_t head = xUART1.usTxFiFoData, tail = xUART1.usTxFiFoTail;
            std::vector<uint8_t> snapshot(uaUART1TxFiFoData, uaUART1TxFiFoData + UART1_TX_BUF_SIZE);
            if (send(frame)) {
                ++acceptedFrames;
                accepted.insert(accepted.end(), frame.begin(), frame.end());
            } else {
                ++rejected;
                assert(xUART1.usTxFiFoData == head && xUART1.usTxFiFoTail == tail);
                assert(std::equal(snapshot.begin(), snapshot.end(), uaUART1TxFiFoData));
            }
        }
        credit += 11520;
        while (credit >= 1000) { credit -= 1000; txTick(); }
    }
    assert(acceptedFrames > 0 && rejected > 0 && acceptedFrames + rejected == 5000);
    drain();
    assert(wire == accepted && wire.size() == acceptedFrames * 25);
}
void caseTouchAcrossRemote() {
    touch(true, false);
    assert(actions.size() == 1 && actions[0].motor == 0 && actions[0].direction == 1);
    touch(true, true); touch(true, false);
    assert(actions.size() == 1);
    touch(false, false); touch(true, false);  // 一次松开不足；重新按住重置计数。
    assert(actions.size() == 1);
    touch(false, false); touch(true, true); touch(true, false);
    assert(actions.size() == 1);
    touch(false, true); touch(false, false);
    touch(true, false, 170, UI_Y0 + UI_ROW_H);
    assert(actions.size() == 2 && actions[1].motor == 1 && actions[1].direction == -1);
    touch(true, false);
    assert(actions.size() == 2);
}
void caseRemoteFirstTouch() {
    touch(true, true);
    assert(actions.empty());
    for (int i = 0; i < 3; ++i) touch(true, false);
    assert(actions.empty());
    touch(false, false); touch(true, false);
    assert(actions.empty());
    touch(false, false); touch(false, false);
    touch(true, false, 100, UI_Y0 + 2 * UI_ROW_H);
    assert(actions.size() == 1 && actions[0].motor == 2 && actions[0].direction == 0);
}
void caseStreamBounds() {
    receive(0x42);
    uint8_t out = 0;
    assert(UART1_ReadRxStream(nullptr, 1) == 0);
    assert(UART1_ReadRxStream(&out, 0) == 0);
    assert(UART1_ReadRxStream(&out, 1) == 1 && out == 0x42);
    for (unsigned i = 0; i < UART1_RX_BUF_SIZE + 5; ++i) receive(static_cast<uint8_t>(i));
    auto data = readStream();
    assert(data.size() == UART1_RX_BUF_SIZE - 1);
    for (size_t i = 0; i < data.size(); ++i) assert(data[i] == static_cast<uint8_t>(i));
    receive(0x00); receive(0xA5);
    UART1_ResetRxStream();
    assert(readStream().empty());
    receive(0x5A);
    assert(readStream() == std::vector<uint8_t>({0x5A}));
}
void caseStreamTicks() {
    uint8_t out[UART1_RX_BUF_SIZE];
    uint32_t ticks[UART1_RX_BUF_SIZE];
    receive(0xA5, 0, 0xFFFFFFFEU);
    receive(0x5A, IDLE, 3U);
    assert(UART1_ReadRxStreamTimed(nullptr, ticks, 2) == 0);
    assert(UART1_ReadRxStreamTimed(out, ticks, 0) == 0);
    rxTickMs = 800U;  // 消费时刻不能覆盖中断接收时刻。
    assert(UART1_ReadRxStreamTimed(out, ticks, 2) == 2);
    assert(out[0] == 0xA5 && ticks[0] == 0xFFFFFFFEU);
    assert(out[1] == 0x5A && ticks[1] == 3U);
    for (unsigned round = 0; round < 3; ++round) {
        uint32_t start = 1000U + round * 1000U;
        for (unsigned i = 0; i < UART1_RX_BUF_SIZE + 5; ++i)
            receive(static_cast<uint8_t>(i), 0, start + i);
        assert(UART1_ReadRxStreamTimed(out, ticks, UART1_RX_BUF_SIZE) == UART1_RX_BUF_SIZE - 1);
        for (unsigned i = 0; i < UART1_RX_BUF_SIZE - 1; ++i) {
            assert(out[i] == static_cast<uint8_t>(i));
            assert(ticks[i] == start + i);
        }
    }
    receive(0x42, 0, 9000U);
    assert(UART1_ReadRxStreamTimed(out, nullptr, 1) == 1 && out[0] == 0x42);
    receive(0x00, 0, 9001U);
    UART1_ResetRxStream();
    assert(UART1_ReadRxStreamTimed(out, ticks, 1) == 0);
    receive(0x5A, 0, 9002U);
    assert(UART1_ReadRxStreamTimed(out, ticks, 1) == 1);
    assert(out[0] == 0x5A && ticks[0] == 9002U);
}
int main(int argc, char **argv) {
    assert(argc == 2);
    init();
    switch (std::atoi(argv[1])) {
        case 0: caseTxIdleArrival(); break;
        case 1: casePureIdleZero(); break;
        case 2: caseCombinedFlags(); break;
        case 3: caseTxCapacity(); break;
        case 4: caseFiniteLoad(); break;
        case 5: caseTouchAcrossRemote(); break;
        case 6: caseRemoteFirstTouch(); break;
        case 7: caseStreamBounds(); break;
        case 8: caseStreamTicks(); break;
        default: return 2;
    }
}
'''


class UartTouchRegressions(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        compiler = shutil.which("clang++")
        if compiler is None:
            raise RuntimeError("本测试需要主机 clang++（macOS Command Line Tools）")
        uart = read_source("Bsp/UART/bsp_UART.c").split("#endif  // endif UART1_EN", 1)[0]
        header = read_source("Bsp/UART/bsp_UART.h")
        ui = read_source("Bsp/LCD_ILI9341/bsp_LCD_UI.c")
        motor_header = read_source("Bsp/motor/bsp_motor.h")
        definitions = re.search(r"typedef struct\s*\{.*?\}\s*xUSATR_TypeDef;", uart, re.S).group()
        start = re.search(r"^static (?:volatile )?xUSATR_TypeDef\s+xUART1\b", uart, re.M).start()
        end = uart.index("/****************************************************************************", start)
        definitions += "\n" + uart[start:end]
        macros = "\n".join(re.findall(r"^#define UART1_(?:RX|TX)_BUF_SIZE[^\n]*", header, re.M))
        macros += "\n" + "\n".join(re.findall(r"^#define UI_[^\n]*", ui, re.M))
        macros += "\n" + re.search(r"^#define MOTOR_NUM[^\n]*", motor_header, re.M).group()
        functions = "\n".join(extract_function(uart, name) for name in (
            "USART1_IRQHandler", "UART1_SendData", "UART1_ReadRxStreamTimed",
            "UART1_ReadRxStream", "UART1_ResetRxStream"))
        functions += "\n" + extract_function(ui, "MotorUI_Touch")
        temporary = tempfile.TemporaryDirectory(prefix="uart-touch-host-")
        cls.addClassCleanup(temporary.cleanup)
        directory = pathlib.Path(temporary.name)
        model = directory / "model.cpp"
        cls.executable = directory / "model"
        model.write_text(MOCKS + "\n" + macros + "\n" + definitions + "\n" + functions + CASES,
                         encoding="utf-8")
        result = subprocess.run([compiler, "-std=c++11", "-O2", "-Wall", "-Wextra",
                                 str(model), "-o", str(cls.executable)],
                                stdout=subprocess.PIPE, stderr=subprocess.PIPE,
                                universal_newlines=True, timeout=60)
        if result.returncode:
            raise RuntimeError("host 模型编译失败\n" + result.stdout + result.stderr)

    def run_case(self, number):
        # 每例独立进程，让真实函数的 static 状态自然从零初始化。
        result = subprocess.run([str(self.executable), str(number)],
                                stdout=subprocess.PIPE, stderr=subprocess.PIPE,
                                universal_newlines=True, timeout=20)
        self.assertEqual(result.returncode, 0, result.stdout + result.stderr)

    def test_txe_idle_arrival_preserves_a5(self):
        self.run_case(0)

    def test_pure_idle_masks_irq_and_preserves_zero(self):
        self.run_case(1)

    def test_idle_rxne_and_ore_rxne_once(self):
        self.run_case(2)

    def test_tx_capacity_atomic_publish_wrap_and_primask(self):
        self.run_case(3)

    def test_finite_500hz_load_preserves_accepted_frames(self):
        self.run_case(4)

    def test_consumed_touch_remains_locked_across_remote(self):
        self.run_case(5)

    def test_first_remote_touch_requires_real_release(self):
        self.run_case(6)

    def test_stream_bounds_wrap_and_reset(self):
        self.run_case(7)

    def test_stream_ticks_match_bytes_wrap_full_and_reset(self):
        self.run_case(8)


if __name__ == "__main__":
    unittest.main(verbosity=2)
