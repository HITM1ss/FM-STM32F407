"""主机定时器模型回归：编译真实控制函数；不替代 ARM 构建或设备测试。

依赖主机 clang/clang++。模型覆盖 preload、UEV、CEN 和 UG；GPIO/短延时为桩。
运行：python3 -m unittest discover -s Tests -p 'test_*.py' -v
"""
import pathlib
import re
import subprocess
import tempfile
import unittest

ROOT = pathlib.Path(__file__).resolve().parents[1]


def function(source, name):
    match = re.search(r"(?m)^(?:static )?(?:void|u?int(?:8|16|32)_t)\s+" + name + r"\s*\(", source)
    if not match:
        raise AssertionError("未找到被测函数：" + name)
    start = source.index("{", match.end())
    depth = 1
    end = start + 1
    while depth:
        depth += (source[end] == "{") - (source[end] == "}")
        end += 1
    return source[match.start():end]


MODEL = r'''
#include <cassert>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include "bsp_motor.h"
#define TIM_CR1_CEN 1U
#define TIM_CR1_UDIS 2U
#define TIM_CR1_ARPE 128U
#define TIM_SR_UIF 1U
#define TIM_EGR_UG 1U
#define MOTOR_DUTY_NUM 7U
#define MOTOR_DUTY_DEN 10U
#define MOTOR_PUL_STOP_US 50U
#define MOTOR_DIR_SETUP_US 50U
#define MOTOR_DIR_FORWARD_LEVEL 1U
#define MOTOR_DIR_REVERSE_LEVEL 0U

static uint32_t primask;
static uint32_t __get_PRIMASK() { return primask; }
static void __disable_irq() { primask = 1; }
static void __enable_irq() { primask = 0; }
struct Timer;
struct Register {
    enum Kind { CONTROL, STATUS, PERIOD, COMPARE, PRESCALER, EVENT, COUNTER } kind;
    Timer *timer;
    uint32_t value;
    Register(Timer *t, Kind k) : kind(k), timer(t), value(0) {}
    operator uint32_t() const { return value; }
    Register &operator=(uint32_t v);
    Register &operator|=(uint32_t v) { return *this = value | v; }
    Register &operator&=(uint32_t v) { return *this = value & v; }
};
struct Timer {
    Register CR1, SR, PSC, ARR, CCR1, CCR2, EGR, CNT;
    unsigned channel;
    uint32_t activePsc, activeArr, activeCcr;
    uint64_t prescalePhase;
    unsigned ugCount, falls, writesRunning, udisCount;
    bool tickAtWrite;
    explicit Timer(unsigned ch) : CR1(this, Register::CONTROL), SR(this, Register::STATUS),
        PSC(this, Register::PRESCALER), ARR(this, Register::PERIOD),
        CCR1(this, Register::COMPARE), CCR2(this, Register::COMPARE),
        EGR(this, Register::EVENT), CNT(this, Register::COUNTER), channel(ch),
        activePsc(0), activeArr(65535), activeCcr(65536), prescalePhase(0),
        ugCount(0), falls(0), writesRunning(0), udisCount(0), tickAtWrite(false) {}
    void load() {
        if (!(CR1.value & TIM_CR1_UDIS)) {
            activePsc = PSC.value; activeArr = ARR.value;
            activeCcr = channel == 1 ? CCR1.value : CCR2.value;
            SR.value |= TIM_SR_UIF;
        }
    }
    void counterTick() {
        if (!(CR1.value & TIM_CR1_CEN)) return;
        if (CNT.value == activeArr) { CNT.value = 0; prescalePhase = 0; load(); }
        else { ++CNT.value; if (CNT.value == activeCcr) ++falls; }
    }
    void advance(uint64_t clocks) {
        if (!(CR1.value & TIM_CR1_CEN)) return;
        while (clocks) {
            uint32_t boundary = activeArr + 1;
            if (CNT.value < activeCcr && activeCcr <= activeArr) boundary = activeCcr;
            uint64_t div = static_cast<uint64_t>(activePsc) + 1;
            uint64_t needed = (boundary - CNT.value) * div - prescalePhase;
            if (clocks < needed) {
                uint64_t phase = prescalePhase + clocks;
                CNT.value += static_cast<uint32_t>(phase / div);
                prescalePhase = phase % div;
                return;
            }
            clocks -= needed; prescalePhase = 0; CNT.value = boundary;
            if (boundary > activeArr) { CNT.value = 0; load(); }
            else ++falls;
        }
    }
};
Register &Register::operator=(uint32_t v) {
    if ((kind == PERIOD || kind == COMPARE || kind == PRESCALER) &&
        (timer->CR1.value & TIM_CR1_CEN)) ++timer->writesRunning;
    if (kind == CONTROL && (v & TIM_CR1_UDIS)) ++timer->udisCount;
    if (kind == STATUS) value &= v; else value = v;
    if (kind == EVENT && (v & TIM_EGR_UG)) {
        ++timer->ugCount; timer->CNT.value = 0; timer->prescalePhase = 0; timer->load();
    }
    if (timer->tickAtWrite) timer->counterTick();
    return *this;
}
static Timer timers[3] = {Timer(1), Timer(1), Timer(2)};
struct MotorPinDef {
    Timer *tim;
    Register *ccr;
    uint32_t timClk;
    void *dirPort;
    uint16_t dirPin;
};
static const MotorPinDef sMotorPin[MOTOR_NUM] = {
    {&timers[0], &timers[0].CCR1, 84000000U, 0, 1},
    {&timers[1], &timers[1].CCR1, 84000000U, 0, 2},
    {&timers[2], &timers[2].CCR2, 168000000U, 0, 3}
};
static bool gpioHigh[3] = {true, true, true};
static void Motor_PulGpioHigh(uint8_t id) { gpioHigh[id] = true; }
static void Motor_PulToTimer(uint8_t id) { gpioHigh[id] = false; }
static void Motor_DelayUs(uint32_t) {}
static void HAL_GPIO_WritePin(void *, uint16_t, uint32_t) {}
'''

CASES = r'''
static void initialize() {
    for (uint8_t i = 0; i < MOTOR_NUM; ++i) {
        Motor_ApplyFrequency(i, MOTOR_FREQ_DEFAULT_HZ, 0U, 1U);
        timers[i].CR1.value = TIM_CR1_CEN | TIM_CR1_ARPE;
    }
}
static void speed(int32_t value, uint8_t axis = 0) {
    int32_t targets[3] = {0, 0, 0}; targets[axis] = value;
    Motor_SetSpeedAll(targets);
}
static void run_case(const char *name) {
    initialize();
    if (!std::strcmp(name, "low_stream")) {
        speed(1); unsigned ug = timers[0].ugCount;
        for (unsigned i = 0; i < 100; ++i) {
            timers[0].advance(8400000U);
            speed(i % 2 ? 1 : 2);
        }
        assert(timers[0].falls > 0 && timers[0].ugCount == ug);
    } else if (!std::strcmp(name, "pending_state")) {
        speed(1); timers[0].advance(59640000U);
        assert(timers[0].CNT.value >= timers[0].activeCcr);
        speed(20000); assert(Motor_GetFreq(0) == 20000);
        assert(Motor_GetSignedSpeed(0) == 1);
        timers[0].advance(8400000U); speed(20000);
        assert(Motor_GetSignedSpeed(0) == 1);
        timers[0].advance(25200000U);
        assert(Motor_GetSignedSpeed(0) == 20000);
    } else if (!std::strcmp(name, "pending_phase")) {
        speed(20000, 1); timers[1].CNT.value = 3000;
        unsigned ug = timers[1].ugCount;
        speed(1, 1); speed(20000, 1);
        assert(timers[1].CNT.value == 3000 && timers[1].ugCount == ug);
        assert(timers[1].activeCcr == 2940 && Motor_GetSignedSpeed(1) == 20000);
    } else if (!std::strcmp(name, "rollover_window")) {
        speed(1, 1); timers[1].CNT.value = timers[1].activeArr;
        unsigned ug = timers[1].ugCount;
        timers[1].writesRunning = 0; timers[1].tickAtWrite = true;
        speed(20000, 1);
        assert(timers[1].writesRunning == 0 && timers[1].udisCount == 0);
        assert(timers[1].ugCount == ug && timers[1].activeArr == 4199);
        assert(Motor_GetSignedSpeed(1) == 20000);
    } else if (!std::strcmp(name, "active_before_replace")) {
        speed(1); speed(2); timers[0].advance(100800000U);
        assert(sMotorFreqPending[0] && sMotorActiveFreq[0] == 1);
        speed(3); assert(Motor_GetSignedSpeed(0) == 2);
        timers[0].advance(42000000U);
        assert(Motor_GetSignedSpeed(0) == 3);
    } else if (!std::strcmp(name, "stop_and_reset")) {
        speed(20000); speed(1); speed(0);
        assert(Motor_GetSignedSpeed(0) == 0 && gpioHigh[0]);
        assert(!sMotorFreqPending[0] && sMotorActiveFreq[0] == 1);
        speed(1); assert(Motor_GetSignedSpeed(0) == 1);
        Motor_StopAndResetFreq();
        for (unsigned i = 0; i < 3; ++i) {
            assert(Motor_GetSignedSpeed(i) == 0 && gpioHigh[i]);
            assert(!sMotorFreqPending[i] && sMotorActiveFreq[i] == MOTOR_FREQ_DEFAULT_HZ);
        }
    } else if (!std::strcmp(name, "irq_and_counter")) {
        speed(1); timers[0].CNT.value = 100;
        primask = 1; speed(2);
        assert(primask == 1 && timers[0].CNT.value == 100);
        assert(timers[0].CR1.value & TIM_CR1_CEN);
        timers[0].CR1.value &= ~TIM_CR1_CEN;
        Motor_ApplyFrequency(0, 3, 0, 1);
        assert(!(timers[0].CR1.value & TIM_CR1_CEN) && primask == 1);
    } else if (!std::strcmp(name, "clamp_and_sign")) {
        int32_t targets[3] = {INT32_MIN, INT32_MAX, -1};
        assert(Motor_SetSpeedAll(targets) == 1);
        assert(Motor_GetSignedSpeed(0) == -20000);
        assert(Motor_GetSignedSpeed(1) == 20000);
        assert(Motor_GetSignedSpeed(2) == -1);
    } else assert(false);
}
int main(int argc, char **argv) {
    assert(argc == 2); run_case(argv[1]); return 0;
}
'''


class MotorRegressionTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.temp = tempfile.TemporaryDirectory(prefix="fm-motor-regression-")
        cls.addClassCleanup(cls.temp.cleanup)
        folder = pathlib.Path(cls.temp.name)
        source = (ROOT / "Bsp/motor/bsp_motor.c").read_text(encoding="utf-8-sig")
        state_start = source.index("static int8_t   sMotorDir")
        state_end = source.index("/* 停止状态", state_start)
        symbols = ["Motor_ClampSignedSpeed", "Motor_CalcPeriod", "Motor_RefreshActiveFrequency",
                   "Motor_ApplyFrequency", "Motor_TimerForceIdle", "Motor_StartTimerOutput",
                   "Motor_SetRun", "Motor_SetSpeedAll", "Motor_StopAndResetFreq",
                   "Motor_GetState", "Motor_GetFreq", "Motor_GetSignedSpeed",
                   "Motor_SetRemoteMode", "Motor_IsRemoteMode"]
        code = MODEL + source[state_start:state_end]
        code += "\n".join(function(source, symbol) for symbol in symbols) + CASES
        cpp = folder / "motor_regression.cpp"
        cpp.write_text(code, encoding="utf-8")
        cls.binary = folder / "motor_regression"
        command = ["clang++", "-std=c++11", "-Wall", "-Wextra", "-Werror",
                   "-I", str(ROOT / "Bsp/motor"), str(cpp), "-o", str(cls.binary)]
        result = subprocess.run(command, stdout=subprocess.PIPE, stderr=subprocess.PIPE,
                                universal_newlines=True)
        if result.returncode:
            raise AssertionError(result.stdout + result.stderr)

    def test_control_regressions(self):
        for case in ["low_stream", "pending_state", "pending_phase", "rollover_window",
                     "active_before_replace", "stop_and_reset", "irq_and_counter", "clamp_and_sign"]:
            with self.subTest(case=case):
                result = subprocess.run([str(self.binary), case], stdout=subprocess.PIPE,
                                        stderr=subprocess.PIPE, universal_newlines=True)
                self.assertEqual(result.returncode, 0, result.stdout + result.stderr)


if __name__ == "__main__":
    unittest.main(verbosity=2)
