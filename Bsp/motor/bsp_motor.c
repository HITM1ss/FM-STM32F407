#include "bsp_motor.h"
#include "main.h"
#include <stdio.h>

/* ================= 三轴主轴电机：脉冲/方向控制 =================
 * 驱动器：M1 = TSDA-C11A 伺服驱动器，M2/M3 = 雷赛 CL57C 闭环步进驱动器。
 * 接线：共阳极接法——三台驱动器的 PUL+ / DIR+ / ENA+ 接 +5V，
 *       PUL- / DIR- 接 MCU（经 3.3V→5V 电平转换），ENA+ / ENA- 直接短接 +5V，
 *       驱动器常使能，不再由 MCU 控制。
 *       GPIO 高 → 光耦截止、驱动器正负端压差低；GPIO 低 → 光耦导通、压差高。
 *       - PUL-：空闲保持高（无脉冲），运行时为 PWM 方波，GPIO 高 70%、低 30%
 *       - DIR-：GPIO 高 = 压差低 = 正转，GPIO 低 = 压差高 = 反转
 * 引脚：M1(TSDA)  PUL=PD12(TIM4_CH1) DIR=PB1，TIM4 时钟 84MHz
 *       M2(CL57C) PUL=PC6 (TIM3_CH1) DIR=PB0，TIM3 时钟 84MHz
 *       M3(CL57C) PUL=PC7 (TIM8_CH2) DIR=PB5，TIM8 时钟 168MHz（独立定时器以支持独立频率）
 * 频率：每轴独立可设 1~65535Hz（uint16），默认 10kHz；占空比固定 70%。
 * CL57C：拨码需拨到 5V 档（出厂默认 24V）、SW7=off 单脉冲、SW6=off 闭环；
 *        脉宽 ≥2.5µs、DIR 建立 ≥5µs；10kHz 时 GPIO 高 70µs / 低 30µs。
 * 速度：TSDA 侧 10000 脉冲/圈 → 10kHz = 60RPM；
 *       CL57C 默认 1600 脉冲/圈 → 10kHz = 375RPM（按细分设定）。
 ******************************************************************************/
#define MOTOR_DUTY_NUM           7U
#define MOTOR_DUTY_DEN          10U
#define MOTOR_TIM_CLK_APB1      84000000UL                    // TIM3/TIM4 挂 APB1，定时器时钟 = 42MHz × 2
#define MOTOR_TIM_CLK_APB2     168000000UL                    // TIM8 挂 APB2，定时器时钟 = 84MHz × 2

#define MOTOR_DIR_FORWARD_LEVEL  GPIO_PIN_SET                  // DIR- 高 = 压差低 = 正转
#define MOTOR_DIR_REVERSE_LEVEL  GPIO_PIN_RESET                // DIR- 低 = 压差高 = 反转

typedef struct
{
    GPIO_TypeDef     *pulPort;
    uint16_t          pulPin;
    uint8_t           pulAF;
    TIM_TypeDef      *tim;                                    // 所属定时器
    uint8_t           channel;                                // 1=CH1，2=CH2
    volatile uint32_t *ccr;                                   // 对应通道比较寄存器
    GPIO_TypeDef     *dirPort;
    uint16_t          dirPin;
    uint32_t          timClk;                                 // 该定时器输入时钟 Hz
    uint8_t           advanced;                               // 1=高级定时器，需要 BDTR.MOE
} MotorPinDef;

static const MotorPinDef sMotorPin[MOTOR_NUM] =
{
    { GPIOD, GPIO_PIN_12, GPIO_AF2_TIM4, TIM4, 1, &TIM4->CCR1, GPIOB, GPIO_PIN_1, MOTOR_TIM_CLK_APB1, 0 },
    { GPIOC, GPIO_PIN_6,  GPIO_AF2_TIM3, TIM3, 1, &TIM3->CCR1, GPIOB, GPIO_PIN_0, MOTOR_TIM_CLK_APB1, 0 },
    { GPIOC, GPIO_PIN_7,  GPIO_AF3_TIM8, TIM8, 2, &TIM8->CCR2, GPIOB, GPIO_PIN_5, MOTOR_TIM_CLK_APB2, 1 },
};

static int8_t   sMotorDir[MOTOR_NUM] = {0, 0, 0};             // 各电机当前方向
static uint32_t sMotorFreq[MOTOR_NUM] = {MOTOR_FREQ_DEFAULT_HZ, MOTOR_FREQ_DEFAULT_HZ, MOTOR_FREQ_DEFAULT_HZ};
static uint32_t sMotorArrPlus1[MOTOR_NUM] = {0, 0, 0};        // 各电机当前周期计数值 ARR+1
static uint8_t  sRemoteMode = 0;                              // 1 = USB 独占接管，本地按键/触摸失效
static uint16_t sMotorKeyCnt = 0;
static uint8_t  sKeyActive = 0;                               // M1 当前是否由实体按键按住在驱动

/* 停止状态：PUL 引脚按普通 GPIO 推挽输出高电平（共阳极下驱动器侧压差低、无脉冲），
 * 不经过定时器输出，避免上电/空闲时定时器通道或复用切换产生任何脉冲毛刺。 */
static void Motor_PulGpioHigh(uint8_t id)
{
    GPIO_InitTypeDef gpio = {0};

    HAL_GPIO_WritePin(sMotorPin[id].pulPort, sMotorPin[id].pulPin, GPIO_PIN_SET);
    gpio.Pin   = sMotorPin[id].pulPin;
    gpio.Mode  = GPIO_MODE_OUTPUT_PP;
    gpio.Pull  = GPIO_NOPULL;
    gpio.Speed = GPIO_SPEED_FREQ_VERY_HIGH;
    HAL_GPIO_Init(sMotorPin[id].pulPort, &gpio);
}

/* 运行状态：PUL 引脚切回对应定时器通道的复用推挽输出。 */
static void Motor_PulToTimer(uint8_t id)
{
    GPIO_InitTypeDef gpio = {0};

    gpio.Pin       = sMotorPin[id].pulPin;
    gpio.Mode      = GPIO_MODE_AF_PP;
    gpio.Pull      = GPIO_NOPULL;
    gpio.Speed     = GPIO_SPEED_FREQ_VERY_HIGH;
    gpio.Alternate = sMotorPin[id].pulAF;
    HAL_GPIO_Init(sMotorPin[id].pulPort, &gpio);
}

/* 根据频率（Hz）计算 PSC 与 ARR+1（自动选择预分频，使 ARR 落在 16 位范围内）。 */
static void Motor_CalcPeriod(uint32_t timClk, uint32_t hz, uint32_t *psc, uint32_t *arrPlus1)
{
    uint64_t f = (uint64_t)hz;
    uint64_t div = ((uint64_t)timClk + f * 65536ULL - 1ULL) / (f * 65536ULL);   // PSC+1
    uint64_t ticks;

    if (div == 0ULL) div = 1ULL;
    if (div > 65536ULL) div = 65536ULL;

    ticks = ((uint64_t)timClk + (f * div) / 2ULL) / (f * div);                  // ARR+1（四舍五入）
    if (ticks < 2ULL) ticks = 2ULL;
    if (ticks > 65536ULL) ticks = 65536ULL;

    *psc = (uint32_t)(div - 1ULL);
    *arrPlus1 = (uint32_t)ticks;
}

/* 写入某轴频率：停止状态强制更新立即生效；运行中只写预装载，下一个更新周期整体切换。 */
static void Motor_ApplyFrequency(uint8_t id, uint32_t hz, uint8_t forceUpdate)
{
    uint32_t psc;
    uint32_t arrPlus1;
    const MotorPinDef *p = &sMotorPin[id];

    if (hz < MOTOR_FREQ_MIN_HZ) hz = MOTOR_FREQ_MIN_HZ;
    if (hz > MOTOR_FREQ_MAX_HZ) hz = MOTOR_FREQ_MAX_HZ;

    Motor_CalcPeriod(p->timClk, hz, &psc, &arrPlus1);
    sMotorFreq[id] = hz;
    sMotorArrPlus1[id] = arrPlus1;

    p->tim->PSC = psc;
    p->tim->ARR = arrPlus1 - 1U;
    *p->ccr = (sMotorDir[id] != 0)
            ? ((arrPlus1 * MOTOR_DUTY_NUM) / MOTOR_DUTY_DEN)                  // 运行：70%
            : arrPlus1;                                                       // 停止：CCR=ARR+1 恒高
    if (forceUpdate != 0U)
        p->tim->EGR = TIM_EGR_UG;
}

static void Motor_TimerSetup(uint8_t id)
{
    TIM_TypeDef *tim = sMotorPin[id].tim;

    tim->CR1 = 0;
    tim->PSC = 0;
    tim->ARR = 0xFFFFU;
    if (sMotorPin[id].channel == 1U)
    {
        tim->CCMR1 = TIM_CCMR1_OC1PE | (0x6UL << TIM_CCMR1_OC1M_Pos);          // PWM1 + 预装载
        tim->CCER  = TIM_CCER_CC1E;
    }
    else
    {
        tim->CCMR1 = TIM_CCMR1_OC2PE | (0x6UL << TIM_CCMR1_OC2M_Pos);
        tim->CCER  = TIM_CCER_CC2E;
    }
    if (sMotorPin[id].advanced != 0U)
        tim->BDTR = TIM_BDTR_MOE;                                             // 高级定时器主输出使能

    Motor_ApplyFrequency(id, MOTOR_FREQ_DEFAULT_HZ, 1U);
    tim->CR1 = TIM_CR1_ARPE | TIM_CR1_CEN;
}

void Motor_Init(void)
{
    GPIO_InitTypeDef gpio = {0};

    __HAL_RCC_GPIOB_CLK_ENABLE();
    __HAL_RCC_GPIOC_CLK_ENABLE();
    __HAL_RCC_GPIOD_CLK_ENABLE();
    __HAL_RCC_TIM3_CLK_ENABLE();
    __HAL_RCC_TIM4_CLK_ENABLE();
    __HAL_RCC_TIM8_CLK_ENABLE();

    for (uint8_t i = 0; i < MOTOR_NUM; i++)
    {
        sMotorDir[i] = 0;

        // DIR：推挽输出，初始正转
        HAL_GPIO_WritePin(sMotorPin[i].dirPort, sMotorPin[i].dirPin, MOTOR_DIR_FORWARD_LEVEL);
        gpio.Pin   = sMotorPin[i].dirPin;
        gpio.Mode  = GPIO_MODE_OUTPUT_PP;
        gpio.Pull  = GPIO_NOPULL;
        gpio.Speed = GPIO_SPEED_FREQ_HIGH;
        HAL_GPIO_Init(sMotorPin[i].dirPort, &gpio);

        // PUL：上电先按普通 GPIO 输出高电平（无脉冲），运行时再切到定时器复用
        Motor_PulGpioHigh(i);
    }

    for (uint8_t i = 0; i < MOTOR_NUM; i++)
        Motor_TimerSetup(i);                                                  // 三轴各自独立定时器，默认 10kHz
}

void Motor_SetRun(uint8_t id, int8_t dir)                 // id: 0~2, dir: 1-正转, -1-反转, 0-停止
{
    if (id >= MOTOR_NUM) return;

    if (dir > 0)      dir = 1;
    else if (dir < 0) dir = -1;
    else              dir = 0;

    if (dir == 0)
    {
        Motor_PulGpioHigh(id);                                                // 立即切回普通 GPIO 高电平，停止脉冲
        *sMotorPin[id].ccr = sMotorArrPlus1[id];
        sMotorDir[id] = 0;
        printf("MOTOR%u: STOP\r", (unsigned)(id + 1));
        return;
    }

    if (dir == sMotorDir[id]) return;                                         // 方向未变化，无需重复操作

    Motor_PulGpioHigh(id);                                                    // 换向前先停脉冲（PUL- 拉高）
    *sMotorPin[id].ccr = sMotorArrPlus1[id];
    HAL_Delay(2);                                                             // 等当前 PWM 周期走完
    HAL_GPIO_WritePin(sMotorPin[id].dirPort, sMotorPin[id].dirPin,
                      dir > 0 ? MOTOR_DIR_FORWARD_LEVEL : MOTOR_DIR_REVERSE_LEVEL);
    HAL_Delay(1);                                                             // 方向建立时间（手册要求 ≥5µs）

    *sMotorPin[id].ccr = (sMotorArrPlus1[id] * MOTOR_DUTY_NUM) / MOTOR_DUTY_DEN; // 装入运行占空比（预装载）
    Motor_PulToTimer(id);                                                     // PUL 切回定时器通道输出脉冲
    sMotorDir[id] = dir;
    printf("MOTOR%u: RUN %s\r", (unsigned)(id + 1), dir > 0 ? "FWD" : "REV");
}

void Motor_SetAll(const int8_t dirs[MOTOR_NUM], const uint32_t freqHz[MOTOR_NUM])
{
    int8_t target[MOTOR_NUM];
    uint8_t hasDirChange = 0;

    if (dirs == 0) return;

    for (uint8_t i = 0; i < MOTOR_NUM; i++)
    {
        int8_t d = dirs[i];
        if (d > 0)      d = 1;
        else if (d < 0) d = -1;
        else            d = 0;
        target[i] = d;
    }

    // 1) 方向变化的轴先同时停脉冲；同方向的轴只更新频率（运行中走预装载，停止态强制更新）
    for (uint8_t i = 0; i < MOTOR_NUM; i++)
    {
        uint8_t freqChanged = (freqHz != 0) && (freqHz[i] != 0U) && (freqHz[i] != sMotorFreq[i]);

        if (target[i] == sMotorDir[i])
        {
            if (freqChanged)
                Motor_ApplyFrequency(i, freqHz[i], (sMotorDir[i] == 0) ? 1U : 0U);
            continue;
        }

        Motor_PulGpioHigh(i);
        *sMotorPin[i].ccr = sMotorArrPlus1[i];

        if (freqChanged)
            Motor_ApplyFrequency(i, freqHz[i], 1U);                   // 引脚已切回 GPIO，强制装入新频率

        if (target[i] == 0)
        {
            sMotorDir[i] = 0;
            printf("MOTOR%u: STOP\r", (unsigned)(i + 1));
        }
        else
        {
            hasDirChange = 1;
        }
    }

    if (!hasDirChange) return;                                        // 没有需要启动/换向的轴

    HAL_Delay(2);                                                     // 等当前 PWM 周期走完（三轴共用一次）
    for (uint8_t i = 0; i < MOTOR_NUM; i++)
    {
        if ((target[i] != 0) && (target[i] != sMotorDir[i]))
        {
            HAL_GPIO_WritePin(sMotorPin[i].dirPort, sMotorPin[i].dirPin,
                              target[i] > 0 ? MOTOR_DIR_FORWARD_LEVEL : MOTOR_DIR_REVERSE_LEVEL);
        }
    }

    HAL_Delay(1);                                                     // 方向建立时间 ≥5µs（三轴共用一次）
    for (uint8_t i = 0; i < MOTOR_NUM; i++)
    {
        if ((target[i] != 0) && (target[i] != sMotorDir[i]))
        {
            *sMotorPin[i].ccr = (sMotorArrPlus1[i] * MOTOR_DUTY_NUM) / MOTOR_DUTY_DEN; // 按该轴频率装运行占空比
            Motor_PulToTimer(i);                                      // 切回定时器通道，开始输出脉冲
            sMotorDir[i] = target[i];
            printf("MOTOR%u: RUN %s\r", (unsigned)(i + 1), target[i] > 0 ? "FWD" : "REV");
        }
    }
}

int8_t Motor_GetState(uint8_t id)
{
    if (id >= MOTOR_NUM) return 0;
    return sMotorDir[id];
}

void Motor_SetRemoteMode(uint8_t active)
{
    active = (active != 0U) ? 1U : 0U;
    sRemoteMode = active;
    sMotorKeyCnt = 0;                                             // 切换控制权时清掉按键状态机残留
    sKeyActive = 0;
}

uint8_t Motor_IsRemoteMode(void)
{
    return sRemoteMode;
}

void Motor_KeyScan(void)
{
    uint8_t keyFwd;
    uint8_t keyRev;
    int8_t  motorWant = 0;

    if (sRemoteMode)                                              // USB 独占接管期间本地按键锁定
    {
        sMotorKeyCnt = 0;
        sKeyActive = 0;
        return;
    }

    keyFwd = (HAL_GPIO_ReadPin(KEY_1_GPIO_Port, KEY_1_Pin) == GPIO_PIN_SET) ? 1 : 0;  // KEY_1 按下为高
    keyRev = (HAL_GPIO_ReadPin(KEY_2_GPIO_Port, KEY_2_Pin) == GPIO_PIN_RESET) ? 1 : 0; // KEY_2 按下为低

    if (keyFwd && !keyRev)      motorWant = 1;
    else if (keyRev && !keyFwd) motorWant = -1;
    else                        motorWant = 0;                // 都不按或两键同时按下：停止

    if (motorWant != 0)                                       // 实体按键按住：点动控制 M1
    {
        if (!sKeyActive || motorWant != sMotorDir[0])
        {
            if (++sMotorKeyCnt >= 20)
            {
                sMotorKeyCnt = 0;
                sKeyActive = 1;
                Motor_SetRun(0, motorWant);
            }
        }
        else
        {
            sMotorKeyCnt = 0;
        }
    }
    else if (keyFwd && keyRev)                                // 两键同时按下：明确停止 M1
    {
        if (sMotorDir[0] != 0 || sKeyActive)
        {
            if (++sMotorKeyCnt >= 20)
            {
                sMotorKeyCnt = 0;
                sKeyActive = 0;
                Motor_SetRun(0, 0);
            }
        }
        else
        {
            sMotorKeyCnt = 0;
        }
    }
    else if (sKeyActive)                                      // 松开实体按键：停止由按键启动的 M1
    {
        if (++sMotorKeyCnt >= 20)
        {
            sMotorKeyCnt = 0;
            sKeyActive = 0;
            Motor_SetRun(0, 0);
        }
    }
    else                                                      // 未按实体键且非按键启动：不动，避免打断触摸按钮的保持运行
    {
        sMotorKeyCnt = 0;
    }
}
