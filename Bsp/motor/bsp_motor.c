#include "bsp_motor.h"
#include "main.h"
#include <stdio.h>

/* ================= 三轴主轴电机：脉冲/方向控制 =================
 * 驱动器：M1 = TSDA-C11A 伺服驱动器，M2/M3 = 雷赛 CL57C 闭环步进驱动器。
 * 接线：共阳极接法——三台驱动器的 PUL+ / DIR+ / ENA+ 接 +5V，
 *       PUL- / DIR- 接 MCU（经 3.3V→5V 电平转换），ENA+ / ENA- 直接短接 +5V，
 *       驱动器常使能，不再由 MCU 控制。
 *       GPIO 高 → 光耦截止、驱动器正负端压差低；GPIO 低 → 光耦导通、压差高。
 *       - PUL-：空闲保持高（无脉冲），运行时 10kHz 方波，低电平 30µs 为导通段
 *       - DIR-：GPIO 高 = 压差低 = 正转，GPIO 低 = 压差高 = 反转
 * 引脚：M1(TSDA)  PUL=PD12(TIM4_CH1) DIR=PB1
 *       M2(CL57C) PUL=PC6 (TIM3_CH1) DIR=PB0
 *       M3(CL57C) PUL=PC7 (TIM3_CH2) DIR=PB5
 * CL57C：拨码需拨到 5V 档（出厂默认 24V）、SW7=off 单脉冲、SW6=off 闭环；
 *        脉宽 ≥2.5µs、DIR 建立 ≥5µs，本代码 30µs/70µs、1ms 均满足。
 * 速度：TSDA 侧 10000 脉冲/圈 → 10kHz = 60RPM；
 *       CL57C 默认 1600 脉冲/圈 → 10kHz = 375RPM（按细分设定）。
 ******************************************************************************/
#define MOTOR_PULSE_HZ           10000UL
#define MOTOR_TIM_CLK_HZ         84000000UL                   // TIM3/TIM4 挂 APB1，定时器时钟 = 42MHz × 2
#define MOTOR_TIM_PERIOD         (MOTOR_TIM_CLK_HZ / MOTOR_PULSE_HZ - 1U)
#define MOTOR_CCR_IDLE           (MOTOR_TIM_PERIOD + 1U)      // CCR > ARR：PWM 恒高（PUL- 高、光耦截止，无脉冲）
#define MOTOR_CCR_RUN            ((MOTOR_TIM_PERIOD + 1U) * 7U / 10U) // 70% 占空比（GPIO 高 70µs、低 30µs）

#define MOTOR_DIR_FORWARD_LEVEL  GPIO_PIN_SET                  // DIR- 高 = 压差低 = 正转
#define MOTOR_DIR_REVERSE_LEVEL  GPIO_PIN_RESET                // DIR- 低 = 压差高 = 反转

typedef struct
{
    GPIO_TypeDef     *pulPort;
    uint16_t          pulPin;
    uint8_t           pulAF;
    volatile uint32_t *ccr;                                   // 对应定时器通道的比较寄存器
    GPIO_TypeDef     *dirPort;
    uint16_t          dirPin;
} MotorPinDef;

static const MotorPinDef sMotorPin[MOTOR_NUM] =
{
    { GPIOD, GPIO_PIN_12, GPIO_AF2_TIM4, &TIM4->CCR1, GPIOB, GPIO_PIN_1 },
    { GPIOC, GPIO_PIN_6,  GPIO_AF2_TIM3, &TIM3->CCR1, GPIOB, GPIO_PIN_0 },
    { GPIOC, GPIO_PIN_7,  GPIO_AF2_TIM3, &TIM3->CCR2, GPIOB, GPIO_PIN_5 },
};

static int8_t sMotorDir[MOTOR_NUM] = {0, 0, 0};               // 各电机当前方向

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

void Motor_Init(void)
{
    GPIO_InitTypeDef gpio = {0};

    __HAL_RCC_GPIOB_CLK_ENABLE();
    __HAL_RCC_GPIOC_CLK_ENABLE();
    __HAL_RCC_GPIOD_CLK_ENABLE();
    __HAL_RCC_TIM3_CLK_ENABLE();
    __HAL_RCC_TIM4_CLK_ENABLE();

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

    // TIM4 通道1（M1，PD12）：PWM 模式1，空闲 CCR > ARR 输出恒高
    TIM4->CR1   = 0;
    TIM4->PSC   = 0;
    TIM4->ARR   = MOTOR_TIM_PERIOD;
    TIM4->CCR1  = MOTOR_CCR_IDLE;
    TIM4->CCMR1 = TIM_CCMR1_OC1PE | (0x6UL << TIM_CCMR1_OC1M_Pos);
    TIM4->CCER  = TIM_CCER_CC1E;
    TIM4->EGR   = TIM_EGR_UG;
    TIM4->CR1   = TIM_CR1_ARPE | TIM_CR1_CEN;

    // TIM3 通道1/2（M2/M3，PC6/PC7）：同一频率、同一占空比
    TIM3->CR1   = 0;
    TIM3->PSC   = 0;
    TIM3->ARR   = MOTOR_TIM_PERIOD;
    TIM3->CCR1  = MOTOR_CCR_IDLE;
    TIM3->CCR2  = MOTOR_CCR_IDLE;
    TIM3->CCMR1 = TIM_CCMR1_OC1PE | (0x6UL << TIM_CCMR1_OC1M_Pos)
                | TIM_CCMR1_OC2PE | (0x6UL << TIM_CCMR1_OC2M_Pos);
    TIM3->CCER  = TIM_CCER_CC1E | TIM_CCER_CC2E;
    TIM3->EGR   = TIM_EGR_UG;
    TIM3->CR1   = TIM_CR1_ARPE | TIM_CR1_CEN;
}

void Motor_SetRun(uint8_t id, int8_t dir)                 // id: 0~2, dir: 1-正转, -1-反转, 0-停止
{
    if (id >= MOTOR_NUM) return;

    if (dir == 0)
    {
        Motor_PulGpioHigh(id);                                        // 立即切回普通 GPIO 高电平，停止脉冲
        *sMotorPin[id].ccr = MOTOR_CCR_IDLE;
        sMotorDir[id] = 0;
        printf("MOTOR%u: STOP\r", (unsigned)(id + 1));
        return;
    }

    if (dir == sMotorDir[id]) return;                                 // 方向未变化，无需重复操作

    Motor_PulGpioHigh(id);                                            // 换向前先停脉冲（PUL- 拉高）
    *sMotorPin[id].ccr = MOTOR_CCR_IDLE;
    HAL_Delay(2);                                                     // 等当前 PWM 周期走完
    HAL_GPIO_WritePin(sMotorPin[id].dirPort, sMotorPin[id].dirPin,
                      dir > 0 ? MOTOR_DIR_FORWARD_LEVEL : MOTOR_DIR_REVERSE_LEVEL);
    HAL_Delay(1);                                                     // 方向建立时间（手册要求 ≥5µs）

    *sMotorPin[id].ccr = MOTOR_CCR_RUN;                               // 装入运行占空比（预装载）
    Motor_PulToTimer(id);                                             // PUL 切回定时器通道输出脉冲
    sMotorDir[id] = dir;
    printf("MOTOR%u: RUN %s\r", (unsigned)(id + 1), dir > 0 ? "FWD" : "REV");
}

int8_t Motor_GetState(uint8_t id)
{
    if (id >= MOTOR_NUM) return 0;
    return sMotorDir[id];
}

void Motor_KeyScan(void)
{
    static uint16_t motorKeyCnt = 0;
    static uint8_t  keyActive = 0;                              // M1 当前是否由实体按键按住在驱动
    uint8_t keyFwd = (HAL_GPIO_ReadPin(KEY_1_GPIO_Port, KEY_1_Pin) == GPIO_PIN_SET) ? 1 : 0;  // KEY_1 按下为高
    uint8_t keyRev = (HAL_GPIO_ReadPin(KEY_2_GPIO_Port, KEY_2_Pin) == GPIO_PIN_RESET) ? 1 : 0; // KEY_2 按下为低
    int8_t  motorWant = 0;

    if (keyFwd && !keyRev)      motorWant = 1;
    else if (keyRev && !keyFwd) motorWant = -1;
    else                        motorWant = 0;                // 都不按或两键同时按下：停止

    if (motorWant != 0)                                       // 实体按键按住：点动控制 M1
    {
        if (!keyActive || motorWant != sMotorDir[0])
        {
            if (++motorKeyCnt >= 20)
            {
                motorKeyCnt = 0;
                keyActive = 1;
                Motor_SetRun(0, motorWant);
            }
        }
        else
        {
            motorKeyCnt = 0;
        }
    }
    else if (keyFwd && keyRev)                                // 两键同时按下：明确停止 M1
    {
        if (sMotorDir[0] != 0 || keyActive)
        {
            if (++motorKeyCnt >= 20)
            {
                motorKeyCnt = 0;
                keyActive = 0;
                Motor_SetRun(0, 0);
            }
        }
        else
        {
            motorKeyCnt = 0;
        }
    }
    else if (keyActive)                                       // 松开实体按键：停止由按键启动的 M1
    {
        if (++motorKeyCnt >= 20)
        {
            motorKeyCnt = 0;
            keyActive = 0;
            Motor_SetRun(0, 0);
        }
    }
    else                                                      // 未按实体键且非按键启动：不动，避免打断触摸按钮的保持运行
    {
        motorKeyCnt = 0;
    }
}
