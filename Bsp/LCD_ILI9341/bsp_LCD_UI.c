#include "bsp_LCD_UI.h"
#include "bsp_LCD_ILI9341.h"
#include "bsp_XPT2046.h"
#include "bsp_motor.h"

/* ================= 三路电机触摸控制界面 ================= */
#define UI_ROW_Y0             250                          // 第一行按钮上沿
#define UI_ROW_H               22                          // 每行按钮高度
#define UI_BTN_FWD_X1          20
#define UI_BTN_FWD_X2          92
#define UI_BTN_STOP_X1         96
#define UI_BTN_STOP_X2        164
#define UI_BTN_REV_X1         168
#define UI_BTN_REV_X2         238

static void MotorUI_Btn(uint16_t x1, uint16_t x2, uint16_t y, const char *text, uint8_t len,
                        uint16_t bg, uint16_t fg)
{
    uint16_t tx = (uint16_t)(x1 + ((x2 - x1 + 1) - (uint16_t)len * 6) / 2);   // 12号字宽 6 像素

    LCD_Fill(x1, y, x2, y + UI_ROW_H - 1, bg);                                // 按钮底色
    LCD_String(tx, y + 5, (char *)text, 12, fg, bg);                          // 按钮文字
}

static void MotorUI_DrawRow(uint8_t i)
{
    static const char *name[MOTOR_NUM] = {"M1", "M2", "M3"};
    uint16_t y = (uint16_t)(UI_ROW_Y0 + i * UI_ROW_H);
    int8_t d = Motor_GetState(i);

    LCD_Fill(0, y, 19, y + UI_ROW_H - 1, BLACK);                              // 行首编号
    LCD_String(2, y + 5, (char *)name[i], 12, WHITE, BLACK);

    MotorUI_Btn(UI_BTN_FWD_X1,  UI_BTN_FWD_X2,  y, "FWD",  3,
                d > 0 ? GREEN : GRAY, d > 0 ? BLACK : WHITE);
    MotorUI_Btn(UI_BTN_STOP_X1, UI_BTN_STOP_X2, y, "STOP", 4,
                d == 0 ? YELLOW : GRAY, d == 0 ? BLACK : WHITE);
    MotorUI_Btn(UI_BTN_REV_X1,  UI_BTN_REV_X2,  y, "REV",  3,
                d < 0 ? BLUE : GRAY, WHITE);
}

static void MotorUI_Update(void)
{
    static int8_t shown[MOTOR_NUM] = {0, 0, 0};

    for (uint8_t i = 0; i < MOTOR_NUM; i++)
    {
        int8_t d = Motor_GetState(i);
        if (d != shown[i])                                                    // 状态变化才重绘该行
        {
            shown[i] = d;
            MotorUI_DrawRow(i);
        }
    }
}

static void MotorUI_Draw(void)
{
    LCD_Fill(0, UI_ROW_Y0 - 2, LCD_WIDTH - 1, LCD_HEIGHT - 1, BLACK);         // 清空按钮区域
    for (uint8_t i = 0; i < MOTOR_NUM; i++)
        MotorUI_DrawRow(i);
}

static void MotorUI_Touch(void)
{
    static uint8_t locked = 0;
    uint16_t x, y;
    uint8_t i;

    if (!XPT2046_IsPressed())                                                 // 松开后解锁，一次按下只触发一次
    {
        locked = 0;
        return;
    }
    if (locked) return;
    locked = 1;

    x = XPT2046_GetX();
    y = XPT2046_GetY();

    if (y >= UI_ROW_Y0 && y < UI_ROW_Y0 + MOTOR_NUM * UI_ROW_H)
    {
        i = (uint8_t)((y - UI_ROW_Y0) / UI_ROW_H);
        if (x >= UI_BTN_FWD_X1 && x <= UI_BTN_FWD_X2)         Motor_SetRun(i, 1);
        else if (x >= UI_BTN_STOP_X1 && x <= UI_BTN_STOP_X2)  Motor_SetRun(i, 0);
        else if (x >= UI_BTN_REV_X1 && x <= UI_BTN_REV_X2)    Motor_SetRun(i, -1);
    }
    MotorUI_Update();
}

void LCD_UI_Init(void)
{
    LCD_Init();                                                              // LCD ILI9341 初始化
    LCD_SetDir(0);                                                           // 0-竖屏
    XPT2046_Init(xLCD.width, xLCD.height, xLCD.dir);                         // 触摸屏初始化（校准数据存于W25Q128）

    LCD_String(5, 5, "STM32F407", 16, GREEN, BLACK);                         // 顶部标题
    MotorUI_Draw();                                                          // 电机控制界面
}

void LCD_UI_Task(void)
{
    static uint16_t tick = 0;

    if (++tick >= 20)                                                        // 20ms 扫描一次触摸
    {
        tick = 0;
        MotorUI_Touch();
        MotorUI_Update();
    }
}
