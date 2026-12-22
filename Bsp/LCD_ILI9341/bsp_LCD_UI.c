#include "bsp_LCD_UI.h"
#include "bsp_LCD_ILI9341.h"
#include "bsp_XPT2046.h"
#include "bsp_motor.h"

/* ================= 三路电机触摸控制界面 =================
 * 点按一次 FWD/REV 后电机保持运行，直到点按 STOP 或切换方向（非点动）；
 * 每行 34 像素高、整行三等分，单键触摸区约 80×34 像素。
 */
#define UI_Y0         218                          // 按钮区域上沿（IMU 显示压缩到其上方）
#define UI_ROW_H       34                          // 每行步进高度（含 2px 纵向黑缝，触摸按整行判定）
#define UI_BTN_H       32                          // 按钮实际绘制高度（行间留 2px 黑缝与列缝一致）
#define UI_COL_FWD_X1   0
#define UI_COL_FWD_X2  78
#define UI_COL_STOP_X1 81
#define UI_COL_STOP_X2 158
#define UI_COL_REV_X1 161
#define UI_COL_REV_X2 239
#define UI_TOUCH_SPLIT1  80                        // 触摸判定分界：0~79 正转
#define UI_TOUCH_SPLIT2 160                        // 80~159 停止，160~239 反转
#define UI_REMOTE_X     100                        // USB 独占接管提示位置（顶部标题右侧）
#define UI_REMOTE_Y       5

static void MotorUI_Btn(uint16_t x1, uint16_t x2, uint16_t y, const char *text, uint8_t len,
                        uint16_t bg, uint16_t fg)
{
    uint16_t w = (uint16_t)(x2 - x1 + 1);
    uint16_t tx = (uint16_t)(x1 + (w - (uint16_t)len * 8) / 2);               // 16号字宽 8 像素

    LCD_Fill(x1, y, x2, y + UI_BTN_H - 1, bg);                                // 按钮底色
    LCD_String(tx, y + (UI_BTN_H - 16) / 2, (char *)text, 16, fg, bg);        // 按钮文字
}

static void MotorUI_DrawRow(uint8_t i)
{
    static const char *fwdLabel[MOTOR_NUM] = {"M1 FWD", "M2 FWD", "M3 FWD"};
    uint16_t y = (uint16_t)(UI_Y0 + i * UI_ROW_H);
    int8_t d = Motor_GetState(i);

    MotorUI_Btn(UI_COL_FWD_X1,  UI_COL_FWD_X2,  y, fwdLabel[i], 6,
                d > 0 ? GREEN : GRAY, d > 0 ? BLACK : WHITE);
    MotorUI_Btn(UI_COL_STOP_X1, UI_COL_STOP_X2, y, "STOP", 4,
                d == 0 ? YELLOW : GRAY, d == 0 ? BLACK : WHITE);
    MotorUI_Btn(UI_COL_REV_X1,  UI_COL_REV_X2,  y, "REV",  3,
                d < 0 ? BLUE : GRAY, WHITE);
}

static void MotorUI_Update(void)
{
    static int8_t shown[MOTOR_NUM] = {0, 0, 0};
    static uint8_t shownRemote = 0;
    uint8_t remote = Motor_IsRemoteMode();

    if (remote != shownRemote)                                                // USB 独占接管提示
    {
        shownRemote = remote;
        LCD_Fill(UI_REMOTE_X, UI_REMOTE_Y, UI_REMOTE_X + 55, UI_REMOTE_Y + 15, BLACK);
        if (remote)
            LCD_String(UI_REMOTE_X, UI_REMOTE_Y, "USB CTL", 16, YELLOW, BLACK);
    }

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
    LCD_Fill(0, UI_Y0 - 2, LCD_WIDTH - 1, LCD_HEIGHT - 1, BLACK);             // 清空按钮区域
    for (uint8_t i = 0; i < MOTOR_NUM; i++)
        MotorUI_DrawRow(i);
}

static void MotorUI_Touch(void)
{
    static uint8_t locked = 0;
    static uint8_t releaseCnt = 0;
    uint16_t x, y;
    uint8_t i;

    if (Motor_IsRemoteMode())                                                 // USB 独占接管期间禁用屏幕按钮
    {
        locked = 0;
        releaseCnt = 0;
        return;
    }

    if (!XPT2046_IsPressed())                                                 // 连续两次确认松开才解锁
    {
        if (locked && ++releaseCnt >= 2)
        {
            locked = 0;
            releaseCnt = 0;
        }
        return;
    }
    releaseCnt = 0;
    if (locked) return;                                                       // 一次按下只触发一次，松手不停止
    locked = 1;

    x = XPT2046_GetX();
    y = XPT2046_GetY();

    if (y >= UI_Y0 && y < UI_Y0 + MOTOR_NUM * UI_ROW_H)
    {
        i = (uint8_t)((y - UI_Y0) / UI_ROW_H);
        if (x < UI_TOUCH_SPLIT1)      Motor_SetRun(i, 1);                     // 正转并保持
        else if (x < UI_TOUCH_SPLIT2) Motor_SetRun(i, 0);                     // 停止
        else                          Motor_SetRun(i, -1);                    // 反转并保持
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
