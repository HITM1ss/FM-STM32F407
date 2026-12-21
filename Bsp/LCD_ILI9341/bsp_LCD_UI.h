#ifndef BSP_LCD_UI_H
#define BSP_LCD_UI_H

/* 初始化 LCD、触摸屏并绘制电机控制界面（调用前需先初始化 W25Q128）。 */
void LCD_UI_Init(void);
/* 主循环调用：每 20ms 扫描一次触摸并刷新按钮状态。 */
void LCD_UI_Task(void);

#endif
