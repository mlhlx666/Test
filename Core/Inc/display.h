/**
  ******************************************************************************
  * @file    display.h
  * @brief   OLED 运行信息页（0.96" SSD1306，I2C1）
  ******************************************************************************
  */
#ifndef DISPLAY_H
#define DISPLAY_H

#ifdef __cplusplus
extern "C" {
#endif

void Display_Init(void);    /* OLED 初始化 + 开机画面 */
void Display_Task(void);    /* 主循环里反复调用：重绘 + 分页刷新 */

#ifdef __cplusplus
}
#endif

#endif /* DISPLAY_H */
