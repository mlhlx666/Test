//
// 0.96 寸 OLED（SSD1306）驱动
// 移植自：中景园电子 0.96OLED 显示屏 STM32F103C8 IIC 例程
// 改动：软件 I2C → STM32 HAL 硬件 I2C（hi2c1，7 位地址 0x3C）
//
#ifndef OLED_OLED_H
#define OLED_OLED_H

#include "i2c.h"

#define OLED_CMD   0
#define OLED_DATA  1

#define Max_Column 128
#define Max_Row    64
#define X_WIDTH    128
#define Y_WIDTH    64
#define Brightness 0xFF

extern volatile uint32_t oled_err;   /* I2C 写失败次数，调试时看这个变量 */
void OLED_WR_Byte(unsigned char dat, unsigned char cmd);
void OLED_Init(void);
void OLED_ReinitFast(void);   /* 运行中纠错：重发配置命令，不做上电延时 */
void OLED_BusRecover(void);   /* I2C 总线锁死时：9 个时钟脉冲解锁 + 重初始化 */
void OLED_Clear(void);
void OLED_On(void);
void OLED_FillAll(void);
void OLED_TestPattern(void);   /* 开机自检：棋盘格，检查 I2C 数据完整性 */

/* ---- 逐像素控制（显存缓冲） ---- */
void OLED_ClearBuff(void);
void OLED_DrawPixel(uint8_t x, uint8_t y, uint8_t on);
void OLED_TogglePixel(uint8_t x, uint8_t y);
void OLED_DrawLine(int16_t x0, int16_t y0, int16_t x1, int16_t y1, uint8_t on);
void OLED_DrawRect(uint8_t x0, uint8_t y0, uint8_t x1, uint8_t y1, uint8_t on);
void OLED_FillRect(uint8_t x0, uint8_t y0, uint8_t x1, uint8_t y1, uint8_t on);
void OLED_Update(void);
void OLED_UpdatePage(uint8_t page);
void OLED_UpdateRange(uint8_t page_from, uint8_t page_to);

/* ---- 6x8 字体写进显存缓冲（y 必须是 8 的倍数），配合 OLED_Update 使用 ---- */
void OLED_DrawChar6x8(uint8_t x, uint8_t y, char ch);
void OLED_DrawString6x8(uint8_t x, uint8_t y, const char *s);
void OLED_DrawBar(uint8_t x, uint8_t y, uint8_t w, uint8_t h, uint16_t level, uint16_t max);
void OLED_DrawImage(const uint8_t *img);   /* 128×64 整屏图片，1024 字节 */
void OLED_Display_On(void);
void OLED_Display_Off(void);
void OLED_Set_Pos(unsigned char x, unsigned char y);
void OLED_ShowChar(uint8_t x, uint8_t y, uint8_t chr, uint8_t Char_Size);
void OLED_ShowNum(uint8_t x, uint8_t y, uint32_t num, uint8_t len, uint8_t size);
void OLED_ShowString(uint8_t x, uint8_t y, uint8_t *p, uint8_t Char_Size);
void OLED_ShowCHinese(uint8_t x, uint8_t y, uint8_t no);
void OLED_DrawBMP(unsigned char x0, unsigned char y0, unsigned char x1,
                  unsigned char y1, unsigned char BMP[]);
void OLED_Fill(unsigned char x1, unsigned char y1, unsigned char x2,
               unsigned char y2, unsigned char dot);
void fill_picture(unsigned char fill_Data);

#endif //OLED_OLED_H
