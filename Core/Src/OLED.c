//
// 0.96 寸 OLED（SSD1306）驱动
// 移植自：中景园电子 0.96OLED 显示屏 STM32F103C8 IIC 例程
// 改动：1）软件 I2C → HAL 硬件 I2C；2）u8/u32 → uint8_t/uint32_t；3）延时改用 HAL_Delay
//
#include "OLED.h"
#include "oledfont.h"

/* SSD1306 的 7 位地址是 0x3C；HAL 的 DevAddress 参数要传"8 位写法"，
 * 也就是 0x3C << 1 = 0x78。传 0x3C 反而通信失败。
 * 若屏幕不亮且 oled_err 一直涨，先核对模块地址跳线（少数整板是 0x3D -> 0x7A）。 */
#define OLED_ADDRESS 0x78

volatile uint32_t oled_err = 0;

/* I2C 超时：绝对不能用 HAL_MAX_DELAY。
 * 总线被干扰卡住（SDA 一直被拉低）时，无限等待会让整个主循环卡死，
 * 表现出来就是"屏幕闪一下就不动了"。
 * 注意：20kHz 下发一页 129 字节要约 60ms，超时必须大于这个值（取 120ms），
 * 否则每次都会判超时，屏幕就"冻住"不更新了。 */
#define OLED_I2C_TIMEOUT_MS   20U

/* 写一个字节：cmd=OLED_CMD 写命令，cmd=OLED_DATA 写数据 */
void OLED_WR_Byte(unsigned char dat, unsigned char cmd)
{
    uint8_t buf[2];
    buf[0] = (cmd == OLED_DATA) ? 0x40 : 0x00;
    buf[1] = dat;
    if (HAL_I2C_Master_Transmit(&hi2c1, OLED_ADDRESS, buf, 2, OLED_I2C_TIMEOUT_MS) != HAL_OK)
    {
        oled_err++;
    }
}

/* 兼容原例程里的延时函数 */
void Delay_1ms(unsigned int Del_1ms)
{
    HAL_Delay(Del_1ms);
}

void Delay_50ms(unsigned int Del_50ms)
{
    HAL_Delay(Del_50ms * 50);
}

/* 整屏填充同一个字节 */
void fill_picture(unsigned char fill_Data)
{
    unsigned char m, n;
    for (m = 0; m < 8; m++)
    {
        OLED_WR_Byte(0xb0 + m, OLED_CMD);
        OLED_WR_Byte(0x00, OLED_CMD);
        OLED_WR_Byte(0x10, OLED_CMD);
        for (n = 0; n < 128; n++)
        {
            OLED_WR_Byte(fill_Data, OLED_DATA);
        }
    }
}

/* 设置坐标：x 0~127，y 为页 0~7 */
void OLED_Set_Pos(unsigned char x, unsigned char y)
{
    OLED_WR_Byte(0xb0 + y, OLED_CMD);
    OLED_WR_Byte(((x & 0xf0) >> 4) | 0x10, OLED_CMD);
    OLED_WR_Byte((x & 0x0f), OLED_CMD);
}

void OLED_Display_On(void)
{
    OLED_WR_Byte(0X8D, OLED_CMD);   /* 电荷泵 */
    OLED_WR_Byte(0X14, OLED_CMD);   /* 打开 */
    OLED_WR_Byte(0XAF, OLED_CMD);   /* 开显示 */
}

void OLED_Display_Off(void)
{
    OLED_WR_Byte(0X8D, OLED_CMD);
    OLED_WR_Byte(0X10, OLED_CMD);
    OLED_WR_Byte(0XAE, OLED_CMD);
}

/* 清屏：全黑 */
void OLED_Clear(void)
{
    uint8_t i, n;
    for (i = 0; i < 8; i++)
    {
        OLED_WR_Byte(0xb0 + i, OLED_CMD);
        OLED_WR_Byte(0x00, OLED_CMD);
        OLED_WR_Byte(0x10, OLED_CMD);
        for (n = 0; n < 128; n++)
        {
            OLED_WR_Byte(0, OLED_DATA);
        }
    }
}

/* 整屏点亮：每个字节 0xFF，128×64 个像素全部点亮。
 * 做法是"一次 I2C 传输写一整页"（控制字节 0x40 + 128 个数据字节），
 * 全屏只要 8 次传输，比逐字节写 1024 次快约两个数量级。 */
void OLED_FillAll(void)
{
    uint8_t buf[1 + 128];
    uint8_t page;
    uint16_t i;

    buf[0] = 0x40;                       /* 控制字节：后面的都是显存数据 */
    for (i = 0; i < 128; i++)
    {
        buf[1 + i] = 0xFF;               /* 0xFF = 这一列 8 个像素全亮 */
    }

    for (page = 0; page < 8; page++)
    {
        OLED_WR_Byte(0xB0 + page, OLED_CMD);   /* 页地址 0~7 */
        OLED_WR_Byte(0x00, OLED_CMD);          /* 列地址低 4 位 */
        OLED_WR_Byte(0x10, OLED_CMD);          /* 列地址高 4 位 */
        if (HAL_I2C_Master_Transmit(&hi2c1, OLED_ADDRESS, buf, sizeof(buf),
                                    OLED_I2C_TIMEOUT_MS) != HAL_OK)
        {
            oled_err++;
        }
    }
}

/* 旧接口：原来写的是 1（只亮 1/8 像素），现在改成真正的全亮 */
void OLED_On(void)
{
    OLED_FillAll();
}

/* 显示一个字符：x 0~127，y 0~63，Char_Size 16 或 12 */
void OLED_ShowChar(uint8_t x, uint8_t y, uint8_t chr, uint8_t Char_Size)
{
    unsigned char c = 0, i = 0;

    if (chr < ' ' || chr > '~')
    {
        chr = '?';
    }
    c = chr - ' ';

    if (x > Max_Column - 1)
    {
        x = 0;
        y = y + 2;
    }
    if (Char_Size == 16)
    {
        OLED_Set_Pos(x, y);
        for (i = 0; i < 8; i++)
        {
            OLED_WR_Byte(F8X16[c * 16 + i], OLED_DATA);
        }
        OLED_Set_Pos(x, y + 1);
        for (i = 0; i < 8; i++)
        {
            OLED_WR_Byte(F8X16[c * 16 + i + 8], OLED_DATA);
        }
    }
    else
    {
        OLED_Set_Pos(x, y);
        for (i = 0; i < 6; i++)
        {
            OLED_WR_Byte(F6x8[c][i], OLED_DATA);
        }
    }
}

/* m 的 n 次方 */
uint32_t oled_pow(uint8_t m, uint8_t n)
{
    uint32_t result = 1;
    while (n--)
    {
        result *= m;
    }
    return result;
}

/* 显示数字：num 最大 4294967295 */
void OLED_ShowNum(uint8_t x, uint8_t y, uint32_t num, uint8_t len, uint8_t size2)
{
    uint8_t t, temp;
    uint8_t enshow = 0;

    for (t = 0; t < len; t++)
    {
        temp = (num / oled_pow(10, len - t - 1)) % 10;
        if (enshow == 0 && t < (len - 1))
        {
            if (temp == 0)
            {
                OLED_ShowChar(x + (size2 / 2) * t, y, ' ', size2);
                continue;
            }
            else
            {
                enshow = 1;
            }
        }
        OLED_ShowChar(x + (size2 / 2) * t, y, temp + '0', size2);
    }
}

/* 显示字符串 */
void OLED_ShowString(uint8_t x, uint8_t y, uint8_t *chr, uint8_t Char_Size)
{
    unsigned char j = 0;
    while (chr[j] != '\0')
    {
        OLED_ShowChar(x, y, chr[j], Char_Size);
        x += 8;
        if (x > 120)
        {
            x = 0;
            y += 2;
        }
        j++;
    }
}

/* 显示汉字：no 为 Hzk 里的序号 */
void OLED_ShowCHinese(uint8_t x, uint8_t y, uint8_t no)
{
    uint8_t t;
    OLED_Set_Pos(x, y);
    for (t = 0; t < 16; t++)
    {
        OLED_WR_Byte(Hzk[2 * no][t], OLED_DATA);
    }
    OLED_Set_Pos(x, y + 1);
    for (t = 0; t < 16; t++)
    {
        OLED_WR_Byte(Hzk[2 * no + 1][t], OLED_DATA);
    }
}

/* 显示 BMP 图片 */
void OLED_DrawBMP(unsigned char x0, unsigned char y0, unsigned char x1,
                  unsigned char y1, unsigned char BMP[])
{
    unsigned int j = 0;
    unsigned char x, y;

    if (y1 % 8 == 0)
    {
        y = y1 / 8;
    }
    else
    {
        y = y1 / 8 + 1;
    }

    for (y = y0; y < y1; y++)
    {
        OLED_Set_Pos(x0, y);
        for (x = x0; x < x1; x++)
        {
            OLED_WR_Byte(BMP[j++], OLED_DATA);
        }
    }
}

/* 矩形填充：y1/y2 为页号，dot 非 0 点亮 */
void OLED_Fill(unsigned char x1, unsigned char y1, unsigned char x2,
               unsigned char y2, unsigned char dot)
{
    unsigned char page, x;
    for (page = y1; page < y2; page++)
    {
        OLED_Set_Pos(x1, page);
        for (x = x1; x < x2; x++)
        {
            OLED_WR_Byte(dot ? 0xFF : 0x00, OLED_DATA);
        }
    }
}

/* 初始化：SSD1306 */
void OLED_Init(void)
{
    HAL_Delay(500);   /* 上电等待，原例程用 800 ms */

    OLED_WR_Byte(0xAE, OLED_CMD); /* 关显示 */

    OLED_WR_Byte(0xD5, OLED_CMD); /* 时钟分频 */
    OLED_WR_Byte(0x80, OLED_CMD);
    OLED_WR_Byte(0xA8, OLED_CMD); /* 复用率 1/64 */
    OLED_WR_Byte(0x3F, OLED_CMD);
    OLED_WR_Byte(0xD3, OLED_CMD); /* 显示偏移 */
    OLED_WR_Byte(0x00, OLED_CMD);
    OLED_WR_Byte(0x40, OLED_CMD); /* 起始行 0 */

    OLED_WR_Byte(0x8D, OLED_CMD); /* SSD1306：开电荷泵 */
    OLED_WR_Byte(0x14, OLED_CMD);
    HAL_Delay(100);               /* 等电荷泵稳定 */

    OLED_WR_Byte(0x20, OLED_CMD); /* 页寻址 */
    OLED_WR_Byte(0x02, OLED_CMD);

    OLED_WR_Byte(0xA1, OLED_CMD); /* 左右方向 */
    OLED_WR_Byte(0xC8, OLED_CMD); /* COM 扫描方向 */
    OLED_WR_Byte(0xDA, OLED_CMD); /* COM 引脚 */
    OLED_WR_Byte(0x12, OLED_CMD);
    OLED_WR_Byte(0x81, OLED_CMD); /* 对比度 */
    OLED_WR_Byte(0xCF, OLED_CMD);
    OLED_WR_Byte(0xD9, OLED_CMD); /* 预充电 */
    OLED_WR_Byte(0xF1, OLED_CMD);
    OLED_WR_Byte(0xDB, OLED_CMD); /* VCOMH */
    OLED_WR_Byte(0x40, OLED_CMD);
    OLED_WR_Byte(0xA4, OLED_CMD); /* 显示跟随 RAM */
    OLED_WR_Byte(0xA6, OLED_CMD); /* 正常显示 */
    OLED_WR_Byte(0x2E, OLED_CMD); /* 关滚动 */

    OLED_WR_Byte(0xAF, OLED_CMD); /* 开显示 */
}

/* =====================================================================
 * 逐像素控制
 * ---------------------------------------------------------------------
 * SSD1306 没有"直接改某个像素"的命令，它只有一块 128×64 的单色显存：
 *   8 页（page）× 128 列（column），每个字节 = 同一列里竖着的 8 个像素，
 *   字节的 bit0 在最上面，bit7 在最下面。
 *
 * 所以要控制像素，标准做法是：
 *   1) 在 MCU 的 RAM 里放一块 1024 字节的镜像（下面的 OLED_GRAM）
 *   2) 所有画点/画线操作只改这块内存
 *   3) 画完调用 OLED_Update()，一次性把整块内存发给屏幕
 * 这样画 100 个点也只需要 8 次 I2C 传输，而不是 100 次。
 * ===================================================================== */

static uint8_t OLED_GRAM[8][128];   /* 显存镜像：OLED_GRAM[页][列] */

/* 清空缓冲（屏幕要在 OLED_Update 之后才变黑） */
void OLED_ClearBuff(void)
{
    uint8_t page, x;
    for (page = 0; page < 8; page++)
    {
        for (x = 0; x < 128; x++)
        {
            OLED_GRAM[page][x] = 0x00;
        }
    }
}

/* 画一个点：x 0~127，y 0~63；on 非 0 点亮，0 熄灭 */
void OLED_DrawPixel(uint8_t x, uint8_t y, uint8_t on)
{
    if (x > 127 || y > 63)
    {
        return;
    }
    if (on)
    {
        OLED_GRAM[y >> 3][x] |= (uint8_t)(1u << (y & 7));
    }
    else
    {
        OLED_GRAM[y >> 3][x] &= (uint8_t)~(1u << (y & 7));
    }
}

/* 反色一个点：亮变灭、灭变亮（做动画很方便，走的时候再异或一次就还原） */
void OLED_TogglePixel(uint8_t x, uint8_t y)
{
    if (x > 127 || y > 63)
    {
        return;
    }
    OLED_GRAM[y >> 3][x] ^= (uint8_t)(1u << (y & 7));
}

/* 画直线：Bresenham 算法，只用到整数加减 */
void OLED_DrawLine(int16_t x0, int16_t y0, int16_t x1, int16_t y1, uint8_t on)
{
    int16_t dx = (x1 > x0) ? (x1 - x0) : (x0 - x1);
    int16_t dy = (y1 > y0) ? (y1 - y0) : (y0 - y1);
    int16_t sx = (x0 < x1) ? 1 : -1;
    int16_t sy = (y0 < y1) ? 1 : -1;
    int16_t err = dx - dy;

    for (;;)
    {
        OLED_DrawPixel((uint8_t)x0, (uint8_t)y0, on);
        if (x0 == x1 && y0 == y1)
        {
            break;
        }
        {
            int16_t e2 = err * 2;
            if (e2 > -dy) { err -= dy; x0 += sx; }
            if (e2 <  dx) { err += dx; y0 += sy; }
        }
    }
}

/* 矩形边框 */
void OLED_DrawRect(uint8_t x0, uint8_t y0, uint8_t x1, uint8_t y1, uint8_t on)
{
    OLED_DrawLine(x0, y0, x1, y0, on);
    OLED_DrawLine(x0, y1, x1, y1, on);
    OLED_DrawLine(x0, y0, x0, y1, on);
    OLED_DrawLine(x1, y0, x1, y1, on);
}

/* 实心矩形 */
void OLED_FillRect(uint8_t x0, uint8_t y0, uint8_t x1, uint8_t y1, uint8_t on)
{
    uint8_t x, y;
    for (y = y0; y <= y1; y++)
    {
        for (x = x0; x <= x1; x++)
        {
            OLED_DrawPixel(x, y, on);
        }
    }
}

/* 把缓冲里的第 page 页刷到屏幕：一次 I2C 写 128 字节 */
void OLED_UpdatePage(uint8_t page)
{
    uint8_t buf[1 + 128];
    uint8_t x;

    if (page > 7)
    {
        return;
    }

    buf[0] = 0x40;                       /* 控制字节：后面都是数据 */
    for (x = 0; x < 128; x++)
    {
        buf[1 + x] = OLED_GRAM[page][x];
    }

    OLED_WR_Byte(0xB0 + page, OLED_CMD); /* 页地址 */
    OLED_WR_Byte(0x00, OLED_CMD);        /* 列地址低 4 位 */
    OLED_WR_Byte(0x10, OLED_CMD);        /* 列地址高 4 位 */
    if (HAL_I2C_Master_Transmit(&hi2c1, OLED_ADDRESS, buf, sizeof(buf),
                                OLED_I2C_TIMEOUT_MS) != HAL_OK)
    {
        oled_err++;
    }
}

/* 整屏刷新：8 页 × 128 字节 = 1024 字节，100kHz 下约 12ms */
void OLED_Update(void)
{
    uint8_t page;
    for (page = 0; page < 8; page++)
    {
        OLED_UpdatePage(page);
    }
}

/* 只刷新 page_from..page_to（含端点），用于局部更新，省 I2C 时间 */
void OLED_UpdateRange(uint8_t page_from, uint8_t page_to)
{
    uint8_t page;

    if (page_from > 7) page_from = 7;
    if (page_to > 7)   page_to = 7;
    for (page = page_from; page <= page_to; page++)
    {
        OLED_UpdatePage(page);
    }
}

/* 把一个 6x8 字符写进显存缓冲：y 必须是 8 的倍数（正好占一页） */
void OLED_DrawChar6x8(uint8_t x, uint8_t y, char ch)
{
    uint8_t i;
    uint8_t page = (uint8_t)(y >> 3);

    if (ch < ' ' || ch > '~')
    {
        ch = '?';
    }
    if (page > 7 || x > 127 - 5)
    {
        return;
    }
    for (i = 0; i < 6; i++)
    {
        OLED_GRAM[page][x + i] = F6x8[(uint8_t)(ch - ' ')][i];
    }
}

/* 字符串写进显存缓冲 */
void OLED_DrawString6x8(uint8_t x, uint8_t y, const char *s)
{
    while (*s != '\0' && x <= 127 - 5)
    {
        OLED_DrawChar6x8(x, y, *s++);
        x += 6;
    }
}

/* 进度条：外框 + 按比例填充，level/max 例如 37/100。
 * 只改显存缓冲，调用前先 OLED_ClearBuff()、画完 OLED_Update()。 */
void OLED_DrawBar(uint8_t x, uint8_t y, uint8_t w, uint8_t h,
                  uint16_t level, uint16_t max)
{
    uint32_t inner;

    if (max == 0 || w < 3 || h < 3)
    {
        return;
    }
    if (level > max)
    {
        level = max;
    }

    OLED_DrawRect(x, y, (uint8_t)(x + w - 1), (uint8_t)(y + h - 1), 1);

    inner = (uint32_t)(w - 2) * level / max;
    if (inner > 0)
    {
        OLED_FillRect((uint8_t)(x + 1), (uint8_t)(y + 1),
                      (uint8_t)(x + inner), (uint8_t)(y + h - 2), 1);
    }
}

/* 显示一张 128×64 的整屏图片：
 * img 指向 1024 字节的数组（格式与显存一致），先拷进缓冲，
 * 调用方再调用 OLED_Update() 才会真正显示出来。 */
void OLED_DrawImage(const uint8_t *img)
{
    uint8_t page, x;
    const uint8_t *p = img;

    if (img == 0)
    {
        return;
    }

    for (page = 0; page < 8; page++)
    {
        for (x = 0; x < 128; x++)
        {
            OLED_GRAM[page][x] = *p++;
        }
    }
}
