/**
  ******************************************************************************
  * @file    text.c
  * @brief   极简字符串拼接（替代 sprintf）
  *
  * 为什么不用 sprintf？
  *   newlib 的 printf 家族一进来就是 5~10KB FLASH，而我们只需要整数/定点数
  *   转字符串，自己写不到 100 行，C8T6 的 64KB FLASH 也能省下来给别的用。
  ******************************************************************************
  */
#include "text.h"

/* 追加一个字符；缓冲区满了就丢掉，保证 buf 始终是合法字符串 */
static void text_put(Text_t *t, char c)
{
    if ((uint16_t)t->len + 1U < (uint16_t)t->cap)
    {
        t->buf[t->len] = c;
        t->len++;
        t->buf[t->len] = '\0';
    }
}

void Text_Init(Text_t *t, char *buf, uint8_t cap)
{
    t->buf = buf;
    t->len = 0;
    t->cap = cap;

    if (cap > 0U)
    {
        buf[0] = '\0';
    }
}

void Text_Char(Text_t *t, char c)
{
    text_put(t, c);
}

void Text_Str(Text_t *t, const char *s)
{
    while (*s != '\0')
    {
        text_put(t, *s);
        s++;
    }
}

/* 无符号整数，width 为最小宽度（不够就用空格在左边补齐） */
void Text_UInt(Text_t *t, uint32_t v, uint8_t width)
{
    char     tmp[10];
    uint8_t  n = 0;
    uint8_t  pad;

    do
    {
        tmp[n] = (char)('0' + (v % 10U));
        n++;
        v /= 10U;
    } while (v != 0U && n < sizeof(tmp));

    pad = (width > n) ? (uint8_t)(width - n) : 0U;
    while (pad > 0U)
    {
        text_put(t, ' ');
        pad--;
    }
    while (n > 0U)
    {
        n--;
        text_put(t, tmp[n]);
    }
}

/* 有符号整数（负号算在 width 里，所以 " -5" 而不是 "- 5"） */
void Text_Int(Text_t *t, int32_t v, uint8_t width)
{
    char     tmp[12];
    uint8_t  n = 0;
    uint8_t  neg = 0;
    uint8_t  total;
    uint32_t u;

    if (v < 0)
    {
        neg = 1U;
        /* 用 int64 取绝对值，避免 INT32_MIN 溢出 */
        u = (uint32_t)(-(int64_t)v);
    }
    else
    {
        u = (uint32_t)v;
    }

    do
    {
        tmp[n] = (char)('0' + (u % 10U));
        n++;
        u /= 10U;
    } while ((u != 0U) && (n < sizeof(tmp)));

    total = (uint8_t)(n + neg);
    while (total < width)
    {
        text_put(t, ' ');
        total++;
    }

    if (neg != 0U)
    {
        text_put(t, '-');
    }
    while (n > 0U)
    {
        n--;
        text_put(t, tmp[n]);
    }
}

/* 定点小数：v 是"放大 10^decimals 倍"后的整数。
 *   Text_Dec(&t, 1234, 1, 1) -> "123.4"
 *   Text_Dec(&t, 1234, 2, 1) -> "12.34"
 *   Text_Dec(&t, -56,  1, 1) -> "-5.6"
 * width 是整个字段（含符号和小数点）的最小宽度。 */
void Text_Dec(Text_t *t, int32_t v, uint8_t decimals, uint8_t width)
{
    int32_t  scale = 1;
    int32_t  ip;
    int32_t  fp;
    uint8_t  neg = 0U;
    uint8_t  i;
    uint8_t  len;

    if (decimals > 4U)
    {
        decimals = 4U;
    }
    for (i = 0; i < decimals; i++)
    {
        scale *= 10;
    }

    if (v < 0)
    {
        neg = 1U;
        /* 用 int64 取绝对值，避免 INT32_MIN 溢出 */
        v = (int32_t)(-(int64_t)v);
    }

    ip = v / scale;
    fp = v % scale;

    /* 字段实际长度 = 符号 + 整数位 + '.' + 小数位 */
    len = (uint8_t)((neg != 0U) ? 1U : 0U);
    {
        int32_t tmp = ip;
        len++;
        while (tmp >= 10)
        {
            tmp /= 10;
            len++;
        }
    }
    if (decimals > 0U)
    {
        len++;
        len = (uint8_t)(len + decimals);
    }

    while (len < width)
    {
        text_put(t, ' ');
        len++;
    }

    if (neg != 0U)
    {
        text_put(t, '-');
    }
    Text_UInt(t, (uint32_t)ip, 1U);

    if (decimals > 0U)
    {
        text_put(t, '.');
        /* 小数部分补前导 0：1 -> "01"（decimals=2 时） */
        for (i = decimals; i > 0U; i--)
        {
            int32_t div = 1;
            uint8_t k;
            for (k = 1; k < i; k++)
            {
                div *= 10;
            }
            text_put(t, (char)('0' + (fp / div) % 10));
        }
    }
}
