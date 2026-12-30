/**
  ******************************************************************************
  * @file    text.h
  * @brief   极简字符串拼接（替代 sprintf，省 3~6KB FLASH）
  *
  * 用法：
  *     char   buf[24];
  *     Text_t t;
  *     Text_Init(&t, buf, sizeof(buf));
  *     Text_Str(&t, "SPD:");
  *     Text_UInt(&t, 40, 3);      // -> "SPD: 40"
  *     Text_Char(&t, '%');        // -> "SPD: 40%"
  *
  * 所有函数都不会越界：超出 cap 的部分自动丢弃（缓冲区始终以 '\0' 结尾）。
  ******************************************************************************
  */
#ifndef TEXT_H
#define TEXT_H

#ifdef __cplusplus
extern "C" {
#endif

#include <stdint.h>

typedef struct
{
    char   *buf;    /* 输出缓冲区 */
    uint8_t len;    /* 当前长度 */
    uint8_t cap;    /* 缓冲区总容量（含 '\0'） */
} Text_t;

void Text_Init(Text_t *t, char *buf, uint8_t cap);
void Text_Char(Text_t *t, char c);
void Text_Str(Text_t *t, const char *s);
void Text_UInt(Text_t *t, uint32_t v, uint8_t width);   /* width=最小宽度，空格右对齐 */
void Text_Int(Text_t *t, int32_t v, uint8_t width);
void Text_Dec(Text_t *t, int32_t v, uint8_t decimals, uint8_t width);

#ifdef __cplusplus
}
#endif

#endif /* TEXT_H */
