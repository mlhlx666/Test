/**
  ******************************************************************************
  * @file    bluetooth.h
  * @brief   HC-06 蓝牙串口（USART2，PA2/PA3）接收与发送
  *
  * 接收：每来一个字节进一次中断，写进 64 字节环形缓冲，主循环非阻塞取字符。
  * 发送：阻塞发送（命令回执只有十几字节，9600 下约 20ms，不影响控制）。
  ******************************************************************************
  */
#ifndef BLUETOOTH_H
#define BLUETOOTH_H

#ifdef __cplusplus
extern "C" {
#endif

#include <stdint.h>

void    BT_Init(void);                  /* 设波特率 + 开接收中断 */
uint8_t BT_ReadChar(char *c);           /* 取一个字符，返回 0 表示缓冲区空 */
void    BT_Send(const char *s);         /* 发字符串（最长 63 字节） */
uint16_t BT_GetTxDrops(void);
uint8_t BT_IsOnline(void);              /* 最近 3 秒内收到过数据 -> 1 */
uint8_t BT_Seen(void);                  /* 上电后是否收到过数据 */

#ifdef __cplusplus
}
#endif

#endif /* BLUETOOTH_H */
