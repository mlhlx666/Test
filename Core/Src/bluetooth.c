/**
  ******************************************************************************
  * @file    bluetooth.c
  * @brief   HC-06 蓝牙串口：USART2 + 单字节接收中断 + 环形缓冲
  *
  * 接线（务必交叉）：
  *   HC-06 TXD -> PA3 (USART2_RX)
  *   HC-06 RXD -> PA2 (USART2_TX)
  *   HC-06 VCC -> 5V（模块自带 LDO，3.6~6V 都能工作）
  *   HC-06 GND -> GND
  *   调试时也可以把 USB-TTL 的 TX/RX 直接接到 PA3/PA2，电脑串口助手当蓝牙用。
  *
  * 为什么用中断而不是 DMA？
  *   HC-06 9600 波特率最快 1ms 来一个字节，每字节一次中断的开销不到 1%，
  *   比配 DMA + IDLE 中断简单，也不会因为 DMA 没配好而丢数据。
  *
  * 中断服务函数直接写在本文件里（startup 里的 USART2_IRQHandler 是弱符号，
  * 这里定义同名函数就会覆盖它），这样 CubeMX 重新生成 stm32f1xx_it.c 也不受影响。
  ******************************************************************************
  */
#include "bluetooth.h"
#include "app_config.h"
#include "main.h"
#include "usart.h"

#define BT_MASK     (BT_RX_SIZE - 1U)

static volatile uint8_t  s_buf[BT_RX_SIZE];
static volatile uint8_t  s_head = 0;      /* 中断里写 */
static volatile uint8_t  s_tail = 0;      /* 主循环读 */
static volatile uint8_t  s_seen = 0;      /* 收到过数据 */
static volatile uint32_t s_last_tick = 0; /* 最后一次收到数据的时刻 */
static uint8_t           s_rx_byte = 0;   /* HAL 单字节接收缓冲 */
static volatile uint16_t s_rx_drop = 0U;   /* 接收缓冲满导致丢字节的次数 */

/* ---- 发送队列：BT_Send 只入队，真正发送在中断里逐字节完成 ---- */
static volatile uint8_t  s_txbuf[BT_TX_SIZE];
static volatile uint16_t s_txhead = 0U;   /* 主循环写 */
static volatile uint16_t s_txtail = 0U;   /* 中断读 */
static volatile uint8_t  s_tx_busy = 0U;
static uint8_t           s_tx_byte = 0U;
static volatile uint16_t s_tx_drop = 0U;   /* 队列满导致整帧丢弃的次数 */

static void bt_tx_start(void)
{
    uint32_t primask = __get_PRIMASK();

    __disable_irq();

    if ((s_tx_busy != 0U) || (s_txhead == s_txtail))
    {
        __set_PRIMASK(primask);
        return;
    }

    s_tx_byte = s_txbuf[s_txtail];
    s_txtail  = (uint16_t)((s_txtail + 1U) & (BT_TX_SIZE - 1U));
    s_tx_busy = 1U;

    __set_PRIMASK(primask);

    if (HAL_UART_Transmit_IT(&huart2, &s_tx_byte, 1U) != HAL_OK)
    {
        s_tx_busy = 0U;                      /* 启动失败，下一个字节再试 */
    }
}

/**
  * @brief  初始化蓝牙接收
  * @note   usart.c 里 CubeMX 生成的是 115200，而 HC-06 出厂默认 9600，
  *         这里按 app_config.h 的 BT_BAUD 重新配置一次，改波特率只改一个宏。
  */
void BT_Init(void)
{
    s_head      = 0;
    s_tail      = 0;
    s_seen      = 0;
    s_last_tick = 0;

    if (huart2.Init.BaudRate != BT_BAUD)
    {
        huart2.Init.BaudRate = BT_BAUD;
        if (HAL_UART_Init(&huart2) != HAL_OK)
        {
            Error_Handler();
        }
    }

    /* USART2 全局中断：优先级 2（SysTick 是 15，串口比它高一点更跟手） */
    HAL_NVIC_SetPriority(USART2_IRQn, 2, 0);
    HAL_NVIC_EnableIRQ(USART2_IRQn);

    /* 挂上第一次接收，之后在回调里不断重挂，形成"永久接收" */
    HAL_UART_Receive_IT(&huart2, &s_rx_byte, 1U);
}

/**
  * @brief  从环形缓冲取一个字符（非阻塞）
  * @retval 1 = 取到；0 = 缓冲区空
  */
uint8_t BT_ReadChar(char *c)
{
    if (s_tail == s_head)
    {
        return 0U;
    }

    *c = (char)s_buf[s_tail];
    s_tail = (uint8_t)((s_tail + 1U) & BT_MASK);
    return 1U;
}

/**
  * @brief  发送字符串（非阻塞：只放进队列，立刻返回）
  * @note   队列空间不够时**整帧丢弃**（不发出半截报文），并计数
  */
void BT_Send(const char *s)
{
    uint16_t len  = 0U;
    uint16_t free_space;
    uint16_t i;

    while (s[len] != '\0')
    {
        len++;
        if (len >= BT_TX_SIZE)               /* 比整个队列还长：不可能放得下 */
        {
            s_tx_drop++;
            return;
        }
    }

    if (len == 0U)
    {
        return;
    }

    /* 队列里还剩多少空位（留 1 个字节区分空/满） */
    free_space = (uint16_t)((s_txtail - s_txhead - 1U) & (BT_TX_SIZE - 1U));

    if (len > free_space)
    {
        s_tx_drop++;                         /* 整帧丢弃，保证报文完整 */
        return;
    }

    for (i = 0U; i < len; i++)
    {
        s_txbuf[s_txhead] = (uint8_t)s[i];
        s_txhead = (uint16_t)((s_txhead + 1U) & (BT_TX_SIZE - 1U));
    }

    bt_tx_start();
}

/**
  * @brief  被丢弃的发送帧数（调试用：说明蓝牙堵了）
  */
uint16_t BT_GetTxDrops(void)
{
    return s_tx_drop;
}

/**
  * @brief  蓝牙是否在线（3 秒内收到过数据）
  */
uint8_t BT_IsOnline(void)
{
    if ((s_seen == 0U) || ((HAL_GetTick() - s_last_tick) >= BT_ONLINE_TIMEOUT_MS))
    {
        return 0U;
    }
    return 1U;
}

uint8_t BT_Seen(void)
{
    return s_seen;
}

/* ========================================================================== */
/*                            中断相关                                        */
/* ========================================================================== */

/**
  * @brief  发送完成回调：接着发队列里的下一个字节
  */
void HAL_UART_TxCpltCallback(UART_HandleTypeDef *huart)
{
    if (huart->Instance != USART2)
    {
        return;
    }

    s_tx_busy = 0U;
    bt_tx_start();
}

/**
  * @brief  接收完成回调：存缓冲 + 立刻重挂接收
  */
void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart)
{    uint8_t next;

    if (huart->Instance != USART2)
    {
        return;
    }

    next = (uint8_t)((s_head + 1U) & BT_MASK);
    if (next != s_tail)                 /* 缓冲满了就丢掉最新字节 */
    {
        s_buf[s_head] = s_rx_byte;
        s_head = next;
    }
    else
    {
        s_rx_drop++;                    /* 缓冲满：丢字节，计数 */
    }

    s_seen = 1U;
    s_last_tick = HAL_GetTick();

    (void)HAL_UART_Receive_IT(&huart2, &s_rx_byte, 1U);
}

/**
  * @brief  串口错误回调：溢出/噪声/帧错误后重新挂接收，防止串口"卡死"
  */void HAL_UART_ErrorCallback(UART_HandleTypeDef *huart)
{
    if (huart->Instance != USART2)
    {
        return;
    }

    __HAL_UART_CLEAR_OREFLAG(huart);
    __HAL_UART_CLEAR_NEFLAG(huart);
    __HAL_UART_CLEAR_FEFLAG(huart);
    __HAL_UART_CLEAR_PEFLAG(huart);

    (void)HAL_UART_Receive_IT(&huart2, &s_rx_byte, 1U);
}

/**
  * @brief  USART2 中断入口（覆盖 startup 里的弱定义）
  */
void USART2_IRQHandler(void)
{
    HAL_UART_IRQHandler(&huart2);
}
