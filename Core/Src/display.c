/**
  ******************************************************************************
  * @file    display.c
  * @brief   OLED 运行信息页：麦轮小车模式/速度 + 四轮转速 + 编码器参数
  *
  * 屏幕内容（8 行 x 21 字符，6x8 字体，每行正好占一页）：
  *   MG310 BT:OK          型号 / 蓝牙状态（3 秒内收到过数据 = OK）
  *   MODE:FWD SPD: 50%    运动模式 / 速度档位
  *   [==========      ]   速度进度条
  *   RPM FL:120 FR:118    左前 / 右前 转速（rpm，整数）
  *   RPM RL:119 RR:121    左后 / 右后 转速
  *   PPR13 GR30 CPR1560   编码器线数 / 减速比 / 输出轴一圈计数
  *   CNT:12345 REV:8.04   左前累计脉冲 / 累计圈数
  *   AVG:119.6 RPM        四轮平均转速（0.1rpm）
  *
  * 刷新策略（原始版本）：
  *   每 100ms 重绘一帧显存，然后整屏 8 页一次性刷出去。
  *   100kHz I2C 下整屏约 12ms，10Hz 刷新完全够用，代码也最简单。
  ******************************************************************************
  */
#include "display.h"
#include "app_config.h"
#include "text.h"
#include "OLED.h"
#include "motor.h"
#include "encoder.h"
#include "bluetooth.h"
#include "car.h"

static uint32_t s_last_render = 0;

/* 分页刷新状态：s_page >= 8 表示空闲 */
#define DISPLAY_PAGES       8U
#define DISPLAY_PAGE_MS     8U      /* 每 8ms 发一页（每页约 3ms） */

static uint8_t  s_page    = DISPLAY_PAGES;
static uint32_t s_page_ms = 0;

/* 转速取绝对值（方向用符号表示不了时至少数字好看） */
static uint32_t rpm_abs(EncoderID id)
{
    int32_t v = Encoder_GetRpmX10(id);

    if (v < 0)
    {
        v = -v;
    }
    return (uint32_t)(v / 10);
}

/* -------------------------------------------------------------------------- */
/*                              绘制一帧                                      */
/* -------------------------------------------------------------------------- */

static void display_render(void)
{
    char    line[24];
    Text_t  t;
    uint8_t pct = Car_GetSpeed();

    OLED_ClearBuff();

    /* ---- 第 0 页：型号 + 蓝牙在线状态 ---- */
    Text_Init(&t, line, sizeof(line));
    Text_Str(&t, "MG310 BT:");
    Text_Str(&t, (BT_IsOnline() != 0U) ? "OK" : "--");
    OLED_DrawString6x8(0, 0, line);

    /* ---- 第 1 页：模式 + 速度档位 ---- */
    Text_Init(&t, line, sizeof(line));
    Text_Str(&t, "MODE:");
    Text_Str(&t, Car_GetModeName());
    Text_Str(&t, " SPD:");
    Text_UInt(&t, pct, 3U);
    Text_Char(&t, '%');
    OLED_DrawString6x8(0, 8, line);

    /* ---- 第 2 页：速度进度条 ---- */
    OLED_DrawBar(0, 16, 128, 7, pct, 100U);

    /* ---- 第 3 页：左前 / 右前转速 ---- */
    Text_Init(&t, line, sizeof(line));
    Text_Str(&t, "RPM FL:");
    Text_UInt(&t, rpm_abs(ENC_FL), 1U);
    Text_Str(&t, " FR:");
    Text_UInt(&t, rpm_abs(ENC_FR), 1U);
    OLED_DrawString6x8(0, 24, line);

    /* ---- 第 4 页：左后 / 右后转速 ---- */
    Text_Init(&t, line, sizeof(line));
    Text_Str(&t, "RPM RL:");
    Text_UInt(&t, rpm_abs(ENC_RL), 1U);
    Text_Str(&t, " RR:");
    Text_UInt(&t, rpm_abs(ENC_RR), 1U);
    OLED_DrawString6x8(0, 32, line);

    /* ---- 第 5 页：编码器参数 ---- */
    Text_Init(&t, line, sizeof(line));
    Text_Str(&t, "PPR");
    Text_UInt(&t, ENC_PPR, 1U);
    Text_Str(&t, " GR");
    Text_UInt(&t, ENC_GEAR_RATIO, 1U);
    Text_Str(&t, " CPR");
    Text_UInt(&t, ENC_CPR, 1U);
    OLED_DrawString6x8(0, 40, line);

    /* ---- 第 6 页：左前累计脉冲 / 圈数（其余三路同理，只是屏上放不下） ---- */
    Text_Init(&t, line, sizeof(line));
    Text_Str(&t, "CNT:");
    Text_Int(&t, Encoder_GetCount(ENC_FL), 1U);
    Text_Str(&t, " REV:");
    Text_Dec(&t, Encoder_GetRevX100(ENC_FL), 2U, 1U);
    OLED_DrawString6x8(0, 48, line);

    /* ---- 第 7 页：四轮平均转速 ---- */
    {
        int32_t sum = 0;
        uint8_t i;

        for (i = 0; i < (uint8_t)ENC_COUNT; i++)
        {
            int32_t v = Encoder_GetRpmX10((EncoderID)i);
            sum += (v < 0) ? -v : v;
        }

        Text_Init(&t, line, sizeof(line));
        Text_Str(&t, "AVG:");
        Text_Dec(&t, sum / (int32_t)ENC_COUNT, 1U, 1U);
        Text_Str(&t, " RPM");
        OLED_DrawString6x8(0, 56, line);
    }
}

/* -------------------------------------------------------------------------- */
/*                              对外接口                                      */
/* -------------------------------------------------------------------------- */

/**
  * @brief  初始化 OLED 并显示开机画面
  */
void Display_Init(void)
{
    OLED_Init();

    OLED_ClearBuff();
    OLED_DrawString6x8(0, 0,  "MG310 4WD");
    OLED_DrawString6x8(0, 16, "2x TB6612");
    OLED_DrawString6x8(0, 32, "4x ENCODER");
    OLED_DrawString6x8(0, 48, "BT 9600 8N1");
    OLED_Update();

    /* 诊断用：初始化里再画一帧信息页。
     * 如果上电后能看到这一帧，说明"渲染 + 整屏刷新"都没问题，
     * 卡住的地方就在主循环；如果还停在上面 4 行，说明第二次刷新就失败了。 */
    HAL_Delay(200);
    display_render();
    OLED_Update();

    s_last_render = HAL_GetTick();
}

/**
  * @brief  主循环任务：非阻塞分页刷新
  * @note   到周期就重绘一帧，然后每 8ms 发一页（每页约 3ms），
  *         8 页用 64ms 刷完，主循环任何时候都不会被卡 24ms。
  */
void Display_Task(void)
{
    uint32_t now = HAL_GetTick();

    /* 空闲：到刷新周期就重绘，并开始新一轮分页刷新 */
    if (s_page >= DISPLAY_PAGES)
    {
        if ((now - s_last_render) >= DISPLAY_PERIOD_MS)
        {
            s_last_render = now;
            display_render();

            OLED_UpdatePage(0U);
            s_page    = 1U;
            s_page_ms = now;
        }
        return;
    }

    /* 刷新中：到点发下一页 */
    if ((now - s_page_ms) >= DISPLAY_PAGE_MS)
    {
        s_page_ms = now;
        OLED_UpdatePage(s_page);
        s_page++;
    }
}
