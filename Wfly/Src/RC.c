/**
 * @file    RC.c
 * @brief   天地飞 W.BUS（兼容 S.BUS）接收机解析实现
 *
 * 用法（main.c）：
 *   RC_Init();
 *   HAL_UARTEx_ReceiveToIdle_DMA(&huart1, RC_DmaBuf(), RC_DmaSize());
 *
 * 串口空闲回调里：
 *   RC_Feed(RC_DmaBuf(), Size);
 *   RC_Parse();
 *   HAL_UARTEx_ReceiveToIdle_DMA(&huart1, RC_DmaBuf(), RC_DmaSize());
 *
 * 读通道：
 *   uint16_t ch1 = RC_GetCh(1);      // 1 ~ 16，原始 11bit（约 0~2047，中位约 1024）
 */

#include "RC.h"
#include <string.h>
#include "main.h"       /* HAL_GetTick() */

RC_t g_rc;
uint16_t SA_last = 0;
uint16_t SD_last = 0;

/* DMA 接收缓冲，交给 HAL_UARTEx_ReceiveToIdle_DMA 使用 */
static uint8_t s_dma_buf[RC_BUF_SIZE];

/* ------------------------------------------------------------------ */
/* 内部：缓冲空间不够时丢掉最老的数据                                   */
/* ------------------------------------------------------------------ */
static void rc_buf_make_room(uint16_t need)
{
    uint16_t drop;

    if ((uint16_t)(g_rc.len + need) <= RC_BUF_SIZE)
    {
        return;
    }

    drop = (uint16_t)(g_rc.len + need - RC_BUF_SIZE);

    if (drop >= g_rc.len)
    {
        g_rc.len = 0U;
        return;
    }

    memmove(g_rc.buf, g_rc.buf + drop, (size_t)(g_rc.len - drop));
    g_rc.len = (uint16_t)(g_rc.len - drop);
}

/* ------------------------------------------------------------------ */
/* 初始化                                                              */
/* ------------------------------------------------------------------ */
void RC_Init(void)
{
    memset(&g_rc, 0, sizeof(g_rc));
}

/* ------------------------------------------------------------------ */
/* 喂字节（串口空闲回调里调用）                                          */
/* ------------------------------------------------------------------ */
void RC_Feed(const uint8_t *data, uint16_t n)
{
    if (data == NULL || n == 0U)
    {
        return;
    }

    /* 一次来的数据比整个缓冲还多，只留最后 RC_BUF_SIZE 字节 */
    if (n > RC_BUF_SIZE)
    {
        data += (n - RC_BUF_SIZE);
        n = RC_BUF_SIZE;
    }

    rc_buf_make_room(n);

    memcpy(g_rc.buf + g_rc.len, data, (size_t)n);
    g_rc.len = (uint16_t)(g_rc.len + n);
}

/* ------------------------------------------------------------------ */
/* 找帧 + 解析                                                         */
/* ------------------------------------------------------------------ */
uint8_t RC_Parse(void)
{
    uint16_t i;

    /* 从头扫，找到 0x0F ... 0x00 的 25 字节完整帧 */
    for (i = 0U; (uint16_t)(i + RC_FRAME_LEN) <= g_rc.len; i++)
    {
        const uint8_t *f;
        uint8_t  lost;
        uint8_t  fail_safe;
        uint16_t used;

        if (g_rc.buf[i] != RC_FRAME_HEAD)
        {
            continue;
        }
        if (g_rc.buf[i + RC_FRAME_LEN - 1U] != RC_FRAME_TAIL)
        {
            continue;
        }

        f = &g_rc.buf[i];

        /* ---- 16 个通道，每个 11bit，低位在前拼接 ---- */
        g_rc.ch[0]  = (uint16_t)(( (f[1])                 | ((f[2]  << 8)))                  & 0x07FF);//右杆 左最小353 右最大1694
        g_rc.ch[1]  = (uint16_t)((((f[2]  >> 3))          | ((f[3]  << 5)))                  & 0x07FF);//右杆 上最小353 下最大1694
        g_rc.ch[2]  = (uint16_t)((((f[3]  >> 6))          | ((f[4]  << 2) | (f[5]  << 10)))  & 0x07FF);//左杆 上最小353 下最大1694
        g_rc.ch[3]  = (uint16_t)((((f[5]  >> 1))          | ((f[6]  << 7)))                  & 0x07FF);//左杆  左最小353 右最大1694
        g_rc.ch[4]  = (uint16_t)((((f[6]  >> 4))          | ((f[7]  << 4)))                  & 0x07FF);//左两档 下最大1694 上最小353
        g_rc.ch[5]  = (uint16_t)((((f[7]  >> 7))          | ((f[8]  << 1) | (f[9]  << 9)))   & 0x07FF);//左三档 上最小353 中1024 下最大1694
        g_rc.ch[6]  = (uint16_t)((((f[9]  >> 2))          | ((f[10] << 6)))                  & 0x07FF);//右三档 上最小353 中1024 下最大1694
        g_rc.ch[7]  = (uint16_t)((((f[10] >> 5))          | ((f[11] << 3)))                  & 0x07FF);//右两档 上最小353 中1024 下最大1694
        g_rc.ch[8]  = (uint16_t)(( (f[12])                | ((f[13] << 8)))                  & 0x07FF);
        g_rc.ch[9]  = (uint16_t)((((f[13] >> 3))          | ((f[14] << 5)))                  & 0x07FF);
        g_rc.ch[10] = (uint16_t)((((f[14] >> 6))          | ((f[15] << 2) | (f[16] << 10)))  & 0x07FF);
        g_rc.ch[11] = (uint16_t)((((f[16] >> 1))          | ((f[17] << 7)))                  & 0x07FF);
        g_rc.ch[12] = (uint16_t)((((f[17] >> 4))          | ((f[18] << 4)))                  & 0x07FF);
        g_rc.ch[13] = (uint16_t)((((f[18] >> 7))          | ((f[19] << 1) | (f[20] << 9)))   & 0x07FF);
        g_rc.ch[14] = (uint16_t)((((f[20] >> 2))          | ((f[21] << 6)))                  & 0x07FF);
        g_rc.ch[15] = (uint16_t)((((f[21] >> 5))          | ((f[22] << 3)))                  & 0x07FF);

        /* ---- 数字通道 ---- */
        g_rc.ch17 = (uint8_t)(f[23] & 0x01U);
        g_rc.ch18 = (uint8_t)((f[23] >> 1) & 0x01U);

        /* ---- 丢帧 / 失控标志 ---- */
        lost      = (uint8_t)((f[23] >> 2) & 0x01U);
        fail_safe = (uint8_t)((f[23] >> 3) & 0x01U);

        if (lost != 0U)
        {
            if (g_rc.lost_cnt < RC_LOST_FRAMES)
            {
                g_rc.lost_cnt++;
            }
        }
        else
        {
            g_rc.lost_cnt = 0U;
        }

        if (fail_safe != 0U)
        {
            if (g_rc.fs_cnt < RC_LOST_FRAMES)
            {
                g_rc.fs_cnt++;
            }
        }
        else
        {
            g_rc.fs_cnt = 0U;
        }

        g_rc.frame_lost = (g_rc.lost_cnt >= RC_LOST_FRAMES) ? 1U : 0U;
        g_rc.fail_safe  = (g_rc.fs_cnt   >= RC_LOST_FRAMES) ? 1U : 0U;

        g_rc.last_tick = HAL_GetTick();
        g_rc.inited    = 1U;

        /* ---- 丢掉已解析的部分，剩下的字节留给下一批拼 ---- */
        used = (uint16_t)(i + RC_FRAME_LEN);
        memmove(g_rc.buf, g_rc.buf + used, (size_t)(g_rc.len - used));
        g_rc.len = (uint16_t)(g_rc.len - used);

        //在这里插入遥控器相关代码
        if (g_rc.ch[2] > 100 && g_rc.ch[2] < 800)//向上拨左摇杆，
        {
            flag_RC=1;
        }
        else if (g_rc.ch[2] > 1250)//向下拨左摇杆
        {
            flag_RC=0;
        }
        else
        {
            //do nothing
        }



        return 1U;
    }

    /* 没找到完整帧：只留最后 24 字节（可能是被切开的帧头） */
    if (g_rc.len >= RC_FRAME_LEN)
    {
        uint16_t keep = (uint16_t)(RC_FRAME_LEN - 1U);

        memmove(g_rc.buf, g_rc.buf + (g_rc.len - keep), (size_t)keep);
        g_rc.len = keep;
    }

    return 0U;
}

/* ------------------------------------------------------------------ */
/* 读取通道                                                            */
/* ------------------------------------------------------------------ */
uint16_t RC_GetCh(uint8_t ch)
{
    if (ch < 1U || ch > RC_CH_NUM)
    {
        return 0U;
    }

    return g_rc.ch[ch - 1U];
}

void RC_GetCh8(uint16_t out[8])
{
    uint8_t i;

    if (out == NULL)
    {
        return;
    }

    for (i = 0U; i < 8U; i++)
    {
        out[i] = g_rc.ch[i];
    }
}

/* ------------------------------------------------------------------ */
/* 链路状态                                                            */
/* ------------------------------------------------------------------ */
uint8_t RC_IsLost(void)
{
    if (g_rc.inited == 0U)
    {
        return 1U;
    }

    if ((uint32_t)(HAL_GetTick() - g_rc.last_tick) > RC_TIMEOUT_MS)
    {
        return 1U;
    }

    return (g_rc.lost_cnt >= RC_LOST_FRAMES) ? 1U : 0U;
}

uint8_t RC_IsFailSafe(void)
{
    if (g_rc.inited == 0U)
    {
        return 1U;
    }

    if ((uint32_t)(HAL_GetTick() - g_rc.last_tick) > RC_TIMEOUT_MS)
    {
        return 1U;
    }

    return (g_rc.fs_cnt >= RC_LOST_FRAMES) ? 1U : 0U;
}

/* ------------------------------------------------------------------ */
/* DMA 缓冲                                                            */
/* ------------------------------------------------------------------ */
uint8_t *RC_DmaBuf(void)
{
    return s_dma_buf;
}

uint16_t RC_DmaSize(void)
{
    return (uint16_t)sizeof(s_dma_buf);
}
