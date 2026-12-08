/**
 * @file    RC.h
 * @brief   天地飞 W.BUS（兼容 S.BUS）接收机解析
 *
 * 帧格式（25 字节）：
 *   byte0      byte1~22            byte23              byte24
 *   0x0F       16 通道 x 11bit     标志位              0x00
 *                                  bit3 = 失控
 *                                  bit2 = 丢帧
 *                                  bit1 = CH18
 *                                  bit0 = CH17
 *
 * 串口参数：100000 baud / 9bit(8 数据 + 偶校验) / 2 停止位 / 电平反相
 *           （若板载已有反相电路，接收机直连即可；否则需外加反相器）
 */

#ifndef WFLY_RC_H
#define WFLY_RC_H

#include <stdint.h>
#include "vofa.h"
#ifdef __cplusplus
extern "C" {
#endif

/* ============================================================
 * 选择用哪一路遥控器：
 *   1 = 天地飞 W.BUS（本文件，25 字节帧）
 *   0 = 大疆 DBUS（RC_remoto_control.c，18 字节帧）
 * 两套代码互不影响，改这一个宏即可切换。
 * ============================================================ */
#define RC_USE_WBUS         1

#define RC_FRAME_HEAD       0x0F    /* 帧头 */
#define RC_FRAME_TAIL       0x00    /* 帧尾 */
#define RC_FRAME_LEN        25      /* 一帧字节数 */
#define RC_BUF_SIZE         64      /* 解析缓冲：>= 2 帧，用于滑动窗口找帧头 */
#define RC_CH_NUM           16      /* 帧内固定 16 个通道槽位 */

#define RC_LOST_FRAMES      5       /* 连续多少帧带标志才判定 */
#define RC_TIMEOUT_MS       100     /* 超过该时间没收到帧判定链路中断 */

extern  uint16_t SA_last;
extern  uint16_t SD_last;
extern volatile uint8_t flag_RC;
typedef struct
{
    uint8_t  buf[RC_BUF_SIZE];      /* 待解析的字节流 */
    uint16_t len;                   /* 有效字节数 */

    uint16_t ch[RC_CH_NUM];         /* 16 通道原始值，11bit，范围 0 ~ 2047 */
    uint8_t  ch17;                  /* 数字通道 CH17 */
    uint8_t  ch18;                  /* 数字通道 CH18 */

    uint8_t  frame_lost;            /* 1 = 丢帧（连续标志或超时） */
    uint8_t  fail_safe;             /* 1 = 失控（连续标志或超时） */

    uint8_t  lost_cnt;              /* 连续丢帧计数 */
    uint8_t  fs_cnt;                /* 连续失控计数 */
    uint32_t last_tick;             /* 最后一次收到完整帧的时刻 */
    uint8_t  inited;                /* 是否收到过至少一帧 */
} RC_t;

extern RC_t g_rc;

/* ---- 初始化：清空状态，上电调用一次 ---- */
void RC_Init(void);

/* ---- 喂数据：把串口/DMA 收到的字节交给解析器（可在中断里调用） ---- */
void RC_Feed(const uint8_t *data, uint16_t n);

/* ---- 解析：找到一帧就解出通道并返回 1，否则返回 0 ---- */
uint8_t RC_Parse(void);

/* ---- 读取通道 ---- */
uint16_t RC_GetCh(uint8_t ch);              /* ch = 1 ~ 16，返回原始 11bit 值 */
void     RC_GetCh8(uint16_t out[8]);        /* 一次取前 8 个通道 */

/* ---- 链路状态 ---- */
uint8_t RC_IsLost(void);                    /* 1 = 丢帧/超时 */
uint8_t RC_IsFailSafe(void);                /* 1 = 失控/超时 */

/* ---- DMA 接收缓冲（给 HAL_UARTEx_ReceiveToIdle_DMA 用） ---- */
uint8_t *RC_DmaBuf(void);
uint16_t RC_DmaSize(void);

#ifdef __cplusplus
}
#endif

#endif /* WFLY_RC_H */
