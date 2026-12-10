#include "fs_i6x.h"
#include <stddef.h>

RC_Ctl_t RC_CtrlData;

volatile uint8_t dc_flag = 1;   /* 0 = 有新到的一帧待消费；1 = 空闲 */

/* DMA 接收缓冲区：长度必须正好等于一帧 iBUS（32 字节），这是整个方案的前提 */
uint8_t ibus_dma_rx_buf[IBUS_FRAME_LEN];

volatile uint16_t ibus_frame_ok  = 0;
volatile uint16_t ibus_frame_bad = 0;

void FS_i6x_Init(void)
{
    ibus_frame_ok  = 0;
    ibus_frame_bad = 0;
}

/* 校验位计算：0xFFFF - sum(字节0~29)，结果以小端放在字节30(低)、31(高) */
uint16_t calc_ibus_cheaksum(uint8_t *buf)
{
    uint16_t sum = 0xFFFFU;
    for (int i = 0; i < IBUS_FRAME_LEN - 2; i++)
    {
        sum -= buf[i];
    }
    return sum;
}

/**
  * @brief  解析IBUS数据包，只留下右摇杆数据
  * @param  pData 指向一帧的起始字节（必须指向 0x20 0x40）
  * @note   只在 UART4 接收中断里被调用
  */
void RemoteDataProcess(uint8_t *pData)
{
    if (pData == NULL) return;

    /* 小端：ch1 = 字节2(低) + 字节3(高)；ch2 = 字节4(低) + 字节5(高) */
    RC_CtrlData.rc.ch1 = ((uint16_t)pData[3] << 8) | (uint16_t)pData[2];
    RC_CtrlData.rc.ch2 = ((uint16_t)pData[5] << 8) | (uint16_t)pData[4];

    /* 通知定时器：来了一帧新数据，可以更新目标角度了 */
    dc_flag = 0;
}

/**
  * @brief  解析一段刚收到的原始字节
  * @param  buf 本次收到的字节（DMA 缓冲区）
    * @param  len 本次实际收到的字节数（HAL 回调给出的 Size）
  * @note   正常情况下 len == 32 且 buf[0] == 0x20。
  *         若出现 31/33 字节等异常，这里逐字节找帧头，能容忍 ±n 的偏移；
  *         校验不过就丢掉本次数据 —— 遥控是 ~143Hz 的连续流，丢一帧无感。
  */
void FS_i6x_ParseFrame(uint8_t *buf, uint16_t len)
{
    if (buf == NULL) return;

    for (uint16_t i = 0; (uint16_t)(i + IBUS_FRAME_LEN) <= len; i++)
    {
        if (buf[i] != 0x20 || buf[i + 1] != 0x40) continue;

        uint16_t rx_sum = (uint16_t)buf[i + IBUS_FRAME_LEN - 2] |
                          ((uint16_t)buf[i + IBUS_FRAME_LEN - 1] << 8);

        if (calc_ibus_cheaksum(&buf[i]) == rx_sum)
        {
            RemoteDataProcess(&buf[i]);
            ibus_frame_ok++;
            return;
        }
        ibus_frame_bad++;
    }
}

/**
  * @brief  将遥控器通道原始值映射为带死区的 -1.0 ~ 1.0 比例值
  * @param  raw_value 原始值（1000 ~ 2000，中位 1500）
  * @param  deadband  死区大小（比如填 30，则 1500±30 范围内都视为 0；初始先填0）
  * @retval 映射后的浮点数 (-1.0 ~ 1.0)
  * @note   这里不再做任何"每包只算一次"的门控 —— 门控由调用方用 dc_flag
  *         统一判断一次，这样 ch1 和 ch2 一定能同时取到新值。
  *         （原来的写法是在函数内用同一个 fs_flag 门控，导致同一时刻的
  *           第二次调用直接 return 0，pitch 通道永远解不出来。）
  */
float Channel1_2_Decode(uint16_t raw_value, uint16_t deadband)
{
    int16_t offset = (int16_t)raw_value - (int16_t)RC_CH_VALUE_OFFSET;
    int16_t db     = (int16_t)deadband;

    /* 死区判断 */
    if (offset > db)
    {
        offset -= db;               /* 扣除死区 */
    }
    else if (offset < -db)
    {
        offset += db;
    }
    else
    {
        return 0.0f;
    }

    /* 映射到 -1.0 ~ 1.0 */
    float result = (float)offset / (float)(RC_CH_VALUE_RANGE - deadband);

    /* 映射值限幅 */
    if (result > 1.0f)       { result =  1.0f; }
    else if (result < -1.0f) { result = -1.0f; }

    return -result;
}
