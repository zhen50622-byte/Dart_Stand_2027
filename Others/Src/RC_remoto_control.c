//
// Created by 28416 on 2026/10/30.
//
#include "RC_remoto_control.h"

#include "RC.h"
#include "stddef.h"
volatile uint8_t flag_RC = 2;//远程遥控相关的标志位 初始值为2 防止镖架上电就激活
volatile uint8_t RxData[18] = {0};//接收遥控器数据的数,单缓冲区
RC_Ctl_t RC_CtrlData;
void RemoteDataProcess(volatile uint8_t *pData)//解析遥控器的数据 参数加上 volatile 能防止编译器的错误优化
{
    if(pData == NULL)
    {
        return;
    }

    RC_CtrlData.rc.ch0 = ((int16_t)pData[0] | ((int16_t)pData[1] << 8)) & 0x07FF;
    RC_CtrlData.rc.ch1 = (((int16_t)pData[1] >> 3) | ((int16_t)pData[2] << 5))
  & 0x07FF;
    RC_CtrlData.rc.ch2 = (((int16_t)pData[2] >> 6) | ((int16_t)pData[3] << 2) |
                         ((int16_t)pData[4] << 10)) & 0x07FF;
    RC_CtrlData.rc.ch3 = (((int16_t)pData[4] >> 1) | ((int16_t)pData[5]<<7)) &
  0x07FF;

    RC_CtrlData.rc.s1 = ((pData[5] >> 4) & 0x000C) >> 2;
    RC_CtrlData.rc.s2 = ((pData[5] >> 4) & 0x0003);

    RC_CtrlData.mouse.x = ((int16_t)pData[6]) | ((int16_t)pData[7] << 8);
    RC_CtrlData.mouse.y = ((int16_t)pData[8]) | ((int16_t)pData[9] << 8);
    RC_CtrlData.mouse.z = ((int16_t)pData[10]) | ((int16_t)pData[11] << 8);

    RC_CtrlData.mouse.press_l = pData[12];
    RC_CtrlData.mouse.press_r = pData[13];

    RC_CtrlData.key.v = ((int16_t)pData[14]);// | ((int16_t)pData[15] << 8); ;//上拨最小，下拨最大
    RC_CtrlData.rc.dial = pData[16] | (pData[17] << 8);//上拨最小，下拨最大
    //your control code ….
    if (RC_CtrlData.rc.ch3 > 1024)//向上拨摇杆，
    {
        flag_RC=1;
    }
    else if (RC_CtrlData.rc.ch3<1024 )//向下拨摇杆
    {
        flag_RC=0;
    }
    else
    {
        //do nothing
    }
}