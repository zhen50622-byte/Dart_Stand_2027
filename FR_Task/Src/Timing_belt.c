//
// Created by 28416 on 2026/11/2.
//
#include "PID_calculate.h"
#include "Timing_belt.h"
static uint8_t ch3_flag_last = 1;          // ch3摇杆上一次的状态
void Task_Timing_belt_start(void *argument)
{
    /* USER CODE BEGIN Task_Timing_belt_start */
    /* Infinite loop */
    for(;;)
    {
        if (RC_CtrlData.rc.s1 == 3)//纯手动操控镖架 左摇杆下拨 同步带向下 上拨 同步带向上 滚轮向下发镖
        {
            //先写3508代码逻辑
            if (flag_RC == 0 && flag_3508_back != 1)//向下拨摇杆时
            {
                DJI_3508_position.target_position = 240.0f;//摇杆向下 3508 1转到指定位置
                DJI_3508_position_0.target_position = 240.0f;

                if (ch3_flag_last != 0)
                {
                    Windmill_Target = Windmill_Target + (PI/3.0f);//后一个角度由实测发现0点位置并不是垂直地面的补上一点 让其垂直地面 大概10°
                    DM_Motor_Setposition(&hcan1,0x51,POSITION,Windmill_Target,7.0f);

                    if (Windmill_flag >= 3)
                    {
                        Windmill_flag = 1;
                    }
                    else
                    {
                        Windmill_flag++;//大风车标志位
                    }
                }
            }
            else if (flag_RC == 1)//摇杆向上拨时
            {
                DJI_3508_position.target_position = 0.0f;//摇杆向上 3508回到原点
                DJI_3508_position_0.target_position = 0.0f;
                flag_3508_back = 0;//复位后退标志位
            }
            else
            {
                //do nothing 防止 镖架上电自动激活
            }


            //控制板机电机是否发镖
            if (RC_CtrlData.rc.dial < 564)
            {
                __HAL_TIM_SetCompare(&htim4, TIM_CHANNEL_1,780.0f);//上膛
            }
            else if (RC_CtrlData.rc.dial > 1484)
            {
                __HAL_TIM_SetCompare(&htim4, TIM_CHANNEL_1,620.0f);//发镖
            }
            else
            {
                //do nothing
            }

            //动态设置板机2006电机的目标值
            //DJI_2006_speed_0.target_speed = ((RC_CtrlData.rc.ch0-1024.0f)/660.0f)*500.0f;//最大转速为500rpm
            //动态设置yaw轴3508电机的目标值
            //DJI_3508_speed_1.target_speed = ((RC_CtrlData.rc.ch1-1024.0f)/660.0f)*8000.0f;//最大转速8000rpm
            if (RC_CtrlData.rc.ch0 > 1024)
            {
                DJI_2006_position_0.target_position = 355.0f;
            }
            else if (RC_CtrlData.rc.ch0 < 1024)
            {
                DJI_2006_position_0.target_position = 0.0f;
            }
            else
            {
                //do nothing
            }

            if (RC_CtrlData.rc.ch1 > 1024)
            {
                DJI_3508_position_1.target_position = 355.0f;
            }
            else if (RC_CtrlData.rc.ch1 < 1024)
            {
                DJI_3508_position_1.target_position= 0.0f;
            }
            else
            {
                //do nothing
            }

        }

        ch3_flag_last = flag_RC;//将摇杆的状态赋值给 ch3_flag_last 确保Windmill_flag不会一直增加
        osDelay(1);
    }
    /* USER CODE END Task_Timing_belt_start */
}