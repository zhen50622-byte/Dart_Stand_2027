//
// Created by 28416 on 2026/11/2.
//
#include "PID_calculate.h"
#include "Timing_belt.h"
#include "RC.h"
#include "math.h"
#include "vofa.h"
static uint8_t ch3_flag_last = 1;     // ch3摇杆上一次的状态
uint8_t flag_one_step = 0;//此为全局变量
uint32_t t0_servo = 0;//用来计数板机舵机停留时间
void Task_Timing_belt_start(void *argument)
{
    /* USER CODE BEGIN Task_Timing_belt_start */
    /* Infinite loop */
    for(;;)
    {
        if (to_position_2006 == 1 && to_position_2006_0 == 1 &&
            to_position_3508 == 1 && to_position_3508_0 == 1 &&
            to_position_3508_1 == 1)//等待5个大疆电机全部完成零点标定后再响应遥控器
        {
        if (g_rc.ch[4] > 300 && g_rc.ch[4] < 600)//纯手动操控镖架 SA上拨手动挡
        {
            flag_one_step = 0;//在自动挡紧急切为手动挡时 将自动挡的状态标志位清0 否则再切回自动挡时 会直接延续上一个状态标志位继续重复执行
            //先写3508代码逻辑
            if (flag_RC == 0 && flag_3508_back != 1)//向下拨摇杆时
            {
                DJI_3508_position.target_position = Start_Position_3508 + 440.0f;//摇杆向下 3508 1转到指定位置 2040发镖
                DJI_3508_position_0.target_position = Start_Position_3508_0 - 440.0f;

                if (ch3_flag_last != 0)
                {
                    Windmill_Target = Windmill_Target + (PI/3.0f);//后一个角度由实测发现0点位置并不是垂直地面的补上一点 让其垂直地面 大概10°
                    DM_Motor_Setposition(&hcan1,DM_WINDMILL_ID,POSITION,Windmill_Target,3.0f);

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
                DJI_3508_position.target_position = Start_Position_3508;//摇杆向上 3508回到原点
                DJI_3508_position_0.target_position = Start_Position_3508_0;
                flag_3508_back = 0;//复位后退标志位
            }
            else
            {
                //do nothing 防止 镖架上电自动激活
            }


            //控制板机电机是否发镖
            if (g_rc.ch[7] < 600)//SD上拨时
            {
                __HAL_TIM_SetCompare(&htim4, TIM_CHANNEL_1,1800.0f);//上膛
            }
            else if (g_rc.ch[7] > 1500)//SD下拨时
            {
                __HAL_TIM_SetCompare(&htim4, TIM_CHANNEL_1,1200.0f);//发镖
            }
            else
            {
                //do nothing
            }
            //设置板机2006电机的速度与yaw3508的速度
            if (g_rc.ch[1] < 100 || (g_rc.ch[1] >= 1004 && g_rc.ch[1] <= 1044))
            {
                DJI_2006_speed_0.target_speed = 0.0f;
            }
            else
            {
                DJI_2006_speed_0.target_speed = (g_rc.ch[1] - 1024.0f) / 670.0f * 150.0f;
            }

            if (g_rc.ch[0] < 100 || (g_rc.ch[0] >= 1004 && g_rc.ch[0] <= 1044))
            {
                DJI_3508_speed_1.target_speed = 0.0f;
            }
            else
            {
                DJI_3508_speed_1.target_speed = (g_rc.ch[0] - 1024.0f) / 670.0f * 150.0f;
            }

        }
        else if (g_rc.ch[4] > 1500)//SA下拨 自动打镖
        {
            if (g_rc.ch[7] > 1500 && SD_last <= 1500 && flag_one_step == 0)//摇杆以ms的速度进这个判断 但是flag_one_step和if (osKernelGetTickCount()-t0>=2700u)会防止一直进入case0 导致t0一直读取出现问题
            {//第三个&& flag_one_step == 0的条件是用来防止误拨的
                flag_one_step = 1;//开始打镖
                Windmill_Target = Windmill_Target + (PI/3.0f);//后一个角度由实测发现0点位置并不是垂直地面的补上一点 让其垂直地面 大概10°
                DM_Motor_Setposition(&hcan1,DM_WINDMILL_ID,POSITION,Windmill_Target,3.0f);

                if (Windmill_flag >= 3)
                {
                    Windmill_flag = 1;
                }
                else
                {
                    Windmill_flag++;//大风车标志位
                }

            }
            switch (flag_one_step)
            {
            case 0:
                //do nothing
                DJI_3508_position.target_position = Start_Position_3508;
                DJI_3508_position_0.target_position = Start_Position_3508_0;
                break;
            case 1://电机向下
                DJI_3508_position.target_position = Start_Position_3508 + 240.0f;
                DJI_3508_position_0.target_position = Start_Position_3508_0 - 240.0f;
                if ((fabsf(DJI_3508_position.actuall_position - DJI_3508_position.target_position) < 50.0f) && (fabsf(DJI_3508_position_0.actuall_position - DJI_3508_position_0.target_position) < 50.0f))
                {
                    flag_one_step = 2;
                }
                break;

            case 2://电机回转
                if (back_zero_begin == 1)
                {
                    flag_3508_back = 0;//复位后退标志位
                    DJI_3508_position.target_position = Start_Position_3508;
                    DJI_3508_position_0.target_position = Start_Position_3508_0;

                    if ((fabsf(DJI_3508_position.actuall_position - DJI_3508_position.target_position) < 50.0f) && (fabsf(DJI_3508_position_0.actuall_position - DJI_3508_position_0.target_position) < 50.0f))
                    {
                        flag_one_step = 3;
                        t0_servo = osKernelGetTickCount();//更新时间
                    }
                }
                break;

            case 3://发镖
                back_zero_begin = 0;
                __HAL_TIM_SetCompare(&htim4, TIM_CHANNEL_1,1200.0f);//发镖
                if (osKernelGetTickCount()-t0_servo >= 500u)//停留500ms保证发镖
                {
                    __HAL_TIM_SetCompare(&htim4, TIM_CHANNEL_1,1800.0f);//上膛
                    flag_one_step = 0;
                }

                break;

            }
            switch (Dart_ID_state)
            {
            case 0x11:
                DJI_2006_position_0.target_position = D1_Data_Force.f - Start_Position_2006_0;//正负现在不确定
                DJI_3508_position_1.target_position = D1_Data_Yaw.f - Start_Position_3508_1;
                break;
            case 0x12:
                DJI_2006_position_0.target_position = D2_Data_Force.f - Start_Position_2006_0;
                DJI_3508_position_1.target_position = D2_Data_Yaw.f - Start_Position_3508_1;
                break;
            case 0x13:
                DJI_2006_position_0.target_position = D3_Data_Force.f + Start_Position_2006_0;
                DJI_3508_position_1.target_position = D3_Data_Yaw.f + Start_Position_3508_1;
                break;
            case 0x14:
                DJI_2006_position_0.target_position = D4_Data_Force.f + Start_Position_2006_0;
                DJI_3508_position_1.target_position = D4_Data_Yaw.f + Start_Position_3508_1;
                break;
            default:
                break;
            }
         }
        }

        ch3_flag_last = flag_RC;//将摇杆的状态赋值给 ch3_flag_last 确保Windmill_flag不会一直增加
        SA_last = g_rc.ch[4];
        SD_last = g_rc.ch[7];

        // //调试代码
        // if (g_rc.ch[0] < 100 || (g_rc.ch[0] >= 1004 && g_rc.ch[0] <= 1044))
        // {
        //     //DJI_2006_speed_0.target_speed = 0.0f;
        //     //DJI_2006_position_0.target_position = 0.0f;
        //     //DJI_3508_speed.target_speed = 0.0f;
        //     //DJI_3508_speed_0.target_speed = 0.0f;
        //     //DJI_3508_position.target_position = 0.0f;
        //     //DJI_3508_position_0.target_position = 0.0f;
        //     DJI_2006_position.target_position = 0.0f;
        // }
        // else if (g_rc.ch[0] <= 353)
        // {
        //     //DJI_2006_speed_0.target_speed = -200.0f;
        //     //DJI_2006_position_0.target_position = -2000.0f;
        //     //DJI_3508_speed.target_speed = -110.0f;
        //     //DJI_3508_speed_0.target_speed = 110.0f;
        //     //DJI_3508_position.target_position = -1500.0f;
        //     //DJI_3508_position_0.target_position = 1500.0f;
        //     DJI_2006_position.target_position = -400.0f;
        // }
        // else if (g_rc.ch[0] >= 1694)
        // {
        //     //DJI_2006_speed_0.target_speed = 200.0f;
        //     //DJI_2006_position_0.target_position = 2000.0f;
        //     //DJI_3508_speed.target_speed = 110.0f;
        //     //DJI_3508_speed_0.target_speed = -110.0f;
        //     //DJI_3508_position.target_position = 1500.0f;
        //     //DJI_3508_position_0.target_position = -1500.0f;
        //     DJI_2006_position.target_position = 400.0f;
        // }
        // else
        // {
        //     //DJI_3508_speed.target_speed = ((float)g_rc.ch[0] - 1024.0f) * 110.0f / 670.0f;
        //     //DJI_3508_speed_0.target_speed = ((float)g_rc.ch[0] - 1024.0f) * (-110.0f) / 670.0f;
        //     //DJI_3508_position.target_position = ((float)g_rc.ch[0] - 1024.0f) * 1500.0f / 670.0f;
        //     //DJI_3508_position_0.target_position = ((float)g_rc.ch[0] - 1024.0f) * (-1500.0f) / 670.0f;
        //     //DJI_2006_position_0.target_position = ((float)g_rc.ch[0] - 1024.0f) * 2000.0f / 670.0f;
        //     DJI_2006_position.target_position = ((float)g_rc.ch[0] - 1024.0f) * 400.0f / 670.0f;
        //
        // }


         static uint16_t vofa_cnt = 0;
         if (++vofa_cnt >= 10)
         {
             vofa_cnt = 0;
             VOFA_Send(&huart7, 4,DJI_2006_speed.target_speed,DJI_2006_speed.actuall_speed,DJI_2006_position.target_position,DJI_2006_position.actuall_position);
         }
        osDelay(1);
    }
    /* USER CODE END Task_Timing_belt_start */
}