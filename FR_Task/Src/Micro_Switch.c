//
// Created by 28416 on 2026/12/8.
//此任务用来上电初始化电机让其达到指定位置作为0点的标定
#include "Micro_Switch.h"

#include "PID_calculate.h"
#include "define_files.h"

uint8_t F0_counter_once = 0;//F0引脚用来做大风车2006上限位
uint8_t F1_counter_once = 0;//F1引脚用来做大风车2006下限位
uint8_t E4_counter_once = 0;//E4做板机2006电机上限位以及零点标定
uint8_t E5_counter_once = 0;//E5做板机2006电机下限位
uint8_t E12_counter_once = 0;//E12做ID为0x201的同步电机的限位以及0点标定
uint8_t E6_counter_once = 0;//E6做ID为0x203的同步电机的限位以及0点标定
uint8_t B0_counter_once = 0;//B0做yaw轴电机的左限位及其零点标定
uint8_t C2_counter_once = 0;//C2做yaw轴电机的右限位

uint8_t F0_counter_twice = 0;

uint8_t E4_counter_twice = 0;

uint8_t E12_counter_twice = 0;
uint8_t E6_counter_twice = 0;
uint8_t B0_counter_twice = 0;

uint16_t time_conter_3508_0x201 = 0;//同步带电机0x201
uint16_t time_conter_3508_0x203 = 0;//同步带电机0x203
uint16_t time_conter_3508_yaw = 0;
uint16_t time_conter_2006_0x202 = 0;//大风车电机
uint16_t time_conter_2006_0x201 = 0;//板机电机

uint8_t flag_3508_0x201_Ready = 0;
uint8_t flag_3508_0x203_Ready = 0;
uint8_t flag_2006_0x201_Ready = 0;
uint8_t flag_2006_0x202_Ready = 0;
uint8_t flag_3508_yaw_Ready = 0;

uint8_t time_flag_3508_0x201 = 1;
uint8_t time_flag_3508_0x203 = 1;
uint8_t time_flag_2006_0x202 = 1;//大风车
uint8_t time_flag_2006_0x201 = 1;
uint8_t time_flag_3508_yaw = 1;

void Micro_Switch_begin(void *argument)
{
    /* USER CODE BEGIN Micro_Switch_begin */
    /* Infinite loop */
    for(;;)
    {
        // if (time_flag_2006_0x202 = 1)//大风车碰到微动开关时 开始计时 要在规定时间到达零点的标定位置
        // {
        //     time_flag_2006_0x202 = 0;//只进一次
        //     time_conter_2006_0x202 = osKernelGetTickCount();
        //     time_conter_3508_0x201 = osKernelGetTickCount();
        //     time_conter_3508_0x203 = osKernelGetTickCount();
        //     time_conter_2006_0x201 = osKernelGetTickCount();
        //     time_conter_3508_yaw = osKernelGetTickCount();
        // }
        //
        // if ((osKernelGetTickCount() - time_conter_2006_0x202 > 1000 && flag_2006_0x202_Ready == 0) || (osKernelGetTickCount() - time_conter_3508_0x201 > 1000 && flag_3508_0x201_Ready == 0)
        //     || (osKernelGetTickCount() - time_conter_3508_0x203 > 1000 && flag_3508_0x203_Ready == 0) || (osKernelGetTickCount() - time_conter_3508_yaw > 1000 && flag_3508_yaw_Ready == 0)
        //     (osKernelGetTickCount() - time_conter_2006_0x201 > 1000 && flag_2006_0x201_Ready == 0))
        // {
        //     Motor_Stop = 1;
        // }

        if (HAL_GPIO_ReadPin(GPIOF, GPIO_PIN_0) == GPIO_PIN_RESET)
        {

            if (F0_counter_once < 25)
            {
                F0_counter_once++;
                if (F0_counter_once == 25)
                {
                    // HAL_GPIO_TogglePin(GPIOG, GPIO_PIN_1 | GPIO_PIN_2 | GPIO_PIN_3 | GPIO_PIN_4 |
                    //                           GPIO_PIN_5 | GPIO_PIN_6 | GPIO_PIN_7 | GPIO_PIN_8);
                    if (F0_counter_twice == 0)//只在第一次时标定0点
                    {
                        zero_position_2006 = DJI_2006_position.actuall_position;
                        DJI_2006_position.target_position = Start_Position_2006;//将这个位置设置为大风车2006电机起始位置
                        DJI_2006_speed.error_accumulate = 0.0f;
                        flag_2006_0x202_Ready = 1;//程序进入此位置即视为零点标定成功
                    }
                    to_position_2006 = 1;
                    F0_counter_twice++;

                }
            }
        }
        else
        {
            F0_counter_once = 0;
        }

        if (HAL_GPIO_ReadPin(GPIOF, GPIO_PIN_1) == GPIO_PIN_RESET)
        {
            if (F1_counter_once < 25)
            {
                F1_counter_once++;
                if (F1_counter_once == 25)
                {
                    // HAL_GPIO_TogglePin(GPIOG, GPIO_PIN_1 | GPIO_PIN_2 | GPIO_PIN_3 | GPIO_PIN_4 |
                    //                           GPIO_PIN_5 | GPIO_PIN_6 | GPIO_PIN_7 | GPIO_PIN_8);
                    Motor_Stop = 1;
                }
            }
        }
        else
        {
            F1_counter_once = 0;
        }

        if (HAL_GPIO_ReadPin(GPIOE, GPIO_PIN_4) == GPIO_PIN_RESET)
        {
            if (E4_counter_once < 25)
            {
                E4_counter_once++;
                if (E4_counter_once == 25)
                {
                    // HAL_GPIO_TogglePin(GPIOG, GPIO_PIN_1 | GPIO_PIN_2 | GPIO_PIN_3 | GPIO_PIN_4 |
                    //                           GPIO_PIN_5 | GPIO_PIN_6 | GPIO_PIN_7 | GPIO_PIN_8);
                    if (E4_counter_twice == 0)
                    {
                        zero_position_2006_0 = DJI_2006_position_0.actuall_position;
                        DJI_2006_position_0.target_position = Start_Position_2006_0;//将这个位置设置为板机电机的起始位置
                        DJI_2006_speed_0.error_accumulate = 0.0f;
                    }
                    to_position_2006_0 = 1;
                    E4_counter_twice++;
                }
            }
        }
        else
        {
            E4_counter_once = 0;
        }

        if (HAL_GPIO_ReadPin(GPIOE, GPIO_PIN_5) == GPIO_PIN_RESET)
        {
            if (E5_counter_once < 25)
            {
                E5_counter_once++;
                if (E5_counter_once == 25)
                {
                    // HAL_GPIO_TogglePin(GPIOG, GPIO_PIN_1 | GPIO_PIN_2 | GPIO_PIN_3 | GPIO_PIN_4 |
                    //                           GPIO_PIN_5 | GPIO_PIN_6 | GPIO_PIN_7 | GPIO_PIN_8);
                    Motor_Stop =1;
                }
            }
        }
        else
        {
            E5_counter_once = 0;
        }

        if (HAL_GPIO_ReadPin(GPIOE, GPIO_PIN_12) == GPIO_PIN_RESET)
        {
            if (E12_counter_once < 25)
            {
                E12_counter_once++;
                if (E12_counter_once == 25)
                {
                    HAL_GPIO_TogglePin(GPIOG, GPIO_PIN_1 | GPIO_PIN_2 | GPIO_PIN_3 | GPIO_PIN_4 |
                                              GPIO_PIN_5 | GPIO_PIN_6 | GPIO_PIN_7 | GPIO_PIN_8);

                    if (E12_counter_twice == 0)
                    {

                        zero_position_3508 = DJI_3508_position.actuall_position;
                        DJI_3508_position.target_position =  Start_Position_3508;//将这个位置设置为同步带0x201电机的起始位置
                        DJI_3508_speed.error_accumulate = 0.0f;
                    }
                    to_position_3508 = 1;
                    E12_counter_twice++;
                }
            }
        }
        else
        {
            E12_counter_once = 0;
        }

        if (HAL_GPIO_ReadPin(GPIOE, GPIO_PIN_6) == GPIO_PIN_RESET)
        {
            if (E6_counter_once < 25)
            {
                E6_counter_once++;
                if (E6_counter_once == 25)
                {
                    // HAL_GPIO_TogglePin(GPIOG, GPIO_PIN_1 | GPIO_PIN_2 | GPIO_PIN_3 | GPIO_PIN_4 |
                    //                           GPIO_PIN_5 | GPIO_PIN_6 | GPIO_PIN_7 | GPIO_PIN_8);
                    if (E6_counter_twice == 0)
                    {
                        zero_position_3508_0 = DJI_3508_position_0.actuall_position;
                        DJI_3508_position_0.target_position = Start_Position_3508_0;//将这个位置设置为同步带0x203的电机的起始位置
                        DJI_3508_speed_0.error_accumulate = 0.0f;
                    }
                    to_position_3508_0 = 1;
                    E6_counter_twice++;
                }
            }
        }
        else
        {
            E6_counter_once = 0;
        }

        if (HAL_GPIO_ReadPin(GPIOB, GPIO_PIN_0) == GPIO_PIN_RESET)
        {
            if (B0_counter_once < 25)
            {
                B0_counter_once++;
                if (B0_counter_once == 25)
                {
                    // HAL_GPIO_TogglePin(GPIOG, GPIO_PIN_1 | GPIO_PIN_2 | GPIO_PIN_3 | GPIO_PIN_4 |
                    //                           GPIO_PIN_5 | GPIO_PIN_6 | GPIO_PIN_7 | GPIO_PIN_8);
                    if (B0_counter_twice == 0)
                    {
                        zero_position_3508_1 = DJI_3508_position_1.actuall_position;
                        DJI_3508_position_1.target_position = Start_Position_3508_1;//将这个位置设置为yaw3508的起始位置
                        DJI_3508_speed_1.error_accumulate = 0.0f;
                    }
                    to_position_3508_1 = 1;
                    B0_counter_twice++;
                }
            }
        }
        else
        {
            B0_counter_once = 0;
        }

        if (HAL_GPIO_ReadPin(GPIOC, GPIO_PIN_2) == GPIO_PIN_RESET)
        {
            if (C2_counter_once < 25)
            {
                C2_counter_once++;
                if (C2_counter_once == 25)
                {
                    // HAL_GPIO_TogglePin(GPIOG, GPIO_PIN_1 | GPIO_PIN_2 | GPIO_PIN_3 | GPIO_PIN_4 |
                    //                           GPIO_PIN_5 | GPIO_PIN_6 | GPIO_PIN_7 | GPIO_PIN_8);
                    Motor_Stop = 1;
                }
            }
        }
        else
        {
            C2_counter_once = 0;
        }
        if (F0_counter_twice == 2 || E4_counter_twice == 2 || E12_counter_twice == 2 || E6_counter_twice == 2 || B0_counter_twice == 2 )
        {
            Motor_Stop = 1;
        }//电机中处达妙以外所有电机其中一个出现问题 全部电机停止
        osDelay(1);
    }
    /* USER CODE END Micro_Switch_begin */
}