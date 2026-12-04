//
// Created by 28416 on 2026/8/1.
//

#ifndef TEST__PID_H
#define TEST__PID_H
#include "stdint.h"
typedef  struct
{
   float error_last;
   float error_accumulate;
   float actuall_position;
   volatile uint16_t actuall_position_raw;//电机未处理的原始位置数据
   float Out_output;//外环输出
   float target_position;
   float angle_last;//转子上次的角度
   int16_t record_flag;//多圈记录
}PID_Struct_Position;//不同电机位置结构体

//各种电机的速度结构体
typedef  struct
{
   float error_last;
   float error_accumulate;
   float actuall_speed;
   volatile float actuall_speed_raw;//电机未处理的原始速度数据
   float Iner_output;//内环输出
   float target_speed;
}PID_Struct_Speed;

void PID_Init_Speed(PID_Struct_Speed*pid);
void PID_Init_Position(PID_Struct_Position*pid);
float PID_SET_Speed (PID_Struct_Speed*pid,float target,float current,float KP,float KI,float KD,float limit_KI,float limit_out);//结尾不带{}而是;
float PID_SET_Position (PID_Struct_Position*pid,float target,float current,float KP,float KI,float KD,float limit_KI,float limit_out);
//使用案例// main.c 或模块顶层
//PID_Struct pid_speed = {0};
//PID_Init(&pid_speed);              // 初始化一次，别放在循环里

// 周期调用（定时器中断/主循环）
//float speed_out = PID_SET(&pid_speed,
//                          1000.0f,        // 目标转速
//                          current_speed,  // 编码器读到的实际转速
//                          1.5f,           // KP
//                          0.02f,          // KI
//                          0.1f,           // KD
//                          500.0f,         // 积分限幅
//                          3000.0f);       // 输出限幅（PWM/电流上限）
#endif //TEST__PID_H