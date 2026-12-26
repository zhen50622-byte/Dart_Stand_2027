//
// Created by 28416 on 2026/10/13.
//

#ifndef DART_STAND_2027_WINDMIL_2006_H
#define DART_STAND_2027_WINDMIL_2006_H
#include "PID.h"
#include "drv_can.h"
#include "define_files.h"
#include "DM_Motor.h"

extern PID_Struct_Speed DJI_2006_speed;
extern PID_Struct_Position DJI_2006_position;
extern PID_Struct_Speed DJI_2006_speed_0;
extern PID_Struct_Position DJI_2006_position_0;
extern PID_Struct_Speed DJI_3508_speed;
extern PID_Struct_Position DJI_3508_position;
extern PID_Struct_Speed DJI_3508_speed_0;
extern PID_Struct_Position DJI_3508_position_0;
extern  PID_Struct_Speed DJI_3508_speed_1;//同步带第二个电机 ID 0x203 CAN2
extern  PID_Struct_Position DJI_3508_position_1;

extern volatile uint8_t flag_FIF0;
extern volatile uint8_t receive_messsgae_flag;
extern volatile uint8_t flag_2006;
extern volatile uint8_t flag_2006_0;
extern volatile uint8_t flag_3508;
extern volatile uint8_t flag_3508_0;
extern volatile uint8_t flag_3508_1;

extern volatile uint8_t to_position_2006;
extern volatile uint8_t to_position_2006_0;
extern volatile uint8_t to_position_3508;
extern volatile uint8_t to_position_3508_0;
extern volatile uint8_t to_position_3508_1;

extern volatile float zero_position_2006;//大风车
extern volatile float zero_position_2006_0;//板机
extern volatile float zero_position_3508;//同步带0x201
extern volatile float zero_position_3508_0;//同步带0x203
extern volatile float zero_position_3508_1;//yaw3508

extern volatile uint8_t Motor_Stop;
#endif //DART_STAND_2027_WINDMIL_2006_H