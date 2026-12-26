//
// Created by 28416 on 2026/10/10.
//

#ifndef DART_STAND_2027_DM_MOTOR_TASK_H
#define DART_STAND_2027_DM_MOTOR_TASK_H
#include "cmsis_os2.h"
#include "DM_Motor.h"
#include "tim.h"
#include "math.h"
#include "vofa.h"
#include "PID_calculate.h"
#include "define_files.h"
extern  volatile float DM_4310_position;
extern  uint32_t t0;
extern volatile uint8_t Windmill_flag;
extern volatile float Windmill_Target;
extern uint8_t Servo_Data_0[15];
extern uint8_t Servo_Data_1[15];
extern uint8_t Servo_Data_2[15];
#endif //DART_STAND_2027_DM_MOTOR_TASK_H