//
// Created by 28416 on 2026/11/2.
//

#ifndef DART_STAND_2027_TIMING_BELT_H
#define DART_STAND_2027_TIMING_BELT_H
#include "cmsis_os2.h"
#include "RC_remoto_control.h"
#include "PID.h"
#include "tim.h"
#include "darts.h"
extern PID_Struct_Position DJI_3508_position;
extern volatile uint8_t Windmill_flag;//大风车的状态机变量
extern volatile uint8_t flag_3508_back;
extern volatile float Windmill_Target;
extern volatile uint8_t back_zero_begin;
#endif //DART_STAND_2027_TIMING_BELT_H