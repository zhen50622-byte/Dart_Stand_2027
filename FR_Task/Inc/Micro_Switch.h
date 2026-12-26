//
// Created by 28416 on 2026/12/8.
//

#ifndef DART_STAND_2027_MICRO_SWITCH_H
#define DART_STAND_2027_MICRO_SWITCH_H
#include "cmsis_os2.h"
#include "gpio.h"
#include "PID.h"
extern uint8_t F0_counter_once;//F0引脚用来做大风车2006上限位
extern uint8_t F1_counter_once;//F1引脚用来做大风车2006下限位
extern uint8_t E4_counter_once;//E4做板机2006电机上限位以及零点标定
extern uint8_t E5_counter_once;//E5做板机2006电机下限位
extern uint8_t E12_counter_once;//E12做ID为0x201的同步电机的限位以及0点标定
extern uint8_t E6_counter_once;//E6做ID为0x203的同步电机的限位以及0点标定
extern uint8_t B0_counter_once;//B0做yaw轴电机的左限位及其零点标定
extern uint8_t C2_counter_once;//C2做yaw轴电机的右限位

extern uint8_t F0_counter_twice;
extern uint8_t E4_counter_twice;
extern uint8_t E12_counter_twice;
extern uint8_t E6_counter_twice;
extern uint8_t B0_counter_twice;
#endif //DART_STAND_2027_MICRO_SWITCH_H