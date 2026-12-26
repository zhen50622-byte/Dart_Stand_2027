//
// Created by 28416 on 2026/10/10.
//
#include "Windmill_4310.h"
#include "darts.h"
uint8_t flag_servo = 0;
uint8_t flag_4310_stop = 0;//4310 if 判断停下标志位
uint32_t t0 = 0;//计时的变量
volatile float DM_4310_position = 0.0f;//大风车达妙电机的位置 因为不需要通过4310位置来判断是否需要2006下降 这个变量可以暂时去掉
volatile uint8_t Windmill_flag = 0;//大风车的状态机变量
volatile float Windmill_Target = 0.0f;//4310 位置目标的变量
uint8_t Windmill_Target_stop = 0;
uint8_t flag_wait = 0;
uint32_t t0_4310 = 0;//计时的变量
uint32_t t_3508 = 0;//此为等待3519的时间
volatile uint8_t flag_3508_back = 0;//3508后退标志位 防止后退时的目标值一直被摇杆下拨的指令干扰
uint8_t flag_stop_this_if = 0;
uint32_t t_servo_wait = 0;
volatile uint8_t back_zero_begin = 0;
void Task_4310_start(void *argument)
{
    /* USER CODE BEGIN DM_Motor_Task_Start */
    /* Infinite loop */
    t0 = osKernelGetTickCount();//获取当前时间
    //Windmill_Target = 0.0f;//第一次位置为初始位置
    for(;;)
    {
        if (to_position_2006 == 1 && to_position_2006_0 == 1 &&
            to_position_3508 == 1 && to_position_3508_0 == 1 &&
            to_position_3508_1 == 1)//等待5个大疆电机全部完成零点标定后再允许风车动作
        {
        if ((fabsf(DJI_3508_position.actuall_position - DJI_3508_position.target_position) < 50.0f) && (fabsf(DJI_3508_position_0.actuall_position - DJI_3508_position_0.target_position) < 50.0f))
        {
            //当两个3508同时到达指定位置附近时 2006才开始下降
            switch (Windmill_flag)//准备第一个舵机放镖

            {

            case 1:
                if (Windmill_Target_stop == 0)
                {
                    Windmill_Target_stop = 1;//第一个if只执行一次 就不会累加目标值
                    // Windmill_Target = Windmill_Target + (PI/3.0f);//后一个角度由实测发现0点位置并不是垂直地面的补上一点 让其垂直地面 大概10°
                    // DM_Motor_Setposition(&hcan1,DM_WINDMILL_ID,POSITION,Windmill_Target,7.0f);
                    DJI_2006_position.target_position = -400.0f + Start_Position_2006;//设置2006目标值
                }
                if (fabsf(DJI_2006_position.actuall_position - DJI_2006_position.target_position) < 10.0f && flag_stop_this_if == 0)
                {
                    flag_servo = 1;
                    flag_stop_this_if = 1;//这样第二个if只会执行一次
                    //flag_2006_test = 0;
                    flag_wait = 1;
                    t_3508 = osKernelGetTickCount();
                    t0_4310 = osKernelGetTickCount();//获取当前时间
                    t_servo_wait = osKernelGetTickCount();
                    //这3个是同时开始记时的
                }
                if (osKernelGetTickCount()-t_3508>=1300u && flag_wait == 1)//等2006达到目标位置
                {
                    HAL_UART_Transmit_DMA(&huart6,Servo_Data_0,15);//ID0CW转1000pwm//2006到位后后放飞镖
                    if (osKernelGetTickCount()- t_servo_wait > 2700u)//过了(2700-1300)ms等待飞镖放置完后 2006准备回到原点
                    {
                        flag_wait = 0;//确保只进一次
                        DJI_2006_position.target_position = Start_Position_2006;
                    }
                }
                if (osKernelGetTickCount()-t0_4310>=4300u && flag_servo == 1)// 将3508后退标志位置为1(true)
                {
                    //__HAL_TIM_SetCompare(&htim5, TIM_CHANNEL_1,320.0f);//爪子恢复初始状态
                    flag_3508_back = 1;//3519后退标志位 当有飞镖时往后退到板机后面的位置



                    //t0 = osKernelGetTickCount();//获取当前时间

                    if (fabsf(DJI_2006_position.actuall_position - DJI_2006_position.target_position) < 10.0f)//2006回到原点之后 所做的操作
                    {
                        //3s 过后 2006可以回到初始位置
                        flag_servo = 0;//确保该if只进一次
                        Windmill_Target =Windmill_Target + (PI/3.0f);
                        DM_Motor_Setposition(&hcan1,DM_WINDMILL_ID,POSITION,Windmill_Target,3.0f);//回到不干涉飞镖的位置

                        //Windmill_Target = Windmill_Target + (2*PI)/3.0f;//因为达妙电机带多圈处理 所以位置目标值在每次的基础上加三分之一圈 放在这儿 防止一直进if判断一直加角度
                        //Windmill_flag = 1;
                        //do nothing
                    }//当误差小于0.05时 即2006回到原点时 DM电机标志位更新 转到240°
                }
                break;

                case 2:
                if (Windmill_Target_stop == 1)
                {
                    Windmill_Target_stop = 2;//第一个if只执行一次 就不会累加目标值
                    // Windmill_Target = Windmill_Target + (PI/3.0f);//后一个角度由实测发现0点位置并不是垂直地面的补上一点 让其垂直地面 大概10°
                    // DM_Motor_Setposition(&hcan1,DM_WINDMILL_ID,POSITION,Windmill_Target,7.0f);//右,正方向/大风车的方向到时候具体看
                    DJI_2006_position.target_position = -400.0f + Start_Position_2006;
                    //flag_2006_test = 1;//此标志位没用了 可以考虑删除
                }
                if (fabsf(DJI_2006_position.actuall_position - DJI_2006_position.target_position) < 10.5f && flag_stop_this_if == 1)
                {
                    flag_servo = 2;
                    flag_stop_this_if = 2;//这样第二个if只会执行一次
                    //flag_2006_test = 0;
                    flag_wait = 2;
                    t_3508 = osKernelGetTickCount();
                    t0_4310 = osKernelGetTickCount();//获取当前时间
                    t_servo_wait = osKernelGetTickCount();
                }
                if (osKernelGetTickCount()-t_3508>=1300u && flag_wait == 2)
                {
                    HAL_UART_Transmit_DMA(&huart6,Servo_Data_1,15);//放第二个镖
                    //__HAL_TIM_SetCompare(&htim5, TIM_CHANNEL_1,200.0f);
                    if (osKernelGetTickCount()- t_servo_wait > 2700u)
                    {
                        flag_wait = 0;//确保只进一次
                        DJI_2006_position.target_position = Start_Position_2006;
                    }
                }
                if (osKernelGetTickCount()-t0_4310>=4300u && flag_servo == 2)
                {
                    //__HAL_TIM_SetCompare(&htim5, TIM_CHANNEL_1,320.0f);
                    flag_3508_back = 1;//3519后退标志位 当有飞镖时往后退到板机后面的位置
                    // DM_Motor_Setposition(&hcan2,0x00,POSITION,(80.0f),18.0f);//右,正方向 680
                    // DM_Motor_Setposition(&hcan2,0x01,POSITION,-(80.0f),18.0f);//左，正方向 电机继续后退


                    //t0 = osKernelGetTickCount();//获取当前时间

                    if (fabsf(DJI_2006_position.actuall_position - DJI_2006_position.target_position) < 10.5f)//2006回到原点之后 所做的操作
                    {
                        //3s 过后 2006可以回到初始位置
                        flag_servo = 0;//确保该if只进一次
                        Windmill_Target =Windmill_Target + (PI/3.0f);
                        DM_Motor_Setposition(&hcan1,DM_WINDMILL_ID,POSITION,Windmill_Target,3.0f);//回到不干涉飞镖的位置

                        //Windmill_Target = Windmill_Target + (2*PI)/3.0f;//因为达妙电机带多圈处理 所以位置目标值在每次的基础上加三分之一圈 放在这儿 防止一直进if判断一直加角度
                        //Windmill_flag = 1;
                        //do nothing
                    }//当误差小于0.05时 即2006回到原点时 DM电机标志位更新 转到240°
                }
                break;

                case 3:
                if (Windmill_Target_stop == 2)
                {
                    Windmill_Target_stop = 0;//第一个if只执行一次 就不会累加目标值
                    // Windmill_Target = Windmill_Target + (PI/3.0f);//后一个角度由实测发现0点位置并不是垂直地面的补上一点 让其垂直地面 大概10°
                    // DM_Motor_Setposition(&hcan1,DM_WINDMILL_ID,POSITION,Windmill_Target,7.0f);//右,正方向/大风车的方向到时候具体看
                    DJI_2006_position.target_position = -400.0f + Start_Position_2006;
                    //flag_2006_test = 1;//此标志位没用了 可以考虑删除
                }
                if (fabsf(DJI_2006_position.actuall_position - DJI_2006_position.target_position) < 10.5f && flag_stop_this_if == 2)
                {
                    flag_servo = 3;
                    flag_stop_this_if = 0;//这样第二个if只会执行一次
                    //flag_2006_test = 0;
                    flag_wait = 3;
                    t_3508 = osKernelGetTickCount();
                    t0_4310 = osKernelGetTickCount();//获取当前时间
                    t_servo_wait = osKernelGetTickCount();
                }
                if (osKernelGetTickCount()-t_3508>=1300u && flag_wait == 3)//
                {
                    HAL_UART_Transmit_DMA(&huart6,Servo_Data_2,15);//放第三个镖
                    //__HAL_TIM_SetCompare(&htim5, TIM_CHANNEL_1,200.0f);//
                    if (osKernelGetTickCount()- t_servo_wait > 2700u)//
                    {
                        flag_wait = 0;//确保只进一次
                        DJI_2006_position.target_position = Start_Position_2006;
                    }
                }
                if (osKernelGetTickCount()-t0_4310>=4300u && flag_servo == 3)
                {
                    //__HAL_TIM_SetCompare(&htim5, TIM_CHANNEL_1,320.0f);//爪子恢复初始状态
                    flag_3508_back = 1;//3519后退标志位 当有飞镖时往后退到板机后面的位置
                    // DM_Motor_Setposition(&hcan2,0x00,POSITION,(80.0f),18.0f);//右,正方向 680
                    // DM_Motor_Setposition(&hcan2,0x01,POSITION,-(80.0f),18.0f);//左，正方向 电机继续后退


                    //t0 = osKernelGetTickCount();//获取当前时间

                    if (fabsf(DJI_2006_position.actuall_position - DJI_2006_position.target_position) < 10.5f)//2006回到原点之后 所做的操作
                    {
                        //3s 过后 2006可以回到初始位置
                        flag_servo = 0;//确保该if只进一次
                        Windmill_Target =Windmill_Target + (PI/3.0f);
                        DM_Motor_Setposition(&hcan1,DM_WINDMILL_ID,POSITION,Windmill_Target,3.0f);//回到不干涉飞镖的位置

                        //Windmill_Target = Windmill_Target + (2*PI)/3.0f;//因为达妙电机带多圈处理 所以位置目标值在每次的基础上加三分之一圈 放在这儿 防止一直进if判断一直加角度
                        //Windmill_flag = 1;
                        //do nothing
                    }//当误差小于0.05时 即2006回到原点时 DM电机标志位更新 转到240°
                }
                break;

                default:
                //do nothing
                break;

            }
            //////VOFA_Send(&huart7,1,DM_4310_position);//发送数据得是浮点数
            if (flag_3508_back == 1)//达妙电机后退到指定位置以达到板机后
            {
                DJI_3508_position.target_position = 460.0f + Start_Position_3508;
                DJI_3508_position_0.target_position = -460.0f + Start_Position_3508_0;
                if ((fabsf(DJI_3508_position.actuall_position - DJI_3508_position.target_position) < 50.0f) && (fabsf(DJI_3508_position_0.actuall_position - DJI_3508_position_0.target_position) < 50.0f))
                {
                    back_zero_begin = 1;
                }
            }
         }
        }

        static uint32_t t_dm = 0;
        if (HAL_GetTick() - t_dm >= 10)
        {
            t_dm = HAL_GetTick();
            DM_Motor_Setposition(&hcan1, DM_WINDMILL_ID, POSITION, Windmill_Target, 3.0f);
        }//防止掉通信 10ms发一次

        /* ---- 达妙错误码调试：每 50ms 通过 UART7 发给电脑 ---- */
        // static uint32_t t_dm_vofa = 0;
        // if (HAL_GetTick() - t_dm_vofa >= 50)
        // {
        //     t_dm_vofa = HAL_GetTick();
        //     VOFA_Send(&huart6, 1, (float)DM_ERR);   // 达妙错误码 = D[0]>>4
        // }
        osDelay(1);
    }
    /* USER CODE END DM_Motor_Task_Start */
}