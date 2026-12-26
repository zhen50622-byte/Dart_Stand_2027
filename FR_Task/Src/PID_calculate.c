//
// Created by 28416 on 2026/10/13.
// 此文件为专门计算PID的文件 任务优先级最高 后面会考虑加上 临界区防止被中断打断 但是现在的本地拷贝可以达到同样的目的
#include "cmsis_os2.h"
#include "PID_calculate.h"
#include "RC.h"
#include "math.h"
/* ---- 全局变量定义（Windmil_2006.h 里已 extern 声明，定义必须放文件作用域） ---- */
//大风车2006电机 ID为0x202 CAN1
PID_Struct_Speed DJI_2006_speed = {0};//2006 速度变量初始化 里面包含上次误差和累加误差
PID_Struct_Position DJI_2006_position = {0};//和上面同理 每个变量的累加误差和上次误差都不一样 所以每个变量单独有一个PID_Struct结构体

PID_Struct_Speed DJI_3508_speed = {0};//同步带第一个电机 ID 0x201 CAN2
PID_Struct_Position DJI_3508_position = {0};

PID_Struct_Speed DJI_3508_speed_0 = {0};//同步带第二个电机 ID 0x203 CAN2
PID_Struct_Position DJI_3508_position_0 = {0};

PID_Struct_Speed DJI_2006_speed_0 = {0};//板机2006 ID 0X201 CAN1
PID_Struct_Position DJI_2006_position_0 = {0};

PID_Struct_Speed DJI_3508_speed_1 = {0};//yaw轴3508电机 ID 0X203 CAN1
PID_Struct_Position DJI_3508_position_1 = {0};

uint16_t raw = 0;
float rotor_deg = 0.0f;
int16_t cmd = 0;
volatile uint8_t flag_2006 = 1;
volatile uint8_t flag_2006_0 = 0;
volatile uint8_t flag_3508 = 0;
volatile uint8_t flag_3508_0 = 0;
volatile uint8_t flag_3508_1 = 0;
volatile uint8_t flag_FIF0 = 0;      // CAN 收到 2006 反馈时置 1
volatile uint8_t receive_messsgae_flag = 1;//这是判断是否从邮箱里面解析数据的标志位 加上此标志位之后 如果计算不能及时使进行 就可能丢帧 即丢失最新的位置数据 这会影响到PID计算 我拿每1ms的数据来进行PID计算(即采样周期相当于1ms) 对PID计算的影响 个人感觉不大
//不对 大疆电机反馈数据的频率本来就是1KHz 所以本来就是1ms发送一次反馈数据 我让邮箱等待1ms让计算完成 然后下一个1ms数据来 但是我PID计算也是1ms所以来一个恰好就解算一个 不会堵塞邮箱
/* ---- 2006 状态变量：放文件作用域，避免 unused 警告，也便于跨函数使用 ---- */

uint8_t first_sample_2006  = 0;   //2006第一帧初始化标志
uint8_t first_sample_2006_0  = 0;
uint8_t first_sample_3508  = 0;
uint8_t first_sample_3508_0  = 0;
uint8_t first_sample_3508_1  = 0;

uint8_t Send_Data_to_Motor_CAN1 [8] = {0};
uint8_t Send_Data_to_Motor_CAN2 [8] = {0};


//以下变量为所有电机(除了4310电机以为)被允许切换为为位置模式的标志位
volatile uint8_t to_position_2006 = 0;
volatile uint8_t to_position_2006_0 = 0;
volatile uint8_t to_position_3508 = 0;
volatile uint8_t to_position_3508_0 = 0;
volatile uint8_t to_position_3508_1 = 1;

//以下为各个电机的标定零点
volatile float zero_position_2006 = 0.0f;//大风车
volatile float zero_position_2006_0 = 0.0f;//板机
volatile float zero_position_3508 = 0.0f;//同步带0x201
volatile float zero_position_3508_0 =0.0f;//同步带0x203
volatile float zero_position_3508_1 = 0.0f;//yaw3508

//电机失控标志位
volatile uint8_t Motor_Stop = 0;

void Task_PID_calculate_task(void *argument)//将所有PID计算一遍
{
    for (;;)//关于内外环的调控周期 此处暂时让内外环调控周期相同
    {
        //多圈处理代码
        if (flag_FIF0==1)//当解析到新的角度后 开始解析角度数据
        {
            if (flag_2006 == 1)
            {
                raw = DJI_2006_position.actuall_position_raw;              // 本地拷贝，避免被中断覆盖 这是未处理的电机的原始数据
                rotor_deg = (float)raw * 360.0f / 8192.0f;   // 转子角 0~360

                if (first_sample_2006 == 0)
                {
                    DJI_2006_position.angle_last = rotor_deg;
                    first_sample_2006 = 1;
                }//该行代码是防止第一次上电时 angle_l = 0 当rotor_deg角度大于180°时就会造成误判跨圈 因为我电机实际的上次角度并不是0°
                else
                {
                    if (DJI_2006_position.angle_last - rotor_deg > 180.0f)      DJI_2006_position.record_flag++;  // 正转跨圈
                    else if (rotor_deg - DJI_2006_position.angle_last > 180.0f) DJI_2006_position.record_flag--;  // 反转跨圈
                }

                DJI_2006_position.angle_last = rotor_deg;
                DJI_2006_position.actuall_position = (rotor_deg + (float)DJI_2006_position.record_flag * 360.0f) / 36.0f; // 输出轴多圈角度 36.0f是2006的减速比
                flag_FIF0 = 0;
                if (to_position_2006 == 0)
                {
                    //以归零速度找开关
                }
                else if (to_position_2006 == 1)
                {
                    //外环速度环代码
                    DJI_2006_speed.target_speed = PID_SET_Position(&DJI_2006_position,DJI_2006_position.target_position,DJI_2006_position.actuall_position,5.6f,0.0f,127.0f,5000.0f,400.0f);
                }
                    //内环速度环代码
                    DJI_2006_speed.actuall_speed = DJI_2006_speed.actuall_speed_raw/36.0f;//此为转子速度
                    DJI_2006_speed.Iner_output = PID_SET_Speed(&DJI_2006_speed,DJI_2006_speed.target_speed,DJI_2006_speed.actuall_speed,57.12f,0.15f,0.0f,8000.0f,7000.0f);
                    cmd = (int16_t)DJI_2006_speed.Iner_output;
                    Send_Data_to_Motor_CAN1[2] = (uint8_t)(cmd >> 8);//数组第几个得看ID是多少
                    Send_Data_to_Motor_CAN1[3] = (uint8_t)(cmd & 0xFF);
                    //CAN_Send_Data(&hcan1, 0x200, Send_Data_to_Motor_CAN1, 8);
                    flag_2006 = 0;

            }

            if (flag_2006_0 == 1)
            {
                raw = DJI_2006_position_0.actuall_position_raw;              // 本地拷贝，避免被中断覆盖 这是未处理的电机的原始数据
                rotor_deg = (float)raw * 360.0f / 8192.0f;   // 转子角 0~360

                if (first_sample_2006_0 == 0)///////////////
                {
                    DJI_2006_position_0.angle_last = rotor_deg;
                    first_sample_2006_0 = 1;
                }//该行代码是防止第一次上电时 angle_l = 0 当rotor_deg角度大于180°时就会造成误判跨圈 因为我电机实际的上次角度并不是0°
                else
                {
                    if (DJI_2006_position_0.angle_last - rotor_deg > 180.0f)      DJI_2006_position_0.record_flag++;  // 正转跨圈
                    else if (rotor_deg - DJI_2006_position_0.angle_last > 180.0f) DJI_2006_position_0.record_flag--;  // 反转跨圈
                }

                DJI_2006_position_0.angle_last = rotor_deg;
                DJI_2006_position_0.actuall_position = (rotor_deg + (float)DJI_2006_position_0.record_flag * 360.0f) / 36.0f; // 输出轴多圈角度 36.0f是2006的减速比
                flag_FIF0 = 0;
                if (to_position_2006_0 == 0)
                {
                    //DJI_2006_speed_0.target_speed = 200.0f;
                }
                else if (to_position_2006 == 1 && to_position_2006_0 == 1 &&
                     to_position_3508 == 1 && to_position_3508_0 == 1 &&
                     to_position_3508_1 == 1 && g_rc.ch[4] > 300 && g_rc.ch[4] < 600)//所有电机都到达起始位置 且为手动挡时
                {
                    //目标速度由拨杆确定
                }
                else
                {
                    //外环速度环代码
                    DJI_2006_speed_0.target_speed = PID_SET_Position(&DJI_2006_position_0,DJI_2006_position_0.target_position,DJI_2006_position_0.actuall_position,4.1f,0.0f,95.0f,5000.0f,200.0f);
                }
                //内环速度环代码
                DJI_2006_speed_0.actuall_speed = DJI_2006_speed_0.actuall_speed_raw/36.0f;//此为转子速度
                DJI_2006_speed_0.Iner_output = PID_SET_Speed(&DJI_2006_speed_0,DJI_2006_speed_0.target_speed,DJI_2006_speed_0.actuall_speed,30.00f,0.08f,0.0f,7000.0f,7000.0f);
                cmd = (int16_t)DJI_2006_speed_0.Iner_output;
                Send_Data_to_Motor_CAN1[0] = (uint8_t)(cmd >> 8);//数组第几个得看ID是多少
                Send_Data_to_Motor_CAN1[1] = (uint8_t)(cmd & 0xFF);
                //CAN_Send_Data(&hcan1, 0x200, Send_Data_to_Motor_CAN1, 8);
                flag_2006_0 = 0;
            }

            if (flag_3508_1 == 1)
            {
                raw = DJI_3508_position_1.actuall_position_raw;              // 本地拷贝，避免被中断覆盖 这是未处理的电机的原始数据
                rotor_deg = (float)raw * 360.0f / 8192.0f;   // 转子角 0~360

                if (first_sample_3508_1 == 0)
                {
                    DJI_3508_position_1.angle_last = rotor_deg;
                    first_sample_3508_1 = 1;
                }//该行代码是防止第一次上电时 angle_l = 0 当rotor_deg角度大于180°时就会造成误判跨圈 因为我电机实际的上次角度并不是0°
                else
                {
                    if (DJI_3508_position_1.angle_last - rotor_deg > 180.0f)      DJI_3508_position_1.record_flag++;  // 正转跨圈
                    else if (rotor_deg - DJI_3508_position_1.angle_last > 180.0f) DJI_3508_position_1.record_flag--;  // 反转跨圈
                }

                DJI_3508_position_1.angle_last = rotor_deg;
                DJI_3508_position_1.actuall_position = (rotor_deg + (float)DJI_3508_position_1.record_flag * 360.0f) / 19.0f; // 输出轴多圈角度 19.0f是3508的减速比
                flag_FIF0 = 0;//需要更改
                //外环速度环代码
                if (to_position_3508_1 == 0)
                {
                    //DJI_3508_speed_1.target_speed = 1000.0f;
                }
                else if (to_position_2006 == 1 && to_position_2006_0 == 1 &&
                     to_position_3508 == 1 && to_position_3508_0 == 1 &&
                     to_position_3508_1 == 1 && g_rc.ch[4] > 300 && g_rc.ch[4] < 600)//所有电机都到达起始位置 且为手动挡时
                {
                    //目标速度由拨杆确定
                }
                else
                {
                    if (fabsf(DJI_3508_position_1.target_position - DJI_3508_position_1.actuall_position) < 0.7f &&
                        fabsf(DJI_3508_speed_1.actuall_speed) < 7.0f)
                    {
                        DJI_3508_speed_1.target_speed = 0.0f;
                        DJI_3508_speed_1.error_accumulate = 0.0f;
                    }
                    else
                    {
                        DJI_3508_speed_1.target_speed = PID_SET_Position(&DJI_3508_position_1,DJI_3508_position_1.target_position,DJI_3508_position_1.actuall_position,7.5f,0.0f,80.0f,5000.0f,350.0f);//KP5.5
                    }
                }
                //内环速度环代码
                DJI_3508_speed_1.actuall_speed = DJI_3508_speed_1.actuall_speed_raw/19.0f;//此为转子速度
                DJI_3508_speed_1.Iner_output = PID_SET_Speed(&DJI_3508_speed_1,DJI_3508_speed_1.target_speed,DJI_3508_speed_1.actuall_speed,71.5f,0.35f,0.0f,7000.0f,8000.0f);
                cmd = (int16_t)DJI_3508_speed_1.Iner_output;
                Send_Data_to_Motor_CAN1[4] = (uint8_t)(cmd >> 8);//数组第几个得看ID是多少
                Send_Data_to_Motor_CAN1[5] = (uint8_t)(cmd & 0xFF);
                //CAN_Send_Data(&hcan2, 0x200, Send_Data_to_Motor_CAN2, 8);
                flag_3508_1 = 0;
            }

            if (flag_3508 == 1)
            {
                raw = DJI_3508_position.actuall_position_raw;              // 本地拷贝，避免被中断覆盖 这是未处理的电机的原始数据
                rotor_deg = (float)raw * 360.0f / 8192.0f;   // 转子角 0~360

                if (first_sample_3508 == 0)
                {
                    DJI_3508_position.angle_last = rotor_deg;
                    first_sample_3508 = 1;
                }//该行代码是防止第一次上电时 angle_l = 0 当rotor_deg角度大于180°时就会造成误判跨圈 因为我电机实际的上次角度并不是0°
                else
                {
                    if (DJI_3508_position.angle_last - rotor_deg > 180.0f)      DJI_3508_position.record_flag++;  // 正转跨圈
                    else if (rotor_deg - DJI_3508_position.angle_last > 180.0f) DJI_3508_position.record_flag--;  // 反转跨圈
                }

                DJI_3508_position.angle_last = rotor_deg;
                DJI_3508_position.actuall_position = (rotor_deg + (float)DJI_3508_position.record_flag * 360.0f) / 19.0f; // 输出轴多圈角度 19.0f是3508的减速比
                flag_FIF0 = 0;//需要更改
                //外环速度环代码
                if (to_position_3508 == 0)
                {
                    //DJI_3508_speed.target_speed = 1000.0f;
                }
                else if (to_position_3508 == 1)
                {
                    DJI_3508_speed.target_speed = PID_SET_Position(&DJI_3508_position,DJI_3508_position.target_position,DJI_3508_position.actuall_position,26.5f,0.0f,55.0f,5000.0f,110.0f);//22.5
                }
                //内环速度环代码
                DJI_3508_speed.actuall_speed = DJI_3508_speed.actuall_speed_raw/19.0f;//此为转子速度
                DJI_3508_speed.Iner_output = PID_SET_Speed(&DJI_3508_speed,DJI_3508_speed.target_speed,DJI_3508_speed.actuall_speed,85.0f,0.9f,0.0f,15000.0f,12000.0f);
                cmd = (int16_t)DJI_3508_speed.Iner_output;
                Send_Data_to_Motor_CAN2[0] = (uint8_t)(cmd >> 8);//数组第几个得看ID是多少
                Send_Data_to_Motor_CAN2[1] = (uint8_t)(cmd & 0xFF);
                //CAN_Send_Data(&hcan2, 0x200, Send_Data_to_Motor_CAN2, 8);
                flag_3508 = 0;
            }
            if (flag_3508_0 == 1)
            {
                raw = DJI_3508_position_0.actuall_position_raw;              // 本地拷贝，避免被中断覆盖 这是未处理的电机的原始数据
                rotor_deg = (float)raw * 360.0f / 8192.0f;   // 转子角 0~360

                if (first_sample_3508_0 == 0)
                {
                    DJI_3508_position_0.angle_last = rotor_deg;
                    first_sample_3508_0 = 1;
                }//该行代码是防止第一次上电时 angle_l = 0 当rotor_deg角度大于180°时就会造成误判跨圈 因为我电机实际的上次角度并不是0°
                else
                {
                    if (DJI_3508_position_0.angle_last - rotor_deg > 180.0f)      DJI_3508_position_0.record_flag++;  // 正转跨圈
                    else if (rotor_deg - DJI_3508_position_0.angle_last > 180.0f) DJI_3508_position_0.record_flag--;  // 反转跨圈
                }

                DJI_3508_position_0.angle_last = rotor_deg;
                DJI_3508_position_0.actuall_position = (rotor_deg + (float)DJI_3508_position_0.record_flag * 360.0f) / 19.0f; // 输出轴多圈角度 19.0f是3508的减速比
                flag_FIF0 = 0;
                if (to_position_3508_0 == 0)
                {
                    //DJI_3508_speed_0.target_speed = 1000.0f;
                }
                else if (to_position_3508_0 == 1)
                {
                    //外环速度环代码
                    DJI_3508_speed_0.target_speed = PID_SET_Position(&DJI_3508_position_0,DJI_3508_position_0.target_position,DJI_3508_position_0.actuall_position,26.5f,0.0f,55.0f,5000.0f,110.0f);
                }
                //内环速度环代码
                DJI_3508_speed_0.actuall_speed = DJI_3508_speed_0.actuall_speed_raw/19.0f;//此为转子速度
                DJI_3508_speed_0.Iner_output = PID_SET_Speed(&DJI_3508_speed_0,DJI_3508_speed_0.target_speed,DJI_3508_speed_0.actuall_speed,85.0f,0.9f,0.0f,15000.0f,12000.0f);//先暂时套用这套参数 后面细调
                cmd = (int16_t)DJI_3508_speed_0.Iner_output;
                Send_Data_to_Motor_CAN2[4] = (uint8_t)(cmd >> 8);//数组第几个得看ID是多少
                Send_Data_to_Motor_CAN2[5] = (uint8_t)(cmd & 0xFF);
                //CAN_Send_Data(&hcan2, 0x200, Send_Data_to_Motor_CAN2, 8);
                flag_3508_0 = 0;
            }
        }
        if (Motor_Stop == 0)
        {
            //电机还没有撞到限位 可以发送指令
            CAN_Send_Data(&hcan1, 0x200, Send_Data_to_Motor_CAN1, 8);
            CAN_Send_Data(&hcan2, 0x200, Send_Data_to_Motor_CAN2, 8);
        }
        else if (Motor_Stop == 1)
        {
            static uint8_t zero_data[8] = {0};
            CAN_Send_Data(&hcan1, 0x200, zero_data, 8);
            CAN_Send_Data(&hcan2, 0x200, zero_data, 8);
        }

        osDelay(1);//严格将计算频率控制在1ms 该任务的任务优先级最高
    }
}