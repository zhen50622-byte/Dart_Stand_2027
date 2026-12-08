/**
 * @file drv_can.c
 * @author yssickjgd (1345578933@qq.com)
 * @brief 仿照SCUT-Robotlab改写的CAN通信初始化与配置流程
 * @version 0.1
 * @date 2022-08-02
 *
 * @copyright USTC-RoboWalker (c) 2022
 *
 */

/* Includes ------------------------------------------------------------------*/

#include "drv_can.h"
#include "PID_calculate.h"
#include "darts.h"
/* Private macros ------------------------------------------------------------*/

/* Private types -------------------------------------------------------------*/

/* Private variables ---------------------------------------------------------*/

/* ---- 达妙电机反馈（0x41）：只保留错误码 ---- */
volatile uint8_t DM_ERR = 0;   // 错误码 = D[0] 高 4 位（按手册）

Struct_CAN_Manage_Object CAN1_Manage_Object = {0};
Struct_CAN_Manage_Object CAN2_Manage_Object = {0};

// CAN通信发送缓冲区
uint8_t CAN1_0x1ff_Tx_Data[8];
uint8_t CAN1_0x200_Tx_Data[8];
uint8_t CAN1_0x2ff_Tx_Data[8];

uint8_t CAN2_0x1ff_Tx_Data[8];
uint8_t CAN2_0x200_Tx_Data[8];
uint8_t CAN2_0x2ff_Tx_Data[8];

uint8_t CAN1_0x220_Tx_Data[8];

extern volatile float DM_4310_position;
/* flag_FIF0 已由 Windmil_2006.h 声明（volatile），此处不要重复声明，否则类型限定符冲突 */
/* Private function declarations ---------------------------------------------*/

/* function prototypes -------------------------------------------------------*/

/**
 * @brief 初始化CAN总线
 *
 * @param hcan CAN编号
 * @param Callback_Function 处理回调函数
 */
void CAN_Init(CAN_HandleTypeDef *hcan, CAN_Call_Back Callback_Function)
{
    HAL_CAN_Start(hcan);
    __HAL_CAN_ENABLE_IT(hcan, CAN_IT_RX_FIFO0_MSG_PENDING);
    __HAL_CAN_ENABLE_IT(hcan, CAN_IT_RX_FIFO1_MSG_PENDING);

    if (hcan->Instance == CAN1)
    {
        CAN1_Manage_Object.CAN_Handler = hcan;
        CAN1_Manage_Object.Callback_Function = Callback_Function;
    }
    else if (hcan->Instance == CAN2)
    {
        CAN2_Manage_Object.CAN_Handler = hcan;
        CAN2_Manage_Object.Callback_Function = Callback_Function;
    }
}

/**
 * @brief 配置CAN的滤波器
 *
 * @param hcan CAN编号
 * @param Object_Para 编号[3:] | FIFOx[2:2] | ID类型[1:1] | 帧类型[0:0]
 * @param ID ID
 * @param Mask_ID 屏蔽位(0x7ff, 0x1fffffff)
 */
void CAN_Filter_Mask_Config(CAN_HandleTypeDef *hcan, uint8_t Object_Para, uint32_t ID, uint32_t Mask_ID)
{
    CAN_FilterTypeDef can_filter_init_structure;

    // 看第0位ID, 判断是数据帧还是遥控帧
    // 遥控帧暂不处理
    if (Object_Para & 0x01)
    {
        return;
    }

    // 看第1位ID, 判断是标准帧还是扩展帧
    // 扩展帧暂不处理
    if ((Object_Para & 0x02) >> 1)
    {
        return;
    }

    // 标准帧

    // ID配置, 标准帧的ID是11bit, 按规定放在高16bit中的[15:5]位
    // 掩码后ID的高16bit
    can_filter_init_structure.FilterIdHigh = (ID & 0x7FF) << 5;//过滤器ID
    // 掩码后ID的低16bit
    can_filter_init_structure.FilterIdLow = 0x0000;
    // 掩码后屏蔽位的高16bit
    can_filter_init_structure.FilterMaskIdHigh = (Mask_ID & 0x7FF) << 5;//掩码ID
    // 掩码后屏蔽位的低16bit
    can_filter_init_structure.FilterMaskIdLow = 0x0000;

    // 滤波器配置
    // 滤波器序号, 0-27, 共28个滤波器, can1是0~13, can2是14~27
    can_filter_init_structure.FilterBank = (Object_Para >> 3) & 0x1F;
    // 滤波器模式, 设置ID掩码模式
    can_filter_init_structure.FilterMode = CAN_FILTERMODE_IDMASK;
    // 32位滤波
    can_filter_init_structure.FilterScale = CAN_FILTERSCALE_32BIT;
    // 使能滤波器
    can_filter_init_structure.FilterActivation = ENABLE;

    // 从机模式配置
    // 从机模式选择开始单元, 一般均分14个单元给CAN1和CAN2
    can_filter_init_structure.SlaveStartFilterBank = 14;

    // 滤波器绑定FIFOx, 只能绑定一个
    can_filter_init_structure.FilterFIFOAssignment = (Object_Para >> 2) & 0x01;

    HAL_CAN_ConfigFilter(hcan, &can_filter_init_structure);
}

/**
 * @brief 发送数据帧
 *
 * @param hcan CAN编号
 * @param ID ID
 * @param Data 被发送的数据指针
 * @param Length 长度
 * @return uint8_t 执行状态
 */
uint8_t CAN_Send_Data(CAN_HandleTypeDef *hcan, uint16_t ID, uint8_t *Data, uint16_t Length)
{
    CAN_TxHeaderTypeDef tx_header;
    uint32_t used_mailbox;

    //检测传参是否正确
    assert_param(hcan != NULL);

    tx_header.StdId = ID;
    tx_header.ExtId = 0;
    tx_header.IDE = 0;//标准帧为0，拓展帧为1
    tx_header.RTR = 0;//数据帧RTR必须为0，遥控帧为1，可用于仲裁
    tx_header.DLC = Length;//数据长度

    return (HAL_CAN_AddTxMessage(hcan, &tx_header, Data, &used_mailbox));
}

/**
 * @brief CAN的TIM定时器中断发送回调函数
 *
 */
void TIM_CAN_PeriodElapsedCallback()
{
    static int mod10 = 0;

    mod10++;

    // CAN1电机
    CAN_Send_Data(&hcan1, 0x1ff, CAN1_0x1ff_Tx_Data, 8);
    CAN_Send_Data(&hcan1, 0x200, CAN1_0x200_Tx_Data, 8);
    CAN_Send_Data(&hcan1, 0x2ff, CAN1_0x2ff_Tx_Data, 8);

    // CAN2电机
    CAN_Send_Data(&hcan2, 0x1ff, CAN2_0x1ff_Tx_Data, 8);
    CAN_Send_Data(&hcan2, 0x200, CAN2_0x200_Tx_Data, 8);
    CAN_Send_Data(&hcan2, 0x2ff, CAN2_0x2ff_Tx_Data, 8);

    if (mod10 == 10 - 1)
    {
        mod10 = 0;
        //CAN1超级电容
        CAN_Send_Data(&hcan1, 0x220, CAN1_0x220_Tx_Data, 8);
    }
}

/**
 * @brief HAL库CAN接收FIFO0中断
 *
 * @param hcan CAN编号
 */
void HAL_CAN_RxFifo0MsgPendingCallback(CAN_HandleTypeDef *hcan)//关于不同电机接收数据的方法还待优化
{
    CAN_RxHeaderTypeDef header;//定义
    uint8_t Receive_data[8];
    if (hcan->Instance != CAN1)
        return;//确保是CAN1,关于如何让数据在CAN2上，将STM32接到A板CAN2就可以了，关于接收电机数据可以配置FIFO接收电机数据，但是要注意掩配置，否者全部数据都进进FIFO0

    while (HAL_CAN_GetRxMessage(hcan, CAN_RX_FIFO0, &header,Receive_data) == HAL_OK)//while 一直读取邮箱数据 然后立马更新标志位让3个电机的PID可以同时计算 防止一直进中断
    {
        /* 只处理标准数据帧8字节 */
        if (header.IDE != CAN_ID_STD)   continue;//如果不是我想要的数据立马跳过本次循环
        if (header.RTR != CAN_RTR_DATA) continue;
        if (header.DLC != 8)            continue;

        /* ---- 达妙电机反馈帧（0x41）：只取错误码 ---- */
        if (header.StdId == 0x41)
        {
            DM_ERR = (uint8_t)((Receive_data[0] >> 4) & 0x0F);   // 手册：ERR 在 D[0] 高 4 位
            continue;
        }

        switch (header.StdId)//其余为DJI电机反馈
        {
        case 0x201 :
            {
                //此为板机电机的数据处理
                DJI_2006_speed_0.actuall_speed_raw = (float)((int16_t)(Receive_data[2] << 8 | Receive_data[3]));
                DJI_2006_position_0.actuall_position_raw = (uint16_t)((Receive_data[0]<<8) | Receive_data[1]);//只保存原始角度
                flag_FIF0 = 1;
                flag_2006_0 = 1;
                break;
            }

        case 0x202 :
            {
                //这里ID得看2006的实际ID
                DJI_2006_speed.actuall_speed_raw = (float)((int16_t)(Receive_data[2] << 8 | Receive_data[3]));
                DJI_2006_position.actuall_position_raw = (uint16_t)((Receive_data[0]<<8) | Receive_data[1]);//只保存原始角度
                flag_FIF0 = 1;
                flag_2006 = 1;
                break;
            }
        case 0x203 :
            {
                //此为板机电机的数据处理
                DJI_3508_speed_1.actuall_speed_raw = (float)((int16_t)(Receive_data[2] << 8 | Receive_data[3]));
                DJI_3508_position_1.actuall_position_raw = (uint16_t)((Receive_data[0]<<8) | Receive_data[1]);//只保存原始角度
                flag_FIF0 = 1;
                flag_3508_1 = 1;
                break;
            }
        // case 0x201:
        //     {
        //         //这里的得看两个3508的实际ID 这是同步带第一个3508
        //         DJI_3508_speed.actuall_speed_raw = (float)((int16_t)(Receive_data[2] << 8 | Receive_data[3]));
        //         DJI_3508_position.actuall_position_raw = (uint16_t)((Receive_data[0]<<8) | Receive_data[1]);//只保存原始角度
        //         flag_FIF0 = 1;
        //         flag_3508 = 1;
        //         break;
        //     }
        // case 0x203 :
        //     {
        //         //这里的得看两个3508的实际ID 这是同步带第二个3508
        //         DJI_3508_speed_0.actuall_speed_raw = (float)((int16_t)(Receive_data[2] << 8 | Receive_data[3]));
        //         DJI_3508_position_0.actuall_position_raw = (uint16_t)((Receive_data[0]<<8) | Receive_data[1]);//只保存原始角度
        //         flag_FIF0 = 1;
        //         flag_3508_0 = 1;//第二个3508电机标志位
        //         break;
        //     }
        default:
            // do nothing
            break;
        }
    }
}

/**
 * @brief HAL库CAN接收FIFO1中断
 *
 * @param hcan CAN编号
 */
void HAL_CAN_RxFifo1MsgPendingCallback(CAN_HandleTypeDef *hcan)
{
     CAN_RxHeaderTypeDef header;//定义
    uint8_t Receive_data[8];
    if (hcan->Instance != CAN2)
        return;//确保是CAN2,关于如何让数据在CAN2上，将STM32接到A板CAN2就可以了，关于接收电机数据可以配置FIFO接收电机数据，但是要注意掩配置，否者全部数据都进进FIFO0

    while (HAL_CAN_GetRxMessage(hcan, CAN_RX_FIFO1, &header,Receive_data) == HAL_OK)//while 一直读取邮箱数据 然后立马更新标志位让3个电机的PID可以同时计算 防止一直进中断
    {
        /* 只处理标准数据帧8字节 */
        if (header.IDE != CAN_ID_STD)   continue;//如果不是我想要的数据立马跳过本次循环
        if (header.RTR != CAN_RTR_DATA) continue;
        if (header.DLC != 8)            continue;

        switch (header.StdId)//此为达妙电机的反馈数据
        {
        case 0x11:
            D1_Data_Force.bytes[0] = Receive_data[0];
            D1_Data_Force.bytes[1] = Receive_data[1];
            D1_Data_Force.bytes[2] = Receive_data[2];
            D1_Data_Force.bytes[3] = Receive_data[3];

            D1_Data_Yaw.bytes[0] = Receive_data[4];
            D1_Data_Yaw.bytes[1] = Receive_data[5];
            D1_Data_Yaw.bytes[2] = Receive_data[6];
            D1_Data_Yaw.bytes[3] = Receive_data[7];

            Dart_ID_state = 0x11;

            break;
        case 0x12:
            D2_Data_Force.bytes[0] = Receive_data[0];
            D2_Data_Force.bytes[1] = Receive_data[1];
            D2_Data_Force.bytes[2] = Receive_data[2];
            D2_Data_Force.bytes[3] = Receive_data[3];

            D2_Data_Yaw.bytes[0] = Receive_data[4];
            D2_Data_Yaw.bytes[1] = Receive_data[5];
            D2_Data_Yaw.bytes[2] = Receive_data[6];
            D2_Data_Yaw.bytes[3] = Receive_data[7];

            Dart_ID_state = 0x12;

            break;
        case 0x13:
            D3_Data_Force.bytes[0] = Receive_data[0];
            D3_Data_Force.bytes[1] = Receive_data[1];
            D3_Data_Force.bytes[2] = Receive_data[2];
            D3_Data_Force.bytes[3] = Receive_data[3];

            D3_Data_Yaw.bytes[0] = Receive_data[4];
            D3_Data_Yaw.bytes[1] = Receive_data[5];
            D3_Data_Yaw.bytes[2] = Receive_data[6];
            D3_Data_Yaw.bytes[3] = Receive_data[7];

            Dart_ID_state = 0x13;

            break;
        case 0x14:
            D4_Data_Force.bytes[0] = Receive_data[0];
            D4_Data_Force.bytes[1] = Receive_data[1];
            D4_Data_Force.bytes[2] = Receive_data[2];
            D4_Data_Force.bytes[3] = Receive_data[3];

            D4_Data_Yaw.bytes[0] = Receive_data[4];
            D4_Data_Yaw.bytes[1] = Receive_data[5];
            D4_Data_Yaw.bytes[2] = Receive_data[6];
            D4_Data_Yaw.bytes[3] = Receive_data[7];

            Dart_ID_state = 0x14;

            break;

        case 0x201:
            {
                //这里的得看两个3508的实际ID 这是同步带第一个3508
                DJI_3508_speed.actuall_speed_raw = (float)((int16_t)(Receive_data[2] << 8 | Receive_data[3]));
                DJI_3508_position.actuall_position_raw = (uint16_t)((Receive_data[0]<<8) | Receive_data[1]);//只保存原始角度
                flag_FIF0 = 1;
                flag_3508 = 1;
                break;
            }
        case 0x203 :
            {
                //这里的得看两个3508的实际ID 这是同步带第二个3508
                DJI_3508_speed_0.actuall_speed_raw = (float)((int16_t)(Receive_data[2] << 8 | Receive_data[3]));
                DJI_3508_position_0.actuall_position_raw = (uint16_t)((Receive_data[0]<<8) | Receive_data[1]);//只保存原始角度
                flag_FIF0 = 1;
                flag_3508_0 = 1;//第二个3508电机标志位
                break;
            }
            //STM32F103C8T6的代码后面补上
        default:
            // do nothing
            break;
        }
    }
}
void User_CANCallback(Struct_CAN_Rx_Buffer *ReceiveBuffer)//can中断接收回调函数
{
    //do nothing
}
//CAN回调原理图 CAN1 CAN2分别有各自的FIFO0 FIFO1 总计4个FIFO 9个邮箱
//CAN1_RX0_IRQHandler ─┐
//CAN1_RX1_IRQHandler ─┴→ HAL_CAN_IRQHandler(&hcan1) ─┐
//                                                     ├→ 同一个 FIFO0 回调(hcan)
//CAN2_RX0_IRQHandler ─┐                               ├→ 同一个 FIFO1 回调(hcan)
//CAN2_RX1_IRQHandler ─┴→ HAL_CAN_IRQHandler(&hcan2) ─┘
/************************ COPYRIGHT(C) USTC-ROBOWALKER **************************/
