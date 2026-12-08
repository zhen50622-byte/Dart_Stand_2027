/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.c
  * @brief          : Main program body
  ******************************************************************************
  * @attention
  *
  * Copyright (c) 2026 STMicroelectronics.
  * All rights reserved.
  *
  * This software is licensed under terms that can be found in the LICENSE file
  * in the root directory of this software component.
  * If no LICENSE file comes with this software, it is provided AS-IS.
  *
  ******************************************************************************
  */
/* USER CODE END Header */
/* Includes ------------------------------------------------------------------*/
#include "main.h"
#include "cmsis_os.h"
#include "can.h"
#include "dma.h"
#include "tim.h"
#include "usart.h"
#include "gpio.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include"DM_Motor.h"
#include "drv_can.h"
#include "vofa.h"
#include "RC_remoto_control.h"
#include "PID_calculate.h"
#include "define_files.h"
#include "RC.h"                 /* 天地飞 WBUS 解析（RC_USE_WBUS 切换） */
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */

/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/

/* USER CODE BEGIN PV */

//uint8_t flag_FIF0 = 0;//收到新帧后再处理角度,暂时设置一个变量

uint8_t Servo_Data_0[15] = {
  '#', '0', '0', '0', 'P', '1', '0', '0', '0', 'T', '0', '6', '5', '0', '!'
};
uint8_t Servo_Data_1[15] = {
  '#', '0', '0', '1', 'P', '1', '0', '0', '0', 'T', '0', '6', '5', '0', '!'
};
uint8_t Servo_Data_2[15] = {
  '#', '0', '0', '2', 'P', '1', '0', '0', '0', 'T', '0', '6', '5', '0', '!'
};
// uint8_t Servo_temple_1[11] = {
//   '#', '0', '0', '0', 'P', 'I', 'D', '0', '0', '1', '!'
// };
// uint8_t Servo_temple_2[11] = {
//   '#', '0', '0', '0', 'P', 'I', 'D', '0', '0', '2', '!'
// };
// uint8_t Change_Mode_CW[10] = {'#', '0', '0', '0', 'P', 'M', 'O', 'D', '1', '!'};
// uint8_t Change_Mode_CCW[10] = {'#', '0', '0', '0', 'P', 'M', 'O', 'D', '2', '!'};

/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
void MX_FREERTOS_Init(void);
/* USER CODE BEGIN PFP */

/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */

//重写串口空闲中断
void HAL_UARTEx_RxEventCallback(UART_HandleTypeDef *huart, uint16_t Size)
{
  if(huart==&huart1)
  {
#if RC_USE_WBUS
    /* ---- 天地飞 W.BUS：先存字节，再找帧解析 ---- */
    RC_Feed(RC_DmaBuf(), Size);
    (void)RC_Parse();
    HAL_UARTEx_ReceiveToIdle_DMA(&huart1, RC_DmaBuf(), RC_DmaSize());//持续接收数据




#else
    /* ---- 大疆 DBUS：一帧固定 18 字节 ---- */
    if (Size==18)//判断是否接收的是完整的数据据
    {
      RemoteDataProcess(RxData);
    }
    HAL_UARTEx_ReceiveToIdle_DMA(&huart1, (uint8_t*)RxData, 18);//持续接收数据
#endif
    __HAL_DMA_DISABLE_IT(&hdma_usart1_rx,DMA_IT_HT);//关掉半字节触发中断
  }
}

/* USER CODE END 0 */

/**
  * @brief  The application entry point.
  * @retval int
  */
int main(void)
{

  /* USER CODE BEGIN 1 */

  /* USER CODE END 1 */

  /* MCU Configuration--------------------------------------------------------*/

  /* Reset of all peripherals, Initializes the Flash interface and the Systick. */
  HAL_Init();

  /* USER CODE BEGIN Init */

  /* USER CODE END Init */

  /* Configure the system clock */
  SystemClock_Config();

  /* USER CODE BEGIN SysInit */

  /* USER CODE END SysInit */

  /* Initialize all configured peripherals */
  MX_GPIO_Init();
  MX_DMA_Init();
  MX_CAN1_Init();
  MX_CAN2_Init();
  MX_TIM5_Init();
  MX_USART1_UART_Init();
  MX_UART7_Init();
  MX_TIM4_Init();
  MX_USART6_UART_Init();
  /* USER CODE BEGIN 2 */

  //总线舵机初始操作




  // HAL_Delay(300);
  // //HAL_UART_Transmit_DMA(&huart6,Servo_Data_0,15);//ID0CW转1000pwm
  // HAL_Delay(1500);
  // HAL_UART_Transmit_DMA(&huart6,Servo_Data_1,15);//ID1CW转1000pwm
  // HAL_Delay(1500);
  // //HAL_UART_Transmit_DMA(&huart6,Servo_Data_2,15);//ID2CW转1000pwm
  // HAL_Delay(1500);
  // //HAL_Delay(50);
  // //HAL_UART_Transmit_DMA(&huart6,Servo_temple_2,11);//先改1ID
  // //HAL_Delay(1000);
  // //HAL_UART_Transmit_DMA(&huart6,Servo_Data_2,15);//CW转1000pwm
  // //HAL_Delay(1500);
  // // HAL_UART_Transmit_DMA(&huart6,Change_Mode_CCW,10);//切换逆时针
  // // HAL_Delay(500);//这里等待 在上一个舵机操作完后发送下一个舵机模式切换代码 可以省去等待时间
  // // HAL_UART_Transmit_DMA(&huart6,Servo_Data_0,15);//逆时针转PWM1000
  // // HAL_Delay(1500);
  // // HAL_UART_Transmit_DMA(&huart6,Change_Mode_CW,10);//切换CW
  // // HAL_Delay(500);
  // // HAL_UART_Transmit_DMA(&huart6,Servo_Data_0,15);//CW转1000pwm

  //注意这不是同一个舵机


  //CAN2初始化代码
  CAN_Init(&hcan1,User_CANCallback);//初始化CN1 准备使用机械臂的达妙电机
  CAN_Init(&hcan2,User_CANCallback);//初始化CN2 准备使用大风车和yaw轴电机

  //关于滤波器的配置 接收时 FIFO0和FIFO1 各自有三个邮箱 当头号邮箱未被读取时 后面的报文会按照顺序排到剩下的邮箱 防止报文丢失 可以人为将一个队列放重要的报文 一个放次要的报文
  //FIF0 / FIFO1还要拿出一个来接收STM32上面发来的数据 现在暂时预计有4个DJI电机平均分配给两个FIFO用

  CAN_Filter_Mask_Config(&hcan1,CAN_FILTER(1)|CAN_FIFO_0|CAN_STDID|CAN_DATA_TYPE,0x200,0x7F0);//配置滤波器 准备接收2006数据 大风车
  CAN_Filter_Mask_Config(&hcan1,CAN_FILTER(2)|CAN_FIFO_0|CAN_STDID|CAN_DATA_TYPE,0x041,0x7FF);//配置滤波器 接收达妙电机反馈(0x41) 调试用
  CAN_Filter_Mask_Config(&hcan2,CAN_FILTER(16)|CAN_FIFO_1|CAN_STDID|CAN_DATA_TYPE,0x200,0x7F0);//配置滤波器 收3508数据 同步带
  CAN_Filter_Mask_Config(&hcan2,CAN_FILTER(15)|CAN_FIFO_1|CAN_STDID|CAN_DATA_TYPE,0x010,0x7F0);//配置滤波器 收F103数据
  //遥控器初始化相关函数
#if RC_USE_WBUS
  RC_Init();
  HAL_UARTEx_ReceiveToIdle_DMA(&huart1, RC_DmaBuf(), RC_DmaSize());//开启遥控器数据接收的串口
#else
  HAL_UARTEx_ReceiveToIdle_DMA(&huart1, (uint8_t*)RxData, 18);//开启遥控器数据接收的串口
#endif
  __HAL_DMA_DISABLE_IT(&hdma_usart1_rx,DMA_IT_HT);//关掉有关DMA的接收一半数据就触发的中断

  //舵机初始化代码
  //还有待加入板机初始化代码
  HAL_TIM_PWM_Start(&htim4, TIM_CHANNEL_1);//扳机舵机初始化

  // HAL_TIM_PWM_Start(&htim5, TIM_CHANNEL_1);//大风车舵机1初始化
  // HAL_TIM_PWM_Start(&htim5, TIM_CHANNEL_2);//大风车舵机2初始化
  // HAL_TIM_PWM_Start(&htim5, TIM_CHANNEL_3);//大风车舵机3初始化
  //换成总线舵机之后 舵机上电自动初始化

  //初始化大风车舵机上电实际角度 具体角度看实际来调
  __HAL_TIM_SetCompare(&htim4, TIM_CHANNEL_1,780.0f);//初始未上膛
  __HAL_TIM_SetCompare(&htim5, TIM_CHANNEL_1,320.0f);//初始未上膛//200.0放飞镖 320夹紧
  __HAL_TIM_SetCompare(&htim5, TIM_CHANNEL_2,590.0f);//初始未上膛//750放飞镖 590夹紧
  __HAL_TIM_SetCompare(&htim5, TIM_CHANNEL_3,450.0f);//初始未上膛//200放飞镖 450夹紧

  //初始化4310电机,变成位置模式
  DM_Motor_Init(&hcan1,0x51,POSITION);
  DM_Motor_Setposition(&hcan1,0x51,POSITION,0.0f,3.0f);//先让达妙电机上电回到0点
  HAL_Delay(600);
  DM_Motor_Setposition(&hcan1,0x51,POSITION,-(PI/3.0f),3.0f);//然后让电机转到60°的位置
  HAL_Delay(500);

  //初始化大疆电机
  PID_Init_Speed(&DJI_2006_speed);
  PID_Init_Position(&DJI_2006_position);
  PID_Init_Speed(&DJI_3508_speed);//准备初始化两个3508电机 但是我只用一个结构体 算出来的out直接同时发送给两个3508
  PID_Init_Position(&DJI_3508_position);
  //后续yaw轴电机 3508 还需要用到结构体


  /* USER CODE END 2 */

  /* Init scheduler */
  osKernelInitialize();  /* Call init function for freertos objects (in cmsis_os2.c) */
  MX_FREERTOS_Init();

  /* Start scheduler */
  osKernelStart();

  /* We should never get here as control is now taken by the scheduler */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {

    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */
  }
  /* USER CODE END 3 */
}

/**
  * @brief System Clock Configuration
  * @retval None
  */
void SystemClock_Config(void)
{
  RCC_OscInitTypeDef RCC_OscInitStruct = {0};
  RCC_ClkInitTypeDef RCC_ClkInitStruct = {0};

  /** Configure the main internal regulator output voltage
  */
  __HAL_RCC_PWR_CLK_ENABLE();
  __HAL_PWR_VOLTAGESCALING_CONFIG(PWR_REGULATOR_VOLTAGE_SCALE1);

  /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSE;
  RCC_OscInitStruct.HSEState = RCC_HSE_ON;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSE;
  RCC_OscInitStruct.PLL.PLLM = 6;
  RCC_OscInitStruct.PLL.PLLN = 180;
  RCC_OscInitStruct.PLL.PLLP = RCC_PLLP_DIV2;
  RCC_OscInitStruct.PLL.PLLQ = 4;
  if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK)
  {
    Error_Handler();
  }

  /** Activate the Over-Drive mode
  */
  if (HAL_PWREx_EnableOverDrive() != HAL_OK)
  {
    Error_Handler();
  }

  /** Initializes the CPU, AHB and APB buses clocks
  */
  RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK|RCC_CLOCKTYPE_SYSCLK
                              |RCC_CLOCKTYPE_PCLK1|RCC_CLOCKTYPE_PCLK2;
  RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;
  RCC_ClkInitStruct.AHBCLKDivider = RCC_SYSCLK_DIV1;
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV4;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV2;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_5) != HAL_OK)
  {
    Error_Handler();
  }
}

/* USER CODE BEGIN 4 */

/* USER CODE END 4 */

/**
  * @brief  Period elapsed callback in non blocking mode
  * @note   This function is called  when TIM14 interrupt took place, inside
  * HAL_TIM_IRQHandler(). It makes a direct call to HAL_IncTick() to increment
  * a global variable "uwTick" used as application time base.
  * @param  htim : TIM handle
  * @retval None
  */
void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim)
{
  /* USER CODE BEGIN Callback 0 */

  /* USER CODE END Callback 0 */
  if (htim->Instance == TIM14)
  {
    HAL_IncTick();
  }
  /* USER CODE BEGIN Callback 1 */

  /* USER CODE END Callback 1 */
}

/**
  * @brief  This function is executed in case of error occurrence.
  * @retval None
  */
void Error_Handler(void)
{
  /* USER CODE BEGIN Error_Handler_Debug */
  /* User can add his own implementation to report the HAL error return state */
  __disable_irq();
  while (1)
  {
  }
  /* USER CODE END Error_Handler_Debug */
}
#ifdef USE_FULL_ASSERT
/**
  * @brief  Reports the name of the source file and the source line number
  *         where the assert_param error has occurred.
  * @param  file: pointer to the source file name
  * @param  line: assert_param error line source number
  * @retval None
  */
void assert_failed(uint8_t *file, uint32_t line)
{
  /* USER CODE BEGIN 6 */
  /* User can add his own implementation to report the file name and line number,
     ex: printf("Wrong parameters value: file %s on line %d\r\n", file, line) */
  /* USER CODE END 6 */
}
#endif /* USE_FULL_ASSERT */
