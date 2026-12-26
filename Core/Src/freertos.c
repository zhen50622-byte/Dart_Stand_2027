/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * File Name          : freertos.c
  * Description        : Code for freertos applications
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
#include "FreeRTOS.h"
#include "task.h"
#include "main.h"
#include "cmsis_os.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */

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
/* USER CODE BEGIN Variables */

/* USER CODE END Variables */
/* Definitions for defaultTask */
osThreadId_t defaultTaskHandle;
const osThreadAttr_t defaultTask_attributes = {
  .name = "defaultTask",
  .stack_size = 128 * 4,
  .priority = (osPriority_t) osPriorityNormal,
};
/* Definitions for Task_4310 */
osThreadId_t Task_4310Handle;
const osThreadAttr_t Task_4310_attributes = {
  .name = "Task_4310",
  .stack_size = 128 * 4,
  .priority = (osPriority_t) osPriorityNormal,
};
/* Definitions for Task_PID_calcul */
osThreadId_t Task_PID_calculHandle;
const osThreadAttr_t Task_PID_calcul_attributes = {
  .name = "Task_PID_calcul",
  .stack_size = 128 * 4,
  .priority = (osPriority_t) osPriorityNormal2,
};
/* Definitions for Task_Timing_bel */
osThreadId_t Task_Timing_belHandle;
const osThreadAttr_t Task_Timing_bel_attributes = {
  .name = "Task_Timing_bel",
  .stack_size = 128 * 4,
  .priority = (osPriority_t) osPriorityNormal,
};
/* Definitions for Micro_Switch */
osThreadId_t Micro_SwitchHandle;
const osThreadAttr_t Micro_Switch_attributes = {
  .name = "Micro_Switch",
  .stack_size = 128 * 4,
  .priority = (osPriority_t) osPriorityNormal1,
};

/* Private function prototypes -----------------------------------------------*/
/* USER CODE BEGIN FunctionPrototypes */

/* USER CODE END FunctionPrototypes */

void StartDefaultTask(void *argument);
void Task_4310_start(void *argument);
void Task_PID_calculate_task(void *argument);
void Task_Timing_belt_start(void *argument);
void Micro_Switch_begin(void *argument);

void MX_FREERTOS_Init(void); /* (MISRA C 2004 rule 8.1) */

/**
  * @brief  FreeRTOS initialization
  * @param  None
  * @retval None
  */
void MX_FREERTOS_Init(void) {
  /* USER CODE BEGIN Init */

  /* USER CODE END Init */

  /* USER CODE BEGIN RTOS_MUTEX */
  /* add mutexes, ... */
  /* USER CODE END RTOS_MUTEX */

  /* USER CODE BEGIN RTOS_SEMAPHORES */
  /* add semaphores, ... */
  /* USER CODE END RTOS_SEMAPHORES */

  /* USER CODE BEGIN RTOS_TIMERS */
  /* start timers, add new ones, ... */
  /* USER CODE END RTOS_TIMERS */

  /* USER CODE BEGIN RTOS_QUEUES */
  /* add queues, ... */
  /* USER CODE END RTOS_QUEUES */

  /* Create the thread(s) */
  /* creation of defaultTask */
  defaultTaskHandle = osThreadNew(StartDefaultTask, NULL, &defaultTask_attributes);

  /* creation of Task_4310 */
  Task_4310Handle = osThreadNew(Task_4310_start, NULL, &Task_4310_attributes);

  /* creation of Task_PID_calcul */
  Task_PID_calculHandle = osThreadNew(Task_PID_calculate_task, NULL, &Task_PID_calcul_attributes);

  /* creation of Task_Timing_bel */
  Task_Timing_belHandle = osThreadNew(Task_Timing_belt_start, NULL, &Task_Timing_bel_attributes);

  /* creation of Micro_Switch */
  Micro_SwitchHandle = osThreadNew(Micro_Switch_begin, NULL, &Micro_Switch_attributes);

  /* USER CODE BEGIN RTOS_THREADS */
  /* add threads, ... */
  /* USER CODE END RTOS_THREADS */

  /* USER CODE BEGIN RTOS_EVENTS */
  /* add events, ... */
  /* USER CODE END RTOS_EVENTS */

}

/* USER CODE BEGIN Header_StartDefaultTask */
/**
  * @brief  Function implementing the defaultTask thread.
  * @param  argument: Not used
  * @retval None
  */
/* USER CODE END Header_StartDefaultTask */
void StartDefaultTask(void *argument)
{
  /* USER CODE BEGIN StartDefaultTask */
  /* Infinite loop */
  for(;;)
  {
    osDelay(1);
  }
  /* USER CODE END StartDefaultTask */
}

/* USER CODE BEGIN Header_Task_4310_start */
/**
* @brief Function implementing the Task_4310 thread.
* @param argument: Not used
* @retval None
*/
/* USER CODE END Header_Task_4310_start */
__weak void Task_4310_start(void *argument)
{
  /* USER CODE BEGIN Task_4310_start */
  /* Infinite loop */
  for(;;)
  {
    osDelay(1);
  }
  /* USER CODE END Task_4310_start */
}

/* USER CODE BEGIN Header_Task_PID_calculate_task */
/**
* @brief Function implementing the Task_PID_calcul thread.
* @param argument: Not used
* @retval None
*/
/* USER CODE END Header_Task_PID_calculate_task */
__weak void Task_PID_calculate_task(void *argument)
{
  /* USER CODE BEGIN Task_PID_calculate_task */
  /* Infinite loop */
  for(;;)
  {
    osDelay(1);
  }
  /* USER CODE END Task_PID_calculate_task */
}

/* USER CODE BEGIN Header_Task_Timing_belt_start */
/**
* @brief Function implementing the Task_Timing_bel thread.
* @param argument: Not used
* @retval None
*/
/* USER CODE END Header_Task_Timing_belt_start */
__weak void Task_Timing_belt_start(void *argument)
{
  /* USER CODE BEGIN Task_Timing_belt_start */
  /* Infinite loop */
  for(;;)
  {
    osDelay(1);
  }
  /* USER CODE END Task_Timing_belt_start */
}

/* USER CODE BEGIN Header_Micro_Switch_begin */
/**
* @brief Function implementing the Micro_Switch thread.
* @param argument: Not used
* @retval None
*/
/* USER CODE END Header_Micro_Switch_begin */
__weak void Micro_Switch_begin(void *argument)
{
  /* USER CODE BEGIN Micro_Switch_begin */
  /* Infinite loop */
  for(;;)
  {
    osDelay(1);
  }
  /* USER CODE END Micro_Switch_begin */
}

/* Private application code --------------------------------------------------*/
/* USER CODE BEGIN Application */

/* USER CODE END Application */

