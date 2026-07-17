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
#include "bsp_adapter_port_temp_dept.h"
#include "i2c_port.h"
#include "temp_dept_handler.h"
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
/* Definitions for uart_notify */
osThreadId_t uart_notifyHandle;
const osThreadAttr_t uart_notify_attributes = {
  .name = "uart_notify",
  .stack_size = 128 * 4,
  .priority = (osPriority_t) osPriorityLow,
};
/* Definitions for uart_parse_thea */
osThreadId_t uart_parse_theaHandle;
const osThreadAttr_t uart_parse_thea_attributes = {
  .name = "uart_parse_thea",
  .stack_size = 128 * 4,
  .priority = (osPriority_t) osPriorityLow,
};
/* Definitions for temp_dept_threa */
osThreadId_t temp_dept_threaHandle;
const osThreadAttr_t temp_dept_threa_attributes = {
  .name = "temp_dept_threa",
  .stack_size = 128 * 4,
  .priority = (osPriority_t) osPriorityLow,
};

/* Private function prototypes -----------------------------------------------*/
/* USER CODE BEGIN FunctionPrototypes */
// 创建队列
temp_dept_status_t os_queue_create_myown(uint32_t item_num, uint32_t item_size, void **queue_handle)
{
    *queue_handle = osMessageQueueNew(item_num, item_size, NULL);
#ifdef MS5837_DEBUG_MODE
    printf("queue_handle addr=%p", *queue_handle);
#endif
    if(NULL == *queue_handle)
    {
        return TEMP_DEPT_HANDLER_PARAMENTERS;
    } else {
        return TEMP_DEPT_HANDLER_OK;
    }
}
// 写队列
temp_dept_status_t os_queue_put_myown(void *queue_handle, void *item, uint32_t timeout)
{
    if (osOK == osMessageQueuePut (queue_handle, item, NULL, timeout))
    {
        return TEMP_DEPT_HANDLER_OK;
    }
    else
    {
        return TEMP_DEPT_HANDLER_RESERVED;
    }
}
// 读队列
temp_dept_status_t os_queue_get_myown(void *queue_handle, void *msg, uint32_t timeout)
{
    if (osOK == osMessageQueueGet (queue_handle, msg, NULL, timeout))
    {
        return TEMP_DEPT_HANDLER_OK;
    }
    else
    {
        return TEMP_DEPT_HANDLER_RESERVED;
    }
}

/* USER CODE END FunctionPrototypes */

void StartDefaultTask(void *argument);
void uart_notify_theard(void *argument);
void uart_parse_theard(void *argument);
void temp_depth_thread(void *argument);

void MX_FREERTOS_Init(void); /* (MISRA C 2004 rule 8.1) */

/**
  * @brief  FreeRTOS initialization
  * @param  None
  * @retval None
  */
void MX_FREERTOS_Init(void) {
  /* USER CODE BEGIN Init */
  //I2C函数挂载到实例
  ms5837_iic_interface_t *p_iic_interface =
      bsp_temp_dept_get_iic_interface();

  if (NULL == p_iic_interface)
  {
    Error_Handler();
  }
  //I2C互斥量
  p_iic_interface->p_iic_mutex_handle = osMutexNew(NULL);
  if (NULL == p_iic_interface->p_iic_mutex_handle)
  {
    Error_Handler();
  }

  core_i2c_register_mutex(
      CORE_I2C_BUS_1,
      p_iic_interface->p_iic_mutex_handle);

  static   ms5837_timebase_driver_t  timebase_driver_interface =
  {
      .pf_get_tick_count = HAL_GetTick
#ifdef OS
      , .pf_rtos_yield = vTaskDelay
#endif
  };

  // RTOS提供的接口
  static temp_dept_handler_os_interface_t os_interface =  
  {
      .pf_os_delay_ms         = vTaskDelay,
      .pf_os_queue_create     = os_queue_create_myown,
      .pf_os_queue_put        = os_queue_put_myown,
      .pf_os_queue_get        = os_queue_get_myown
  };


  static temp_dept_handler_all_input_arg_t input_arg = 
  {
      .p_iic_driver_interface       = NULL,
      .p_timebase_driver_interface  = &timebase_driver_interface,
      .p_os_interface               = &os_interface
  };

  input_arg.p_iic_driver_interface = p_iic_interface;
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

  /* creation of uart_notify */
  uart_notifyHandle = osThreadNew(uart_notify_theard, NULL, &uart_notify_attributes);

  /* creation of uart_parse_thea */
  uart_parse_theaHandle = osThreadNew(uart_parse_theard, NULL, &uart_parse_thea_attributes);

  /* creation of temp_dept_threa */
  temp_dept_threaHandle = osThreadNew(temp_depth_thread, (void *)&input_arg, &temp_dept_threa_attributes);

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

/* USER CODE BEGIN Header_uart_notify_theard */
/**
* @brief Function implementing the uart_notify thread.
* @param argument: Not used
* @retval None
*/
/* USER CODE END Header_uart_notify_theard */
__weak void uart_notify_theard(void *argument)
{
  /* USER CODE BEGIN uart_notify_theard */
  /* Infinite loop */
  for(;;)
  {
    osDelay(1);
  }
  /* USER CODE END uart_notify_theard */
}

/* USER CODE BEGIN Header_uart_parse_theard */
/**
* @brief Function implementing the uart_parse_thea thread.
* @param argument: Not used
* @retval None
*/
/* USER CODE END Header_uart_parse_theard */
__weak void uart_parse_theard(void *argument)
{
  /* USER CODE BEGIN uart_parse_theard */
  /* Infinite loop */
  for(;;)
  {
    osDelay(1);
  }
  /* USER CODE END uart_parse_theard */
}

/* USER CODE BEGIN Header_temp_depth_thread */
/**
* @brief Function implementing the temp_dept_threa thread.
* @param argument: Not used
* @retval None
*/
/* USER CODE END Header_temp_depth_thread */
__weak void temp_depth_thread(void *argument)
{
  /* USER CODE BEGIN temp_depth_thread */
  /* Infinite loop */
  for(;;)
  {
    osDelay(1);
  }
  /* USER CODE END temp_depth_thread */
}

/* Private application code --------------------------------------------------*/
/* USER CODE BEGIN Application */

/* USER CODE END Application */

