/* USER CODE BEGIN Header */
/**
 ******************************************************************************
 * File Name          : freertos.c
 * Description        : Code for freertos applications
 ******************************************************************************
 * @attention
 *
 * Copyright (c) 2024 STMicroelectronics.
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
#include "Motor.h"
#include "PID.h"
#include "usart.h"
#include "STP32L.h"
#include "gpio.h"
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
u16 receive_cnt; // 计算成功接收数据帧次数
u8 confidence, dis;
u16 distance, noise, reftof;
u32 peak, intg;
LidarPointTypedef Pack_Data[12];
LidarPointTypedef Pack_sum; /* 输出结果储存 */

uint16_t receive_cnt6;
uint8_t confidence6;
uint16_t distance6, noise6, reftof6;
uint32_t peak6, intg6;
LidarPointTypedef Pack6_Data[12];
LidarPointTypedef Pack6_sum; /* 输出结果储存 */

uint16_t receive_cnt5;
uint8_t confidence5;
uint16_t distance5, noise5, reftof5;
uint32_t peak5, intg5;
LidarPointTypedef Pack5_Data[12];
LidarPointTypedef Pack5_sum; /* 输出结果储存 */

float IMU_Z, IMU_init_data;
float speed_X = 4.2;											// 垄间行驶速度
float speed_Y = -3.3;
float distance_3, distance_2, distance_1; // 右，前，左激光距离
uint8_t wall_distance = 240;							// 判断垄结束距离(原240)
uint8_t forward_Delaytime = 75;					// 进垄走固定时间(原100)
uint8_t forward_Delaytime_2 = 125;
uint16_t Stop_Delay = 500;

float ex_yaw;					// 期望角度
float ac_yaw;					// 实际角度
float Vx_crt, Vy_crt; // 期望姿态调整

uint8_t road_time = 0;		 // 垄数
int road_num = 0;					 // 走垄标志位
float dir = 1;						 // 进垄方向
int flag_road = 0;				 // 走垄状态位
int start_time = 0;				 // 启动标志位
uint8_t tree_color_g;			 // 绿树颜色信号接收
uint8_t tree_color_r;			 // 红树
uint8_t last_tree_color_g; // 绿树颜色信号上一输入值
uint8_t last_tree_color_r; // 红树颜色信号上一输入值
uint8_t tree_color;				 // 树颜色
uint8_t GREEN_TREE = 2;		 // 绿色
uint8_t RED_TREE = 3;			 // 红色
uint8_t TREE_NUM = 0;			 // 已喷树数量
uint8_t LEFT_Wall;				 // 左侧光电标志位
uint8_t RIGHT_Wall;				 // 右侧光电标志位
uint8_t Chassis_Move;

static void Correctdata_process(void);

/* USER CODE END Variables */
osThreadId ChassisTaskHandle;
osThreadId myTask02Handle;
osThreadId waterHandle;

/* Private function prototypes -----------------------------------------------*/
/* USER CODE BEGIN FunctionPrototypes */

/* USER CODE END FunctionPrototypes */

void Chassis_task(void const * argument);
void StartTask02(void const * argument);
void StartTask03(void const * argument);

void MX_FREERTOS_Init(void); /* (MISRA C 2004 rule 8.1) */

/* GetIdleTaskMemory prototype (linked to static allocation support) */
void vApplicationGetIdleTaskMemory( StaticTask_t **ppxIdleTaskTCBBuffer, StackType_t **ppxIdleTaskStackBuffer, uint32_t *pulIdleTaskStackSize );

/* USER CODE BEGIN GET_IDLE_TASK_MEMORY */
static StaticTask_t xIdleTaskTCBBuffer;
static StackType_t xIdleStack[configMINIMAL_STACK_SIZE];

void vApplicationGetIdleTaskMemory(StaticTask_t **ppxIdleTaskTCBBuffer, StackType_t **ppxIdleTaskStackBuffer, uint32_t *pulIdleTaskStackSize)
{
	*ppxIdleTaskTCBBuffer = &xIdleTaskTCBBuffer;
	*ppxIdleTaskStackBuffer = &xIdleStack[0];
	*pulIdleTaskStackSize = configMINIMAL_STACK_SIZE;
	/* place for user code */
}
/* USER CODE END GET_IDLE_TASK_MEMORY */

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
  /* definition and creation of ChassisTask */
  osThreadDef(ChassisTask, Chassis_task, osPriorityNormal, 0, 1024);
  ChassisTaskHandle = osThreadCreate(osThread(ChassisTask), NULL);

  /* definition and creation of myTask02 */
  osThreadDef(myTask02, StartTask02, osPriorityNormal, 0, 512);
  myTask02Handle = osThreadCreate(osThread(myTask02), NULL);

  /* definition and creation of water */
  osThreadDef(water, StartTask03, osPriorityNormal, 0, 128);
  waterHandle = osThreadCreate(osThread(water), NULL);

  /* USER CODE BEGIN RTOS_THREADS */
	/* add threads, ... */

  /* USER CODE END RTOS_THREADS */

}

/* USER CODE BEGIN Header_Chassis_task */
/**
 * @brief  Function implementing the ChassisTask thread.
 * @param  argument: Not used
 * @retval None
 */
/* USER CODE END Header_Chassis_task */
void Chassis_task(void const * argument)
{
  /* USER CODE BEGIN Chassis_task */

	osDelay(500);
	/* Infinite loop */
	for (;;)
	{
		if (start_time == 0)
		{
			osDelay(2500);
			start_time = 1;
		}

		Motor_Control(); // 底盘各电机控制

		Correctdata_process(); // 纠正位置数据获取

		if (start_time == 1)
		{
			// 开始
			if (road_num == 0 && flag_road == 1)
			{
				getValues(Vx_crt, 4.5, ac_yaw);
				flag_road = 5;										//
			}
			
			
			if (flag_road <= 1)
			{
				switch (Chassis_Move)
				{
				case 1:
					getValues(Vx_crt, speed_Y, ac_yaw);
					break;
				case 2:
					getValues(speed_X * dir, Vy_crt, ac_yaw);
					break;
				case 3:
					getValues(Vx_crt, speed_Y, ac_yaw);
					break;		
				}
			}
			if(flag_road == 2)
			{
				getValues(0,0,ac_yaw);
			}
			// 返回
			if(road_time == 6 || flag_road == 3)
			{
				getValues(Vx_crt, -3.3, ac_yaw);
			}
			if (road_time > 6)
			{	
				getValues(0,0,0);
			}
		}
		
		else if (start_time == 2)
		{
			getValues(Vx_crt,0,ac_yaw);
		}
		
		else
		{
			getValues(0, 0, 0);
		}
		osDelay(1);
	}
  /* USER CODE END Chassis_task */
}

/* USER CODE BEGIN Header_StartTask02 */
/**
 * @brief Function implementing the myTask02 thread.
 * @param argument: Not used
 * @retval None
 */
/* USER CODE END Header_StartTask02 */
void StartTask02(void const * argument)
{
  /* USER CODE BEGIN StartTask02 */
	/* Infinite loop */
	for (;;)
	{
		// road_num = 0 		//静止

		LEFT_Wall = HAL_GPIO_ReadPin(GPIOE, GPIO_PIN_6);
		RIGHT_Wall = HAL_GPIO_ReadPin(GPIOE, GPIO_PIN_12);

		if ( (start_time == 1 && road_num == 0) && flag_road == 0)
		{
			flag_road = 1;
		}
		
//走到底
		if(flag_road == 5 && distance_2 < 240)
		{
			road_num++;
			flag_road  = 2;
			osDelay(Stop_Delay);
			flag_road = 1;
			Chassis_Move = 2;
		}
		
		if (flag_road == 1)
		{
			if (Chassis_Move == 1 && ( RIGHT_Wall == 1)	&& distance_3 > 500)
			{
				osDelay(forward_Delaytime_2);
				flag_road = 2;
				osDelay(Stop_Delay);
				flag_road = 1;
				Chassis_Move = 2;
				road_num++;
			}

			if (Chassis_Move == 2 && ( RIGHT_Wall == 0) && distance_3 < wall_distance)
			{
				start_time = 2;
				osDelay(Stop_Delay);
				start_time = 1;
				Chassis_Move = 3;
				road_num++;
				dir = -dir; // 转换进垄方向
				flag_road = 0;
				road_time++;
			}
		}

		if (Chassis_Move == 3  && (distance_3 < wall_distance && distance_1 < wall_distance) )
		{
			Chassis_Move = 1;
		}

		if (flag_road == 0)
		{
			if (Chassis_Move == 1 && (LEFT_Wall == 1 ) && distance_1 > 500)
			{
				osDelay(forward_Delaytime_2);
				flag_road = 2;
				osDelay(Stop_Delay);
				flag_road = 0;
				Chassis_Move = 2;
				road_num++;
			}

			if ( Chassis_Move == 2 && (LEFT_Wall == 0 ) && distance_1 < wall_distance)
			{
				start_time = 2;
				osDelay(Stop_Delay);
				start_time  = 1;
				Chassis_Move = 3;
				road_num++;
				dir = -dir; // 转换进垄方向
				flag_road = 1;
				road_time++;
			}
		}		
		//返回
		if (road_time == 6 && flag_road <= 1)
			{
				flag_road = 3;
				osDelay(1000);
				road_time++;
				start_time = 3;
			}

		osDelay(1);
	}
  /* USER CODE END StartTask02 */
}

/* USER CODE BEGIN Header_StartTask03 */
/**
 * @brief Function implementing the water thread.
 * @param argument: Not used
 * @retval None
 */
/* USER CODE END Header_StartTask03 */
void StartTask03(void const * argument)
{
  /* USER CODE BEGIN StartTask03 */
	/* Infinite loop */
	for (;;)
	{
		/*if(distance_2 <= 100 && distance_2 > 5)
		{
			HAL_GPIO_WritePin(GPIOE, GPIO_PIN_4, GPIO_PIN_SET); // 开启下水泵
			//HAL_GPIO_WritePin(GPIOE, GPIO_PIN_5, GPIO_PIN_SET); // 开启上水泵
		}
		else
		{
			HAL_GPIO_WritePin(GPIOE, GPIO_PIN_4, GPIO_PIN_RESET); // 关闭下水泵
		//	HAL_GPIO_WritePin(GPIOE, GPIO_PIN_5, GPIO_PIN_RESET); // 关闭上水泵
		}*/

		last_tree_color_g = tree_color_g;
		last_tree_color_r = tree_color_r;
		tree_color_g = HAL_GPIO_ReadPin(GPIOF, GPIO_PIN_0);
		tree_color_r = HAL_GPIO_ReadPin(GPIOF, GPIO_PIN_1);

		if (start_time == 1)
		{
			// 未检测到状态判断
			if (tree_color_g == tree_color_r)
			{
				tree_color = 0;
			}
			if (tree_color_g != tree_color_r)
			{
				tree_color = 1;
			}
			// 树颜色判断
			if (tree_color == 1)
			{
				// 绿树
				if (last_tree_color_g != tree_color_g)
				{
					tree_color = GREEN_TREE;
				}
				// 红树
				if (last_tree_color_r != tree_color_r)
				{
					tree_color = RED_TREE;
				}
			}
		}
	if(road_time >= 1 && road_time <= 6)
	{
		if (tree_color == GREEN_TREE)
		{
			HAL_GPIO_WritePin(GPIOE, GPIO_PIN_4, GPIO_PIN_SET); // 开启下水泵
			osDelay(50);
			HAL_GPIO_WritePin(GPIOE, GPIO_PIN_4, GPIO_PIN_RESET); // 关闭下水泵
			osDelay(700);
			tree_color = 0;
		}
		if (tree_color == RED_TREE)
		{
			HAL_GPIO_WritePin(GPIOE, GPIO_PIN_4, GPIO_PIN_SET); // 开启下水泵
			HAL_GPIO_WritePin(GPIOE, GPIO_PIN_5, GPIO_PIN_SET); // 开启上水泵
			osDelay(50);
			HAL_GPIO_WritePin(GPIOE, GPIO_PIN_4, GPIO_PIN_RESET); // 关闭下水泵
			HAL_GPIO_WritePin(GPIOE, GPIO_PIN_5, GPIO_PIN_RESET); // 关闭上水泵
			osDelay(700);
			tree_color = 0;
		}
	}
		osDelay(1);
	}
  /* USER CODE END StartTask03 */
}

/* Private application code --------------------------------------------------*/
/* USER CODE BEGIN Application */

/*底盘姿态、位置纠正数据处理函数*/
static void Correctdata_process()
{
	ex_yaw = IMU_init_data;
	ac_yaw = IMU_Z - ex_yaw; // 陀螺仪数据获取

	if (ac_yaw > 180)
	{
		ac_yaw = -(ac_yaw - 180);
	}

	float ForwardSpeed_limit = 0.9f;
	float Crt_SpeedLimit = 0.9f;

	// z轴纠正
	// 死区
	if (ac_yaw < 2 && ac_yaw > -2)
	{
		ac_yaw = 0;
	}
	// 对速度进行限幅
	if (ac_yaw > 5.0f)
	{
		ac_yaw = 5.0f;
	}
	if (ac_yaw < -5.0f)
	{
		ac_yaw = -5.0f;
	}
	// 前进左右距离纠正
	if (flag_road <= 1)
	{
		if (flag_road == 1)
		{
			if ((distance_1 < 65 || distance_1 > 90))
			{
				Vx_crt = (75.0f - distance_1) / 50.0f;
			}
			else 
			{
				Vx_crt = 0;
			}
		}
		
		if (flag_road == 0)
		{
			if (distance_3 < 65 || distance_3 > 90)
			{
				Vx_crt = (distance_3 - 75.0f) / 50.0f;
			}
			else
			{
				Vx_crt = 0;
			}
		}
	}
	// 前进左右距离纠正

	if(flag_road  == 5)
	{
		if (distance_1 > 90 || distance_1 < 60)
		{
			Vx_crt = (80.0f - distance_1) / 50.0f;
		}
		if ( (distance_1 > 60 && distance_1 < 90) || distance_1 > 200)
		{
			Vx_crt = 0;
		}
	}
	// 对速度进行限幅
	if (Vx_crt > Crt_SpeedLimit)
	{
		Vx_crt = Crt_SpeedLimit;
	}
	if (Vx_crt < -Crt_SpeedLimit)
	{
		Vx_crt = -Crt_SpeedLimit;
	}
	// 前后距离纠正
	if ((distance_2 > 100 && distance_2 < 300) || distance_2 < 65)
	{
		Vy_crt = (distance_2 - 75.0f) / 50.0f;
	}
	// 对速度限幅
	if (Vy_crt > ForwardSpeed_limit)
	{
		Vy_crt = ForwardSpeed_limit;
	}
	if (Vy_crt < -ForwardSpeed_limit)
	{
		Vy_crt = -ForwardSpeed_limit;
	}

	if ((distance_2 < 90 && distance_2 > 60) || distance_2 >= 300)
	{
		Vy_crt = 0;
	}
}
/* USER CODE END Application */

