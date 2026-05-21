#ifndef   	__STP32L_H
#define 	 	__STP32L_H

#include "main.h"
#include "usart.h"
#include "cmsis_os.h"
#include "stm32f4xx_hal.h"
#include "stm32f4xx_hal_conf.h"


extern float distance_3,distance_2,distance_1;	//实际数据

typedef struct {
	int16_t distance;  						/* 距离数据：测量目标距离单使 mm */
	uint16_t noise;	 							/* 环境噪声：当前测量环境下的外部环境噪声，越大说明噪声越大 */
	uint32_t peak;								/* 接收强度信息：测量目标反射回的光强度 */
	uint8_t confidence;						/* 置信度：由环境噪声和接收强度信息融合后的测量点的可信庿 */
	uint32_t intg;     						/* 积分次数：当前传感器测量的积分次敿 */
	int16_t reftof;   						/* 温度表征值：测量芯片内部温度变化表征值，只是丿个温度变化量无法与真实温度对庿 */
}LidarPointTypedef;

extern uint8_t Uart2_Receive_buf[1];          //串口2接收中断数据存放的缓冲区
extern uint8_t Uart6_Receive_buf[1];          //串口6接收中断数据存放的缓冲区
extern uint8_t Uart8_Receive_buf[1];          //串口8接收中断数据存放的缓冲区

//extern uint16_t point1;
extern LidarPointTypedef Pack_Data[12];/* 左雷达接收的数据储存在这个变量之中 */
 
extern uint16_t receive_cnt;
extern uint8_t confidence;
extern uint16_t distance,noise,reftof;
extern uint32_t peak,intg;

extern LidarPointTypedef Pack6_Data[12];/* 右雷达接收的数据储存在这个变量之中 */

extern uint16_t receive_cnt6;
extern uint8_t confidence6;
extern uint16_t distance6,noise6,reftof6;
extern uint32_t peak6,intg6;

extern LidarPointTypedef Pack5_Data[12];/* 前雷达接收的数据储存在这个变量之中 */

extern uint16_t receive_cnt5;
extern uint8_t confidence5;
extern uint16_t distance5,noise5,reftof5;
extern uint32_t peak5,intg5;


extern uint8_t value_IMU;            					// 串口7陀螺仪数据接收暂存


void data_process(void);
void data6_process(void);
void data5_process(void);
#endif
