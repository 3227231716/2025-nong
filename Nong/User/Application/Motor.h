#ifndef __MOTOR_H
#define __MOTOR_H

#include "main.h"
#include "drv_can.h"
#include "PID.h"

#define pi 3.14159265357            
#define vals pi/180.0               
#define cosa 	cos(45.0*vals)      	//轮组角度
#define Lenth  0.159f                 //车身半径（单位m）
#define reduction_ratio 36.0        //减速比
	typedef struct ss
{
	int16_t Rx_Encoder;
	int16_t Omeag;
	int16_t Torque;
	int16_t Rx_Temperature;
	int16_t Pre_Rx_Encoder;
	float real_angle;
	float old_angle;
	float out_angle;
	float out_real_angle;
	int totalrounds;
	float total_angles;
}Motor_Data;
extern float VxTarget,VyTarget,VzTarget;
extern Motor_Data Lf_Motor_Data;
extern Motor_Data Lb_Motor_Data;
extern Motor_Data Rf_Motor_Data;
extern Motor_Data Rb_Motor_Data;
extern int16_t LFMotor_Torque;
extern int16_t LBMotor_Torque;
extern int16_t RFMotor_Torque;
extern int16_t RBMotor_Torque;
extern float LFMotor_Target;
extern float LBMotor_Target;
extern float RFMotor_Target;
extern float RBMotor_Target;



void Motor_Control(void);
void Set_MotorTarget(int LFTarget,int LBTarget,int RFTarget,int RBTarget);
void All_MotorPID_Init(void);
void All_MotorFilter_Init(void);
void All_SetMotorNowSpeed(void);
void All_MotorPID_TorqueChange(void);
void Torque_Limit(PID_CANSHU p,int x);
void All_TorqueLimit(void);
void CAN_Motor_Call_Back(Struct_CAN_Rx_Buffer *Rx_Buffer);
void getValues(float Vx ,float Vy, float Vz);
#endif
