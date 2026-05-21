#include "Motor.h"
#include "main.h"

float VxTarget=0,VyTarget=0,VzTarget=0;//底盘运动期望速度
//-------------------------------------------------------
Motor_Data Lf_Motor_Data;
Motor_Data Lb_Motor_Data;
Motor_Data Rf_Motor_Data;
Motor_Data Rb_Motor_Data;
/*底盘3508电机接收参数结构体*/
//--------------------------------
float LFMotor_Target=0;
float LBMotor_Target=0;
float RFMotor_Target=0;
float RBMotor_Target=0;
//底盘3508电机期望转速度
//-------------------------------
int16_t LFMotor_Torque=0;
int16_t LBMotor_Torque=0;
int16_t RFMotor_Torque=0;
int16_t RBMotor_Torque=0;
//底盘3508电机电流值设￿??
//-------------------------------------
float kp=0.268,ki=0.0005, kd=0.015, kf=0;
float Out_TorqueLimit = 3500;
//底盘3508电机PID整定参数


void Motor_Control()
{
		All_MotorPID_TorqueChange();/* 更改电流值 */
	
		CAN1_0x200_Tx_Data[0] = LFMotor_Torque>>8;
		CAN1_0x200_Tx_Data[1] = LFMotor_Torque;
	
		CAN1_0x200_Tx_Data[2] = LBMotor_Torque>>8;
		CAN1_0x200_Tx_Data[3] = LBMotor_Torque;
	
		CAN1_0x200_Tx_Data[4] = RFMotor_Torque>>8;
		CAN1_0x200_Tx_Data[5] = RFMotor_Torque;
	
		CAN1_0x200_Tx_Data[6] = RBMotor_Torque>>8;
		CAN1_0x200_Tx_Data[7] = RBMotor_Torque;
	//将电流数据写到CAN发送数组当中
	
		CAN_Send_Data(&hcan1, 0x200, CAN1_0x200_Tx_Data, 8);//发送CAN报文
	
}
//设置目标转速
void Set_MotorTarget(int LFTarget,int LBTarget,int RFTarget,int RBTarget)
{
	LFMotor_Target = LFTarget;
	LBMotor_Target = LBTarget;
	RFMotor_Target = RFTarget;
	RBMotor_Target = RBTarget;
	Set_Target(LFMotor_Target,&PID_canshu_LFMotor);
	Set_Target(LBMotor_Target,&PID_canshu_LBMotor);
	Set_Target(RFMotor_Target,&PID_canshu_RFMotor);
	Set_Target(RBMotor_Target,&PID_canshu_RBMotor);
}
void All_MotorPID_Init()
{
	float kp=0.268,ki=2.5, kd=0.015,kf=0.12;
	PID_INIT(kp,ki,kd,kf,1000,1200,12000,5000,10000,10000,0,0.002,&PID_canshu_LFMotor);
	PID_INIT(kp,ki,kd,kf,1000,1200,12000,5000,10000,10000,0,0.002,&PID_canshu_LBMotor);
	PID_INIT(kp,ki,kd,kf,1000,1200,12000,5000,10000,10000,0,0.002,&PID_canshu_RFMotor);
	PID_INIT(kp,ki,kd,kf,1000,1200,12000,5000,10000,10000,0,0.002,&PID_canshu_RBMotor);
	
}
void All_MotorFilter_Init()//为所有电机设置一个滤波掩码
{
	CAN_Filter_Mask_Config(&hcan1,CAN_FILTER(13)|CAN_FIFO_1|CAN_STDID|CAN_DATA_TYPE,0x201,0x7ff);
	CAN_Filter_Mask_Config(&hcan1,CAN_FILTER(12)|CAN_FIFO_1|CAN_STDID|CAN_DATA_TYPE,0x202,0x7ff);
	CAN_Filter_Mask_Config(&hcan1,CAN_FILTER(11)|CAN_FIFO_1|CAN_STDID|CAN_DATA_TYPE,0x203,0x7ff);
	CAN_Filter_Mask_Config(&hcan1,CAN_FILTER(10)|CAN_FIFO_1|CAN_STDID|CAN_DATA_TYPE,0x204,0x7ff);
	
}
void All_SetMotorNowSpeed()
{
	Set_Now(Lf_Motor_Data.Omeag,&PID_canshu_LFMotor);//将当前电机数据结构体里的速度存放到PID计算结构体当中
	Set_Now(Lb_Motor_Data.Omeag,&PID_canshu_LBMotor);
	Set_Now(Rf_Motor_Data.Omeag,&PID_canshu_RFMotor);
	Set_Now(Rb_Motor_Data.Omeag,&PID_canshu_RBMotor);
}
//通过PID计算出电流的变化量
void All_MotorPID_TorqueChange()
{
	float lfmotorchange=0.0f;
	float lbmotorchange=0.0f;
	float rfmotorchange=0.0f;
	float rbmotorchange=0.0f;//首先将变化量初始化为0
	
	PID_Computing(&PID_canshu_LFMotor);
	PID_Computing(&PID_canshu_LBMotor);
	PID_Computing(&PID_canshu_RFMotor);
	PID_Computing(&PID_canshu_RBMotor);//通过PID结构体计算出结果，结果保存在结构体里
	
	lfmotorchange=Get_Out(PID_canshu_LFMotor);
	lbmotorchange=Get_Out(PID_canshu_LBMotor);
	rfmotorchange=Get_Out(PID_canshu_RFMotor);
	rbmotorchange=Get_Out(PID_canshu_RBMotor);//通过Get_Out函数来获得计算的结果
	
	LFMotor_Torque+=lfmotorchange;//将变化值加到当前值上去
	LBMotor_Torque+=lbmotorchange;
	RFMotor_Torque+=rfmotorchange;
	RBMotor_Torque+=rbmotorchange;
	All_TorqueLimit();//对电流进行限幅
	
}
//对输出的电流值进行限幅
//参数一：保留PID的参数的结构体 参数二：选择要限幅的电机的ID号
void Torque_Limit(PID_CANSHU p,int x)
{
	if(p.Target>0)
	{
		switch(x)
		{
			case 1:
				if(LFMotor_Torque>Out_TorqueLimit)
					LFMotor_Torque=Out_TorqueLimit;
				break;
				
				case 2:
				if(LBMotor_Torque>Out_TorqueLimit)
					LBMotor_Torque=Out_TorqueLimit;
				break;
				
				case 3:
				if(RFMotor_Torque>Out_TorqueLimit)
					RFMotor_Torque=Out_TorqueLimit;
				break;
				
				case 4:
				if(RBMotor_Torque>Out_TorqueLimit)
					RBMotor_Torque=Out_TorqueLimit;
				break;
		}
	}
	else
	{
		switch(x)
		{
			case 1:
				if(LFMotor_Torque<-Out_TorqueLimit)
					LFMotor_Torque=-Out_TorqueLimit;
				break;
				
				case 2:
				if(LBMotor_Torque<-Out_TorqueLimit)
					LBMotor_Torque=-Out_TorqueLimit;
				break;
				
				case 3:
				if(RFMotor_Torque<-Out_TorqueLimit)
					RFMotor_Torque=-Out_TorqueLimit;
				break;
				
				case 4:
				if(RBMotor_Torque<-Out_TorqueLimit)
					RBMotor_Torque=-Out_TorqueLimit;
				break;
		}
	}   
}
//对所有电机的电流输入进行限幅
//只是将Torque_Limit集合起来

void All_TorqueLimit()
{
	Torque_Limit(PID_canshu_LFMotor,1);
	Torque_Limit(PID_canshu_LBMotor,2);
	Torque_Limit(PID_canshu_RFMotor,3);
	Torque_Limit(PID_canshu_RBMotor,4);
}

void CAN_Motor_Call_Back(Struct_CAN_Rx_Buffer *Rx_Buffer)//can报文回调函数
{
    uint8_t *Rx_Data = Rx_Buffer->Data;
    switch (Rx_Buffer->Header.StdId)//首先判断电机的ID号
    {
			
    case (0x201):
    {
        Lf_Motor_Data.Rx_Encoder = (Rx_Data[0] << 8) | Rx_Data[1];//存入编码器�??
        Lf_Motor_Data.Omeag = (Rx_Data[2] << 8) | Rx_Data[3];//存入转速
        Lf_Motor_Data.Torque = (Rx_Data[4] << 8) | Rx_Data[5];//存入电流值
				Lf_Motor_Data.Rx_Temperature = Rx_Data[6];//存入温度值
			
    } 
    break;
		 case (0x202):
    {
				Lb_Motor_Data.Rx_Encoder = (Rx_Data[0] << 8) | Rx_Data[1];
        Lb_Motor_Data.Omeag = (Rx_Data[2] << 8) | Rx_Data[3];
        Lb_Motor_Data.Torque = (Rx_Data[4] << 8) | Rx_Data[5];
				Lb_Motor_Data.Rx_Temperature = Rx_Data[6];
        
    }
    break;
		 case (0x203):
    {
        Rf_Motor_Data.Rx_Encoder = (Rx_Data[0] << 8) | Rx_Data[1];
        Rf_Motor_Data.Omeag = (Rx_Data[2] << 8) | Rx_Data[3];
        Rf_Motor_Data.Torque = (Rx_Data[4] << 8) | Rx_Data[5];
				Rf_Motor_Data.Rx_Temperature = Rx_Data[6];
    }
    break;
		 case (0x204):
    {
        Rb_Motor_Data.Rx_Encoder = (Rx_Data[0] << 8) | Rx_Data[1];
        Rb_Motor_Data.Omeag = (Rx_Data[2] << 8) | Rx_Data[3];
        Rb_Motor_Data.Torque = (Rx_Data[4] << 8) | Rx_Data[5];
				Rb_Motor_Data.Rx_Temperature = Rx_Data[6];
    }
    break;
    }
		All_SetMotorNowSpeed();//将接收到的电机�?�度设置到PID计算的结构体当中
		
}

//全向轮底盘解算
//参数1：X轴期望速度 	参数2：Y轴期望速度 		参数3：Z轴期望速度
//具体参数根据车的类型不同更改
//固定参数：cosa夹角余弦值， Lenth车身半径  reduction_ratio减速比
void getValues(float Vx ,float Vy, float Vz)
{
	float circleLenth = 2*pi*Lenth;
	RFMotor_Target = (float)((+Vx*cosa-Vy*cosa+Vz*Lenth)/circleLenth*reduction_ratio*60.0f);
	LFMotor_Target = (float)((+Vx*cosa+Vy*cosa+Vz*Lenth)/circleLenth*reduction_ratio*60.0f);
	LBMotor_Target = (float)((-Vx*cosa+Vy*cosa+Vz*Lenth)/circleLenth*reduction_ratio*60.0f);
	RBMotor_Target = (float)((-Vx*cosa-Vy*cosa+Vz*Lenth)/circleLenth*reduction_ratio*60.0f);
	Set_MotorTarget(LFMotor_Target,LBMotor_Target,RFMotor_Target,RBMotor_Target);
}
