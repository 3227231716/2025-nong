#include "STP32L.h"

extern LidarPointTypedef Pack_sum;     /* 输出结果储存 */   
extern LidarPointTypedef Pack6_sum;     /* 输出结果储存 */
extern LidarPointTypedef Pack5_sum;     /* 输出结果储存 */



void data_process(void)/*数据处理函数，完成一帧之后可进行数据处理*/
{
		/* 计算距离 */

		u8 i;
		static u16 count = 0;
		for(i=0;i<12;i++)									/* 12个点取平均 */
		{
				if(Pack_Data[i].distance != 0 )  	/* 去除0的点 */
				{
						count++;
						Pack_sum.distance += Pack_Data[i].distance;
						Pack_sum.noise += Pack_Data[i].noise;
						Pack_sum.peak += Pack_Data[i].peak;
						Pack_sum.confidence += Pack_Data[i].confidence;
						Pack_sum.intg += Pack_Data[i].intg;
						Pack_sum.reftof += Pack_Data[i].reftof;
				}
		}
		if(count !=0)
		{

					distance = Pack_sum.distance/count;
					noise = Pack_sum.noise/count;
					peak = Pack_sum.peak/count;
					confidence = Pack_sum.confidence/count;
					intg = Pack_sum.intg/count;
					reftof = Pack_sum.reftof/count;
					Pack_sum.distance = 0;
					Pack_sum.noise = 0;
					Pack_sum.peak = 0;
					Pack_sum.confidence = 0;
					Pack_sum.intg = 0;
					Pack_sum.reftof = 0;
		}
}

void data6_process(void)/*数据处理函数，完成一帧之后可进行数据处理*/
{
		/* 计算距离 */

		u8 i;
		static u16 count = 0;
		for(i=0;i<12;i++)									/* 12个点取平均 */
		{
				if(Pack6_Data[i].distance != 0)  /* 去除0的点 */
				{
						count++;
						Pack6_sum.distance += Pack6_Data[i].distance;
						Pack6_sum.noise += Pack6_Data[i].noise;
						Pack6_sum.peak += Pack6_Data[i].peak;
						Pack6_sum.confidence += Pack6_Data[i].confidence;
						Pack6_sum.intg += Pack6_Data[i].intg;
						Pack6_sum.reftof += Pack6_Data[i].reftof;
				}
		}
		if(count !=0)
		{

					distance6 = Pack6_sum.distance/count;
					noise6 = Pack6_sum.noise/count;
					peak6 = Pack6_sum.peak/count;
					confidence6 = Pack6_sum.confidence/count;
					intg6 = Pack6_sum.intg/count;
					reftof6 = Pack6_sum.reftof/count;
					Pack6_sum.distance = 0;
					Pack6_sum.noise = 0;
					Pack6_sum.peak = 0;
					Pack6_sum.confidence = 0;
					Pack6_sum.intg = 0;
					Pack6_sum.reftof = 0;
					count = 0;
		}
}

void data5_process(void)/*数据处理函数，完成一帧之后可进行数据处理*/
{
		/* 计算距离 */

		u8 i;
		static u16 count = 0;

		for(i=0;i<12;i++)									/* 12个点取平均 */
		{
				if(Pack5_Data[i].distance != 0)  /* 去除0的点 */
				{
						count++;
						Pack5_sum.distance += Pack5_Data[i].distance;
						Pack5_sum.noise += Pack5_Data[i].noise;
						Pack5_sum.peak += Pack5_Data[i].peak;
						Pack5_sum.confidence += Pack5_Data[i].confidence;
						Pack5_sum.intg += Pack5_Data[i].intg;
						Pack5_sum.reftof += Pack5_Data[i].reftof;
				}
		}
		if(count !=0)
		{

					distance5 = Pack5_sum.distance/count;
					noise5 = Pack5_sum.noise/count;
					peak5 = Pack5_sum.peak/count;
					confidence5 = Pack5_sum.confidence/count;
					intg5 = Pack5_sum.intg/count;
					reftof5 = Pack5_sum.reftof/count;
					Pack5_sum.distance = 0;
					Pack5_sum.noise = 0;
					Pack5_sum.peak = 0;
					Pack5_sum.confidence = 0;
					Pack5_sum.intg = 0;
					Pack5_sum.reftof = 0;
					count = 0;
		}
}

static uint8_t state = 0;			//状态位	
static uint8_t crc = 0;				//校验�??
static uint8_t cnt = 0;				//用于�??�??12个点的计�??
static uint8_t PACK_FLAG = 0;  //命令标志�??
static uint8_t data_len  = 0;  //数据长度
static uint32_t timestamp = 0; //时间�??
static uint8_t state_flag = 1; //转入数据接收标志�??
uint8_t temp_data_1;

static uint8_t state6 = 0;			//状态位
static uint8_t crc6 = 0;				//校验�??
static uint8_t cnt6 = 0;				//用于�??�??12个点的计�??
static uint8_t PACK6_FLAG = 0;  //命令标志�??
static uint8_t data6_len  = 0;  //数据长度
static uint32_t timestamp6 = 0; //时间�??
static uint8_t state6_flag = 1; //转入数据接收标志�??
uint8_t temp_data6;

static uint8_t state5 = 0;			//状态位
static uint8_t crc5 = 0;				//校验位
static uint8_t cnt5 = 0;				//用于�??�??12个点的计�??
static uint8_t PACK5_FLAG = 0;  //命令标志位
static uint8_t data5_len  = 0;  //数据长度
static uint32_t timestamp5 = 0; //时间�??
static uint8_t state5_flag = 1; //转入数据接收标志位
uint8_t temp_data;



char flag = 0;    										// 判断接收状态
char now_IMU_flag = 0;        							// 陀螺仪当前输入值
char last_IMU_flag = 0;    								// 陀螺仪上一个输入值
uint8_t getBuffer[22];        							// 陀螺仪数据接收暂存
float IMU_DATA;        									// 陀螺仪数据储存
uint8_t IMU_DATAL;    									// 陀螺仪数据低八位
uint8_t IMU_DATAH;    									// 陀螺仪数据高八位
extern float IMU_Z ;									//
extern float IMU_init_data  ;        					/* 陀螺仪初始角度*/
volatile char first_flag = 0;                        	/* 判断第一次录入陀螺仪角度 */
uint8_t countOfGetBuffer = 0;    // 


void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart)
{
if (huart->Instance == USART6) //接收回调函数
{
				HAL_UART_IRQHandler(&huart6);
        temp_data6=Uart6_Receive_buf[0];
        if(state6< 4) 																					 /* 起始符验�?? �??4个数据均�??0xAA */
        {                                          
            if(temp_data6 == HEADER) 
            {					
            state6 ++;
            }
            else 
            {
            state6 = 0;
            }
        }
        else if(state6<10&&state6>3)
        {
            switch(state6)
            {
                case 4:   
                    if(temp_data6 == device_address)              /* 设备地址验证 */
                    {							
                                    state6 ++;
                                    crc6 = crc6 + temp_data6;									
                                    break;        
                    } 
                    else state6 = 0,crc6 = 0;
                case 5:   
                    if(temp_data6 == PACK_GET_DISTANCE)					 /* 获取测量数据命令 */
                    {  
                                    PACK6_FLAG = PACK_GET_DISTANCE;
                                    state6 ++;	
                                    crc6 = crc6 + temp_data6;	
                                    break;									
                    }		 

                    else if(temp_data6 == PACK_RESET_SYSTEM) 		 /* 复位命令 */
                    {
                                    PACK6_FLAG = PACK_RESET_SYSTEM;
                                    state6 ++; 
                                    crc6 = crc6 + temp_data6;	
                                    break;	
                    }
                    else if(temp_data6 == PACK_STOP)							 /* 停止测量数据传输命令 */
                    { 
                                    PACK6_FLAG = PACK_STOP;
                                    state6 ++; 
                                    crc6 = crc6 + temp_data6;	
                                    break;
                    }
                    else if(temp_data6 == PACK_ACK)							 /* 应答码命�?? */
                    {  
                                    PACK6_FLAG = PACK_ACK;
                                    state6 ++;
                                    crc6 = crc6 + temp_data6;	
                                    break;
                    }			 				 
                    else if(temp_data6 == PACK_VERSION)					 /* 获取传感器信息命令 */
                    { 
                                    PACK6_FLAG = PACK_VERSION,
                                    state6 ++,
                                    crc6 = crc6 + temp_data6;	   	     
                                    break;
                    }
                    else state6 = 0,crc6 = 0;
                case 6: if(temp_data6 == chunk_offset)          /* 偏移地址 */
                                {  
                                    state6 ++;
                                    crc6 = crc6 + temp_data6;
                                    break; 	  
                                }	
                                else state6 = 0,crc6 = 0;
                case 7: if(temp_data6 == chunk_offset)
                                {  
                                    state6 ++;
                                    crc6 = crc6 + temp_data6;
                                    break;
                                }
                                else state6 = 0,crc6 = 0;
                case 8: 
                        data6_len = (u16)temp_data6;								 /* 数据长度低八位 */
                        state6 ++; 
                        crc6 = crc6 + temp_data6;
                        break;																			 
                case 9: 
                        data6_len = data6_len + ((u16)temp_data6<<8); 			 /* 数据长度高八位 */
                        state6 ++;
                        crc6 = crc6 + temp_data6;
                        break; 
                default: break;
            }
        }
  else if(state6 == 10 ) state6_flag = 0;                    /*由switch跳出来时state�??10，但temp_data仍为距离长度高八位数据，�??跳过�??次中�??*/
  if(PACK6_FLAG == PACK_GET_DISTANCE&&state6_flag == 0)      /* 获取�??帧数据并校验 */
    {
        if(state6>9)
        {
                if(state6<190)
                {
                        static uint8_t state_num;
                        state_num = (state6-10)%15;
                        switch(state_num)
                        {
                                case 0: 
                                    Pack6_Data[cnt6].distance = (uint16_t)temp_data6 ;				 /* 距离数据低八�?? */
                                    crc6 = crc6 + temp_data6;
                                    state6++;
                                    break;        
                                case 1: 
                                    Pack6_Data[cnt6].distance = ((u16)temp_data6<<8) + Pack6_Data[cnt6].distance;	 /* 距离数据 */
                                    crc6 = crc6 + temp_data6;
                                    state6++;
                                    break; 
                                case 2:
                                    Pack6_Data[cnt6].noise = (u16)temp_data6;				 /* 环境噪音低八�?? */
                                    crc6 = crc6 + temp_data6;
                                    state6++;
                                    break; 
                                case 3:
                                    Pack6_Data[cnt6].noise = ((u16)temp_data6<<8) + Pack6_Data[cnt6].noise;				 /* 环境噪音 */
                                    crc6 = crc6 + temp_data6;
                                    state6++;
                                    break; 
                                case 4:
                                    Pack6_Data[cnt6].peak = (u32)temp_data6;				 										 /* 接受强度信息低八�?? */
                                    crc6 = crc6 + temp_data6;
                                    state6++;
                                    break; 
                                case 5:
                                    Pack6_Data[cnt6].peak = ((u32)temp_data6<<8) + Pack6_Data[cnt6].peak;
                                    crc6 = crc6 + temp_data6;
                                    state6++;
                                    break; 
                                case 6:
                                    Pack6_Data[cnt6].peak = ((u32)temp_data6<<16) + Pack6_Data[cnt6].peak;	
                                    crc6 = crc6 + temp_data6;
                                    state6++;
                                    break; 
                                case 7:
                                    Pack6_Data[cnt6].peak = ((u32)temp_data6<<24) + Pack6_Data[cnt6].peak;				    /* 接受强度信息 */
                                    crc6 = crc6 + temp_data6;
                                    state6++;
                                    break; 
                                case 8:
                                    Pack6_Data[cnt6].confidence = temp_data6;				 /* 置信�?? */
                                    crc6 = crc6 + temp_data6;
                                    state6++;
                                    break; 
                                case 9:
                                    Pack6_Data[cnt6].intg = (u32)temp_data6;															/* 积分次数低八�?? */
                                    crc6 = crc6 + temp_data6;
                                    state6++;
                                    break; 
                                case 10:
                                    Pack6_Data[cnt6].intg = ((u32)temp_data6<<8) + Pack6_Data[cnt6].intg;
                                    crc6 = crc6 + temp_data6;
                                    state6++;
                                    break; 
                                case 11:
                                    Pack6_Data[cnt6].intg = ((u32)temp_data6<<16) + Pack6_Data[cnt6].intg;
                                    crc6 = crc6 + temp_data6;
                                    state6++;
                                    break; 
                                case 12:
                                    Pack6_Data[cnt6].intg = ((u32)temp_data6<<24) + Pack6_Data[cnt6].intg;				  	 /* 积分次数 */
                                    crc6 = crc6 + temp_data6;
                                    state6++;
                                    break; 
                                case 13:
                                    Pack6_Data[cnt6].reftof = (int16_t)temp_data6;				 								 /* 温度表征值低八位 */
                                    crc6 = crc6 + temp_data6;
                                    state6++;
                                    break; 
                                case 14:
                                    Pack6_Data[cnt6].reftof = ((int16_t)temp_data6<<8) +Pack6_Data[cnt6].reftof;			/* 温度表征�?? */
                                    crc6 = crc6 + temp_data6;
                                    state6++;
                                    cnt6++;							 /* 进入下一个测量点 */
                                    break; 
                                default: break;
                        }
            }
                        /* 时间�?? */
                        if(state6 == 190) timestamp6 = temp_data6,state6++,crc6 = crc6 + temp_data6;
                        else if(state6 == 191) timestamp6 = ((u32)temp_data6<<8) + timestamp6,state6++,crc6 = crc6 + temp_data6; 
                        else if(state6 == 192) timestamp6 = ((u32)temp_data6<<16) + timestamp6,state6++,crc6 = crc6 + temp_data6;
                        else if(state6 == 193) timestamp6 = ((u32)temp_data6<<24) + timestamp6,state6++,crc6 = crc6 + temp_data6; 
                        else if(state6==194)
                        {
                                    if(temp_data6 == crc6)   /* 校验成功 */
                                    {
                                            data6_process();  	 /* 数据处理函数，完成一帧之后可进行数据处理 */
                                            receive_cnt6++;	 	 /* 输出接收到正确数据的次数 */
                                    }
                                    distance6 = Pack6_Data[0].distance;
                                    crc6 = 0;
                                    state6 = 0;
                                    state6_flag = 1;
                                    cnt6 = 0; 							 /* 复位*/
                        }
        }
  }
    distance_1 = distance6;
    HAL_UART_Receive_DMA(&huart6,Uart6_Receive_buf,sizeof(Uart6_Receive_buf));
}

if (huart->Instance == UART8) //接收回调函数
{
				HAL_UART_IRQHandler(&huart8);
        temp_data_1=Uart8_Receive_buf[0];	
          if(state< 4) 																					 /* 起始符验�?? �??4个数据均�??0xAA */
            {                                          
                    if(temp_data_1 == HEADER) state ++;
                    else state = 0;
            }
            else if(state<10&&state>3)
            {
                    switch(state)
                    {
                            case 4:   
                                if(temp_data_1 == device_address)              /* 设备地址验证 */
                                {							
                                                state ++;
                                                crc = crc + temp_data_1;									
                                                break;        
                                } 
                                else state = 0,crc = 0;
                            case 5:   
                                if(temp_data_1 == PACK_GET_DISTANCE)					 /* 获取测量数据命令 */
                                {  
                                                PACK_FLAG = PACK_GET_DISTANCE;
                                                state ++;	
                                                crc = crc + temp_data_1;	
                                                break;									
                                }		 

                                else if(temp_data_1 == PACK_RESET_SYSTEM) 		 /* 复位命令 */
                                {
                                                PACK_FLAG = PACK_RESET_SYSTEM;
                                                state ++; 
                                                crc = crc + temp_data_1;	
                                                break;	
                                }
                                else if(temp_data_1 == PACK_STOP)							 /* 停止测量数据传输命令 */
                                { 
                                                PACK_FLAG = PACK_STOP;
                                                state ++; 
                                                crc = crc + temp_data_1;	
                                                break;
                                }
                                else if(temp_data_1 == PACK_ACK)							 /* 应答码命�?? */
                                {  
                                                PACK_FLAG = PACK_ACK;
                                                state ++;
                                                crc = crc + temp_data_1;	
                                                break;
                                }			 				 
                                else if(temp_data_1 == PACK_VERSION)					 /* 获取传感器信息命�?? */
                                { 
                                                PACK_FLAG = PACK_VERSION,
                                                state ++,
                                                crc = crc + temp_data_1;	   	     
                                                break;
                                }
                                else state = 0,crc = 0;
                            case 6: if(temp_data_1 == chunk_offset)          /* 偏移地址 */
                                            {  
                                                state ++;
                                                crc = crc + temp_data_1;
                                                break; 	  
                                            }	
                                            else state = 0,crc = 0;
                            case 7: if(temp_data_1 == chunk_offset)
                                            {  
                                                state ++;
                                                crc = crc + temp_data_1;
                                                break;
                                            }
                                            else state = 0,crc = 0;
                            case 8: 
                                    data_len = (u16)temp_data_1;								 /* 数据长度低八�?? */
                                    state ++; 
                                    crc = crc + temp_data_1;
                                    break;																			 
                            case 9: 
                                    data_len = data_len + ((u16)temp_data_1<<8); 			 /* 数据长度高八�?? */
                                    state ++;
                                    crc = crc + temp_data_1;
                                    break; 
                            default: break;
                    }
            }
            else if(state == 10 ) state_flag = 0;                    /*由switch跳出来时state�??10，但temp_data_1仍为距离长度高八位数据，�??跳过�??次中�??*/
            if(PACK_FLAG == PACK_GET_DISTANCE&&state_flag == 0)      /* 获取�??帧数据并校验 */
            {
                    if(state>9)
                    {
                            if(state<190)
                            {
                                    static uint8_t state_num;
                                    state_num = (state-10)%15;
                                    switch(state_num)
                                    {
                                            case 0: 
                                                Pack_Data[cnt].distance = (uint16_t)temp_data_1 ;				 /* 距离数据低八�?? */
                                                crc = crc + temp_data_1;
                                                state++;
                                                break;        
                                            case 1: 
                                                Pack_Data[cnt].distance = ((u16)temp_data_1<<8) + Pack_Data[cnt].distance;	 /* 距离数据 */
                                                crc = crc + temp_data_1;
                                                state++;
                                                break; 
                                            case 2:
                                                Pack_Data[cnt].noise = (u16)temp_data_1;				 /* 环境噪音低八�?? */
                                                crc = crc + temp_data_1;
                                                state++;
                                                break; 
                                            case 3:
                                                Pack_Data[cnt].noise = ((u16)temp_data_1<<8) + Pack_Data[cnt].noise;				 /* 环境噪音 */
                                                crc = crc + temp_data_1;
                                                state++;
                                                break; 
                                            case 4:
                                                Pack_Data[cnt].peak = (u32)temp_data_1;				 										 /* 接受强度信息低八�?? */
                                                crc = crc + temp_data_1;
                                                state++;
                                                break; 
                                            case 5:
                                                Pack_Data[cnt].peak = ((u32)temp_data_1<<8) + Pack_Data[cnt].peak;
                                                crc = crc + temp_data_1;
                                                state++;
                                                break; 
                                            case 6:
                                                Pack_Data[cnt].peak = ((u32)temp_data_1<<16) + Pack_Data[cnt].peak;	
                                                crc = crc + temp_data_1;
                                                state++;
                                                break; 
                                            case 7:
                                                Pack_Data[cnt].peak = ((u32)temp_data_1<<24) + Pack_Data[cnt].peak;				    /* 接受强度信息 */
                                                crc = crc + temp_data_1;
                                                state++;
                                                break; 
                                            case 8:
                                                Pack_Data[cnt].confidence = temp_data_1;				 /* 置信�?? */
                                                crc = crc + temp_data_1;
                                                state++;
                                                break; 
                                            case 9:
                                                Pack_Data[cnt].intg = (u32)temp_data_1;															/* 积分次数低八�?? */
                                                crc = crc + temp_data_1;
                                                state++;
                                                break; 
                                            case 10:
                                                Pack_Data[cnt].intg = ((u32)temp_data_1<<8) + Pack_Data[cnt].intg;
                                                crc = crc + temp_data_1;
                                                state++;
                                                break; 
                                            case 11:
                                                Pack_Data[cnt].intg = ((u32)temp_data_1<<16) + Pack_Data[cnt].intg;
                                                crc = crc + temp_data_1;
                                                state++;
                                                break; 
                                            case 12:
                                                Pack_Data[cnt].intg = ((u32)temp_data_1<<24) + Pack_Data[cnt].intg;				  	 /* 积分次数 */
                                                crc = crc + temp_data_1;
                                                state++;
                                                break; 
                                            case 13:
                                                Pack_Data[cnt].reftof = (int16_t)temp_data_1;				 								 /* 温度表征值低八位 */
                                                crc = crc + temp_data_1;
                                                state++;
                                                break; 
                                            case 14:
                                                Pack_Data[cnt].reftof = ((int16_t)temp_data_1<<8) +Pack_Data[cnt].reftof;			/* 温度表征�?? */
                                                crc = crc + temp_data_1;
                                                state++;
                                                cnt++;							 /* 进入下一个测量点 */
                                                break; 
                                            default: break;
                                    }
                        }
                                    /* 时间�?? */
                                    if(state == 190) timestamp = temp_data_1,state++,crc = crc + temp_data_1;
                                    else if(state == 191) timestamp = ((u32)temp_data_1<<8) + timestamp,state++,crc = crc + temp_data_1; 
                                    else if(state == 192) timestamp = ((u32)temp_data_1<<16) + timestamp,state++,crc = crc + temp_data_1;
                                    else if(state == 193) timestamp = ((u32)temp_data_1<<24) + timestamp,state++,crc = crc + temp_data_1; 
                                    else if(state==194)
                                    {
                                                if(temp_data_1 == crc)   /* 校验成功 */
                                                {
                                                        data_process();  	 /* 数据处理函数，完成一帧之后可进行数据处理 */
                                                        receive_cnt++;	 	 /* 输出接收到正确数据的次数 */
                                                }
                                                distance = Pack_Data[0].distance;
                                                crc = 0;
                                                state = 0;
                                                state_flag = 1;
                                                cnt = 0; 					 /* 复位*/
                                    }
                        
                    }
            }
        distance_3 = distance;
        //HAL_UART_Receive_IT(&huart8,Uart8_Receive_buf,sizeof(Uart8_Receive_buf));
        HAL_UART_Receive_DMA(&huart8,Uart8_Receive_buf,sizeof(Uart8_Receive_buf));
}

  
if (huart->Instance == USART2) //接收回调函数
{
		HAL_UART_IRQHandler(&huart2);
    temp_data = Uart2_Receive_buf[0];
    if(state5< 4) 																					 /* 起始符验�? �?4个数据均�?0xAA */
    {                                          
            if(temp_data == HEADER) 
            {
                state5 ++;
            }
            else 
            {
                state5 = 0;
            }
    }
    else if(state5<10&&state5>3)
    {
            switch(state5)
            {
                    case 4:   
                        if(temp_data == device_address)              /* 设备地址验证 */
                        {							
                                        state5 ++;
                                        crc5 = crc5 + temp_data;									
                                        break;        
                        } 
                        else state5 = 0,crc5 = 0;
                    case 5:   
                        if(temp_data == PACK_GET_DISTANCE)					 /* 获取测量数据命令 */
                        {  
                                        PACK5_FLAG = PACK_GET_DISTANCE;
                                        state5 ++;	
                                        crc5 = crc5 + temp_data;	
                                        break;									
                        }		 

                        else if(temp_data == PACK_RESET_SYSTEM) 		 /* 复位命令 */
                        {
                                        PACK5_FLAG = PACK_RESET_SYSTEM;
                                        state5 ++; 
                                        crc5 = crc5 + temp_data;	
                                        break;	
                        }
                        else if(temp_data == PACK_STOP)							 /* 停止测量数据传输命令 */
                        { 
                                        PACK5_FLAG = PACK_STOP;
                                        state5 ++; 
                                        crc5 = crc5 + temp_data;	
                                        break;
                        }
                        else if(temp_data == PACK_ACK)							 /* 应答码命�? */
                        {  
                                        PACK5_FLAG = PACK_ACK;
                                        state5 ++;
                                        crc5 = crc5 + temp_data;	
                                        break;
                        }			 				 
                        else if(temp_data == PACK_VERSION)					 /* 获取传感器信息命�? */
                        { 
                                        PACK5_FLAG = PACK_VERSION,
                                        state5 ++,
                                        crc5 = crc5 + temp_data;	   	     
                                        break;
                        }
                        else state5 = 0,crc5 = 0;
                    case 6: if(temp_data == chunk_offset)          /* 偏移地址 */
                                    {  
                                        state5 ++;
                                        crc5 = crc5 + temp_data;
                                        break; 	  
                                    }	
                                    else state5 = 0,crc5 = 0;
                    case 7: if(temp_data == chunk_offset)
                                    {  
                                        state5 ++;
                                        crc5 = crc5 + temp_data;
                                        break;
                                    }
                                    else state5 = 0,crc5 = 0;
                    case 8: 
                            data5_len = (u16)temp_data;								 /* 数据长度低八�? */
                            state5 ++; 
                            crc5 = crc5 + temp_data;
                            break;																			 
                    case 9: 
                            data5_len = data5_len + ((u16)temp_data<<8); 			 /* 数据长度高八�? */
                            state5 ++;
                            crc5 = crc5 + temp_data;
                            break; 
                    default: break;
            }
    }
    else if(state5 == 10 ) state5_flag = 0;                    /*由switch跳出来时state5�?10，但temp_data仍为距离长度高八位数据，�?跳过�?次中�?*/
    if(PACK5_FLAG == PACK_GET_DISTANCE&&state5_flag == 0)      /* 获取�?帧数据并校验 */
    {
            if(state5>9)
            {
                    if(state5<190)
                    {
                            static uint8_t state5_num;
                            state5_num = (state5-10)%15;
                            switch(state5_num)
                            {
                                    case 0: 
                                        Pack5_Data[cnt5].distance = (uint16_t)temp_data ;				 /* 距离数据低八�? */
                                        crc5 = crc5 + temp_data;
                                        state5++;
                                        break;        
                                    case 1: 
                                        Pack5_Data[cnt5].distance = ((u16)temp_data<<8) + Pack5_Data[cnt5].distance;	 /* 距离数据 */
                                        crc5 = crc5 + temp_data;
                                        state5++;
                                        break; 
                                    case 2:
                                        Pack5_Data[cnt5].noise = (u16)temp_data;				 /* 环境噪音低八�? */
                                        crc5 = crc5 + temp_data;
                                        state5++;
                                        break; 
                                    case 3:
                                        Pack5_Data[cnt5].noise = ((u16)temp_data<<8) + Pack5_Data[cnt5].noise;				 /* 环境噪音 */
                                        crc5 = crc5 + temp_data;
                                        state5++;
                                        break; 
                                    case 4:
                                        Pack5_Data[cnt5].peak = (u32)temp_data;				 										 /* 接受强度信息低八�? */
                                        crc5 = crc5 + temp_data;
                                        state5++;
                                        break; 
                                    case 5:
                                        Pack5_Data[cnt5].peak = ((u32)temp_data<<8) + Pack5_Data[cnt5].peak;
                                        crc5 = crc5 + temp_data;
                                        state5++;
                                        break; 
                                    case 6:
                                        Pack5_Data[cnt5].peak = ((u32)temp_data<<16) + Pack5_Data[cnt5].peak;	
                                        crc5 = crc5 + temp_data;
                                        state5++;
                                        break; 
                                    case 7:
                                        Pack5_Data[cnt5].peak = ((u32)temp_data<<24) + Pack5_Data[cnt5].peak;				    /* 接受强度信息 */
                                        crc5 = crc5 + temp_data;
                                        state5++;
                                        break; 
                                    case 8:
                                        Pack5_Data[cnt5].confidence = temp_data;				 /* 置信�? */
                                        crc5 = crc5 + temp_data;
                                        state5++;
                                        break; 
                                    case 9:
                                        Pack5_Data[cnt5].intg = (u32)temp_data;															/* 积分次数低八�? */
                                        crc5 = crc5 + temp_data;
                                        state5++;
                                        break; 
                                    case 10:
                                        Pack5_Data[cnt5].intg = ((u32)temp_data<<8) + Pack5_Data[cnt5].intg;
                                        crc5 = crc5 + temp_data;
                                        state5++;
                                        break; 
                                    case 11:
                                        Pack5_Data[cnt5].intg = ((u32)temp_data<<16) + Pack5_Data[cnt5].intg;
                                        crc5 = crc5 + temp_data;
                                        state5++;
                                        break; 
                                    case 12:
                                        Pack5_Data[cnt5].intg = ((u32)temp_data<<24) + Pack5_Data[cnt5].intg;				  	 /* 积分次数 */
                                        crc5 = crc5 + temp_data;
                                        state5++;
                                        break; 
                                    case 13:
                                        Pack5_Data[cnt5].reftof = (int16_t)temp_data;				 								 /* 温度表征值低八位 */
                                        crc5 = crc5 + temp_data;
                                        state5++;
                                        break; 
                                    case 14:
                                        Pack5_Data[cnt5].reftof = ((int16_t)temp_data<<8) +Pack5_Data[cnt5].reftof;			/* 温度表征�? */
                                        crc5 = crc5 + temp_data;
                                        state5++;
                                        cnt5++;							 /* 进入下一个测量点 */
                                        break; 
                                    default: break;
                            }
                }
                            /* 时间�? */
                            if(state5 == 190) timestamp5 = temp_data,state5++,crc5 = crc5 + temp_data;
                            else if(state5 == 191) timestamp5 = ((u32)temp_data<<8) + timestamp5,state5++,crc5 = crc5 + temp_data; 
                            else if(state5 == 192) timestamp5 = ((u32)temp_data<<16) + timestamp5,state5++,crc5 = crc5 + temp_data;
                            else if(state5 == 193) timestamp5 = ((u32)temp_data<<24) + timestamp5,state5++,crc5 = crc5 + temp_data; 
                            else if(state5==194)
                            {
                                        if(temp_data == crc5)   /* 校验成功 */
                                        {
                                                data5_process();  	 /* 数据处理函数，完成一帧之后可进行数据处理 */
                                                receive_cnt5++;	 	 /* 输出接收到正确数据的次数 */
                                        }
                                        distance5 = Pack5_Data[0].distance;
                                        crc5 = 0;
                                        state5 = 0;
                                        state5_flag = 1;
                                        cnt5 = 0; 							 /* 复位*/
                            }
                
            }
     }
        distance_2 = distance5;
       // HAL_UART_Receive_IT(&huart2,Uart2_Receive_buf,sizeof(Uart2_Receive_buf));
			HAL_UART_Receive_DMA(&huart2,Uart2_Receive_buf,sizeof(Uart2_Receive_buf));
}


if (huart->Instance == UART7) //接收回调函数
{
		last_IMU_flag = now_IMU_flag;        // 
		now_IMU_flag = value_IMU;            // 
		if(last_IMU_flag == 0x55 && now_IMU_flag == 0x52)        // 
		{

			flag = 1;        // 接收数据
		}
	 
		if(flag == 1)
		{
			getBuffer[countOfGetBuffer++] = value_IMU; 
			if(countOfGetBuffer == 18)        // 
			{
				flag = 0;

				IMU_DATAL = getBuffer[16];
				IMU_DATAH = getBuffer[17];
				IMU_DATA = (((short)IMU_DATAH<<8) | IMU_DATAL);        // 高8位低8位
	
				IMU_Z = ((float)IMU_DATA/32768)*180-180;    // 将360°范围改为-180°到180°
	
				if(first_flag == 0)        // 单片机复位第一次获取陀螺仪值设置为初始正向
				{
					IMU_init_data = IMU_Z;
					first_flag = 1;
				}    
				memset(getBuffer, 0, countOfGetBuffer);        // 清空数组
				countOfGetBuffer = 0;    // 
			}
		}
		HAL_UART_Receive_DMA(&huart7,(uint8_t *)&value_IMU,1);
}

}
