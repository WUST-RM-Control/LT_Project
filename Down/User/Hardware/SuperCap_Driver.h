#ifndef __SuperCap_Driver__
#define __SuperCap_Driver__

#include "main.h"

 
#define CAP_CAN_RX_ID 0x30

/*===| 电机控制结构体定义 |===*/
typedef __PACKED_STRUCT
{
    uint8_t Enable_Flag;
    uint8_t Power_Buff_Energy;
    uint8_t Max_Referee_P;
} SuperCap_Control_Data_StructTypedef;

/*===| 电机反馈结构体定义 |===*/
typedef __PACKED_STRUCT
{
    uint8_t State;                       //超电开关状态
    uint16_t SuperCap_V_x100;            //电容组电压x100
    uint16_t Referee_P_x10;              //裁判系统功率x10
    uint16_t Chassis_P_x10;              //底盘功率x10
    uint8_t None; 
} SuperCap_FeedBack_Data_StructTypedef;

/*===| 超电控制数据结构体 |===*/
extern SuperCap_Control_Data_StructTypedef Chassis_SuperCap_Control_Data;
/*===| 超电反馈数据结构体 |===*/
extern SuperCap_FeedBack_Data_StructTypedef Chassis_SuperCap_FeedBack_Data;
/*===| 关节缓冲电容控制数据结构体 |===*/
extern SuperCap_Control_Data_StructTypedef Joint_SuperCap_Control_Data;
/*===| 关节缓冲电容反馈数据结构体 |===*/
extern SuperCap_FeedBack_Data_StructTypedef Joint_SuperCap_FeedBack_Data;

void Chassis_SuperCap_Send_Control_Data(void);

void Chassis_SuperCap_Unpack_Data(uint8_t *Data);

void Joint_SuperCap_Send_Control_Data(void);

void Joint_SuperCap_Unpack_Data(uint8_t *Data);
  

#endif
