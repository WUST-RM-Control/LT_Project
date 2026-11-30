//============================================================================================================================================================================
//                                              Super_Driver[超电驱动]
//      包含了一些超电驱动相关的封装好的函数
//      队内超电定义控制CANID为0x30,无反馈
//      通过双板通信得到超电开关
//      在底盘communicate_task以100Hz循环发送控制信息[开关，功率限制，缓冲区能量]
//      未获取裁判系统数据时默认关断超电
//
//============================================================================================================================================================================
#include "SuperCap_Driver.h"
#include "RoboControl.h"
#include "Referee_Unpack.h"

/*===| 超电控制数据结构体 |===*/
SuperCap_Control_Data_StructTypedef Chassis_SuperCap_Control_Data;
/*===| 超电反馈数据结构体 |===*/
SuperCap_FeedBack_Data_StructTypedef Chassis_SuperCap_FeedBack_Data;

/**
 * @brief 循环发送超电控制帧
 */
void Chassis_SuperCap_Send_Control_Data(void)
{
    /*===| 如果没有裁判系统数据，则强制关断输出 |===*/
    if(Robo_State.chassis_power_limit == 0) Chassis_SuperCap_Control_Data.Enable_Flag = 0; 
    else Chassis_SuperCap_Control_Data.Enable_Flag = RoboControl_Struct.SuperCap_State; 
    
    Chassis_SuperCap_Control_Data.Max_Referee_P = Robo_State.chassis_power_limit;
    Chassis_SuperCap_Control_Data.Power_Buff_Energy = Robo_PowerHeatData.buffer_energy;
    
    CAN_Send_Data_STD(&Chassis_SuperCap_CAN, SuperCap_Control_CAN_ID, (uint8_t *)&Chassis_SuperCap_Control_Data);
}

/**
 * @brief 解析超电反馈帧
 */
void Chassis_SuperCap_Unpack_Data(uint8_t *Data)
{
    memcpy((uint8_t *)&Chassis_SuperCap_FeedBack_Data, Data, 8);
}

/*===| 关节缓冲电容控制数据结构体 |===*/
SuperCap_Control_Data_StructTypedef Joint_SuperCap_Control_Data;
/*===| 关节缓冲电容反馈数据结构体 |===*/
SuperCap_FeedBack_Data_StructTypedef Joint_SuperCap_FeedBack_Data;

/*** 
 * @brief 关节电机缓冲电容控制
 * 
 */
void Joint_SuperCap_Send_Control_Data(void)
{
    /*===| 使能再充电|===*/
    if(RoboControl_Struct.Robo_Enable == 1)
    {
        Joint_SuperCap_Control_Data.Enable_Flag = 1;
        Joint_SuperCap_Control_Data.Max_Referee_P = 240;
        Joint_SuperCap_Control_Data.Power_Buff_Energy = 55;
    }
    else
    {
        Joint_SuperCap_Control_Data.Enable_Flag = 1;
        Joint_SuperCap_Control_Data.Max_Referee_P = 100;
        Joint_SuperCap_Control_Data.Power_Buff_Energy = 55;
    }
    CAN_Send_Data_STD(&Joint_SuperCap_CAN, SuperCap_Control_CAN_ID, (uint8_t *)&Joint_SuperCap_Control_Data);
}

/**
 * @brief 解析超电反馈帧
 */
void Joint_SuperCap_Unpack_Data(uint8_t *Data)
{
    memcpy((uint8_t *)&Joint_SuperCap_FeedBack_Data, Data, 8);
    if(Joint_SuperCap_FeedBack_Data.SuperCap_V_x100<2000)
    {
        Buzzer_Set_SoundEffect(Buzzer_SoundEffect_SuperCap_Undervoltage);
    }
}
