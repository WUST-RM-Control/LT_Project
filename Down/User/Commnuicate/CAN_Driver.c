//=====================================================================================
//                    CAN_Driver[CAN通信驱动]
//      包含了一些CAN通信相关的封装好的函数
//
//      CAN初始化 CAN_Init(void)
//      CAN发送   CAN_Send_Data(FDCAN_HandleTypeDef *hfdcan, uint16_t ID, uint8_t *Data)
//      CAN接收回调函数：CAN1CAN2默认无过滤，接收到数据都会来到CAN_RxCallback内统一处理
//
//      @note 本文件在 MC02 原版基础上按 Down(轮腿底盘)的上层用法改写收包分派:
//      @note   - 删除云台(Pitch1/Pitch2/Small_Yaw/Large_Yaw)与麦轮(Chassis1~4)的分派
//      @note   - 改为轮腿的轮电机(Wheel_Motor1/2)与四个关节电机(Joint1~4)
//      @note   - 保留超电、外部IMU、双板通信(hfdcan3 上的 0x50/0x51/0x52)
//=====================================================================================

#include "CAN_Driver.h"
#include "SuperCap_Driver.h"
#include "INS.h"
#include "Motor_DJI_Driver.h"
#include "Motor_DAMIAO_Driver.h"
#include "Motor_Driver.h"
#include "Communicate.h"
#include "Define.h"

volatile uint16_t CAN1_Err_Ticker;
volatile uint16_t CAN2_Err_Ticker;
volatile uint16_t CAN3_Err_Ticker;

uint16_t CAN_RX_ID;

uint8_t CAN_RX_Data1[8];
void HAL_FDCAN_RxFifo0Callback(FDCAN_HandleTypeDef *hfdcan, uint32_t RxFifo0ITs)
{
    FDCAN_RxHeaderTypeDef RxHeader;
    HAL_FDCAN_GetRxMessage(hfdcan, FDCAN_RX_FIFO0, &RxHeader, CAN_RX_Data1);
    
    if(hfdcan == &hfdcan1) CAN1_Err_Ticker = 0;
    if(hfdcan == &hfdcan2) CAN2_Err_Ticker = 0;
    if(hfdcan == &hfdcan3) CAN3_Err_Ticker = 0;
    
    CAN_RX_ID = RxHeader.Identifier;
    
    /*===| 轮腿:轮电机(大疆) |===*/
    if      (hfdcan == &Chassis_DriverMotor_CAN && CAN_RX_ID == Chassis_Motor1_Feedback_CAN_ID)  Motor_DJI_Storage_Data(CAN_RX_Data1, &Motor.Wheel_Motor1);
    else if (hfdcan == &Chassis_DriverMotor_CAN && CAN_RX_ID == Chassis_Motor2_Feedback_CAN_ID)  Motor_DJI_Storage_Data(CAN_RX_Data1, &Motor.Wheel_Motor2);

    /*===| 轮腿:关节电机(达妙 MIT) |===*/
    else if (hfdcan == &Chassis_JointMotor1_CAN && CAN_RX_ID == Chassis_JointMotor1_Feedback_ID) Motor_DM_Storage_Data(CAN_RX_Data1, &Motor.Joint1);
    else if (hfdcan == &Chassis_JointMotor2_CAN && CAN_RX_ID == Chassis_JointMotor2_Feedback_ID) Motor_DM_Storage_Data(CAN_RX_Data1, &Motor.Joint2);
    else if (hfdcan == &Chassis_JointMotor3_CAN && CAN_RX_ID == Chassis_JointMotor3_Feedback_ID) Motor_DM_Storage_Data(CAN_RX_Data1, &Motor.Joint3);
    else if (hfdcan == &Chassis_JointMotor4_CAN && CAN_RX_ID == Chassis_JointMotor4_Feedback_ID) Motor_DM_Storage_Data(CAN_RX_Data1, &Motor.Joint4);

    /*===| 超电数据 |===*/  
    else if (hfdcan == &Chassis_SuperCap_CAN    && CAN_RX_ID == SuperCap_FeedBack_CAN_ID) Chassis_SuperCap_Unpack_Data(CAN_RX_Data1);
    else if (hfdcan == &Joint_SuperCap_CAN      && CAN_RX_ID == SuperCap_FeedBack_CAN_ID) Joint_SuperCap_Unpack_Data(CAN_RX_Data1);

    /*===| 双板通信数据(Up板 -> Down板) |===*/  
    else if (hfdcan == &hfdcan3             && CAN_RX_ID == 0x50) Chassis_Receive_Remote_Pack1(CAN_RX_Data1);
    else if (hfdcan == &hfdcan3             && CAN_RX_ID == 0x51) Chassis_Receive_Remote_Pack2(CAN_RX_Data1);
    else if (hfdcan == &hfdcan3             && CAN_RX_ID == 0x52) Chassis_Receive_attitude_Pack(CAN_RX_Data1);
}

//CAN-发送标准帧(FDCAN, CANID，发送数据数组（八字节）)
void CAN_Send_Data_STD(FDCAN_HandleTypeDef *hfdcan, uint16_t ID, uint8_t *TX_Data)
{
    FDCAN_TxHeaderTypeDef TxHeader;
    TxHeader.Identifier = ID;
    TxHeader.IdType = FDCAN_STANDARD_ID;
    TxHeader.TxFrameType = FDCAN_DATA_FRAME;
    TxHeader.DataLength = FDCAN_DLC_BYTES_8;
    TxHeader.ErrorStateIndicator = FDCAN_ESI_ACTIVE;
    TxHeader.BitRateSwitch = FDCAN_BRS_OFF;
    TxHeader.FDFormat = FDCAN_CLASSIC_CAN;
    TxHeader.TxEventFifoControl = FDCAN_NO_TX_EVENTS;
    TxHeader.MessageMarker = 0; 
    
    uint32_t OverTick = 0;
    // while(HAL_FDCAN_GetTxFifoFreeLevel(hfdcan) == 0)
    // {
    //     OverTick++;
    //     if(OverTick > 1000) break;
    // }
    
    if(HAL_FDCAN_GetTxFifoFreeLevel(hfdcan) != 0)
    HAL_FDCAN_AddMessageToTxFifoQ(hfdcan, &TxHeader, TX_Data);
}

//CAN-发送拓展帧(FDCAN, CANID，发送数据数组，发送数据长度）
void CAN_Send_Data_EXD(FDCAN_HandleTypeDef *hfdcan, uint32_t ID, uint8_t *TX_Data, uint8_t Length)
{
    FDCAN_TxHeaderTypeDef TxHeader;
    TxHeader.Identifier = ID;
    TxHeader.IdType = FDCAN_EXTENDED_ID;
    TxHeader.TxFrameType = FDCAN_DATA_FRAME;
    TxHeader.DataLength = Length;
    TxHeader.ErrorStateIndicator = FDCAN_ESI_ACTIVE;
    TxHeader.BitRateSwitch = FDCAN_BRS_OFF;
    TxHeader.FDFormat = FDCAN_CLASSIC_CAN;
    TxHeader.TxEventFifoControl = FDCAN_NO_TX_EVENTS;
    TxHeader.MessageMarker = 0; 
    
    uint32_t OverTick = 0;
    // while(HAL_FDCAN_GetTxFifoFreeLevel(hfdcan) == 0)
    // {
    //     OverTick++;
    //     if(OverTick > 1000) break;
    // }
    
    if(HAL_FDCAN_GetTxFifoFreeLevel(hfdcan) != 0)
    HAL_FDCAN_AddMessageToTxFifoQ(hfdcan, &TxHeader, TX_Data);
}


void CAN_Init(void)
{
    HAL_FDCAN_Start(&hfdcan1);
    HAL_FDCAN_Start(&hfdcan2);
    HAL_FDCAN_Start(&hfdcan3);
    CAN_Filter_Init(&hfdcan1);
    CAN_Filter_Init(&hfdcan2);
    CAN_Filter_Init(&hfdcan3);
}

void CAN_Filter_Init(FDCAN_HandleTypeDef *hfdcan) 
{
	FDCAN_FilterTypeDef sFilterConfig;

    sFilterConfig.IdType = FDCAN_STANDARD_ID;
    sFilterConfig.FilterIndex = 0;
    sFilterConfig.FilterType = FDCAN_FILTER_RANGE;
    sFilterConfig.FilterConfig = FDCAN_FILTER_TO_RXFIFO0;
    sFilterConfig.FilterID1 = 0x00;
    sFilterConfig.FilterID2 = 0x7FF;
    
    HAL_FDCAN_ConfigFilter(hfdcan, &sFilterConfig);
    HAL_FDCAN_ConfigGlobalFilter(hfdcan, FDCAN_REJECT, FDCAN_REJECT, FDCAN_FILTER_REMOTE, FDCAN_FILTER_REMOTE);
    HAL_FDCAN_ActivateNotification(hfdcan, FDCAN_IT_RX_FIFO0_NEW_MESSAGE, 0);
}
