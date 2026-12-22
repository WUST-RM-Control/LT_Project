#include "ErrorHandle.h"
#include "RoboControl.h"
#include "INS.h"
#include "Motor_DJI_Driver.h"
#include "Motor_DAMIAO_Driver.h"
#include "Chassis.h"
#include "INS_Chassis_Data.h"
#include "Aim.h"
#include "Remote_Control.h"

/*===| 云台控制数据结构体 |===*/
Gimbal_Control_StructTypeDef Gimbal_Control_Struct;

//采样ADC
#define Battery_VCC_AC hadc1
//ADC采样电压缩小比值
#define ADC_2_VCC_K 11
//ADC参考电压、16位ADC满量程及DMA循环采样点数
#define BATTERY_ADC_VREF        3.3f
#define BATTERY_ADC_FULL_SCALE  65535.0f
#define BATTERY_ADC_DMA_LEN     64U

//ADC1配置为16位、连续转换、DMA循环模式，DMA直接写入该缓冲区
static volatile uint16_t Battery_VCC_DMA_Buffer[BATTERY_ADC_DMA_LEN];
static uint8_t Battery_VCC_ADC_Started = 0U;

/**
 * @brief 采样电池电压
 * @note 首次调用时校准ADC并启动DMA循环采样，之后直接读取最新采样结果。
 *       引脚反馈电压乘以分压比 ADC_2_VCC_K，得到电池电压。
 * @return 电池电压，单位V；校准、启动或等待首次转换失败时返回0.0f
 */
float ADC_Battery_VCC(void)
{
    uint32_t Sum = 0U;
    uint32_t Timeout_Start;

    if (Battery_VCC_ADC_Started == 0U)
    {
        //ADC必须处于关闭状态才能校准；MX_ADC1_Init()后ADC尚未启动
        if (HAL_ADCEx_Calibration_Start(&Battery_VCC_AC, ADC_CALIB_OFFSET,
                                        ADC_SINGLE_ENDED) != HAL_OK)
        {
            return 0.0f;
        }

        //16位分辨率对应半字DMA传输，缓冲区类型为uint16_t
        if (HAL_ADC_Start_DMA(&Battery_VCC_AC,
                              (uint32_t *)(uintptr_t)Battery_VCC_DMA_Buffer,
                              BATTERY_ADC_DMA_LEN) != HAL_OK)
        {
            return 0.0f;
        }

        //等待DMA填满一轮缓冲，确保第一次返回的就是有效采样值
        Timeout_Start = HAL_GetTick();
        while ((HAL_ADC_GetState(&Battery_VCC_AC) & HAL_ADC_STATE_REG_EOC) == 0U)
        {
            if ((HAL_GetTick() - Timeout_Start) > 50U)
            {
                (void)HAL_ADC_Stop_DMA(&Battery_VCC_AC);
                return 0.0f;
            }
        }
        Battery_VCC_ADC_Started = 1U;
    }

    //对一轮循环缓冲取平均，降低ADC噪声；求和最大为64 * 65535，不会溢出
    for (uint32_t i = 0U; i < BATTERY_ADC_DMA_LEN; i++)
    {
        Sum += Battery_VCC_DMA_Buffer[i];
    }

    return ((float)Sum / (float)BATTERY_ADC_DMA_LEN)
           * BATTERY_ADC_VREF / BATTERY_ADC_FULL_SCALE * ADC_2_VCC_K;
}

//CAN离线看门狗
extern volatile uint16_t CAN1_Err_Ticker;
extern volatile uint16_t CAN2_Err_Ticker;
extern volatile uint16_t CAN3_Err_Ticker;

void ErrorHandle_Task(void *argument)
{
    for(;;)
    {
		/*===| 遥控器断连处理 |===*/
        Remote_Control_Struct.Remote_GetData_Ticker++;

        if(Remote_Control_Struct.Remote_GetData_Ticker >= 500)
        {
            Remote_Control_Struct.If_Remote_Connect = 0;
            Remote_Control_Struct.Remote_GetData_Ticker = 500;
        }

        if(Remote_Control_Struct.If_Remote_Connect == 0)
        {
            Robo_Stop();
        }
		
        //24V输入电压检测
		if(ADC_Battery_VCC()<22.0f)
        {
            Buzzer_Set_SoundEffect(Buzzer_SoundEffect_SuperCap_Undervoltage);
            // Robo_Stop();
        }

		/*===| CAN错误处理 |===*/
        CAN1_Err_Ticker++;
        CAN2_Err_Ticker++;
        CAN3_Err_Ticker++;
        if(CAN1_Err_Ticker > 100)
        {
            MX_FDCAN1_Init();
            HAL_FDCAN_Start(&hfdcan1);
            CAN_Filter_Init(&hfdcan1);
            CAN1_Err_Ticker = 0;
        }
        if(CAN2_Err_Ticker > 100)
        {
            MX_FDCAN2_Init();
            HAL_FDCAN_Start(&hfdcan2);
            CAN_Filter_Init(&hfdcan2);
            CAN2_Err_Ticker = 0;
        }
        if(CAN3_Err_Ticker > 100)
        {
            MX_FDCAN3_Init();
            HAL_FDCAN_Start(&hfdcan3);
            CAN_Filter_Init(&hfdcan3);
            CAN3_Err_Ticker = 0;
        }

		/*===| 轮电机离线检测 |===*/
		Motor.Wheel_Motor1.Ticker++; 
		if(Motor.Wheel_Motor1.Ticker >= 100) Motor.Wheel_Motor1.If_Online = 0; 
		if(Motor.Wheel_Motor1.Ticker >  110) Motor.Wheel_Motor1.Ticker = 100;
		
        Motor.Wheel_Motor2.Ticker++; 
		if(Motor.Wheel_Motor2.Ticker >= 100) Motor.Wheel_Motor2.If_Online = 0; 
		if(Motor.Wheel_Motor2.Ticker >  110) Motor.Wheel_Motor2.Ticker = 100;
		
        if(Motor.Wheel_Motor1.If_Online == 0 || Motor.Wheel_Motor2.If_Online == 0)
        {
            Robo_Stop();
        }

		/*===| 关节电机离线检测 |===*/
		Motor.Joint1.Ticker++; 
		if(Motor.Joint1.Ticker >= 100) Motor.Joint1.If_Online = 0; 
		if(Motor.Joint1.Ticker >  110) Motor.Joint1.Ticker = 100;
		
        Motor.Joint2.Ticker++; 
		if(Motor.Joint2.Ticker >= 100) Motor.Joint2.If_Online = 0; 
		if(Motor.Joint2.Ticker >  110) Motor.Joint2.Ticker = 100;
		
        Motor.Joint3.Ticker++; 
		if(Motor.Joint3.Ticker >= 100) Motor.Joint3.If_Online = 0; 
		if(Motor.Joint3.Ticker >  110) Motor.Joint3.Ticker = 100;
		
        Motor.Joint4.Ticker++; 
		if(Motor.Joint4.Ticker >= 100) Motor.Joint4.If_Online = 0; 
		if(Motor.Joint4.Ticker >  110) Motor.Joint4.Ticker = 100;
        
		/*===| 关节电机离线断连处理 |===*/
        if(Motor.Joint1.Ticker == 110)      
        {
            Motor_DM_CMD_ClearErr(&Chassis_JointMotor1_CAN, Chassis_JointMotor1_Send_CAN_ID);
            osDelay(1);
            Motor_DM_CMD_Enable(&Chassis_JointMotor1_CAN,Chassis_JointMotor1_Send_CAN_ID);
			osDelay(1);
        }
		if(Motor.Joint2.Ticker == 110)      
        {
            Motor_DM_CMD_ClearErr(&Chassis_JointMotor2_CAN, Chassis_JointMotor2_Send_CAN_ID);
            osDelay(1);
            Motor_DM_CMD_Enable(&Chassis_JointMotor2_CAN,Chassis_JointMotor2_Send_CAN_ID);
			osDelay(1);
        }
		if(Motor.Joint3.Ticker == 110)      
        {
            Motor_DM_CMD_ClearErr(&Chassis_JointMotor3_CAN, Chassis_JointMotor3_Send_CAN_ID);
            osDelay(1);
            Motor_DM_CMD_Enable(&Chassis_JointMotor3_CAN,Chassis_JointMotor3_Send_CAN_ID);
			osDelay(1);
        }
		if(Motor.Joint4.Ticker == 110)      
        {
            Motor_DM_CMD_ClearErr(&Chassis_JointMotor4_CAN, Chassis_JointMotor4_Send_CAN_ID);
            osDelay(1);
            Motor_DM_CMD_Enable(&Chassis_JointMotor4_CAN,Chassis_JointMotor4_Send_CAN_ID);
			osDelay(1);
        }
			
        osDelay(1);
    }
}
