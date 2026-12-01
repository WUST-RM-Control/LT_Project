//====================================================================================
//                           RoboControl[机器状态控制]
//      根据操控意愿把遥控器数据处理成机器人
//      整体[RoboEnable,Vx,Vy,Wz,Yaw,Pitch等],各个模块[Gimbal,Shoot,Chassis等]的状态,
//      各个模块再根据状态执行相应的功能
//      其中包括状态设置，冲突处理，错误检测与处理等    
//
//      机器人状态结构体：RoboControl_Struct
//====================================================================================

#include "RoboControl.h"
#include "INS.h"
#include "Buzzer.h"
#include "Remote_Control.h"
#include "Motor_DJI_Driver.h"
#include "Motor_DAMIAO_Driver.h"
#include "Aim.h"
#include "Function.h"
#include "SuperCap_Driver.h"
#include "Chassis.h"

/*===| 机器人整体状态数据结构体 |===*/
RoboControl_StructTypeDef RoboControl_Struct;

/*===| 计算Wz的PID结构体 |===*/
PID_Struct_TypeDef RoboWz_PID_Struct;

uint16_t Board_Commnuicate_Error_Ticker;
uint8_t IF_Chassis_Online;

extern float Tof_Displacement_M;//m
// //开始跳跃距离
// float Jump_Displacement_Set = 0.85f;
// //距离太小,拒绝跳跃
// float Jump_Displacement_Error = 0.35f;
// //允许自动跳跃时间
// float Jump_Displacement_OK_Tim = 0.0f;
//0：正常跳跃
//1：自动跳跃
uint8_t Jump_Automatic = 0;

//跳至最高点的时间T,可调整
float Jump_to_High_Max_Time = 0.15;//s

/*===| 自动跳跃:障碍距离估计参数 |===*/
//ToF量测噪声方差(m²):模块自身约±2cm,叠加装配俯仰与地面不平整后取(0.1m)²
#define Jump_Auto_KF_R				0.0100f
//预测过程噪声方差(m²/周期):主要来自底盘速度误差与轮胎打滑,1kHz下取1e-4
#define Jump_Auto_KF_Q				0.0001f
//新息门限(m):|ToF补偿值-预测值|超过该值判为野值(没正对/不平整/无障碍物),本周期只预测不更新
#define Jump_Auto_KF_Gate_M			0.40f
//ToF量测延迟(s):量测值对应的是该延迟之前的位置,用当前底盘速度外推补偿到此刻
float Jump_Auto_Tof_Delay_s = 0.05f;
//可信测距范围(m):超出认为数据无效(无障碍物时ToF会出现极大或极小的值)
#define Jump_Auto_Tof_Min_M			0.16f
#define Jump_Auto_Tof_Max_M			3.00f
//允许自动跳跃的底盘速度范围(m/s):速度太低越不过去,速度太高来不及起跳
#define Jump_Auto_Speed_Min			0.40f
#define Jump_Auto_Speed_Max			3.00f
//连续无有效量测的时间上限(s):超过则认为距离估计已不可信,禁止跳跃
#define Jump_Auto_Lost_Max_Tim		0.15f

/**
 * @brief 检查是否到达自动跳跃的距离阈值
 * @note 只有Jump_Automatic=1时并且根据速度估计距离可成功跳跃障碍时可以返回1
 * @note 原理：跳至最高点的时间T约为定值，那么距离障碍Chassis_Speed*T时跳跃，在跳跃的最高点正下方为障碍物(成功越过的概率最大)
 * @note Tof_Displacement_M的数据变化存在延迟，在底盘速度大时，实际距离与Tof_Displacement_M不符
 * @note 障碍距离由Tof_Displacement_M与底盘速度卡尔曼滤波得到
 * @note 数据注意：低速或静止时Tof_Displacement_M可能可信，Tof_Displacement_M在不平整障碍物或没有正对时距离不准，没有障碍物时存在极大或极小的值情况
 * @note 默认进入Jump_Automatic=1自动跳跃模式时Tof_Displacement_M测量的才是平整障碍物
 * @note 距离估计:一维卡尔曼滤波,状态为障碍距离(沿车头为正),底盘速度作为预测输入
 * @note 量测补偿:Tof 先按 Chassis_Speed*Jump_Auto_Tof_Delay_s 外推补偿数据延迟,再判断是否在可信范围内
 * @note 野值处理:新息超过 Jump_Auto_KF_Gate_M 时只做预测不更新;连续无有效量测超过 Jump_Auto_Lost_Max_Tim 直接返回0
 * @note 判据:估计距离 <= Chassis_Speed*Jump_to_High_Max_Time 时返回1,使跳跃最高点正好落在障碍上方
 * 
 * @param Chassis_Speed-----Chassis_Control_Struct.Chassis_Control.Chassis_Speed_Feedback
 * 
 * @return 1:允许跳跃
 * @return 0:不允许跳跃
 */
/*===| 卡尔曼滤波状态:一维状态[障碍距离],底盘速度作为预测输入 |===*/
uint8_t Kf_Init = 0;				//0:还没有可靠距离,需要一次有效量测来初始化
float Obj_Dis_Est = 0.0f;		//障碍距离估计(m),沿车头方向为正
float Obj_Dis_Var = 0.0f;		//距离估计方差(m²)
float Obj_Dis_Lost_Tim = 0.0f;	//连续没有有效量测的累计时间(s)
int8_t Jump_Automatic_Fun(float Chassis_Speed)
{

    float Dt = RoboControl_Struct.Dt;		//本周期采样时间(s),由Robo_Task统一更新
    float Obj_Dis_Measure;					//本周期量测距离(m,已补偿ToF延迟)
    float Obj_Dis_Predict;					//按底盘速度预测的距离(m)
    float Obj_Dis_Innovation;				//新息(量测-预测)
    float Obj_Dis_K;						//卡尔曼增益
    uint8_t Measure_Valid;

    /*===| 未开自动跳跃:清滤波状态,下次进入时用当时的量测重新初始化 |===*/
    if(Jump_Automatic == 0)
    {
        Kf_Init = 0;
        Obj_Dis_Lost_Tim = 0.0f;
        return 0;
    }

    /*===| 采样周期无效(首帧/调试暂停):本周期不预测也不判断 |===*/
    if(Dt <= 0.0f || Dt > 0.10f)
    {
        return 0;
    }

    /*===| 量测:先判断ToF是否在可信范围,再按底盘速度补偿量测延迟 |===*/
    Measure_Valid = 1;
    if(Tof_Displacement_M < Jump_Auto_Tof_Min_M || Tof_Displacement_M > Jump_Auto_Tof_Max_M)
    {
        Measure_Valid = 0;
    }
    Obj_Dis_Measure = Tof_Displacement_M - Chassis_Speed * Jump_Auto_Tof_Delay_s;

    if(Kf_Init == 0)
    {
        /*===| 还没有可靠距离:等一次有效量测直接初始化 |===*/
        if(Measure_Valid == 0)
        {
            return 0;
        }
        Obj_Dis_Est = Obj_Dis_Measure;
        Obj_Dis_Var = Jump_Auto_KF_R;
        Obj_Dis_Lost_Tim = 0.0f;
        Kf_Init = 1;
    }
    else
    {
        /*===| 预测:障碍距离随接近速度线性减小 ===*/
        Obj_Dis_Predict = Obj_Dis_Est - Chassis_Speed * Dt;
        Obj_Dis_Var += Jump_Auto_KF_Q;

        Obj_Dis_Innovation = Obj_Dis_Measure - Obj_Dis_Predict;
        if(Obj_Dis_Innovation < 0.0f)
        {
            Obj_Dis_Innovation = -Obj_Dis_Innovation;
        }

        if(Measure_Valid == 1 && Obj_Dis_Innovation <= Jump_Auto_KF_Gate_M)
        {
            /*===| 量测可信:一维卡尔曼增益更新 ===*/
            Obj_Dis_K = Obj_Dis_Var / (Obj_Dis_Var + Jump_Auto_KF_R);
            Obj_Dis_Est = Obj_Dis_Predict + Obj_Dis_K * (Obj_Dis_Measure - Obj_Dis_Predict);
            Obj_Dis_Var = (1.0f - Obj_Dis_K) * Obj_Dis_Var;
            Obj_Dis_Lost_Tim = 0.0f;
        }
        else
        {
            /*===| 无数据或野值:只用预测,并累计失联时间 ===*/
            Obj_Dis_Est = Obj_Dis_Predict;
            Obj_Dis_Lost_Tim += Dt;
        }
    }

    /*===| 长时间测不到可靠障碍:距离不可信,禁止跳跃 ===*/
    if(Obj_Dis_Lost_Tim > Jump_Auto_Lost_Max_Tim)
    {
        return 0;
    }

    // VOFA_JustFloat_AddValue(1,Obj_Dis_Est);
    /*===| 速度不在可跳范围:太低越不过去,太高来不及 ===*/
    if(Chassis_Speed < Jump_Auto_Speed_Min || Chassis_Speed > Jump_Auto_Speed_Max)
    {
        return 0;
    }

    /*===| 起跳判据:距离 <= 速度*T,使最高点正好落在障碍上方;距离<=0说明已冲过头 ===*/
    if(Obj_Dis_Est > 0.0f && Obj_Dis_Est <= Chassis_Speed * Jump_to_High_Max_Time)
    {
        return 1;
    }
    return 0;
}

void Robo_Task(void *argument)
{
	DWT_GetDeltaT(&RoboControl_Struct.DWT_Count);
	osDelay(1);

    /*===| Wz_PID初始化 |===*/
	RoboControl_Struct.Target_Direction = 0.0f;
	PID_Init(&RoboWz_PID_Struct,0.15f, 0.0f, 0.0f, 0.0f, 0.0f, 5.0f);
	
    /*===| 默认模块状态 |===*/
    RoboControl_Struct.Chassis_State = Chassis_OFF;
    RoboControl_Struct.Shoot_State = Shoot_State_Off;
    RoboControl_Struct.Gimbal_State = Gimbal_State_Normal;
    RoboControl_Struct.Chassis_Speed_Level = 1;
    RoboControl_Struct.SuperCap_State = 0;//平衡步兵默认上电开超电
    Referee_Data_Init();
    for(;;)
    {
		RoboControl_Struct.Dt = DWT_GetDeltaT(&RoboControl_Struct.DWT_Count);
        /*===| 如果遥控器连接 |===*/
        if(Remote_Control_Struct.If_Remote_Connect)
        {
			/*===| 遥控方式选择 |===*/
			/*===| 如果遥控器连接 |===*/
			if(Remote_Control_Struct.If_Remote_Connect)
			{
				/*===| 右拨杆拨到最下面开启键盘控制，否则是遥控器控制 |===*/
				if(Remote_Control_Struct.S1 != SW_Down && RoboControl_Struct.Robo_Enable == 0)
				{
					Robo_Restart();
					RoboControl_Struct.Controler = Joystick;
				}
				else if(Remote_Control_Struct.S1 != SW_Down) 
				{
					RoboControl_Struct.Controler = Joystick;
					RoboControl_Struct.Robo_Enable = 1;
				}
				else
				{
					RoboControl_Struct.Controler = none;
					RoboControl_Struct.Robo_Enable = 0;
					Robo_Stop();
				} 
			}
		}
        else
        {
            Robo_Stop(); 
        }
        
        /*===| 遥控方式 |===*/
        /*===| 遥控器摇杆控制 |===*/
        if(RoboControl_Struct.Controler == Joystick)
        {
            RemoteControl_Float();
            //自动跳
            if(Jump_Automatic_Fun(Chassis_Control_Struct.Chassis_Control.Chassis_Speed_Feedback)
            && Remote_Control_Struct.RC_Side < -0.7f
            && Remote_Control_Struct.RC_Right_X > 0.8f && Remote_Control_Last_Struct.RC_Right_X > 0.8f)
            {
                if(RoboControl_Struct.Chassis_State == Chassis_FOLLOW)
                {
                    RoboControl_Struct.Chassis_State = Chassis_Jump;
                    RoboControl_Struct.Chassis_Control_Flag.Chassis_Jump_FLag = 1;
                    Jump_Automatic = 0;
                }
            }
            // if(Remote_Control_Struct.If_Remote_Data_New == 1 && Remote_Control_Last_Struct.If_Remote_Data_New == 1)
            if(Remote_Control_Struct.If_Remote_Data_New == 1)
            {
//                if(Remote_ReleaseSingle_Pause) RoboControl_Struct.Controler = Customer;
                RemoteControl_Bool();
                Remote_Control_Struct.If_Remote_Data_New = 0; 
                Remote_Control_Last_Struct.If_Remote_Data_New =0;
            }
        }
        /*===| 控制参数限幅 |===*/              
		Limit_float(&RoboControl_Struct.Leg_Length,Leg_Length_Max,Leg_Length_Min);
				
        /*===| 根据底盘运动状态得到Wz |===*/  
		Get_Chassis_Wz();		
        
        /*===| 控制参数低通滤波 |===*/         
        Control_Filter();
        
        /*===| 平滑启停 |===*/    
        if(RoboControl_Struct.Robo_Enable)
            RoboControl_Struct.Smooth_Start_K += 0.00033333f;
        else 
            RoboControl_Struct.Smooth_Start_K -= 0.0007f;
        Limit_float(&RoboControl_Struct.Smooth_Start_K, 1, 0);
				
		/*===| 遥控器断连处理 |===*/
		Board_Commnuicate_Error_Ticker++;
		if(Board_Commnuicate_Error_Ticker >= 500)
        {
            Board_Commnuicate_Error_Ticker = 500;
			IF_Chassis_Online = 0;
        }	

        if(Remote_Control_Struct.If_Remote_Connect == 0 && IF_Chassis_Online == 0)
        {
            Robo_Stop();
            memset(&Remote_Control_Struct.Mouse_Speed_X, 0, 30);
        }
		
//		//电管底盘失能 机器人也失能 防止重使能关节乱动
//		if(Robo_State.power_management_chassis_output == 0)
//		{
//			Robo_Stop();
//		}
		
		osDelay(1);
	} 
}

/**
 * @brief 根据底盘运动状态得到Wz
 */
void Get_Chassis_Wz(void)
{
    /*===| 底盘关闭 |===*/
    if(RoboControl_Struct.Chassis_State == Chassis_OFF)
    {
        RoboControl_Struct.Robo_Target_Wz = 0;
    }
    /*===| 底盘跟随 WASD控制底盘转向朝向 |===*/
    else if(RoboControl_Struct.Chassis_State == Chassis_FOLLOW
    ||      RoboControl_Struct.Chassis_State == Chassis_UpStep)//上台阶准备态运控与跟随一致
    {
        if(RoboControl_Struct.Yaw_Err<90.0f&&RoboControl_Struct.Yaw_Err>-90.0f)
        {
            RoboControl_Struct.Target_Direction_Flag = 0;
        }
        else
        {
            RoboControl_Struct.Target_Direction_Flag = 1;
        }
        if(RoboControl_Struct.Target_Direction_Flag == 0)
        {
            RoboControl_Struct.Target_Direction_Err = RoboControl_Struct.Yaw_Err;
        }
        else
        {
            if(RoboControl_Struct.Yaw_Err>0.0f)
            {
                RoboControl_Struct.Target_Direction_Err = RoboControl_Struct.Yaw_Err - 180.0f;
            }
            else
            {
                RoboControl_Struct.Target_Direction_Err = RoboControl_Struct.Yaw_Err + 180.0f;
            }
            
        }
       
		PID_Position_Calculate(&RoboWz_PID_Struct, RoboControl_Struct.Target_Direction, RoboControl_Struct.Target_Direction_Err);
        RoboControl_Struct.Robo_Target_Wz = RoboWz_PID_Struct.Output;

//		RoboControl_Struct.Robo_Target_Wz = 0;
    }
    /*===| 底盘小陀螺 |===*/
    else if(RoboControl_Struct.Chassis_State == Chassis_SPIN)
    {
        /*===| 小陀螺得到Wz,每次切换正反转 |===*/
        if(RoboControl_Struct.SPIN_Direction_Flag)
        {
            RoboControl_Struct.Robo_Target_Wz = Robo_Wz_MaxSpeed;
        }                                                         
        else 
        {
            RoboControl_Struct.Robo_Target_Wz = -Robo_Wz_MaxSpeed;
        }
        /*===| 根据档位限制旋转速度，遥控器控制状态不限制 |===*/
			switch(RoboControl_Struct.Chassis_Speed_Level)
			{
				case 1:
					RoboControl_Struct.Robo_Target_Wz = RoboControl_Struct.Robo_Target_Wz*(6.0f/12.0f);
					break; 
				case 2:
					RoboControl_Struct.Robo_Target_Wz = RoboControl_Struct.Robo_Target_Wz*(7.50f/12.0f);
					break;
				case 3:
					RoboControl_Struct.Robo_Target_Wz = RoboControl_Struct.Robo_Target_Wz*(9.00f/12.0f);
					break;
				case 4:
					RoboControl_Struct.Robo_Target_Wz = RoboControl_Struct.Robo_Target_Wz*(10.5f/12.0f);
					break; 
				case 5:
					RoboControl_Struct.Robo_Target_Wz = RoboControl_Struct.Robo_Target_Wz;
					break;
			}
		
    }
}


/**
 * @brief 输入参数低通滤波
 */
void Control_Filter(void)
{
    RoboControl_Struct.Robo_Target_Vx    = 0.4f * RoboControl_Struct.Robo_Target_Vx    + (1 - 0.4f)  * RoboControl_Struct.Robo_Target_Vx_Last   ;
    RoboControl_Struct.Robo_Target_Vy    = 0.4f * RoboControl_Struct.Robo_Target_Vy    + (1 - 0.4f)  * RoboControl_Struct.Robo_Target_Vy_Last   ;
    RoboControl_Struct.Robo_Target_Wz    = 0.9f * RoboControl_Struct.Robo_Target_Wz    + (1 - 0.9f)  * RoboControl_Struct.Robo_Target_Wz_Last   ;

    RoboControl_Struct.Robo_Target_Vx_Last    =  RoboControl_Struct.Robo_Target_Vx   ;
    RoboControl_Struct.Robo_Target_Vy_Last    =  RoboControl_Struct.Robo_Target_Vy   ;              
    RoboControl_Struct.Robo_Target_Wz_Last    =  RoboControl_Struct.Robo_Target_Wz   ;
}

/**
 * @brief 遥控器控制
 */
void RemoteControl_Float(void)
{
   /*===| 底盘和云台运动控制 |===*/
   if(Remote_Control_Struct.S1 != SW_Down)
   {
		/*===| 底盘运动控制 |===*/
		switch(RoboControl_Struct.Chassis_Speed_Level)
		{
			case 1:
				RoboControl_Struct.Robo_Target_Vy = 1.4f * (Remote_Control_Struct.RC_Left_Y);
				break; 
			case 2:
				RoboControl_Struct.Robo_Target_Vy = 1.7f * (Remote_Control_Struct.RC_Left_Y);
				break;
			case 3:
				RoboControl_Struct.Robo_Target_Vy = 2.0f  * (Remote_Control_Struct.RC_Left_Y);
				break;                              
			case 4:                                 
				RoboControl_Struct.Robo_Target_Vy = 2.15f * (Remote_Control_Struct.RC_Left_Y);
				break;                              
			case 5:                                 
				RoboControl_Struct.Robo_Target_Vy = 2.30f * (Remote_Control_Struct.RC_Left_Y);
				break;
		}
        if(RoboControl_Struct.Target_Direction_Flag) RoboControl_Struct.Robo_Target_Vy = -RoboControl_Struct.Robo_Target_Vy;

	   /*===| 底盘静止状态下 以云台为正方向 左摇杆直接控制底盘全向移动 先转向再前进 与云台控制解耦 |===*/
	   if(RoboControl_Struct.Chassis_State == Chassis_FOLLOW || RoboControl_Struct.Chassis_State == Chassis_SPIN
	   || RoboControl_Struct.Chassis_State == Chassis_UpStep)//上台阶准备态运控与跟随一致
	   {
		   switch(RoboControl_Struct.Chassis_Speed_Level)
			{
				case 1:
					RoboControl_Struct.Robo_Target_Vx = 1.4f * (Remote_Control_Struct.RC_Left_X);
					break;                              
				case 2:                                 
					RoboControl_Struct.Robo_Target_Vx = 1.7f * (Remote_Control_Struct.RC_Left_X);
					break;                              
				case 3:                                 
					RoboControl_Struct.Robo_Target_Vx = 2.0f * (Remote_Control_Struct.RC_Left_X);
					break;                              
				case 4:                                 
					RoboControl_Struct.Robo_Target_Vx = 2.15f * (Remote_Control_Struct.RC_Left_X);
					break;                              
				case 5:                                 
					RoboControl_Struct.Robo_Target_Vx = 2.30f * (Remote_Control_Struct.RC_Left_X);
					break;
			}  
			
			Limit_float(&RoboControl_Struct.Robo_Target_Vx, 1.8f, -1.8f); 
	   }
	}
}

void RemoteControl_Bool(void)
{
	static uint32_t Remote_DWT_Count;
    float Dt = DWT_GetDeltaT(&Remote_DWT_Count);
    if(Dt>1.0f) Dt=0;
	
		// /*===| 滑键滑至C模式关闭所有设备 |===*/     
        // if(Remote.Mode == Remote_Mode_C && RoboControl_Struct.Robo_Enable == 1) Robo_Stop();
        
        // /*===| 重启设备 |===*/     
        // else if(Remote.Mode == Remote_Mode_N && RoboControl_Struct.Robo_Enable == 0) Robo_Restart();
		
		if((RoboControl_Struct.Robo_Enable == 1) && Remote_Control_Struct.RC_Side > 0.7f)
		{
			RoboControl_Struct.Leg_Length += 0.4f * Remote_Control_Struct.RC_Right_Y * Dt;//控制腿长
			/*===| 自定义功能-左摇杆向右 |===*/
            if(Remote_Control_Struct.RC_Left_X > 0.8f && Remote_Control_Last_Struct.RC_Left_X < 0.8f)
            {
				// /*===| 底盘跟随模式 |===*/
                // RoboControl_Struct.Chassis_State = Chassis_FOLLOW;
            }
            /*===| 自定义功能-左摇杆向左 |===*/
            else if (Remote_Control_Struct.RC_Left_X < -0.8f && Remote_Control_Last_Struct.RC_Left_X > -0.8f)
            {
				// /*===| 底盘静止模式 |===*/
                // RoboControl_Struct.Chassis_State = Chassis_STATIC;
            }
            /*===| 自定义功能-左摇杆向上 |===*/
            if      (Remote_Control_Struct.RC_Left_Y > 0.8f && Remote_Control_Last_Struct.RC_Left_Y < 0.8f)
            {

            }
            /*===| 自定义功能-左摇杆向下 |===*/
            else if (Remote_Control_Struct.RC_Left_Y < -0.8f && Remote_Control_Last_Struct.RC_Left_Y > -0.8f)
            {

            }
            /*===| 自定义功能- 右摇杆向右 |===*/
            if      (Remote_Control_Struct.RC_Right_X > 0.8f && Remote_Control_Last_Struct.RC_Right_X < 0.8f)
            {
				/*===| 速度等级+1 |===*/
                RoboControl_Struct.Chassis_Speed_Level += 1;
                if(RoboControl_Struct.Chassis_Speed_Level > 5) RoboControl_Struct.Chassis_Speed_Level = 5;
				RoboControl_Struct.Jump_Level += 1;
				if(RoboControl_Struct.Jump_Level > 3) RoboControl_Struct.Jump_Level = 3;
            }
            /*===| 自定义功能- 右摇杆向左 |===*/
            else if (Remote_Control_Struct.RC_Right_X < -0.8f && Remote_Control_Last_Struct.RC_Right_X > -0.8f)
            {
				/*===| 速度等级-1 |===*/
                RoboControl_Struct.Chassis_Speed_Level -= 1;
                if(RoboControl_Struct.Chassis_Speed_Level < 1) RoboControl_Struct.Chassis_Speed_Level = 1;
				RoboControl_Struct.Jump_Level -= 1;
				if(RoboControl_Struct.Jump_Level < 1) RoboControl_Struct.Jump_Level = 1;
            }
            /*===| 自定义功能-右摇杆向上 |===*/
            if      (Remote_Control_Struct.RC_Right_Y > 0.8f && Remote_Control_Last_Struct.RC_Right_Y < 0.8f)
            {
                /*===| 开超电 |===*/
                RoboControl_Struct.SuperCap_State = 0;
                Buzzer_Set_SoundEffect(Buzzer_SoundEffect_SuperCap_ON);
            }
            /*===| 自定义功能-右摇杆向下 |===*/
            else if (Remote_Control_Struct.RC_Right_Y < -0.8f && Remote_Control_Last_Struct.RC_Right_Y > -0.8f)
            {
                /*===| 关超电 |===*/
                RoboControl_Struct.SuperCap_State = 0;
                Buzzer_Set_SoundEffect(Buzzer_SoundEffect_SuperCap_OFF);
            }
		}
		 
		else if(Remote_Control_Struct.RC_Side < -0.7f)
		{
			 /*===| 自定义功能-左摇杆向右 |===*/
            if(Remote_Control_Struct.RC_Left_X > 0.8f && Remote_Control_Last_Struct.RC_Left_X < 0.8f)
            {
                Jump_Automatic = 1;
				Buzzer_Set_SoundEffect(Buzzer_SoundEffect_SuperCap_OFF);
            }
            /*===| 自定义功能-左摇杆向左 |===*/
            else if (Remote_Control_Struct.RC_Left_X < -0.8f && Remote_Control_Last_Struct.RC_Left_X > -0.8f)
            {
				//手动清零部分功能标志位 避免疯车
                RoboControl_Struct.Chassis_Control_Flag.Chassis_Flag_Reset = 1;
                RoboControl_Struct.Chassis_Control_Flag.Chassis_Jump_FLag = 0;
                RoboControl_Struct.Chassis_Control_Flag.Chassis_RESET_Slow_FLag = 0;
                RoboControl_Struct.Chassis_Control_Flag.Off_ground_Flag = 0;
                RoboControl_Struct.Chassis_Control_Flag.Up_Step_Flag = 0;
                Jump_Automatic = 0;
				Buzzer_Set_SoundEffect(Buzzer_SoundEffect_Chassis_Flag_Reset);
            }
            /*===| 自定义功能-左摇杆向上 |===*/
            if      (Remote_Control_Struct.RC_Left_Y > 0.8f && Remote_Control_Last_Struct.RC_Left_Y < 0.8f)
            {
				// RoboControl_Struct.If_SettingZero = 1;//设零点
            }
            /*===| 自定义功能-左摇杆向下 |===*/
            else if (Remote_Control_Struct.RC_Left_Y < -0.8f && Remote_Control_Last_Struct.RC_Left_Y > -0.8f)
            {
				// Chassis_Control_Struct.Recover_from_ground_Flag = 1;//翻倒自起功能
            }
            /*===| 自定义功能-滑轮下滑 右摇杆向右 |===*/
            if      (Remote_Control_Struct.RC_Right_X > 0.8f && Remote_Control_Last_Struct.RC_Right_X < 0.8f)
            {
				// Chassis_Control_Struct.Jump_Flag = 1;//机器人跳跃功能
                if(RoboControl_Struct.Chassis_State == Chassis_FOLLOW)
                {
                    if(Jump_Automatic == 0)
                    {
                        RoboControl_Struct.Chassis_State = Chassis_Jump;
                        RoboControl_Struct.Chassis_Control_Flag.Chassis_Jump_FLag = 1;
                    }
                }
            }
            /*===| 自定义功能-滑轮下滑 右摇杆向左 |===*/
            else if (Remote_Control_Struct.RC_Right_X < -0.8f && Remote_Control_Last_Struct.RC_Right_X > -0.8f)
            {
				RoboControl_Struct.Chassis_Control_Flag.Up_Step_Flag = 1;//机器人上台阶磕碰检测标志位
                Buzzer_Set_SoundEffect(Buzzer_SoundEffect_Chassis_UpStep);
                // RoboControl_Struct.Chassis_State = Chassis_FOLLOW;
                // RoboControl_Struct.Chassis_Control_Flag.Chassis_Jump_FLag = 0;
            }
            /*===| 自定义功能-右摇杆向上 |===*/
            if      (Remote_Control_Struct.RC_Right_Y > 0.8f && Remote_Control_Last_Struct.RC_Right_Y < 0.8f)
            {
				
            }
            /*===| 自定义功能-右摇杆向下 |===*/
            else if (Remote_Control_Struct.RC_Right_Y < -0.8f && Remote_Control_Last_Struct.RC_Right_Y > -0.8f)
            {
                // Chassis_Control_Struct.Up_Slope_Mode_Flag = 0;
                // RoboControl_Struct.If_SettingZero = 1;//设零点
            }
		}
		 /*===| 开启小陀螺 |===*/
        if(Remote_Control_Struct.S1 == SW_Up) 
		{
			if(RoboControl_Struct.Chassis_State != Chassis_SPIN)
			{
				INS_Data_Self.Yaw_Round = 0;
			}
			RoboControl_Struct.Chassis_State = Chassis_SPIN;
		}
		else
		{
			if(RoboControl_Struct.Chassis_State == Chassis_SPIN)
			{
				RoboControl_Struct.Chassis_State = Chassis_FOLLOW;
				RoboControl_Struct.SPIN_Direction_Flag = !RoboControl_Struct.SPIN_Direction_Flag;
				INS_Data_Self.Yaw_Round = 0;
			}
			
		}
} 


// /**
//  * @brief 键盘控制
//  */
// void KeyControl_Float(void)
// {
//     static uint32_t Key_DWT_Count;
//     float Dt = DWT_GetDeltaT(&Key_DWT_Count);
    
//     /*===| 键盘控制Pitch错误值过滤 |===*/
//     if(fabs(Remote.Mouse_Vy - Remote_Control_Last_Struct.Mouse_Vy) > 3.6f)
//     {
//         Remote.Mouse_Vy = 0;
//     }  
	
// 	if(Remote.Mouse_Vz>0.5f)//鼠标滚轮控制跳跃等级
// 	{
// 		Chassis_Control_Struct.Jump_Level = 1;
// 	}
// 	else if(Remote.Mouse_Vz<-0.5f)
// 	{
// 		Chassis_Control_Struct.Jump_Level = 2;
// 	}

// 	switch(RoboControl_Struct.Chassis_Speed_Level)
// 		{
// 			case 1:
// 				RoboControl_Struct.Robo_Target_Vy = 1.4f * (Remote.Keyboard_W - Remote.Keyboard_S);
// 				break;                              
// 			case 2:                                 
// 				RoboControl_Struct.Robo_Target_Vy = 1.7f * (Remote.Keyboard_W - Remote.Keyboard_S);
// 				break;                              
// 			case 3:                                 
// 				RoboControl_Struct.Robo_Target_Vy = 2.0f * (Remote.Keyboard_W - Remote.Keyboard_S);
// 				break;                              
// 			case 4:                                 
// 				RoboControl_Struct.Robo_Target_Vy = 2.15f * (Remote.Keyboard_W - Remote.Keyboard_S);
// 				break;                              
// 			case 5:                                 
// 				RoboControl_Struct.Robo_Target_Vy = 2.30f * (Remote.Keyboard_W - Remote.Keyboard_S);
// 				break;
// 		}
	
// 	RoboControl_Struct.Robo_Target_Wz = RoboControl_Struct.Robo_Target_Wz;
		
// 	/*===| 底盘静止状态下 以云台为正方向 左摇杆直接控制底盘全向移动 先转向再前进 与云台控制解耦 |===*/
//     if(RoboControl_Struct.Chassis_State == Chassis_STATIC || RoboControl_Struct.Chassis_State == Chassis_SPIN)
//     {
// 	    switch(RoboControl_Struct.Chassis_Speed_Level)
// 		{
// 			case 1:
// 				RoboControl_Struct.Robo_Target_Vx = 1.4f * (Remote.Keyboard_D - Remote.Keyboard_A);
// 				break;                              
// 			case 2:                                 
// 				RoboControl_Struct.Robo_Target_Vx = 1.7f * (Remote.Keyboard_D - Remote.Keyboard_A);
// 				break;                              
// 			case 3:                                 
// 				RoboControl_Struct.Robo_Target_Vx = 2.0f * (Remote.Keyboard_D - Remote.Keyboard_A);
// 				break;                              
// 			case 4:                                 
// 				RoboControl_Struct.Robo_Target_Vx = 2.15f * (Remote.Keyboard_D - Remote.Keyboard_A);
// 				break;                              
// 			case 5:                                 
// 				RoboControl_Struct.Robo_Target_Vx = 2.30f * (Remote.Keyboard_D - Remote.Keyboard_A);
// 				break;
// 		}
		
// 		Limit_float(&RoboControl_Struct.Robo_Target_Vx, 1.8f, -1.8f); 
//     }
// }

// void KeyControl_Bool(void) 
// {	
// 	static uint32_t Key_DWT_Count;
// 	float Dt = DWT_GetDeltaT(&Key_DWT_Count);
	
//     /*===| 按住C进入上台阶检测模式 |===*/
// 		if(Remote_Press_C)
// 		{
// 			Chassis_Control_Struct.UpStep_Dect_Flag = 1;//机器人上台阶磕碰检测标志位
// 			Buzzer_Set_SoundEffect(Buzzer_SoundEffect_Aim_ON);
// 		}
// 		else if(Remote_ReleaseSingle_C)
// 		{
// 			Chassis_Control_Struct.UpStep_Dect_Flag = 0;
// 		}
    
// 		/*===| 按Q降腿长 按E升腿长 |===*/
// 		if(!Remote_Press_Ctrl && Remote_PressSingle_E)
// 		{
// 			Chassis_Control_Struct.Leg_length_Level ++ ;
// 			if(Chassis_Control_Struct.Leg_length_Level > 5)
// 			{
// 				Chassis_Control_Struct.Leg_length_Level = 5;
// 			}
// 			switch(Chassis_Control_Struct.Leg_length_Level)
// 			{
// 				case 1:
// 					RoboControl_Struct.Leg_Length = 0.15f;
// 					break; 
// 				case 2:
// 					RoboControl_Struct.Leg_Length = 0.21f; 
// 					break;
// 				case 3:
// 					RoboControl_Struct.Leg_Length = 0.25f;
// 					break;
// 				case 4:
// 					RoboControl_Struct.Leg_Length = 0.30f;
// 					break;
// 				case 5:
// 					RoboControl_Struct.Leg_Length = 0.35f;
// 					break;
// 			}
// 		}
// 		if(!Remote_Press_Ctrl && Remote_PressSingle_Q)
// 		{
// 			Chassis_Control_Struct.Leg_length_Level -- ;
// 			if(Chassis_Control_Struct.Leg_length_Level < 1)
// 			{
// 				Chassis_Control_Struct.Leg_length_Level = 1;
// 			}
// 			switch(Chassis_Control_Struct.Leg_length_Level)
// 			{
// 				case 1:
// 					RoboControl_Struct.Leg_Length = 0.15f;
// 					break; 
// 				case 2:
// 					RoboControl_Struct.Leg_Length = 0.21f; 
// 					break;
// 				case 3:
// 					RoboControl_Struct.Leg_Length = 0.25f;
// 					break;
// 				case 4:
// 					RoboControl_Struct.Leg_Length = 0.30f;
// 					break;
// 				case 5:
// 					RoboControl_Struct.Leg_Length = 0.35f;
// 					break;
// 			}
// 		}
			
// 		/*===| Ctrl组合键 |===*/
// 		if(Remote_Press_Ctrl) 
// 		{
// 			if(Remote_PressSingle_R)
// 			{
// 				Chassis_Control_Struct.Recover_from_ground_Flag = 1;//翻倒自起功能
// 			}
// 			if(Remote_PressSingle_E)
// 			{
// 				Chassis_Control_Struct.Smooth_restand_Flag = 1;//缓起立自救功能
// 			}
// 			if(Remote_PressSingle_Q)
// 			{
// 				Chassis_Control_Struct.UpStep_Flag = 1;
// 			}				
// 			if(Remote_PressSingle_Z)
// 			{
// 				//手动清零部分功能标志位 避免疯车
// 				Chassis_Control_Struct.Recover_from_ground_Flag = 0;
// 				Chassis_Control_Struct.Recover_State    = 0;
// 				Chassis_Control_Struct.Jump_Flag        = 0;
// 				Chassis_Control_Struct.Jump_State       = 0;
// 				Chassis_Control_Struct.UpStep_Dect_Flag = 0;
// 				Chassis_Control_Struct.UpStep_Flag   	= 0;
// 				Chassis_Control_Struct.UpStep_State  	= 0;
// 			}
// 		}  
		
// 		/*===| 按鼠标中键跳跃 |===*/
// 		if(Remote_PressSingle_Mouse_M)
// 		{
// 			Chassis_Control_Struct.Jump_Flag = 1;//机器人跳跃功能
// 		}
		
// 		/*===| 按住Shift开启小陀螺 松手即停 每次松手后自动改变下次小陀螺的方向 |===*/
// 		if(Remote_Press_Shift) 
// 		{
// 			if(RoboControl_Struct.Chassis_State != Chassis_SPIN)
//             {
//                 RoboControl_Struct.Chassis_State = Chassis_SPIN;
//             }  
// 		}
// 		else if(Remote_ReleaseSingle_Shift) 
// 		{
// 			RoboControl_Struct.SPIN_Direction_Flag = !RoboControl_Struct.SPIN_Direction_Flag;
// 			RoboControl_Struct.Chassis_State = Chassis_STATIC;
// 			if(fabsf(RoboControl_Struct.Yaw_Err)<90.0f)
// 			{
// 				Chassis_Control_Struct.Chassis_Forward_Change_Flag = 0;
// 			}
// 			else
// 			{
// 				Chassis_Control_Struct.Chassis_Forward_Change_Flag = 1;
// 			}
// 		}
		
// 		/*===| 按V开关超电 |===*/
// 		if(Remote_PressSingle_V)
// 		{
// 			RoboControl_Struct.SuperCap_State = !RoboControl_Struct.SuperCap_State;
// 			if(RoboControl_Struct.SuperCap_State) Buzzer_Set_SoundEffect(Buzzer_SoundEffect_SuperCap_ON);
// 			else Buzzer_Set_SoundEffect(Buzzer_SoundEffect_SuperCap_OFF);
// 		}   
		
// 		/*===| 按F切换速度档位 |===*/
// 		if(Remote_PressSingle_F)
// 		{
// 			RoboControl_Struct.Chassis_Speed_Level++;
// 			if(RoboControl_Struct.Chassis_Speed_Level == 6) RoboControl_Struct.Chassis_Speed_Level = 1;
// 		}
		
// 		/*===| 长按B重刷UI |===*/
// 		if(Remote_Press_B)
// 		{
// 			RoboControl_Struct.Refresh_UI_Flag = 1;
// 		}
// 		else
// 		{
// 			RoboControl_Struct.Refresh_UI_Flag = 0;
// 		}
    
// 		/*===| 按Z切换底盘静止状态 |===*/
// 		if(!Remote_Press_Ctrl && Remote_PressSingle_Z)
// 		{
// 			if(RoboControl_Struct.Chassis_State != Chassis_STATIC) RoboControl_Struct.Chassis_State = Chassis_STATIC;
// 			else RoboControl_Struct.Chassis_State = Chassis_FOLLOW;
// 		} 
		
// 		/*===| 按X失能 |===*/
// 		if(Remote_PressSingle_X) 
// 		{
// 			Robo_Stop();
// 		}
		
// 		/*===| 按G重启 |===*/
// 		if(Remote_PressSingle_G || Chassis_Control_Struct.Smooth_restand_Flag == 1)
// 		{
// 			Robo_Restart();
// 		} 
// }
		

/**
 * @brief 关闭机器人
 */
void Robo_Stop(void)
{
    RoboControl_Struct.Robo_Enable = 0;

    //0:缓失能，1:直接失能
	if(Remote_Control_Struct.S2 == SW_Down && RoboControl_Struct.Chassis_State  != Chassis_OFF)
	{
	    RoboControl_Struct.Chassis_State  = Chassis_OFF_Slow;
	    // RoboControl_Struct.Chassis_State  = Chassis_OFF;
	}
	else
	{
	    RoboControl_Struct.Chassis_State  = Chassis_OFF;
	}
    RoboControl_Struct.Robo_Target_Vx = 0.0f;
    RoboControl_Struct.Robo_Target_Vy = 0.0f;
    RoboControl_Struct.Robo_Target_Wz = 0.0f;

    RoboControl_Struct.SuperCap_State = 0;
    RoboControl_Struct.Power_Limit_Flag = 0;
    RoboControl_Struct.Slow_RESET_Flag = 0;
	
}


/**
 * @brief 重启机器人
 */
void Robo_Restart(void)
{
    //电压太小不允许重启
    if(Joint_SuperCap_FeedBack_Data.SuperCap_V_x100<2300)
    {
        return;
    }


	RoboControl_Struct.Robo_Enable = 1;

	//0:LQR自起，1:PID倒地缓自起
	if(Remote_Control_Struct.S2 == SW_Down)
	{
		RoboControl_Struct.Chassis_Control_Flag.Chassis_RESET_Slow_FLag = 1;
        // Buzzer_Set_SoundEffect(Buzzer_SoundEffect_Chassis_Recover);
	}
	else
	{
		RoboControl_Struct.Chassis_Control_Flag.Chassis_RESET_Slow_FLag = 1;
		// RoboControl_Struct.Chassis_Control_Flag.Chassis_RESET_Slow_FLag = 0;
	}
	/*===| 默认模块状态 |===*/
	RoboControl_Struct.Chassis_State  = Chassis_Recover;
    RoboControl_Struct.SuperCap_State = 0;
	
	RoboControl_Struct.Leg_Length = Leg_Length_Min;
	RoboControl_Struct.Jump_Level = 1;

	INS_Data_Self.Yaw_Round  = 0;

}

