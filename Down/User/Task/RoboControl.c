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
#include "WheelLeg_LQR.h"
#include "Tof_Driver.h"
#include <math.h>   //atan2f/sqrtf

/* 当前SJ_or_Zzz_LQR=0分支的WheelLeg_LQR.h只声明了类型,这里补上定义在WheelLeg_LQR.c的全局实例 */
extern WheelLeg_LQR_StructTypeDef WheelLeg_LQR_Struct;

/*===| 机器人整体状态数据结构体 |===*/
RoboControl_StructTypeDef RoboControl_Struct;

/*===| 计算Wz的PID结构体 |===*/
PID_Struct_TypeDef RoboWz_PID_Struct;

uint16_t Board_Commnuicate_Error_Ticker;
uint8_t IF_Chassis_Online;

float Tof_Displacement_M;        // 最新估计距离，米
float Tof_Speed_M;               // d(distance)/dt，米/秒
// //开始跳跃距离
// float Jump_Displacement_Set = 0.85f;
// //距离太小,拒绝跳跃
// float Jump_Displacement_Error = 0.35f;
// //允许自动跳跃时间
// float Jump_Displacement_OK_Tim = 0.0f;
//0：正常跳跃
//1：自动跳跃
uint8_t Jump_Automatic = 0;

/*===| 底盘全向运动(自转中平移 / 先转向后前进)的中间状态 |===*/
static float   Chassis_Dir_Slow      = 0.0f;  //已平滑的目标方向(相对云台, 前=0, 左=+90°), 与 Target_Direction_Err 同向
static float   Chassis_Dir_Err_Raw   = 0.0f;  //底盘当前朝向与目标方向的真实夹角(°, 未折回±90°; 自转曲线与速度投影用它)
static uint8_t Chassis_Speed_Release = 0;     //0:还在转向, 速度锁0; 1:已进允许角度, 速度直接放行

/*===| 全向运动参数(只在本文件使用) |===*/
#define Chassis_Dir_Slew_Speed       230.0f   //目标方向相位变化率(°/s): 约两个自转周期(2*2π/8≈1.57s)走完360°
#define Chassis_Dir_Release_Angle     25.0f   //非自转时: 朝向误差≤25°才放行速度; >25°先原地转向
#define Chassis_Dir_Release_Hys       30.0f   //回差: 误差>30°重新锁住, 防止在25°门限附近反复开关
// #define Chassis_Dir_Compensation      -135.0f   //相位延迟补偿，正反转数值相反
float Chassis_Dir_Compensation_changes_Now_time = -135.0f;   //实时相位延迟补偿，正反转数值相反（-135°为理论值，45°来自加速度to速度，-180°来自神秘的LQR线性系统运算） 
#define Chassis_Speed_DeadZone         0.05f  //摇杆死区(m/s): 小于它算回中, 目标方向回到"正对云台"
// #define Chassis_Dir_Sign              (-1.0f) //摇杆X(右正)->目标方向角; 实测左右反了就把这里改成 -1.0f

//跳至最高点的时间T,可调整
#define Jump_1_to_High_Max_Time  0.17f   //s
#define Jump_2_to_High_Max_Time  0.25f  //s
#define Jump_3_to_High_Max_Time  0.33f   //s

/*===| 自动跳跃:Tof距离积分与简化起跳判据 |===*/
// Tof在近距离内出现超过此门限的突变时，视为可疑数据，用速度积分保持估计
#define Jump_Auto_Tof_Near_Range_Max_M     3.50f   //m，只对该范围内的大突变做抑制
#define Jump_Auto_Tof_Jump_Threshold_M     1.00f   //m，0~3.5m内超过此值的突变用速度积分
//允许自动跳跃的底盘速度范围(m/s):速度太低越不过去,速度太高来不及起跳
#define Jump_Auto_Speed_Min_Mps             0.40f
#define Jump_Auto_Speed_Max_Mps             3.00f
//Robo_Task单周期合法范围(s):超过认为首帧/调试暂停
#define Jump_Auto_Max_Dt_s                 0.10f

/*===| 自动跳跃距离估计状态与调试观测 |===*/
float Obj_Dis_Est = 0.0f;                   //当前障碍距离估计(m),沿车头方向为正
float Jump_Auto_Last_Tof_M = 0.0f;          //上一次被接受/用于积分起点的Tof距离(m)
uint8_t Jump_Auto_Has_Estimate = 0U;        //1:已有距离估计基准
uint8_t Jump_Auto_Using_Integration = 0U;   //1:本周期Tof无效或被突变抑制，正在用速度积分

/**
 * @brief 清空自动跳跃距离估计状态
 */
static void Jump_Auto_Clear(void)
{
    Obj_Dis_Est = 0.0f;
    Jump_Auto_Last_Tof_M = 0.0f;
    Jump_Auto_Has_Estimate = 0U;
    Jump_Auto_Using_Integration = 0U;
}

/**
 * @brief 检查是否到达自动跳跃的距离阈值
 * @param Chassis_Speed 底盘前向速度反馈(m/s,前进为正)，与传入的Tof_Displacement_M一起判断
 * @return 1:允许跳跃；0:不允许跳跃
 *
 * 以Tof_Displacement_M为当前障碍距离。若Tof_Displacement_M==0，或上一次与当前Tof
 * 都在0~Jump_Auto_Tof_Near_Range_Max_M范围内且发生超过Jump_Auto_Tof_Jump_Threshold_M
 * 的突变，则从最后一次接受的Tof距离起，用传入的Chassis_Speed积分推算当前距离：
 *     Obj_Dis_Est -= Chassis_Speed * Dt
 * 正向速度使障碍距离减小，倒车使距离增大。Tof大于该近距范围（包括从远距纠回近距）
 * 时，大突变视为正常的远距测距跳变，直接接受新的Tof值。
 */
int8_t Jump_Automatic_Fun(float Chassis_Speed)
{
    float Dt = RoboControl_Struct.Dt;
    float Tof = Tof_Displacement_M;
    float Jump_to_High_Max_Time_ = 0.0f;
    uint8_t Tof_Valid;

    if(Jump_Automatic == 0U || RoboControl_Struct.Chassis_State != Chassis_FOLLOW)
    {
        Jump_Auto_Clear();
        return 0;
    }

    if(!isfinite(Dt) || !(Dt > 0.0f) || Dt > Jump_Auto_Max_Dt_s || !isfinite(Chassis_Speed))
    {
        Jump_Auto_Clear();
        return 0;
    }

    Tof_Valid = (isfinite(Tof) && Tof > 0.0f) ? 1U : 0U;

    if(Jump_Auto_Has_Estimate == 0U)
    {
        if(Tof_Valid == 0U)
        {
            Obj_Dis_Est = 0.0f;
            return 0;
        }
        Obj_Dis_Est = Tof;
        Jump_Auto_Last_Tof_M = Tof;
        Jump_Auto_Has_Estimate = 1U;
        Jump_Auto_Using_Integration = 0U;
    }
    else
    {
        /* 每周期先按传入速度外推上一次的有效距离，Tof有效时再用它重新锚定。 */
        Obj_Dis_Est -= Chassis_Speed * Dt;
        if(!isfinite(Obj_Dis_Est))
        {
            Jump_Auto_Clear();
            return 0;
        }

        if(Tof_Valid == 0U)
        {
            /* Tof无效/为0:保持速度积分得到的估测距离。 */
            Jump_Auto_Using_Integration = 1U;
        }
        else if(Jump_Auto_Last_Tof_M <= Jump_Auto_Tof_Near_Range_Max_M
             && Tof <= Jump_Auto_Tof_Near_Range_Max_M
             && fabsf(Tof - Obj_Dis_Est) > Jump_Auto_Tof_Jump_Threshold_M)
        {
            /* 近距离内超过门限的突变:丢弃新值，继续用速度积分。 */
            Jump_Auto_Using_Integration = 1U;
        }
        else
        {
            /* 正常Tof，或大于3.5m的远距突变:直接采用Tof作为当前距离。 */
            Obj_Dis_Est = Tof;
            Jump_Auto_Last_Tof_M = Tof;
            Jump_Auto_Using_Integration = 0U;
        }
    }

    /* 速度不在可跳范围:太低越不过去,太高来不及 */
    if(Chassis_Speed < Jump_Auto_Speed_Min_Mps || Chassis_Speed > Jump_Auto_Speed_Max_Mps)
    {
        return 0;
    }

    switch (RoboControl_Struct.Jump_Level)
    {
    case 1:
        Jump_to_High_Max_Time_ = Jump_1_to_High_Max_Time;
        break;
    case 2:
        Jump_to_High_Max_Time_ = Jump_2_to_High_Max_Time;
        break;
    case 3:
        Jump_to_High_Max_Time_ = Jump_3_to_High_Max_Time;
        break;
    default:
        Jump_to_High_Max_Time_ = Jump_1_to_High_Max_Time;
        break;
    }

    /* 起跳判据:估测距离 <= 速度*到最高点的时间。 */
    if(Obj_Dis_Est > 0.0f && Obj_Dis_Est <= Chassis_Speed * Jump_to_High_Max_Time_)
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
        (void)Tof_Estimate(&Tof_Displacement_M, &Tof_Speed_M);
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
            && Remote_Control_Struct.RC_Side < -0.7f)
            //&& Remote_Control_Struct.RC_Right_X > 0.8f && Remote_Control_Last_Struct.RC_Right_X > 0.8f)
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
				
        /*===| 摇杆速度矢量 -> 底盘前向速度 + 目标朝向(必须先于 Get_Chassis_Wz) |===*/
        Get_Robo_Chassis_Speed();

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
            Remote_Control_Struct.RC_Left_X = 0;
            Remote_Control_Struct.RC_Left_Y = 0;
            Remote_Control_Struct.RC_Right_X = 0;
            Remote_Control_Struct.RC_Right_Y = 0;
            Remote_Control_Struct.Mouse_Speed_X = 0;
            Remote_Control_Struct.Mouse_Speed_Y = 0;
            Remote_Control_Struct.Mouse_Press_L = 0;
            Remote_Control_Struct.Mouse_Press_R = 0;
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
        /* @note 目标朝向已由 Get_Robo_Chassis_Speed 折算进 Target_Direction_Err(折回±90°, 就近对准),
         *       这里只需要让 Wz 环把它拉到 0, 不再需要 Target_Direction_Flag 的 0/180 判断。
         *       保持 Target_Direction 恒为 0, 与 WheelLeg_LQR 里
         *       (Target_Direction - Target_Direction_Err) 的用法保持一致。 */
        RoboControl_Struct.Target_Direction_Flag = 0;

		PID_Position_Calculate(&RoboWz_PID_Struct, RoboControl_Struct.Target_Direction, RoboControl_Struct.Target_Direction_Err);
        RoboControl_Struct.Robo_Target_Wz = RoboWz_PID_Struct.Output;

//		RoboControl_Struct.Robo_Target_Wz = 0;
    }
    /*===| 底盘小陀螺 |===*/
    else if(RoboControl_Struct.Chassis_State == Chassis_SPIN)
    {
        /*===| 小陀螺变速旋转: Wz = 平移量 - 幅值*cos(2*目标方向夹角) |===*/
        /* @note 夹角取 Chassis_Dir_Err_Raw = 底盘朝向与"摇杆目标速度方向"的夹角(°), 乘2后:
         * @note   对准目标方向(0°)与反向对准(±180°) -> 平移量-幅值 = 7.5 rad/s(最慢);
         * @note   ±90°(速度投影为0, 只能侧向) -> 平移量+幅值 = 13.5 rad/s(最快)。
         * @note 这样底盘在"能出力前进"的角度段放慢, 在"只能侧向"的角度段加快, 配合
         * @note Robo_Chassis_Speed 的 ±投影, 就得到自转中的全向平移。
         * @note SPIN_Direction_Flag 仍只决定整体旋转方向(每次切换正反转), 不改变本曲线形状。 */
        RoboControl_Struct.Target_Direction_Flag = 0;
        float SPIN_Wz_Target = Robo_Wz_MidSpeed
                             - Robo_Wz_MaxMinSpeed * arm_cos_f32(2.0f * Chassis_Dir_Err_Raw * Angle2Radain);
        if(RoboControl_Struct.SPIN_Direction_Flag)
        {
            RoboControl_Struct.Robo_Target_Wz = SPIN_Wz_Target;
        }                                                         
        else 
        {
            RoboControl_Struct.Robo_Target_Wz = -SPIN_Wz_Target;
        }
        /*===| 根据档位限制旋转速度，遥控器控制状态不限制 |===*/
			switch(RoboControl_Struct.Chassis_Speed_Level)
			{
				case 1:
					RoboControl_Struct.Robo_Target_Wz = RoboControl_Struct.Robo_Target_Wz*0.5f;
					break; 
				case 2:
					RoboControl_Struct.Robo_Target_Wz = RoboControl_Struct.Robo_Target_Wz*0.625f;
					break;
				case 3:
					RoboControl_Struct.Robo_Target_Wz = RoboControl_Struct.Robo_Target_Wz*0.75f;
					break;
				case 4:
					RoboControl_Struct.Robo_Target_Wz = RoboControl_Struct.Robo_Target_Wz*0.85;
					break; 
				case 5:
					RoboControl_Struct.Robo_Target_Wz = RoboControl_Struct.Robo_Target_Wz;
					break;
			}
		
    }
}

/**
 * @brief 摇杆速度矢量(云台系 Vx右/Vy前) -> 底盘前向速度 + 目标朝向
 * @note  1. 摇杆方向(相对云台: 前=0°, 摇杆向右为正角; 正角对应车头该往哪边转由 Chassis_Dir_Sign 标定);
 * @note     摇杆回中时目标方向回到"正对云台";
 * @note  2. 自转时目标方向的相位限速平滑(约两个自转周期走完360°), 不自转时直接跟随;
 * @note  3. 夹角折回 ±90° 交给 Wz 环 => 最小角度转向: 正对或倒着走, 取更近的一侧;
 * @note  4. 前进速度 = |V|*cos(夹角) 投影到本车前进轴, 天然带正负号;
 * @note  5. 非自转时夹角 >25° 先原地转向(速度锁0), ≤25° 后把目标速度直接给出去(不做斜坡);
 * @note  6. 自转时不再设门限, 速度随 夹角 自动 ± 交替, 叠加自转即"边转边按摇杆方向平移"。
 */
void Get_Robo_Chassis_Speed(void)
{
    float Vx = RoboControl_Struct.Robo_Target_Vx;   //云台系: 右为正
    float Vy = RoboControl_Struct.Robo_Target_Vy;   //云台系: 前为正
    float V_Mag = sqrtf(Vx * Vx + Vy * Vy);
    float Dir_Stick = 0.0f;
    float Angle_Err = 0.0f;
    float Speed_Cmd = 0.0f;

    /*===| 1. 摇杆 -> 目标方向(相对云台: 前=0°, 摇杆向右为正角) |===*/
    if(V_Mag > Chassis_Speed_DeadZone)
    {
        if(RoboControl_Struct.Chassis_State == Chassis_SPIN)
        Dir_Stick = atan2f(-1.0f * Vx, Vy) * Radain2Angle+Chassis_Dir_Compensation_changes_Now_time*(RoboControl_Struct.SPIN_Direction_Flag?1:-1);
        else
        Dir_Stick = atan2f(-1.0f * Vx, Vy) * Radain2Angle;
    }
    else
    {
        /*摇杆回中: 不驱动, 目标方向回到"正对云台";
         *取正方向还是反方向, 由下面 ±90° 折回按最小角度自动选择*/
        V_Mag     = 0.0f;
        Dir_Stick = 0.0f;
    }

    /*===| 2. 目标方向相位: 自转时限速平滑(约两个自转周期走完360°), 不自转直接跟随 |===*/
    if(RoboControl_Struct.Chassis_State == Chassis_SPIN)
    {
        //限制Chassis_Dir_Slow变化速度和最小弧方向改变
        Angle_Err = Dir_Stick - Chassis_Dir_Slow;
        while(Angle_Err >  180.0f) Angle_Err -= 360.0f;
        while(Angle_Err < -180.0f) Angle_Err += 360.0f;
        Limit_float(&Angle_Err, Chassis_Dir_Slew_Speed * RoboControl_Struct.Dt,
                               -Chassis_Dir_Slew_Speed * RoboControl_Struct.Dt);
        Chassis_Dir_Slow += Angle_Err;
        while(Chassis_Dir_Slow >  180.0f) Chassis_Dir_Slow -= 360.0f;
        while(Chassis_Dir_Slow < -180.0f) Chassis_Dir_Slow += 360.0f;
    }
    else
    {
        /*非自转: 目标方向直接跟随摇杆(回中即 0°), 不做过渡*/
        Chassis_Dir_Slow = Dir_Stick;
    }

    /*===| 3. "当前朝向 - 目标方向"(与 Wz PID / LQR 里 Target_Direction_Err 的约定一致) |===*/
    Chassis_Dir_Err_Raw = RoboControl_Struct.Yaw_Err - Chassis_Dir_Slow;
    while(Chassis_Dir_Err_Raw >  180.0f) Chassis_Dir_Err_Raw -= 360.0f;
    while(Chassis_Dir_Err_Raw < -180.0f) Chassis_Dir_Err_Raw += 360.0f;

    /*===| 4. 折回 ±90°: 最小角度转向(正对或倒着走, 取更近的一侧), 交给 Wz 环 |===*/
    Angle_Err = Chassis_Dir_Err_Raw;
    if(Angle_Err >  90.0f) Angle_Err -= 180.0f;
    if(Angle_Err < -90.0f) Angle_Err += 180.0f;
    RoboControl_Struct.Target_Direction_Err = Angle_Err;

    /*===| 5. 前进速度: 投影到本车前进轴(cos 为偶函数, 倒着走时自然为负) |===*/
    Speed_Cmd = V_Mag * arm_cos_f32(Chassis_Dir_Err_Raw * Angle2Radain);

    if(RoboControl_Struct.Chassis_State == Chassis_SPIN
    || RoboControl_Struct.Chassis_State == Chassis_Jump)
    {
        /*自转/空中: 直接按投影给速度(空中保持原有动量, 不做"先转向"门限)*/
        RoboControl_Struct.Robo_Chassis_Speed = Speed_Cmd;
        Chassis_Speed_Release = 1;
    }
    else if(RoboControl_Struct.Chassis_State == Chassis_FOLLOW
         || RoboControl_Struct.Chassis_State == Chassis_UpStep)
    {
        /*非自转: 朝向误差 >25° 先原地转向(速度锁0); ≤25° 后把目标速度直接给出去(不做斜坡)*/
        float Abs_Err = fabsf(RoboControl_Struct.Target_Direction_Err);
        if     (Abs_Err <= Chassis_Dir_Release_Angle) Chassis_Speed_Release = 1;
        else if(Abs_Err >= Chassis_Dir_Release_Hys)   Chassis_Speed_Release = 0;

        RoboControl_Struct.Robo_Chassis_Speed = Chassis_Speed_Release ? (Speed_Cmd) : 0.0f;
    }
    else
    {
        RoboControl_Struct.Robo_Chassis_Speed = 0.0f;
        Chassis_Speed_Release = 0;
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
	   if((RoboControl_Struct.Chassis_State == Chassis_FOLLOW
       || RoboControl_Struct.Chassis_State == Chassis_SPIN
	   || RoboControl_Struct.Chassis_State == Chassis_UpStep)
       && Remote_Control_Struct.RC_Side<0.7f&&Remote_Control_Struct.RC_Side>-0.7f)//上台阶准备态运控与跟随一致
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
				// INS_Data_Self.Yaw_Round = 0;
			}
			RoboControl_Struct.Chassis_State = Chassis_SPIN;
		}
		else
		{
			if(RoboControl_Struct.Chassis_State == Chassis_SPIN)
			{
				RoboControl_Struct.Chassis_State = Chassis_FOLLOW;
				RoboControl_Struct.SPIN_Direction_Flag = !RoboControl_Struct.SPIN_Direction_Flag;
				// INS_Data_Self.Yaw_Round = 0;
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

	// INS_Data_Self.Yaw_Round  = 0;

}
