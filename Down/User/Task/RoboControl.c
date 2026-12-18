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
#include <math.h>   //atan2f/sqrtf

/* 当前SJ_or_Zzz_LQR=0分支的WheelLeg_LQR.h只声明了类型,这里补上定义在WheelLeg_LQR.c的全局实例 */
extern WheelLeg_LQR_StructTypeDef WheelLeg_LQR_Struct;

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
#define Jump_1_to_High_Max_Time  0.27f   //s
#define Jump_2_to_High_Max_Time  0.38f  //s
#define Jump_3_to_High_Max_Time  0.5f   //s

/*===| 自动跳跃:障碍距离估计参数 |===*/
//ToF量测噪声方差(m²):模块自身约±2cm,叠加装配俯仰与地面不平整后取(0.1m)²
#define Jump_Auto_KF_R				0.0100f
//预测过程噪声方差(m²/周期):主要来自底盘速度误差与轮胎打滑,1kHz下取1e-4
#define Jump_Auto_KF_Q				0.0001f
//新息门限(m):初始化阶段|ToF延迟补偿值-预测值|超过该值时不融合,只按运动增量融合递推
#define Jump_Auto_KF_Gate_M			0.40f
//ToF量测延迟(s):Tof_Displacement_M对应的是该延迟之前的障碍距离
//默认取百毫秒量级(200ms);实测后按实际延迟修改,代码内最长使用0.70s
float Jump_Auto_Tof_Delay_s = 0.20f;
//可信测距范围(m):超出认为数据无效(无障碍物时ToF会出现极大或极小的值)
#define Jump_Auto_Tof_Min_M			0.16f
#define Jump_Auto_Tof_Max_M			3.00f
//允许自动跳跃的底盘速度范围(m/s):速度太低越不过去,速度太高来不及起跳
#define Jump_Auto_Speed_Min			0.40f
#define Jump_Auto_Speed_Max			3.00f
//进入自动跳时允许的当前估计障碍距离(m):由操作手保证;不满足则退出并报警一次
#define Jump_Auto_Entry_Max_M		1.50f
//ToF初始化阶段最长时间(s):低于1s,到时立即锁定当前估计并切换到速度卡尔曼融合跟踪
#define Jump_Auto_Acquire_Time_s	0.25f
//后退检测:轮速反馈<-0.15m/s或相对进入点后退超过0.01m时立即停用ToF
#define Jump_Auto_Reverse_Speed_Mps			(-0.15f)
#define Jump_Auto_Reverse_Displacement_M	0.01f
/*===| 运动速度卡尔曼滤波:状态为底盘前进速度v(m/s) |===*/
//轮端速度量测噪声方差((m/s)²):轮位移增量/Dt的正常量测噪声
#define Jump_Auto_Vel_R_Wheel			0.0050f
//Chassis_Speed量测噪声方差((m/s)²):该值已经是WheelLeg_LQR速度KF的输出,只作低频修正
#define Jump_Auto_Vel_R_Chassis			0.0100f
//加速度计未建模加速度的标准差(m/s²),每周期给速度方差增加(sigma*dt)²
#define Jump_Auto_Vel_Accel_Noise_Mps2	2.00f
//轮端/Chassis_Speed新息平方门限(4σ):超过认为该量测本周期不可信(典型为轮端打滑)
#define Jump_Auto_Vel_Gate_Chi			16.0f
//速度KF首次建立/重置后的速度方差((m/s)²),相当于初值标准差0.2m/s
#define Jump_Auto_Vel_P_Init			0.0400f
//Acceleration_Y输入限幅(m/s²):防止碰撞尖峰/异常值破坏速度预测
#define Jump_Auto_Vel_Accel_Max_Mps2	20.0f
//融合位移历史缓冲区:约1ms/次时可回看约1.024s,用于补偿百毫秒级ToF延迟
#define Jump_Auto_History_Size			1024U
#define Jump_Auto_History_Mask			(Jump_Auto_History_Size - 1U)
#define Jump_Auto_Tof_Delay_Max_s		0.70f
//原始轮位移连续性保护:实际前进速度上限+允许裕量,用于识别轮位移基准重置/数据跳变
#define Jump_Auto_Odo_Max_Speed_Mps		6.0f
#define Jump_Auto_Odo_Jump_Margin_M		0.02f
//Robo_Task单周期合法范围(s):与旧实现一致,超过认为首帧/调试暂停
#define Jump_Auto_Max_Dt_s				0.10f

/**
 * @brief 检查是否到达自动跳跃的距离阈值
 * @note 只有Jump_Automatic=1时并且根据速度估计距离可成功跳跃障碍时可以返回1
 * @note 原理：跳至最高点的时间T约为定值，那么距离障碍Chassis_Speed*T时跳跃，在跳跃的最高点正下方为障碍物(成功越过的概率最大)
 * @note 进入条件:当前障碍距离估计<1.5m且ToF在可信范围内,否则退出自动跳并报警一次
 * @note 阶段1(ToF初始化,最多0.25s):用融合位移历史把延迟的ToF外推到当前时刻,再送一维KF
 *       D_now = Tof_Displacement_M + s(t-ToF延迟) - s(t)
 *       s(t)为速度KF融合轮位移/Chassis_Speed/Acceleration_Y后积分得到的位移(前进为正)
 * @note 运动速度卡尔曼滤波:x=[v]. 用Acceleration_Y预测v,用轮端速度Odo_Delta/Dt和传入的Chassis_Speed作量测
 *       新息超过4σ时判为打滑/离群并跳过对应量测,由惯性预测和另一可靠量测维持速度估计
 *       融合位移由滤波后的速度积分得到,不再固定依赖轮位移
 * @note 阶段2(融合跟踪):一旦检测到后退或初始化超时,不再使用ToF
 *       障碍距离按融合位移增量递推:D_now = D_prev - ds_fused,后退时距离自然增大
 * @note 判据与原实现一致:估计距离 <= Chassis_Speed*Jump_to_High_Max_Time 时允许起跳
 *
 * @param Chassis_Speed-----Chassis_Control_Struct.Chassis_Control.Chassis_Speed_Feedback
 *
 * @return 1:允许跳跃
 * @return 0:不允许跳跃
 */
/*===| 自动跳跃距离估计状态与调试观测 |===*/
typedef enum
{
    Jump_Auto_State_Idle = 0,	//空闲
    Jump_Auto_State_Acquire,	//用延迟补偿后的ToF做短时初始化
    Jump_Auto_State_Track		//用速度卡尔曼融合连续跟踪障碍距离
} Jump_Auto_State_EnumTypedef;

Jump_Auto_State_EnumTypedef Jump_Auto_State = Jump_Auto_State_Idle;
uint8_t Kf_Init = 0U;				//1:已有当前障碍距离锚点
float Obj_Dis_Est = 0.0f;			//当前障碍距离估计(m),沿车头方向为正
float Obj_Dis_Var = 0.0f;			//ToF初始化阶段KF距离估计方差(m²)
float Jump_Auto_Acquire_Tim = 0.0f;	//ToF初始化已用时间(s)
float Jump_Auto_Last_Measure = 0.0f;	//最近一次延迟补偿后的ToF当前距离(m)
uint16_t Jump_Auto_Update_Count = 0U;	//ToF初始化阶段接受的KF更新次数
float Jump_Auto_Vel_Est = 0.0f;			//速度KF估计(m/s,前进为正,调试用)
float Jump_Auto_Vel_Var = 0.0f;			//速度KF方差((m/s)²,调试用)
float Jump_Auto_Wheel_Innovation_Mps = 0.0f;	//轮端速度新息(m/s,调试用)
float Jump_Auto_Chassis_Innovation_Mps = 0.0f;	//Chassis_Speed新息(m/s,调试用)
uint8_t Jump_Auto_Wheel_Usable = 0U;	//1:本周期轮端新息通过4σ门限
uint8_t Jump_Auto_Chassis_Usable = 0U;	//1:本周期Chassis_Speed新息通过4σ门限

/*===| 融合位移历史(即使未开自动跳也持续记录,保证进入瞬间即可回看) |===*/
static float Jump_Auto_Motion_History[Jump_Auto_History_Size];	//m,前进为正
static uint32_t Jump_Auto_Time_History_us[Jump_Auto_History_Size];	//微秒时间戳
static uint16_t Jump_Auto_History_Head = 0U;	//下一个写入位置
static uint16_t Jump_Auto_History_Count = 0U;
static uint32_t Jump_Auto_Odo_Time_us = 0U;
static float Jump_Auto_Last_Recorded_Odo = 0.0f;
static uint8_t Jump_Auto_History_Valid = 0U;
static float Jump_Auto_Fused_Displacement = 0.0f;	//速度KF融合后积分得到的累计位移(m)

/*===| 当前估计过程使用的融合位移基准 |===*/
static float Jump_Auto_Last_Motion = 0.0f;
static float Jump_Auto_Entry_Motion = 0.0f;

/**
 * @brief 读取并限制ToF延迟标定值
 */
static float Jump_Auto_Get_Tof_Delay(void)
{
    float Delay_s = Jump_Auto_Tof_Delay_s;

    if(!isfinite(Delay_s) || Delay_s < 0.0f)
    {
        Delay_s = 0.0f;
    }
    if(Delay_s > Jump_Auto_Tof_Delay_Max_s)
    {
        Delay_s = Jump_Auto_Tof_Delay_Max_s;
    }
    return Delay_s;
}

/**
 * @brief 清空融合位移历史(不重置微秒时间轴)
 */
static void Jump_Auto_History_Clear(void)
{
    Jump_Auto_History_Head = 0U;
    Jump_Auto_History_Count = 0U;
    Jump_Auto_History_Valid = 0U;
}

/**
 * @brief 用速度KF融合轮位移速度、Chassis_Speed和加速度,并记录融合位移与时间戳
 * @param Odo_Dis 当前轮位移(m,前进为正)
 * @param Chassis_Speed 当前底盘前向速度反馈(m/s,由WheelLeg_LQR速度KF传入)
 * @param Acceleration_Y 当前底盘前向加速度(m/s²,与WheelLeg_LQR速度KF使用的是同一个量)
 * @param Dt 本周期(s)
 * @return 1:本周期与上一记录连续; 0:检测到原始轮位移跳变,已重启融合位移
 */
static uint8_t Jump_Auto_History_Update(float Odo_Dis, float Chassis_Speed, float Acceleration_Y, float Dt)
{
    uint32_t Dt_us;
    uint8_t Continuous = 1U;
    float Odo_Delta;
    float Odo_Speed;
    float Max_Delta_Dis;
    float Accel;
    float Vel_Predict;
    float Vel_Var_Predict;
    float Innovation;
    float Innovation_Var;
    float K;
    uint8_t Wheel_Usable;
    uint8_t Chassis_Usable;

    if(Jump_Auto_History_Valid == 0U)
    {
        Jump_Auto_History_Head = 0U;
        Jump_Auto_History_Count = 0U;
        Jump_Auto_Last_Recorded_Odo = Odo_Dis;
        Jump_Auto_Fused_Displacement = Odo_Dis;
        Jump_Auto_Vel_Est = Chassis_Speed;
        Jump_Auto_Vel_Var = Jump_Auto_Vel_P_Init;
        Jump_Auto_Wheel_Innovation_Mps = 0.0f;
        Jump_Auto_Chassis_Innovation_Mps = 0.0f;
        Jump_Auto_Wheel_Usable = 0U;
        Jump_Auto_Chassis_Usable = 0U;
        Jump_Auto_History_Valid = 1U;
    }
    else
    {
        Odo_Delta = Odo_Dis - Jump_Auto_Last_Recorded_Odo;
        Max_Delta_Dis = Jump_Auto_Odo_Max_Speed_Mps * Dt + Jump_Auto_Odo_Jump_Margin_M;

        if(!isfinite(Odo_Delta) || fabsf(Odo_Delta) > Max_Delta_Dis)
        {
            //轮位移基准重置/数据跳变:丢弃旧片段,只用当前轮位移重启融合位移与速度KF
            Jump_Auto_History_Head = 0U;
            Jump_Auto_History_Count = 0U;
            Jump_Auto_Fused_Displacement = Odo_Dis;
            Jump_Auto_Vel_Est = Chassis_Speed;
            Jump_Auto_Vel_Var = Jump_Auto_Vel_P_Init;
            Jump_Auto_Wheel_Innovation_Mps = 0.0f;
            Jump_Auto_Chassis_Innovation_Mps = 0.0f;
            Jump_Auto_Wheel_Usable = 0U;
            Jump_Auto_Chassis_Usable = 0U;
            Continuous = 0U;
        }
        else
        {
            /*===| 1.预测:以加速度为控制输入,给未建模加速度留过程噪声 ===*/
            Accel = Acceleration_Y;
            if(!isfinite(Accel))
            {
                Accel = 0.0f;
            }
            if(Accel > Jump_Auto_Vel_Accel_Max_Mps2)
            {
                Accel = Jump_Auto_Vel_Accel_Max_Mps2;
            }
            if(Accel < -Jump_Auto_Vel_Accel_Max_Mps2)
            {
                Accel = -Jump_Auto_Vel_Accel_Max_Mps2;
            }
            Vel_Predict = Jump_Auto_Vel_Est + Accel * Dt;
            Vel_Var_Predict = Jump_Auto_Vel_Var
                            + (Jump_Auto_Vel_Accel_Noise_Mps2 * Dt) * (Jump_Auto_Vel_Accel_Noise_Mps2 * Dt);

            /*===| 2.两个速度量测都先对预测值做新息门限,避免受打滑污染的速度拉偏状态 ===*/
            Odo_Speed = Odo_Delta / Dt;
            Jump_Auto_Wheel_Innovation_Mps = Odo_Speed - Vel_Predict;
            Jump_Auto_Chassis_Innovation_Mps = Chassis_Speed - Vel_Predict;
            Innovation_Var = Vel_Var_Predict + Jump_Auto_Vel_R_Wheel;
            Wheel_Usable = (isfinite(Jump_Auto_Wheel_Innovation_Mps)
                         && Jump_Auto_Wheel_Innovation_Mps * Jump_Auto_Wheel_Innovation_Mps
                            <= Jump_Auto_Vel_Gate_Chi * Innovation_Var) ? 1U : 0U;
            Innovation_Var = Vel_Var_Predict + Jump_Auto_Vel_R_Chassis;
            Chassis_Usable = (isfinite(Jump_Auto_Chassis_Innovation_Mps)
                           && Jump_Auto_Chassis_Innovation_Mps * Jump_Auto_Chassis_Innovation_Mps
                              <= Jump_Auto_Vel_Gate_Chi * Innovation_Var) ? 1U : 0U;
            Jump_Auto_Wheel_Usable = Wheel_Usable;
            Jump_Auto_Chassis_Usable = Chassis_Usable;

            /*===| 3.标量Kalman量测更新:先用Chassis_Speed修正低频速度,再用轮端速度校正 ===*/
            Jump_Auto_Vel_Est = Vel_Predict;
            Jump_Auto_Vel_Var = Vel_Var_Predict;
            if(Chassis_Usable != 0U)
            {
                Innovation_Var = Jump_Auto_Vel_Var + Jump_Auto_Vel_R_Chassis;
                K = Jump_Auto_Vel_Var / Innovation_Var;
                Innovation = Chassis_Speed - Jump_Auto_Vel_Est;
                Jump_Auto_Vel_Est += K * Innovation;
                Jump_Auto_Vel_Var = (1.0f - K) * Jump_Auto_Vel_Var;
            }
            if(Wheel_Usable != 0U)
            {
                Innovation_Var = Jump_Auto_Vel_Var + Jump_Auto_Vel_R_Wheel;
                K = Jump_Auto_Vel_Var / Innovation_Var;
                Innovation = Odo_Speed - Jump_Auto_Vel_Est;
                Jump_Auto_Vel_Est += K * Innovation;
                Jump_Auto_Vel_Var = (1.0f - K) * Jump_Auto_Vel_Var;
            }
            if(!isfinite(Jump_Auto_Vel_Est) || !isfinite(Jump_Auto_Vel_Var) || Jump_Auto_Vel_Var < 0.0f)
            {
                Jump_Auto_Vel_Est = Chassis_Speed;
                Jump_Auto_Vel_Var = Jump_Auto_Vel_P_Init;
            }

            /*===| 4.用滤波后的速度积分得到本周期融合位移 ===*/
            Jump_Auto_Fused_Displacement += Jump_Auto_Vel_Est * Dt;
        }
        Jump_Auto_Last_Recorded_Odo = Odo_Dis;
    }

    Dt_us = (uint32_t)(Dt * 1000000.0f + 0.5f);
    if(Dt_us == 0U)
    {
        Dt_us = 1U;
    }
    Jump_Auto_Odo_Time_us += Dt_us;
    Jump_Auto_Motion_History[Jump_Auto_History_Head] = Jump_Auto_Fused_Displacement;
    Jump_Auto_Time_History_us[Jump_Auto_History_Head] = Jump_Auto_Odo_Time_us;
    Jump_Auto_History_Head = (uint16_t)((Jump_Auto_History_Head + 1U) & Jump_Auto_History_Mask);
    if(Jump_Auto_History_Count < Jump_Auto_History_Size)
    {
        Jump_Auto_History_Count++;
    }
    return Continuous;
}

/**
 * @brief 查Delay_s秒之前的融合位移,时间戳之间线性插值
 * @return 1:历史覆盖该延迟; 0:历史不足/尚未记录
 */
static uint8_t Jump_Auto_History_Get_Ago(float Delay_s, float *Motion_Dis_Ago)
{
    uint32_t Delay_us;
    uint32_t Now_us;
    uint32_t Prev_Age_us;
    uint32_t Age_us;
    uint16_t Newest_Index;
    uint16_t Oldest_Index;
    uint16_t Index;
    uint16_t Offset;
    float Prev_Dis;
    float Ratio;

    if(Motion_Dis_Ago == NULL || Jump_Auto_History_Count == 0U)
    {
        return 0U;
    }

    Delay_us = (uint32_t)(Delay_s * 1000000.0f + 0.5f);
    Now_us = Jump_Auto_Odo_Time_us;
    Newest_Index = (uint16_t)((Jump_Auto_History_Head + Jump_Auto_History_Size - 1U) & Jump_Auto_History_Mask);
    if(Delay_us == 0U)
    {
        *Motion_Dis_Ago = Jump_Auto_Motion_History[Newest_Index];
        return 1U;
    }

    Oldest_Index = (uint16_t)((Jump_Auto_History_Head + Jump_Auto_History_Size - Jump_Auto_History_Count) & Jump_Auto_History_Mask);
    if((uint32_t)(Now_us - Jump_Auto_Time_History_us[Oldest_Index]) < Delay_us)
    {
        return 0U;
    }

    Prev_Age_us = (uint32_t)(Now_us - Jump_Auto_Time_History_us[Newest_Index]);
    Prev_Dis = Jump_Auto_Motion_History[Newest_Index];
    for(Offset = 1U; Offset < Jump_Auto_History_Count; Offset++)
    {
        Index = (uint16_t)((Jump_Auto_History_Head + Jump_Auto_History_Size - 1U - Offset) & Jump_Auto_History_Mask);
        Age_us = (uint32_t)(Now_us - Jump_Auto_Time_History_us[Index]);
        if(Age_us >= Delay_us)
        {
            Ratio = (float)(Delay_us - Prev_Age_us) / (float)(Age_us - Prev_Age_us);
            *Motion_Dis_Ago = Prev_Dis + (Jump_Auto_Motion_History[Index] - Prev_Dis) * Ratio;
            return 1U;
        }
        Prev_Age_us = Age_us;
        Prev_Dis = Jump_Auto_Motion_History[Index];
    }
    return 0U;
}

/**
 * @brief 清空自动跳跃距离估计器(保留融合位移历史供下次进入使用)
 */
static void Jump_Auto_Estimate_Clear(void)
{
    Jump_Auto_State = Jump_Auto_State_Idle;
    Kf_Init = 0U;
    Obj_Dis_Est = 0.0f;
    Obj_Dis_Var = 0.0f;
    Jump_Auto_Acquire_Tim = 0.0f;
    Jump_Auto_Last_Measure = 0.0f;
    Jump_Auto_Update_Count = 0U;
    Jump_Auto_Last_Motion = 0.0f;
    Jump_Auto_Entry_Motion = 0.0f;
}

/**
 * @brief 退出自动跳跃并报警一次;Jump_Automatic清零后后续周期不会重复触发
 */
static void Jump_Auto_Abort_With_Alarm(void)
{
    Jump_Automatic = 0U;
    Jump_Auto_Estimate_Clear();
    Buzzer_Set_SoundEffect(Buzzer_SoundEffect_SuperCap_Undervoltage);
}

int8_t Jump_Automatic_Fun(float Chassis_Speed)
{
    float Dt = RoboControl_Struct.Dt;			//本周期采样时间(s),由Robo_Task统一更新
    float Odo_Dis = WheelLeg_LQR_Struct.Wheel_Displacement_Feedback;	//m,前进为正
    float Raw_Tof = Tof_Displacement_M;			//m,异步UART更新的原始ToF
    float Accel_Y = Chassis_Control_Struct.Chassis_Control.Acceleration_Y;	//m/s²,前向加速度
    float Tof_Delay_s;
    float Motion_Dis_Ago;
    float Motion_Dis;
    float Motion_Delta;
    float Max_Motion_Delta;
    float Obj_Dis_Measure;
    float Obj_Dis_Predict;
    float Obj_Dis_Innovation;
    float Obj_Dis_K;
    float Jump_to_High_Max_Time_ = 0.0f;
    uint8_t Odo_Continuous = 1U;
    uint8_t Measure_Valid;
    uint8_t Reverse_Detected;

    /*===| 运动融合/历史与自动跳开关无关:进入前也要记录,才能回看ToF延迟期间的融合位移 ===*/
    if(RoboControl_Struct.Chassis_State == Chassis_FOLLOW
    && isfinite(Dt) && Dt > 0.0f && Dt <= Jump_Auto_Max_Dt_s
    && isfinite(Odo_Dis) && isfinite(Chassis_Speed))
    {
        Odo_Continuous = Jump_Auto_History_Update(Odo_Dis, Chassis_Speed, Accel_Y, Dt);
    }
    else
    {
        Jump_Auto_History_Clear();
        Odo_Continuous = 0U;
    }
    Motion_Dis = Jump_Auto_Fused_Displacement;

    /*===| 未开自动跳跃:清估计状态,下次进入重新初始化 |===*/
    if(Jump_Automatic == 0U)
    {
        Jump_Auto_Estimate_Clear();
        return 0;
    }

    /*===| 只在FOLLOW(正常轮式行驶)下使用里程计;状态切换后重新开始 ===*/
    if(RoboControl_Struct.Chassis_State != Chassis_FOLLOW)
    {
        Jump_Auto_Estimate_Clear();
        return 0;
    }

    /*===| 采样周期无效(首帧/调试暂停):本周期不预测也不判断,下次有效周期重新校验进入条件 |===*/
    if(!isfinite(Dt) || !(Dt > 0.0f) || !(Dt <= Jump_Auto_Max_Dt_s))
    {
        Jump_Auto_Estimate_Clear();
        return 0;
    }

    /*===| 底盘速度/轮位移必须有限,否则退出自动跳并报警一次 ===*/
    if(!isfinite(Chassis_Speed) || !isfinite(Odo_Dis))
    {
        Jump_Auto_Abort_With_Alarm();
        return 0;
    }

    /*===| 轮位移基准跳变只允许发生在空闲准备阶段;估计中跳变则退出 ===*/
    if(Jump_Auto_State != Jump_Auto_State_Idle && Odo_Continuous == 0U)
    {
        Jump_Auto_Abort_With_Alarm();
        return 0;
    }

    Tof_Delay_s = Jump_Auto_Get_Tof_Delay();

    /*===| 阶段1:进入自动跳,用当前可信ToF+轮位移历史补偿延迟,确定当前障碍距离 ===*/
    if(Jump_Auto_State == Jump_Auto_State_Idle)
    {
        Measure_Valid = 1U;
        if(!isfinite(Raw_Tof)
        || Raw_Tof < Jump_Auto_Tof_Min_M || Raw_Tof > Jump_Auto_Tof_Max_M)
        {
            Measure_Valid = 0U;
        }
        if(Measure_Valid == 0U)
        {
            Jump_Auto_Abort_With_Alarm();
            return 0;
        }

        //必须已有覆盖整个ToF延迟的融合位移历史,才能把旧距离外推到当前时刻
        if(Jump_Auto_History_Get_Ago(Tof_Delay_s, &Motion_Dis_Ago) == 0U)
        {
            return 0;
        }
        //D_now = D_tof(t-delay) + s_fused(t-delay) - s_fused(t)
        Obj_Dis_Measure = Raw_Tof + Motion_Dis_Ago - Motion_Dis;
        if(!isfinite(Obj_Dis_Measure)
        || Obj_Dis_Measure < Jump_Auto_Tof_Min_M
        || Obj_Dis_Measure >= Jump_Auto_Entry_Max_M)
        {
            Jump_Auto_Abort_With_Alarm();
            return 0;
        }

        Obj_Dis_Est = Obj_Dis_Measure;		//用第一次延迟补偿量测直接初始化KF
        Obj_Dis_Var = Jump_Auto_KF_R;
        Kf_Init = 1U;
        Jump_Auto_Last_Measure = Obj_Dis_Measure;
        Jump_Auto_Acquire_Tim = 0.0f;
        Jump_Auto_Update_Count = 0U;
        Jump_Auto_Last_Motion = Motion_Dis;
        Jump_Auto_Entry_Motion = Motion_Dis;
        Jump_Auto_State = Jump_Auto_State_Acquire;
        return 0;
    }

    /*===| 用轮位移增量与Chassis_Speed*Dt的融合位移递推:前进距离减小,后退距离增大 ===*/
    Motion_Delta = Motion_Dis - Jump_Auto_Last_Motion;
    Max_Motion_Delta = Jump_Auto_Odo_Max_Speed_Mps * Dt + Jump_Auto_Odo_Jump_Margin_M;
    if(!isfinite(Motion_Delta) || fabsf(Motion_Delta) > Max_Motion_Delta)
    {
        Jump_Auto_Abort_With_Alarm();
        return 0;
    }
    Jump_Auto_Last_Motion = Motion_Dis;
    Obj_Dis_Est -= Motion_Delta;
    if(!isfinite(Obj_Dis_Est))
    {
        Jump_Auto_Abort_With_Alarm();
        return 0;
    }

    /*===| 阶段2:短时ToF初始化;一旦后退立即停用ToF,之后只用速度卡尔曼融合 ===*/
    if(Jump_Auto_State == Jump_Auto_State_Acquire)
    {
        Jump_Auto_Acquire_Tim += Dt;
        Reverse_Detected = (Chassis_Speed < Jump_Auto_Reverse_Speed_Mps
                         || (Motion_Dis - Jump_Auto_Entry_Motion) < -Jump_Auto_Reverse_Displacement_M) ? 1U : 0U;

        if(Reverse_Detected != 0U || Jump_Auto_Acquire_Tim >= Jump_Auto_Acquire_Time_s)
        {
            Jump_Auto_State = Jump_Auto_State_Track;
        }
        else
        {
            Obj_Dis_Var += Jump_Auto_KF_Q;
            Measure_Valid = 1U;
            if(!isfinite(Raw_Tof)
            || Raw_Tof < Jump_Auto_Tof_Min_M || Raw_Tof > Jump_Auto_Tof_Max_M)
            {
                Measure_Valid = 0U;
            }
            if(Measure_Valid != 0U && Jump_Auto_History_Get_Ago(Tof_Delay_s, &Motion_Dis_Ago) != 0U)
            {
                Obj_Dis_Predict = Obj_Dis_Est;		//已按本轮融合位移递推
                Obj_Dis_Measure = Raw_Tof + Motion_Dis_Ago - Motion_Dis;
                Obj_Dis_Innovation = Obj_Dis_Measure - Obj_Dis_Predict;
                if(isfinite(Obj_Dis_Measure) && Obj_Dis_Measure > 0.0f
                && fabsf(Obj_Dis_Innovation) <= Jump_Auto_KF_Gate_M)
                {
                    Obj_Dis_K = Obj_Dis_Var / (Obj_Dis_Var + Jump_Auto_KF_R);
                    Obj_Dis_Est = Obj_Dis_Predict + Obj_Dis_K * Obj_Dis_Innovation;
                    Obj_Dis_Var = (1.0f - Obj_Dis_K) * Obj_Dis_Var;
                    Jump_Auto_Last_Measure = Obj_Dis_Measure;
                    Jump_Auto_Update_Count++;
                }
            }
        }
    }

    /*===| 只有Track阶段(ToF已退出)才允许起跳;初始化阶段不触发 ===*/
    if(Jump_Auto_State != Jump_Auto_State_Track || Kf_Init == 0U)
    {
        return 0;
    }

    // VOFA_JustFloat_AddValue(1,Obj_Dis_Est);
    /*===| 速度不在可跳范围:太低越不过去,太高来不及 ===*/
    if(Chassis_Speed < Jump_Auto_Speed_Min || Chassis_Speed > Jump_Auto_Speed_Max)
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
    /*===| 起跳判据:距离 <= 速度*T,使最高点正好落在障碍上方;距离<=0说明已冲过头 ===*/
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
