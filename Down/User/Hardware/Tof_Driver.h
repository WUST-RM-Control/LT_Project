#ifndef __Tof_Driver__
#define __Tof_Driver__

#include <stdint.h>

#define TOF_POINT_COUNT 12U
#define TOF_FRAME_SIZE 195U

typedef struct
{
    int16_t distance;       // 距离，单位 mm
    uint16_t noise;         // 环境噪声
    uint32_t peak;          // 接收强度
    uint8_t confidence;     // 置信度
    uint32_t intg;          // 积分次数
    int16_t reftof;         // 温度表征值
} Tof_Point_t;

typedef struct
{
    Tof_Point_t point[TOF_POINT_COUNT];
    uint32_t timestamp;
    uint8_t checksum;   //字节校验和
    uint32_t DWT_Count;
} Tof_Frame_t;

typedef enum
{
    Tof_Estimate_None = 0,
    Tof_Estimate_Init,
    Tof_Estimate_Track,
    Tof_Estimate_Jump,
    Tof_Estimate_Invalid_Points,
    Tof_Estimate_Incoherent,
    Tof_Estimate_No_Track,
    Tof_Estimate_Timeout,
    Tof_Estimate_Reacquire
} Tof_Estimate_Kind_t;

typedef struct
{
    float distance_m;       // 最近一次更新时、帧到达时刻的距离估计
    float speed_mps;        // 距离变化速度 d(distance)/dt，接近障碍时为负
    float p00;
    float p01;
    float p11;
    uint32_t dwt_ref;       // 距离状态对应的 DWT 计数
    uint32_t valid_frames;
    uint32_t invalid_frames;
    uint32_t jumps;
    uint8_t initialized;
    uint8_t last_kind;      // Tof_Estimate_Kind_t
} Tof_Estimate_State_t;

extern Tof_Frame_t Tof_Frame;
extern volatile uint32_t Tof_FrameSeq;
extern Tof_Estimate_State_t Tof_Estimate_State;

uint8_t Tof_Date_Unpack(const uint8_t *Date, uint16_t Size);
uint8_t Tof_Feed(const uint8_t *Data, uint16_t Size);
void Tof_Reset(void);
void Tof_Estimate_Reset(void);
float Tof_Estimate(float *Tof_Displacement_M, float *Tof_Speed_M);

#endif
