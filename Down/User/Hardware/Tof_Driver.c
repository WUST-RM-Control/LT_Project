//=====================================================================================
//                    Tof_Driver[STP-23L ToF 数据解包]
//      负责协议流拼帧、重同步、校验和解析 STP-23L 测距数据
//=====================================================================================

#include "Tof_Driver.h"
#include <math.h>
#include <string.h>
#include "stm32h7xx.h"

Tof_Frame_t Tof_Frame;
volatile uint32_t Tof_FrameSeq = 0U;
Tof_Estimate_State_t Tof_Estimate_State;

static void Tof_Estimate_Invalidate(void);

//========================= STP-23L ToF 数据协议 =========================
// 测距帧（命令 0x02）共 195 字节，多字节字段均为小端：
// AA AA AA AA | 地址 00 | 命令 02 | 整包偏移 00 00 | 长度 B8 00 |
// 12 个测量点（每个 15 字节） | 时间戳（4 字节） | 校验和（1 字节）
// 校验和 = 从地址字节到时间戳末字节的逐字节累加和（低 8 位），不含 4 字节帧头。
enum
{
    Tof_Header_Size = 4,
    Tof_Address_Index = 4,
    Tof_Command_Index = 5,
    Tof_Chunk_Offset_Index = 6,
    Tof_Length_Index = 8,
    Tof_Fixed_Size = 10,
    Tof_Point_Count = 12,
    Tof_Point_Size = 15,
    Tof_Timestamp_Size = 4,
    Tof_Timestamp_Index = Tof_Fixed_Size + Tof_Point_Count * Tof_Point_Size,
    Tof_Data_Size = Tof_Timestamp_Index + Tof_Timestamp_Size - Tof_Fixed_Size,
    Tof_Checksum_Index = Tof_Timestamp_Index + Tof_Timestamp_Size,
    Tof_Frame_Size = Tof_Checksum_Index + 1,
    Tof_Point_Distance_Index = 0,
    Tof_Point_Noise_Index = 2,
    Tof_Point_Peak_Index = 4,
    Tof_Point_Confidence_Index = 8,
    Tof_Point_Intg_Index = 9,
    Tof_Point_Reftof_Index = 13
};

static const uint8_t Tof_Header_Byte = 0xAAU;
static const uint8_t Tof_Device_Address = 0x00U;
static const uint8_t Tof_Command_Get_Distance = 0x02U;
static const uint16_t Tof_Chunk_Offset = 0x0000U;

typedef struct
{
    uint8_t buffer[TOF_FRAME_SIZE]; // 暂存跨 UART 回调到达的半帧
    uint16_t length;
} Tof_Parser_t;

static Tof_Parser_t Tof_Parser;
static Tof_Frame_t Tof_Estimate_Snapshot;
static uint32_t Tof_Estimate_LastSeq = 0U;

static uint16_t Tof_Read_UInt16(const uint8_t *data)
{
    return (uint16_t)((uint16_t)data[0] | (uint16_t)((uint16_t)data[1] << 8));
}

static uint32_t Tof_Read_UInt32(const uint8_t *data)
{
    return (uint32_t)data[0]
         | ((uint32_t)data[1] << 8)
         | ((uint32_t)data[2] << 16)
         | ((uint32_t)data[3] << 24);
}

static uint8_t Tof_Checksum_Calc(const uint8_t *frame)
{
    uint8_t checksum = 0U;

    for (uint16_t i = Tof_Address_Index; i < Tof_Checksum_Index; i++)
    {
        checksum = (uint8_t)(checksum + frame[i]);
    }

    return checksum;
}

static uint8_t Tof_Frame_Fixed_Valid(const uint8_t *frame)
{
    return (uint8_t)(
           frame[Tof_Address_Index] == Tof_Device_Address
        && frame[Tof_Command_Index] == Tof_Command_Get_Distance
        && Tof_Read_UInt16(&frame[Tof_Chunk_Offset_Index]) == Tof_Chunk_Offset
        && Tof_Read_UInt16(&frame[Tof_Length_Index]) == (uint16_t)Tof_Data_Size);
}

static void Tof_Frame_Decode(const uint8_t *buffer, Tof_Frame_t *frame)
{
    for (uint16_t i = 0U; i < Tof_Point_Count; i++)
    {
        const uint8_t *raw = &buffer[Tof_Fixed_Size + i * Tof_Point_Size];
        Tof_Point_t *point = &frame->point[i];

        point->distance = (int16_t)Tof_Read_UInt16(&raw[Tof_Point_Distance_Index]);
        point->noise = Tof_Read_UInt16(&raw[Tof_Point_Noise_Index]);
        point->peak = Tof_Read_UInt32(&raw[Tof_Point_Peak_Index]);
        point->confidence = raw[Tof_Point_Confidence_Index];
        point->intg = Tof_Read_UInt32(&raw[Tof_Point_Intg_Index]);
        point->reftof = (int16_t)Tof_Read_UInt16(&raw[Tof_Point_Reftof_Index]);
    }

    frame->timestamp = Tof_Read_UInt32(&buffer[Tof_Timestamp_Index]);
    frame->checksum = buffer[Tof_Checksum_Index];
}

/**
 * @brief 解包一帧完整的 STP-23L 测距数据
 * @param Date 指向一帧数据，帧头必须位于 Date[0]
 * @param Size Date 中有效数据的字节数，至少为 195
 * @return 1 表示帧格式和校验和均正确且 Tof_Frame 已更新；0 表示无效
 *
 * 仅做帧头、固定字段、校验和检查及各测量点还原，不计算距离。
 * 校验失败时保留上一次有效的 Tof_Frame。
 */
uint8_t Tof_Date_Unpack(const uint8_t *Date, uint16_t Size)
{
    if (Date == 0 || Size < (uint16_t)Tof_Frame_Size)
    {
        return 0U;
    }

    for (uint16_t i = 0U; i < Tof_Header_Size; i++)
    {
        if (Date[i] != Tof_Header_Byte)
        {
            return 0U;
        }
    }

    if (Tof_Frame_Fixed_Valid(Date) == 0U)
    {
        return 0U;
    }

    if (Tof_Checksum_Calc(Date) != Date[Tof_Checksum_Index])
    {
        return 0U;
    }

    Tof_FrameSeq++;
    __DMB();
    Tof_Frame_Decode(Date, &Tof_Frame);
    Tof_Frame.DWT_Count = DWT->CYCCNT;
    __DMB();
    Tof_FrameSeq++;
    return 1U;
}

/**
 * @brief 当前帧无效时，在暂存区中寻找下一个可能的帧头
 */
static void Tof_Parser_Resync(Tof_Parser_t *parser)
{
    uint16_t candidate;
    uint16_t keep = 0U;

    for (candidate = 1U;
         (uint16_t)(candidate + Tof_Header_Size) <= parser->length;
         candidate++)
    {
        if (parser->buffer[candidate] == Tof_Header_Byte
            && parser->buffer[candidate + 1U] == Tof_Header_Byte
            && parser->buffer[candidate + 2U] == Tof_Header_Byte
            && parser->buffer[candidate + 3U] == Tof_Header_Byte)
        {
            uint16_t remaining = (uint16_t)(parser->length - candidate);
            memmove(parser->buffer, &parser->buffer[candidate], remaining);
            parser->length = remaining;
            return;
        }
    }

    // 暂存区尾部可能只有半个帧头，保留下来等下一次数据补齐
    while (keep < parser->length
        && keep < Tof_Header_Size
        && parser->buffer[parser->length - 1U - keep] == Tof_Header_Byte)
    {
        keep++;
    }

    if (keep > 0U)
    {
        memmove(parser->buffer, &parser->buffer[parser->length - keep], keep);
    }
    parser->length = keep;
}

/**
 * @brief 接收一段协议字节流，拼接完整帧后交给解包函数
 * @param Data UART 一次接收事件中的有效数据
 * @param Size 本次有效字节数
 * @return 1 表示至少解出一帧有效测距数据；0 表示尚未形成有效帧
 *
 * 协议层自行处理半帧、多帧、前导杂散字节以及一次接收在帧中间结束的情况，
 * 调用者只负责提供字节，不需要关心当前帧的对齐位置。
 */
uint8_t Tof_Feed(const uint8_t *Data, uint16_t Size)
{
    Tof_Parser_t *parser = &Tof_Parser;
    uint8_t received = 0U;

    if (Data == 0)
    {
        return 0U;
    }

    while (Size > 0U)
    {
        // 先对齐 4 字节帧头，非 0xAA 的数据直接丢弃
        if (parser->length < Tof_Header_Size)
        {
            if (*Data == Tof_Header_Byte)
            {
                parser->buffer[parser->length] = *Data;
                parser->length++;
            }
            else
            {
                parser->length = 0U;
            }
            Data++;
            Size--;
            continue;
        }

        {
            uint16_t space = (uint16_t)(TOF_FRAME_SIZE - parser->length);
            uint16_t copy = (Size < space) ? Size : space;

            memcpy(&parser->buffer[parser->length], Data, copy);
            parser->length = (uint16_t)(parser->length + copy);
            Data += copy;
            Size = (uint16_t)(Size - copy);
        }

        // 固定字段到齐后立即校验，避免在错误帧上继续等待整帧
        if (parser->length >= Tof_Fixed_Size
            && Tof_Frame_Fixed_Valid(parser->buffer) == 0U)
        {
            Tof_Parser_Resync(parser);
            continue;
        }

        if (parser->length == TOF_FRAME_SIZE)
        {
            if (Tof_Checksum_Calc(parser->buffer) == parser->buffer[Tof_Checksum_Index])
            {
                if (Tof_Date_Unpack(parser->buffer, (uint16_t)TOF_FRAME_SIZE) != 0U)
                {
                    received = 1U;
                }
                parser->length = 0U;
            }
            else
            {
                Tof_Parser_Resync(parser);
            }
        }
    }

    return received;
}

/**
 * @brief 清空跨回调暂存的半帧，不清除上一次有效的 Tof_Frame
 */
void Tof_Reset(void)
{
    Tof_Parser.length = 0U;
    Tof_Estimate_Invalidate();
    Tof_Estimate_State.last_kind = (uint8_t)Tof_Estimate_None;
}

//========================= ToF 距离/速度估计 =========================
// 每帧 12 个点按时间顺序排列，相邻点约 1/120 s；一帧约 10 Hz 到达。
// 用 12 点线性回归得到帧内中心和斜率，再用二维常速度卡尔曼滤波融合。
enum
{
    Tof_Est_Min_Points = 4,
    Tof_Est_Jump_Points = 8
};

static const float Tof_Est_SamplePeriod = 1.0f / 120.0f;
static const float Tof_Est_DwtHz = 480000000.0f;
// 传感器帧末尾采样点到 DWT 接收时刻的有效传输/处理延迟（秒）。
// 由带 timestamp 的静/动态实测与 195B@230400 8N1 传输时间共同标定。
static const float Tof_Est_MeasurementLatency = 0.01834f;
static const float Tof_Est_PositionGate = 0.070f;
static const float Tof_Est_JumpGate = 0.120f;
static const float Tof_Est_Timeout = 0.300f;
static const float Tof_Est_ProcessNoise = 0.100f;
static const float Tof_Est_PositionVarMin = 0.005f * 0.005f;
static const float Tof_Est_VelocityVarMin = 0.020f * 0.020f;
static const float Tof_Est_MinDistance = 0.030f;
static const float Tof_Est_MaxDistance = 7.500f;
static const float Tof_Est_MaxSpeed = 8.000f;
static const float Tof_Est_CandidateResidual = 0.020f;
static const float Tof_Est_CandidateRms = 0.025f;

typedef struct
{
    float mean_m;
    float slope_m_per_sample;
    float rms_m;
    float sxx;
    float kbar;
    uint8_t count;
} Tof_LineFit_t;

static uint8_t Tof_Estimate_MaskCount(uint16_t mask)
{
    uint8_t count = 0U;
    uint8_t k;

    for (k = 0U; k < (uint8_t)Tof_Point_Count; k++)
    {
        if ((mask & (uint16_t)(1U << k)) != 0U)
        {
            count++;
        }
    }
    return count;
}

static void Tof_Estimate_Invalidate(void)
{
    Tof_Estimate_State_t *state = &Tof_Estimate_State;
    state->initialized = 0U;
    state->distance_m = 0.0f;
    state->speed_mps = 0.0f;
    state->p00 = 0.0f;
    state->p01 = 0.0f;
    state->p11 = 0.0f;
}

static uint8_t Tof_Estimate_FitLine(const float *distance,
                                    uint16_t mask,
                                    Tof_LineFit_t *fit)
{
    float sum_k = 0.0f;
    float sum_d = 0.0f;
    float sxx = 0.0f;
    float sxy = 0.0f;
    float ss = 0.0f;
    float kbar;
    float mean;
    float slope;
    uint8_t count = 0U;
    uint8_t k;

    for (k = 0U; k < (uint8_t)Tof_Point_Count; k++)
    {
        if ((mask & (uint16_t)(1U << k)) != 0U)
        {
            sum_k += (float)k;
            sum_d += distance[k];
            count++;
        }
    }
    if (count < 2U)
    {
        return 0U;
    }

    kbar = sum_k / (float)count;
    mean = sum_d / (float)count;
    for (k = 0U; k < (uint8_t)Tof_Point_Count; k++)
    {
        if ((mask & (uint16_t)(1U << k)) != 0U)
        {
            float dk = (float)k - kbar;
            sxx += dk * dk;
            sxy += dk * (distance[k] - mean);
        }
    }
    if (sxx <= 0.0f)
    {
        return 0U;
    }

    slope = sxy / sxx;
    for (k = 0U; k < (uint8_t)Tof_Point_Count; k++)
    {
        if ((mask & (uint16_t)(1U << k)) != 0U)
        {
            float err = distance[k] - (mean + slope * ((float)k - kbar));
            ss += err * err;
        }
    }

    fit->mean_m = mean;
    fit->slope_m_per_sample = slope;
    fit->rms_m = sqrtf(ss / (float)((count > 2U) ? (count - 2U) : 1U));
    fit->sxx = sxx;
    fit->kbar = kbar;
    fit->count = count;
    return 1U;
}

/**
 * @brief 在先验距离不可用时，从当前帧的有效点中寻找最一致的线性簇
 */
static uint8_t Tof_Estimate_FindCandidate(const float *distance,
                                          uint16_t valid_mask,
                                          Tof_LineFit_t *best_fit)
{
    Tof_LineFit_t fit;
    float best_score = -1.0f;
    uint8_t found = 0U;
    uint8_t i;
    uint8_t j;

    for (i = 0U; i < (uint8_t)Tof_Point_Count; i++)
    {
        if ((valid_mask & (uint16_t)(1U << i)) == 0U)
        {
            continue;
        }
        for (j = (uint8_t)(i + 1U); j < (uint8_t)Tof_Point_Count; j++)
        {
            uint16_t candidate_mask = 0U;
            float slope;
            float intercept;
            float score;
            uint8_t k;

            if ((valid_mask & (uint16_t)(1U << j)) == 0U)
            {
                continue;
            }
            slope = (distance[j] - distance[i]) / (float)(j - i);
            if (fabsf(slope) > Tof_Est_MaxSpeed * Tof_Est_SamplePeriod)
            {
                continue;
            }
            intercept = distance[i] - slope * (float)i;
            for (k = 0U; k < (uint8_t)Tof_Point_Count; k++)
            {
                if ((valid_mask & (uint16_t)(1U << k)) != 0U)
                {
                    float residual = distance[k] - (intercept + slope * (float)k);
                    if (fabsf(residual) <= Tof_Est_CandidateResidual)
                    {
                        candidate_mask |= (uint16_t)(1U << k);
                    }
                }
            }
            if (Tof_Estimate_MaskCount(candidate_mask) < (uint8_t)Tof_Est_Min_Points)
            {
                continue;
            }
            if (Tof_Estimate_FitLine(distance, candidate_mask, &fit) == 0U
                || fit.rms_m > Tof_Est_CandidateRms)
            {
                continue;
            }
            score = (float)fit.count * 100.0f + fit.kbar;
            if (found == 0U || score > best_score)
            {
                found = 1U;
                best_score = score;
                *best_fit = fit;
            }
        }
    }
    return found;
}

static void Tof_Estimate_Predict(float dt)
{
    Tof_Estimate_State_t *state = &Tof_Estimate_State;
    float dt2 = dt * dt;
    float dt3 = dt2 * dt;
    float p00 = state->p00;
    float p01 = state->p01;
    float p11 = state->p11;

    state->distance_m += state->speed_mps * dt;
    state->p00 = p00 + 2.0f * dt * p01 + dt2 * p11
               + Tof_Est_ProcessNoise * dt3 / 3.0f;
    state->p01 = p01 + dt * p11 + Tof_Est_ProcessNoise * dt2 / 2.0f;
    state->p11 = p11 + Tof_Est_ProcessNoise * dt;
}

static void Tof_Estimate_UpdatePosition(float measurement_m, float measurement_var)
{
    Tof_Estimate_State_t *state = &Tof_Estimate_State;
    float s = state->p00 + measurement_var;
    float k0;
    float k1;
    float y;
    float p00 = state->p00;
    float p01 = state->p01;
    float p11 = state->p11;

    if (s <= 0.0f)
    {
        return;
    }
    k0 = state->p00 / s;
    k1 = state->p01 / s;
    y = measurement_m - state->distance_m;
    state->distance_m += k0 * y;
    state->speed_mps += k1 * y;
    state->p00 = p00 - k0 * p00;
    state->p01 = p01 - k0 * p01;
    state->p11 = p11 - k1 * p01;
    if (state->p00 < 0.0f) state->p00 = 0.0f;
    if (state->p11 < 0.0f) state->p11 = 0.0f;
}

static void Tof_Estimate_UpdateSpeed(float measurement_mps, float measurement_var)
{
    Tof_Estimate_State_t *state = &Tof_Estimate_State;
    float s = state->p11 + measurement_var;
    float k0;
    float k1;
    float y;
    float p00 = state->p00;
    float p01 = state->p01;
    float p11 = state->p11;

    if (s <= 0.0f)
    {
        return;
    }
    k0 = state->p01 / s;
    k1 = state->p11 / s;
    y = measurement_mps - state->speed_mps;
    state->distance_m += k0 * y;
    state->speed_mps += k1 * y;
    state->p00 = p00 - k0 * p01;
    state->p01 = p01 - k0 * p11;
    state->p11 = p11 - k1 * p11;
    if (state->p00 < 0.0f) state->p00 = 0.0f;
    if (state->p11 < 0.0f) state->p11 = 0.0f;
}

static void Tof_Estimate_UpdateFrame(const Tof_Frame_t *frame)
{
    Tof_Estimate_State_t *state = &Tof_Estimate_State;
    Tof_LineFit_t fit;
    float distance[Tof_Point_Count];
    uint16_t valid_mask = 0U;
    uint8_t selected = 0U;
    uint8_t jumped = 0U;
    uint8_t reacquired = 0U;
    uint8_t k;
    uint32_t dt_cycles;
    float dt;
    float v_local;
    float z_arrival;
    float sigma2;
    float r_pos;
    float r_vel;

    for (k = 0U; k < (uint8_t)Tof_Point_Count; k++)
    {
        int16_t distance_mm = frame->point[k].distance;
        distance[k] = (float)distance_mm * 0.001f;
        if (frame->point[k].confidence >= 80U
            && distance_mm > 0
            && distance[k] >= Tof_Est_MinDistance
            && distance[k] <= Tof_Est_MaxDistance)
        {
            valid_mask |= (uint16_t)(1U << k);
        }
    }

    if (Tof_Estimate_MaskCount(valid_mask) < (uint8_t)Tof_Est_Min_Points)
    {
        Tof_Estimate_Invalidate();
        state->invalid_frames++;
        state->last_kind = (uint8_t)Tof_Estimate_Invalid_Points;
        return;
    }

    dt_cycles = frame->DWT_Count - state->dwt_ref;
    dt = (float)dt_cycles / Tof_Est_DwtHz;
    if (state->initialized != 0U
        && (dt_cycles > 0x80000000U || dt > Tof_Est_Timeout))
    {
        Tof_Estimate_Invalidate();
        dt_cycles = 0U;
        dt = 0.0f;
    }

    if (state->initialized != 0U)
    {
        uint16_t inlier_mask = 0U;
        Tof_LineFit_t inlier_fit;

        for (k = 0U; k < (uint8_t)Tof_Point_Count; k++)
        {
            if ((valid_mask & (uint16_t)(1U << k)) != 0U)
            {
                float age = dt - Tof_Est_MeasurementLatency
                          + ((float)k - (float)(Tof_Point_Count - 1))
                            * Tof_Est_SamplePeriod;
                float predicted = state->distance_m + state->speed_mps * age;
                if (fabsf(distance[k] - predicted) <= Tof_Est_PositionGate)
                {
                    inlier_mask |= (uint16_t)(1U << k);
                }
            }
        }

        if (Tof_Estimate_MaskCount(inlier_mask) >= (uint8_t)Tof_Est_Min_Points
            && Tof_Estimate_FitLine(distance, inlier_mask, &inlier_fit) != 0U)
        {
            uint16_t keep_mask = 0U;
            float residual_limit = 0.020f;
            if (residual_limit < 4.0f * inlier_fit.rms_m)
            {
                residual_limit = 4.0f * inlier_fit.rms_m;
            }
            for (k = 0U; k < (uint8_t)Tof_Point_Count; k++)
            {
                if ((inlier_mask & (uint16_t)(1U << k)) != 0U)
                {
                    float residual = distance[k]
                        - (inlier_fit.mean_m
                           + inlier_fit.slope_m_per_sample
                             * ((float)k - inlier_fit.kbar));
                    if (fabsf(residual) <= residual_limit)
                    {
                        keep_mask |= (uint16_t)(1U << k);
                    }
                }
            }
            if (Tof_Estimate_MaskCount(keep_mask) >= (uint8_t)Tof_Est_Min_Points
                && Tof_Estimate_FitLine(distance, keep_mask, &inlier_fit) != 0U)
            {
                fit = inlier_fit;
                selected = 1U;
            }
        }
    }

    if (selected == 0U)
    {
        Tof_LineFit_t candidate_fit;
        if (Tof_Estimate_FindCandidate(distance, valid_mask, &candidate_fit) == 0U)
        {
            Tof_Estimate_Invalidate();
            state->invalid_frames++;
            state->last_kind = (uint8_t)Tof_Estimate_Incoherent;
            return;
        }

        if (state->initialized != 0U)
        {
            float pred_mean = state->distance_m
                + state->speed_mps
                  * (dt - Tof_Est_MeasurementLatency
                     + (candidate_fit.kbar - (float)(Tof_Point_Count - 1))
                       * Tof_Est_SamplePeriod);
            if (candidate_fit.count >= (uint8_t)Tof_Est_Jump_Points)
            {
                if (fabsf(candidate_fit.mean_m - pred_mean) >= Tof_Est_JumpGate)
                {
                    jumped = 1U;
                }
                else
                {
                    // 加速度很大时，真实帧可能刚好落在跟踪门限与突变
                    // 门限之间；整帧仍高度一致，应重新捕获而不是清零。
                    reacquired = 1U;
                }
            }
            else
            {
                Tof_Estimate_Invalidate();
                state->invalid_frames++;
                state->last_kind = (uint8_t)Tof_Estimate_No_Track;
                return;
            }
        }
        fit = candidate_fit;
    }

    v_local = fit.slope_m_per_sample / Tof_Est_SamplePeriod;
    {
        float target_index = ((float)(Tof_Point_Count - 1) - fit.kbar)
                           + Tof_Est_MeasurementLatency / Tof_Est_SamplePeriod;

    z_arrival = fit.mean_m
              + fit.slope_m_per_sample * target_index;
    sigma2 = fit.rms_m * fit.rms_m;
    r_pos = Tof_Est_PositionVarMin
          + sigma2 * (1.0f / (float)fit.count
                      + target_index * target_index / fit.sxx);
    }
    r_vel = sigma2 / (fit.sxx * Tof_Est_SamplePeriod * Tof_Est_SamplePeriod);
    if (r_vel < Tof_Est_VelocityVarMin)
    {
        r_vel = Tof_Est_VelocityVarMin;
    }
    if (r_vel > 1.0f)
    {
        r_vel = 1.0f;
    }

    if (state->initialized == 0U || jumped != 0U || reacquired != 0U)
    {
        float old_speed = state->speed_mps;
        float old_p11 = state->p11;
        float p11;

        if (jumped != 0U)
        {
            state->jumps++;
            state->last_kind = (uint8_t)Tof_Estimate_Jump;
        }
        else if (reacquired != 0U)
        {
            state->last_kind = (uint8_t)Tof_Estimate_Reacquire;
        }
        else
        {
            state->last_kind = (uint8_t)Tof_Estimate_Init;
        }

        if (fit.count >= 6U && r_vel < 0.25f)
        {
            state->speed_mps = v_local;
            p11 = (r_vel > Tof_Est_VelocityVarMin) ? r_vel : Tof_Est_VelocityVarMin;
        }
        else if (jumped != 0U || reacquired != 0U)
        {
            state->speed_mps = old_speed;
            p11 = (old_p11 > 0.04f) ? old_p11 : 0.04f;
        }
        else
        {
            state->speed_mps = 0.0f;
            p11 = 0.25f;
        }

        state->initialized = 1U;
        state->distance_m = z_arrival;
        state->p00 = (r_pos > Tof_Est_PositionVarMin) ? r_pos : Tof_Est_PositionVarMin;
        state->p01 = 0.0f;
        state->p11 = p11;
        state->dwt_ref = frame->DWT_Count;
    }
    else
    {
        state->last_kind = (uint8_t)Tof_Estimate_Track;
        Tof_Estimate_Predict(dt);
        Tof_Estimate_UpdatePosition(z_arrival, r_pos);
        Tof_Estimate_UpdateSpeed(v_local, r_vel);
        state->dwt_ref = frame->DWT_Count;
    }
    state->valid_frames++;
}

/**
 * @brief 在任务周期中调用，返回当前时刻外推后的距离估计
 * @param Tof_Displacement_M 输出距离（米）
 * @param Tof_Speed_M 输出距离变化速度 d(distance)/dt（米/秒）
 * @return 有效时返回当前距离（米），无有效数据/超时/数据不可信时返回 -1，
 *         同时将两个输出都置为 0.0f
 *
 * 需要每 0.5~2 ms 调用一次。DWT 接收时刻由 UART 解包时记录；函数从最近一帧
 * 到达时刻到当前 DWT 作常速度外推。建议单任务调用，内部不做互斥。
 */
float Tof_Estimate(float *Tof_Displacement_M, float *Tof_Speed_M)
{
    Tof_Estimate_State_t *state = &Tof_Estimate_State;
    uint32_t now;
    uint32_t seq;
    uint32_t age_cycles;
    float age;
    float distance;

    if (Tof_Displacement_M == 0 || Tof_Speed_M == 0)
    {
        if (Tof_Displacement_M != 0)
        {
            *Tof_Displacement_M = 0.0f;
        }
        if (Tof_Speed_M != 0)
        {
            *Tof_Speed_M = 0.0f;
        }
        return -1.0f;
    }

    now = DWT->CYCCNT;
    seq = Tof_FrameSeq;
    if ((seq & 1U) == 0U && seq != Tof_Estimate_LastSeq)
    {
        uint32_t seq_before = seq;
        __DMB();
        memcpy(&Tof_Estimate_Snapshot, &Tof_Frame, sizeof(Tof_Estimate_Snapshot));
        __DMB();
        if (seq_before == Tof_FrameSeq)
        {
            Tof_Estimate_LastSeq = seq_before;
            Tof_Estimate_UpdateFrame(&Tof_Estimate_Snapshot);
            now = DWT->CYCCNT;
        }
    }

    if (state->initialized == 0U)
    {
        *Tof_Displacement_M = 0.0f;
        *Tof_Speed_M = 0.0f;
        return -1.0f;
    }

    age_cycles = now - state->dwt_ref;
    age = (float)age_cycles / Tof_Est_DwtHz;
    if (age_cycles > 0x80000000U || age > Tof_Est_Timeout)
    {
        Tof_Estimate_Invalidate();
        state->last_kind = (uint8_t)Tof_Estimate_Timeout;
        *Tof_Displacement_M = 0.0f;
        *Tof_Speed_M = 0.0f;
        return -1.0f;
    }

    distance = state->distance_m + state->speed_mps * age;
    if (isfinite(distance) == 0
        || isfinite(state->speed_mps) == 0
        || distance < Tof_Est_MinDistance
        || distance > Tof_Est_MaxDistance
        || fabsf(state->speed_mps) > 12.0f)
    {
        Tof_Estimate_Invalidate();
        *Tof_Displacement_M = 0.0f;
        *Tof_Speed_M = 0.0f;
        return -1.0f;
    }

    *Tof_Displacement_M = distance;
    *Tof_Speed_M = state->speed_mps;
    return distance;
}

/**
 * @brief 重置估计器及已记录的状态（不改变解包器的帧数据）
 */
void Tof_Estimate_Reset(void)
{
    memset(&Tof_Estimate_State, 0, sizeof(Tof_Estimate_State));
    Tof_Estimate_LastSeq = Tof_FrameSeq;
}
