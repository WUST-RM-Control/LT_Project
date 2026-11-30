#include "Buzzer.h"

#define TIMClock_Fequency 240000000
#define Buzzer_TIM &htim12
#define Buzzer_TIM_CHANNAL TIM_CHANNEL_2

/* 当前请求的音效: Buzzer_Set_SoundEffect() 写, Buzzer_Task() 读。 */
static Buzzer_SoundEffect_EnumTypedef Buzzer_SoundEffect = Buzzer_SoundEffect_OFF;
void Buzzer_Init(void)
{
    /*===| 启动蜂鸣器PWM |===*/
    HAL_TIM_Base_Start(Buzzer_TIM);
    HAL_TIM_PWM_Start(Buzzer_TIM, Buzzer_TIM_CHANNAL);
}
/*===| PWM 启停: 只在本文件内部使用 |===*/
static void Buzzer_Start(void)
{
    HAL_TIM_PWM_Start(Buzzer_TIM, Buzzer_TIM_CHANNAL);
}

static void Buzzer_Stop(void)
{
    HAL_TIM_PWM_Stop(Buzzer_TIM, Buzzer_TIM_CHANNAL);
}



void Buzzer_Task(void)
{
    /* 注意: Buzzer_Init() 已由 main.c 在 osKernelStart() 之前调用过,
     * 这里不再重复初始化 TIM12。 */

	for (;;)
	{
        /*===| 根据需要播放的声音来分别播放音符 |===*/
        switch((uint8_t)Buzzer_SoundEffect)
        {
            case Buzzer_SoundEffect_SystemStart:
            {
                Buzzer_Start();
                Buzzer_Set_Tone(M1); osDelay(200); Buzzer_Set_Tone(P); osDelay(50); 
                Buzzer_Set_Tone(M2); osDelay(200); Buzzer_Set_Tone(P); osDelay(50);
                Buzzer_Set_Tone(M3); osDelay(200); Buzzer_Set_Tone(P); osDelay(50);
                Buzzer_Set_Tone(M2); osDelay(200); Buzzer_Set_Tone(P); osDelay(50);
                Buzzer_Set_Tone(M5); osDelay(200); Buzzer_Set_Tone(P); osDelay(50);
                Buzzer_Set_Tone(M7); osDelay(200); Buzzer_Set_Tone(P); osDelay(50);
                Buzzer_Set_Tone(M6); osDelay(500);
                Buzzer_Set_Tone(M5); osDelay(250);
                Buzzer_Set_Tone(M6); osDelay(750);
                break;
            }    
            case Buzzer_SoundEffect_SuperCap_ON:
            {
                Buzzer_Start();
                Buzzer_Set_Tone(M1); osDelay(200);
                Buzzer_Set_Tone(M3); osDelay(200);
                Buzzer_Set_Tone(M5); osDelay(200);
                break;
            }  
            case Buzzer_SoundEffect_SuperCap_OFF:
            {
                Buzzer_Start();
                Buzzer_Set_Tone(M5); osDelay(200);
                Buzzer_Set_Tone(M3); osDelay(200);
                Buzzer_Set_Tone(M1); osDelay(200);
                break;
            }   
            case Buzzer_SoundEffect_SuperCap_Undervoltage:
            {
                /* 电容欠压: 0.6s, 6 声高音短促"嘀嘀嘀", 间隔比发声更短 -> 急促报警感 */
                Buzzer_Start();
                for (uint8_t i = 0; i < 6; i++)
                {
                    Buzzer_Set_Tone(H5); osDelay(55);
                    Buzzer_Set_Tone(P);  osDelay(45);
                }
                break;
            }
            case Buzzer_SoundEffect_Aim_ON:
            {
                Buzzer_Start();
                Buzzer_Set_Tone(M7); osDelay(50); Buzzer_Set_Tone(P); osDelay(150);
                Buzzer_Set_Tone(M7); osDelay(50); Buzzer_Set_Tone(P); osDelay(150);
                Buzzer_Set_Tone(M7); osDelay(50); Buzzer_Set_Tone(P); osDelay(150);
                break;
            }  
            case Buzzer_SoundEffect_Chassis_OFF_Slow:
            {
                /* 底盘缓失能: 1.9s, 连音下行(无停顿), 像"睡着"一样慢慢沉下去 */
                Buzzer_Start();
                Buzzer_Set_Tone(M5); osDelay(250);
                Buzzer_Set_Tone(M3); osDelay(250);
                Buzzer_Set_Tone(M2); osDelay(250);
                Buzzer_Set_Tone(M1); osDelay(300);
                Buzzer_Set_Tone(L6); osDelay(300);
                Buzzer_Set_Tone(L5); osDelay(550);
                break;
            }
            case Buzzer_SoundEffect_Chassis_Recover:
            {
                /* 翻倒回正: 2.0s, 4 组"高-低"双音(滴度 滴度), 对应倒车提示的节奏 */
                Buzzer_Start();
                for (uint8_t i = 0; i < 4; i++)
                {
                    Buzzer_Set_Tone(H3); osDelay(150);
                    Buzzer_Set_Tone(P);  osDelay(25);
                    Buzzer_Set_Tone(M5); osDelay(150);
                    Buzzer_Set_Tone(P);  osDelay(175);
                }
                break;
            }
            case Buzzer_SoundEffect_Chassis_UpStep:
            {
                /* 磕台阶: 0.8s, 先一声低音"闷响"再两次快速上扬, 突出瞬间受力 */
                Buzzer_Start();
                Buzzer_Set_Tone(L4); osDelay(50);
                Buzzer_Set_Tone(P);  osDelay(20);
                for (uint8_t i = 0; i < 2; i++)
                {
                    Buzzer_Set_Tone(M5); osDelay(70);
                    Buzzer_Set_Tone(P);  osDelay(30);
                    Buzzer_Set_Tone(H1); osDelay(70);
                    Buzzer_Set_Tone(P);  osDelay(30);
                    Buzzer_Set_Tone(H4); osDelay(100);
                    Buzzer_Set_Tone(P);  osDelay(70);
                }
                break;
            }
            case Buzzer_SoundEffect_Chassis_Flag_Reset:
            {
                /* 清零标志位: 0.97s, 高音区上行琶音(断奏), 音头短、停顿干净 -> 清脆 */
                Buzzer_Start();
                Buzzer_Set_Tone(H1); osDelay(70);  Buzzer_Set_Tone(P); osDelay(60);
                Buzzer_Set_Tone(H3); osDelay(70);  Buzzer_Set_Tone(P); osDelay(60);
                Buzzer_Set_Tone(H5); osDelay(70);  Buzzer_Set_Tone(P); osDelay(60);
                Buzzer_Set_Tone(H7); osDelay(150); Buzzer_Set_Tone(P); osDelay(100);
                Buzzer_Set_Tone(H5); osDelay(70);  Buzzer_Set_Tone(P); osDelay(60);
                Buzzer_Set_Tone(H7); osDelay(200);
                break;
            }
            case Buzzer_SoundEffect_OFF:
            default:
            {
                Buzzer_Stop();
                break;
            }
        }

        /* 一段音效播完后统一回到 OFF(静音), 不用每个 case 各写一遍 */
        Buzzer_SoundEffect = Buzzer_SoundEffect_OFF;

		osDelay(BUZZER_TASK_CONTROL_TIME);
	}
}

/**
 * @brief 设置蜂鸣器音效
 */
void Buzzer_Set_SoundEffect(Buzzer_SoundEffect_EnumTypedef SoundEffect)
{
    Buzzer_SoundEffect = SoundEffect;
}

/**
 * @brief 设置蜂鸣器音调
 */
void Buzzer_Set_Tone(Buzzer_Tone_EnumTypedef Tone)
{
    uint16_t PSC;
    uint32_t ARL;
    
    switch((uint8_t)Tone)
    {
        case P:  PSC = 50;    ARL = 100;  break;
        case L1: PSC = 50;    ARL = TIMClock_Fequency / PSC / 262;  break;
        case L2: PSC = 50;    ARL = TIMClock_Fequency / PSC / 294;  break;
        case L3: PSC = 50;    ARL = TIMClock_Fequency / PSC / 330;  break;
        case L4: PSC = 50;    ARL = TIMClock_Fequency / PSC / 349;  break;
        case L5: PSC = 50;    ARL = TIMClock_Fequency / PSC / 392;  break;
        case L6: PSC = 50;    ARL = TIMClock_Fequency / PSC / 440;  break;
        case L7: PSC = 50;    ARL = TIMClock_Fequency / PSC / 494;  break;
        case M1: PSC = 50;    ARL = TIMClock_Fequency / PSC / 523;  break;
        case M2: PSC = 50;    ARL = TIMClock_Fequency / PSC / 587;  break;
        case M3: PSC = 50;    ARL = TIMClock_Fequency / PSC / 659;  break;
        case M4: PSC = 50;    ARL = TIMClock_Fequency / PSC / 698;  break;
        case M5: PSC = 50;    ARL = TIMClock_Fequency / PSC / 784;  break;
        case M6: PSC = 50;    ARL = TIMClock_Fequency / PSC / 880;  break;
        case M7: PSC = 50;    ARL = TIMClock_Fequency / PSC / 988;  break;
        case H1: PSC = 50;    ARL = TIMClock_Fequency / PSC / 1046; break;
        case H2: PSC = 50;    ARL = TIMClock_Fequency / PSC / 1175; break;
        case H3: PSC = 50;    ARL = TIMClock_Fequency / PSC / 1318; break;
        case H4: PSC = 50;    ARL = TIMClock_Fequency / PSC / 1397; break;
        case H5: PSC = 50;    ARL = TIMClock_Fequency / PSC / 1568; break;
        case H6: PSC = 50;    ARL = TIMClock_Fequency / PSC / 1760; break;
        case H7: PSC = 50;    ARL = TIMClock_Fequency / PSC / 1976; break;
        default: PSC = 50;    ARL = 100;  break;   /* 非法音调按 P(静音) 处理 */
    }
    __HAL_TIM_SET_PRESCALER(Buzzer_TIM, PSC - 1);
    __HAL_TIM_SET_AUTORELOAD(Buzzer_TIM, ARL - 1);
    __HAL_TIM_SetCompare(Buzzer_TIM, Buzzer_TIM_CHANNAL, ARL / 2);
}
