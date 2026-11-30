# LT_Project
轮腿上下板代码

## 本次提交说明

> 新增 ToF + 底盘速度的卡尔曼滤波自动跳跃（含量测延迟补偿、野值门限与失联保护）；超电拆成底盘超电与关节缓冲电容两路，关节电容欠压播报警音；蜂鸣器音效枚举重建（26 个砍到 10 个，删 21 个从未使用的、补 5 个状态音）并删掉 150 KB 无用采样；`Robo_Stop` 回归缓失能并防重复触发、`Robo_Restart` 加 23 V 电压门限；Roll 双环重调、INS 装配 Roll 偏置改 -1.5°。

### Down（轮腿底盘 / STM32H723）

**自动跳跃（新增）**
- `RoboControl.c` 新增 `Jump_Automatic` 模式位与 `Jump_Automatic_Fun()`：一维卡尔曼滤波估计"沿车头方向的障碍距离"，状态只有距离一个量，`Chassis_Speed_Feedback` 作为预测输入（`Obj_Dis_Predict = Obj_Dis_Est - v*Dt`），`R = 0.01 m²`、`Q = 1e-4 m²/周期`。
- 量测补偿：ToF 数据本身有约 `50 ms` 延迟（`Jump_Auto_Tof_Delay_s`），先把读数外推成 `Tof_Displacement_M - v*0.05`，再看是否落在 `0.16 ~ 3.00 m` 可信区间——没有障碍物时 ToF 会给出极大/极小值。
- 野值处理：新息超过 `Jump_Auto_KF_Gate_M = 0.40 m` 时只做预测不更新（没正对障碍、地面不平整都会被挡掉）；连续 `0.15 s` 没有有效量测直接返回 0，不允许跳。
- 起跳判据：`0 < 估计距离 <= v * Jump_to_High_Max_Time(0.15 s)`，即让跳跃最高点正好落在障碍正上方；底盘速度还须在 `0.4 ~ 3.0 m/s`（太低越不过去、太高来不及）。
- 触发条件：`RC_Side < -0.7`（侧拨轮到底）+ 右摇杆向右 `> 0.8` 且上一帧也 `> 0.8`（连续两帧防抖）+ `Chassis_State == Chassis_FOLLOW`；跳一次后 `Jump_Automatic = 0`，不会连跳。
- 手动跳跃（左摇杆向上）加 `Jump_Automatic == 0` 互锁，自动模式下手动摇杆不再抢跳。

**超电：底盘超电 / 关节缓冲电容拆成两路**
- `Define.h`：`SuperCap_CAN` 拆成 `Chassis_SuperCap_CAN(hfdcan1)` 与 `Joint_SuperCap_CAN(hfdcan2)`，控制/反馈 CAN ID 不变（`0x030 / 0x031`）。同时删掉 `#define Robo RoboControl_Struct` 别名，统一写 `RoboControl_Struct`。
- `SuperCap_Driver.c/.h`：原有那套结构体与函数统一加 `Chassis_` 前缀；新增关节缓冲电容的 `Joint_SuperCap_Send_Control_Data()` / `Joint_SuperCap_Unpack_Data()`。
- 关节电容使能策略：`RoboControl_Struct.Robo_Enable == 1` 时 `Max_Referee_P = 240`，失能时给 `100`（缓冲能量固定 55）——上电就充满，平时也不断补。
- `Joint_SuperCap_Unpack_Data()` 里加欠压报警：`SuperCap_V_x100 < 2000`（20 V）即播 `Buzzer_SoundEffect_SuperCap_Undervoltage`。
- `CAN_Driver.c` 的 RxFifo0 回调按 `hfdcan` 分派到两套解包；`Communicate.c` 目前只发关节那一帧（底盘那帧以注释保留），循环节拍 `1/1/1/2 ms`。
- 顺手删掉 `SuperCap_Driver.h` 里从未实现的 `SuperCap_Control()` 声明，以及 `SuperCap_Driver.c` 整段注释掉的"关节电容测试"旧代码。

**音效（Buzzer）**
- `Buzzer.h` 音效枚举重建：26 个砍到 10 个。删掉 21 个全工程从未被请求的（`Aim_OFF`、`Speed1~5`、`Shoot1~8`、`Nav_On/Off`、`Search_On/Off`、`Fire_Auto_On/Off`、`Gimbal_Position_Change`），保留 5 个并新增 5 个，每个成员都写了显式枚举值和注释。
- 调用点改动：上台阶由 `Aim_ON` 改成 `Chassis_UpStep`；"开超电"分支原来误播 `SuperCap_OFF`，改成 `SuperCap_ON`；开自动跳跃与一键清零暂时借用 `SuperCap_OFF` / `SystemStart` 当模式提示音（清零本应播新增的 `Chassis_Flag_Reset`，一行可换）；`WheelLeg_Chassis.c` 里翻倒回正和两段缓自起的 `Chassis_Recover` 以注释形式预埋。
- 现在真正会响的：`SystemStart`（氮气弹簧标定完成 / 一键清零）、`SuperCap_ON`（开超电）、`SuperCap_OFF`（关超电 / 开自跳模式提示）、`SuperCap_Undervoltage`（关节电容 `SuperCap_V_x100 < 2000` 欠压报警，`SuperCap_Driver.c`）、`Chassis_UpStep`（上台阶磕碰）；`Chassis_OFF_Slow` / `Chassis_Recover` / `Chassis_Flag_Reset` 与旧的 `Aim_ON` 目前只有定义或注释掉的调用，等对应状态机接上再启用。
- `Buzzer.c` 删掉 `you_data[150017]`（150 KB PCM 采样，全工程无引用，链接时本来就被丢弃）及对应分支，文件从 9683 行降到 199 行。
- `Buzzer.c` 结构收拢：`Buzzer_Task()` 不再重复调用 `Buzzer_Init()`（main 已在 `osKernelStart()` 之前启动 TIM12），任务签名从 `void const *argument` 收回 `void`；`Buzzer_Start/Buzzer_Stop/Buzzer_SoundEffect` 收成 `static`；每个 case 结尾重复的 `Buzzer_SoundEffect = OFF` 提到 switch 之后写一次，`OFF` 分支与 `default` 合并；`Buzzer_Set_Tone()` 补 `default`，非法音调按静音处理。
- 新增音效音型：欠压 `0.6 s`（6 声高音急促嘀嘀嘀）、缓失能 `1.9 s`（连音下行）、翻倒回正 `2.0 s`（4 组高低双音，倒车提示节奏）、磕台阶 `0.8 s`（低音闷响 + 两次上扬）、清零标志位 `0.97 s`（高音区上行琶音、断奏）。
- `main.h` 里统一 `#include "Buzzer.h"`，各任务文件不再各自包含。

**遥控与状态机**
- `Robo_Stop()`：`S2 == SW_Down` 时改回**缓失能** `Chassis_OFF_Slow`（上一版是立即 `Chassis_OFF`），并补 `Chassis_State != Chassis_OFF` 判断，已在失能态时不重复触发。
- `Robo_Restart()`：新增电压门限——`Joint_SuperCap_FeedBack_Data.SuperCap_V_x100 < 2300`（23 V）直接 return，电容没电时不允许重启。
- 调试输出收敛：`freertos.c` 的 `UI_Task` 里 `VOFA_JustFloat_Send(&huart1)` 注释掉，`Chassis_Task` 的 5 个 VOFA 通道（状态/Roll/Pitch/Yaw/`Chassis_Dt`）一并注释，需要时按需打开。

**轮腿控制**
- Roll 双环重调：`Leg_Roll_PID` 由 `Kp15 / Kd500 / 限幅50` 改为 `Kp13 / Kd100 / 限幅120`，`Leg_Roll_Speed_PID` 输出限幅 `80 → 150`（`Kp2.0 / Kf1.0` 不变）——D 大幅下调、限幅放宽，横滚补偿更依赖角度环。
- `WheelLeg_Output_Struct` 由 `static` 提升为外部可见，调试/VOFA 可直接读取；注释区补上 Roll 双环 6 个通道，横滚可以单独看。
- `WheelLeg_LQR.c` 两处注释由"左/右轮速度"订正为"左/右腿速度"（取的是轮速反馈，但对象是轮腿），`WheelLeg_Chassis.c` 一处"不稳定平衡姿态"改为"不稳定姿态"。

**INS**
- `INS_Chassis_Data.c`：装配误差补偿 `INS_CHASSIS_MOUNT_ROLL_DEG` 由 `+0.0f` 改为 `-1.5f`（车放平时 Roll 的实际读数）。

### UP（云台上板 / STM32G474）

- 本次无改动。

### 工程文件
- 同步暂存了 `Kawashiro_MC02.hex`、`*.uvoptx`、`*.uvguix.*`、`.vscode/*`，以及 EmberProbe 的 `.agents/skills` 调试技能目录（工具配置，与固件逻辑无关）。

## Zzz_test 分支提交记录

按时间顺序排列。

| 时间 | 提交消息 |
| --- | --- |
| 2026-09-08 00:52 | Initial commit |
| 2026-09-08 21:45 | init |
| 2026-09-25 20:56 | test |
| 2026-09-25 22:09 | DT7_军训招新用 |
| 2026-10-04 13:01 | 完成氮气弹簧移植 |
| 2026-10-06 03:20 | 优化后的氮气弹簧(加入摩擦力的补偿，抛弃末端15个脏数据点，并在超出末端的部分拟合，还有一些细枝末节的优化) |
| 2026-10-07 04:52 | 完成WheelLeg_Output封装 |
| 2026-10-09 17:58 | 完成底盘的封装 |
| 2026-10-13 04:37 | No_Error_No_Warning等待上车测试和任务函数的完善 |
| 2026-10-16 03:10 | 完成上车测试，LQR运控无问题<br>加入了Tof测距解包<br>优化了翻倒自起(最终版) |
| 2026-10-16 03:28 | 加了翻倒自起的堵转处理，现在是最终版翻倒自起 |
| 2026-11-02 00:28 | 补交翻倒自起的堵转处理<br>修改关节电机4的fdcan<br>加入跳跃的逻辑<br>加入离地检测，上台阶函数<br>注释腿部数据卡尔曼滤波，暂时改为新数据更新腿部数据<br>上台阶函数待改BUG，存在上台阶后未及时退出上台阶状态情况 |
| 2026-11-02 00:28 | 删除编译文件，并修改了README.md<br>优化了氮气弹簧补偿的一个bug<br>修正了腿部数据的一个逻辑错误<br>改了倒地自起的参数，让机体更快自起 |
| 2026-11-09 06:33 | 轮腿下位机由 G474 换成 DM_MC02(H723)<br>上层代码重新分层并迁移轮腿底盘<br>加入了更好的陀螺仪驱动<br>氮气弹簧标定落盘并加头帧校验<br>腿部 EKF 抗饱和与卡方逻辑改造<br>UP 修 Yaw_Err的赋值 bug，重标云台零点与 Pitch 限位 |
| 2026-11-13 01:29 | 云台Yaw轴改用达妙电机(MIT控制)并重调云台PID<br>修Pitch速度环反馈被除以6的bug<br>轮腿底盘新增"倒着走"方向判定，腿长调节与缓失能调整<br>修正达妙电机反馈解析(错误码/温度字段)<br>跳跃与倒地自起调参、LQR增益表重拟合<br>UP/Down接入VOFA JustFloat调试通道 |
| 2026-11-17 14:23 | CAN发送改为满则丢帧的非阻塞方式，VOFA改DMA，Tof测距加入解包<br>底盘标志位新增一键清零，跳跃/缓起/上台阶改边沿触发，跳跃限定FOLLOW<br>新增Roll角速度并取消差分，Roll加角速度环串联，腿长速度环加P<br>LQR增益表重拟合并整理跳跃/离地分支，倒地自起与跳跃判据细化<br>角度换算宏统一为Angle2Radain/Radain2Angle，INS加热默认关闭<br>UP移除麦轮底盘，修packed结构体非对齐HardFault，重标云台零点 |
| 2026-11-30 15:56 | 新增基于ToF与底盘速度卡尔曼滤波的自动跳跃，含量测延迟补偿、野值门限与失联保护，自动跳跃待测试<br>超电拆分为底盘超电(hfdcan1)与关节缓冲电容(hfdcan2)，关节电容欠压播报警音<br>蜂鸣器音效枚举重建：26个砍到10个(删21个未用、新增5个状态音)，删150KB无用采样<br>Robo_Stop回归缓失能并防重复触发，Robo_Restart增加23V电压门限<br>Roll双环重调(Kp13/Kd100/限幅120，速度环限幅150)，INS装配Roll偏置改-1.5° |
