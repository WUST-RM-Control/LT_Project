# LT_Project
轮腿上下板代码

## 本次提交说明

> 重做自动跳跃：进入后校验当前障碍距离（可信范围内且 < 1.5 m），用融合位移历史补偿 ToF 延迟完成短时初始化，随后改用速度卡尔曼滤波融合轮位移、`Chassis_Speed` 与 `Acceleration_Y` 连续跟踪，4σ 新息门限抑制轮端打滑，后退后停用 ToF；新增摇杆矢量全向平移/倒车和变速小陀螺；调整各等级蹬伸腿长、蹬腿力与收腿到位时间，重做离地后 0.5 s 腿长缓冲；修复裁判/图传非法帧递归、ToF 解包越界、加减速零边界和底盘状态同步等问题并清理旧 INS 双数据链；Keil 优化选项 `<Optim>` 由 0 → 2（ARMCLANG 实际参数由默认变为 `-O1`），同步构建产物。

### Down（轮腿底盘 / STM32H723）

**自动跳跃：ToF 初始化 + 速度卡尔曼融合**
- `Jump_Automatic_Fun()` 重做为 `Idle → Acquire → Track` 状态机，只在 `Jump_Automatic = 1` 且底盘处于 `Chassis_FOLLOW` 时工作。进入时要求原始 ToF 有限且在 `0.16～3.00 m` 可信范围内，经延迟补偿后的当前障碍距离在 `[0.16, 1.50) m`；不满足则清零 `Jump_Automatic`、设置一次 `Buzzer_SoundEffect_SuperCap_Undervoltage` 并退出。
- 默认 ToF 延迟 `Jump_Auto_Tof_Delay_s` 由 `0.05 s` 改为 `0.20 s`（可标定，代码限制最大 `0.70 s`）。在 `FOLLOW` 下即使未开启自动跳也持续记录 1024 点融合位移历史（约 1 ms/点），用 `D_now = Tof_Displacement_M + s(t - 延迟) - s(t)` 把延迟的 ToF 外推到当前时刻。
- ToF 初始化阶段最长 `0.25 s`，一维距离 KF 参数保持 `R = 0.01 m²`、`Q = 1e-4 m²/周期`、`0.40 m` 新息门限。检测到 `Chassis_Speed < -0.15 m/s` 或融合位移相对进入点后退超过 `0.01 m` 时立即停止使用 ToF，否则最多 `0.25 s` 后退出初始化；进入 `Track` 后不再用 ToF 更新，仅按融合位移增量递推障碍距离。
- 新增速度卡尔曼滤波，状态为底盘前进速度 `v`：用 `Acceleration_Y`（限幅 `±20 m/s²`）预测并计入 `2 m/s²` 未建模加速度过程噪声；以轮端速度 `Odo_Delta/Dt`（`R = 0.005 (m/s)²`）和传入的 `Chassis_Speed`（`R = 0.010 (m/s)²`）为量测，先按 `4σ`（卡方门限 `16`）判新息，超限则跳过对应量测，由惯性预测和另一可靠量测维持估计；融合位移由滤波后的速度积分 `s_fused += v_est * Dt` 得到。新增 `Jump_Auto_Vel_Est/Var`、轮端/`Chassis_Speed` 新息及 `Usable` 标志等调试量。
- 最高点时间由单一 `0.15 s` 改为按 `Jump_Level` 取 `0.27 / 0.38 / 0.50 s`；起跳判据仍为 `0 < Obj_Dis_Est <= Chassis_Speed * T`，速度范围保持 `0.40～3.00 m/s`，且仅在 `Track` 阶段允许触发，初始化阶段不触发。自动跳触发只保留 `RC_Side < -0.7`，取消右摇杆连续两帧向右的附加条件；跳一次后清 `Jump_Automatic`。

**全向平移、倒车与变速小陀螺**
- `RoboControl.h/.c` 新增 `Robo_Chassis_Speed` 与 `Get_Robo_Chassis_Speed()`：将云台系摇杆矢量 `(Vx, Vy)` 转为摇杆目标方向和底盘前向投影速度 `|V|·cos(夹角)`，天然支持倒车；摇杆死区 `0.05 m/s`。方向夹角折回 `±90°` 就近平移，非自转时 `≤25°` 放行速度、`≥30°` 重新锁速（回差）；自转时目标方向按 `230°/s` 平滑并加 `-135°` 相位补偿，边转边平移不再锁速。
- `RoboControl_Struct.Robo_Chassis_Speed` 最终接入 `Chassis_Control.Vy_Target`，删除 `Chassis_Control.Vx_Target` 及对应赋值；左摇杆左右分量仅在 `RC_Side` 位于 `±0.7` 内时参与生成 `Vx`，避免侧拨杆处于自动跳模式时误驱动。遥控断连时由 `memset` 改为逐项清零摇杆和鼠标字段。
- `Get_Chassis_Wz()` 的 `FOLLOW/UpStep` 分支直接使用已折回 `±90°` 的 `Target_Direction_Err` 做 Wz 环，固定 `Target_Direction_Flag = 0`，移除旧的 `Yaw_Err` 正反 90°/180° 判断。`SPIN` 改为变速小陀螺：`WZ = 10 - 2·cos(2·方向误差)`，`SPIN_Direction_Flag` 只决定整体正反转；档位缩放改为 `0.5 / 0.625 / 0.75 / 0.85 / 1.0`。`Define.h` 删除旧的 `Robo_Vy/Vx_MaxSpeed*`，新增 `Robo_Wz_MaxMinSpeed = 2`、`Robo_Wz_MidSpeed = 10`。

**跳跃参数、离地缓冲与轮腿控制**
- `WheelLeg_Chassis.c`：三个等级的蹬伸腿长阈值 `0.20 / 0.25 / 0.33 → 0.22 / 0.27 / 0.35 m`，蹬腿沿杆前馈 `330 → 380 N`、爬升速率 `25 → 30`；收腿到位时间不再是统一 `0.08 s`，按等级设为 `0.15 / 0.20 / 0.28 s`，并在 Jump `flag == 3` 中动态选择。
- 重做离地腿长缓冲：进入离地时保存 `Leg_Length_Target_End` 并把目标腿长置 `0.35 m`；退出离地后由新增的 `Off2On_Length_Tim` 在 `0.5 s` 内从 `0.35 m` 线性过渡回保存的落地腿长；置 `Off_ground_Flag` 时同时给 `Cooldown_Time = 0.5 s`。进入/退出缓冲改按 `Off_ground_Flag` 边沿判断。
- 翻倒自起“摆腿到位”条件补上外层括号，修正左右腿目标/误差条件与后面的角度近90°分支的 `||` 优先级；`WheelLeg_SpringComp.c` 给 `phi1 / phi4` 初值，避免非法腿身份时使用未初始化值。
- `WheelLeg_LQR.c`：两处速度观测器 `L/R_vaEstimateKF_F` 的 `dt` 由 `0.002 → 0.001 s`；三次多项式求值改 Horner 嵌套形式；`WheelLeg_LQR_calculation()` 第二参数由结构体值传递改为 `const` 指针，并在非法 `Leg_LR` 时提前返回。

**通信、数值与并发保护**
- `Referee_Unpack.c`：`Referee_Data_Unpack()` / `ImageLink_Data_Unpack()` 的 `Judge_Length` 初始化为 0，只有 `Judge_Length > 0` 才继续递归解析后续帧，修复非法帧下 `*(frame + 0) == 0xA5` 导致无限递归、撑爆栈的问题；`Referee_Unpack.h` 注释 `#pragma PACK(push, 1)`。
- `USART_Driver.c` 的 `Tof_Date_Unpack()` 在找不到 `"d:"` 时直接返回，并把找结束字符 `'m'` 的循环限定最多 200 步，避免异常串口帧死循环或越界读。
- `CAN1/2/3_Err_Ticker` 与 `Motor_Data_StructTypeDef.Date_New` 加 `volatile`，对应头文件与 `ErrorHandle.c` 的 extern 同步，明确 CAN 中断与任务共享变量的可见性。
- `Function.c` 的 `Acc_and_Dec()` / `Acc_and_Dec_double()` 修正输出恰为 0 时的分支边界（`<= 0` → `< 0`、`> 0` → `>= 0`）：目标为正且当前为 0 时按加速度限幅起步，不再误归入减速分支。
- `Chassis.c` 的底盘状态双向同步改用 `Chassis_State_Last` 比较并回写该缓存，删除未更新的 `RoboControl_State_Last`，修复 `RoboControl_Struct.Chassis_State` 下发后无法正确回写 `Chassis_Control_Struct` 的问题。

**INS 数据链清理**
- `INS.c/.h` 停用并注释 `INS_Data_External` / `INS_Data_Internal`、`IMU_Param`、外部 IMU 接入回调 `INS_Get_Data_Call_Back()` 和 `IMU_Param_Correction()`；`INS_Task` 去掉 `#if (INS_USE_EKF)` 的另一分支，统一运行板载 BMI088 的四元数 EKF，姿态和运动加速度由单一 `INS` 结构输出。
- `Define.h`、`INS.h` 注释 `INS_Data_Gimbal → INS_Data_External`、`INS_Data_Self → INS_Data_Internal` 别名及 extern；`Aim.c`、`Communicate.c`、`RoboControl.c` 对旧 `INS_Data_Gimbal/Self` 的赋值/清零同步注释，不再维护失效的第二套姿态数据。

### UP（云台上板 / STM32G474）

- 本次无改动。

### 工程文件
- `Kawashiro_MC02.uvprojx` 的 C 编译优化选项 `<Optim>` 由 `0 → 2`：`0` 为 Keil 的“Default”（ARMCLANG 调用未显式传 `-O`），`2` 对应 Level 1，实际编译参数为 `-O1`，不是 `-O2`；同步暂存了重新生成的 `Kawashiro_MC02.hex`、`*.uvguix.*`、`.vscode/*` 的配置/构建日志，以及新增的 EmberProbe `.agents/skills/_emberprobe/agent-bridge.json`（工具配置，与固件逻辑无关）。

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
| 2026-12-02 03:12 | LQR新增SJ_or_Zzz_LQR开关：十状态(移植自SJ十状态工程，240个K系数逐位一致)与八状态两套并存可切，联动Chassis_Acc/Dec/Slow(15→3)与Leg_Length_Max(0.366→0.34)<br>离地检测重做：支撑力去掉轮组重力，判据合并为两腿离地+加速度<-7m/s²+冷却为0，跳跃置1s冷却，新增Cooldown_Time与Leg_Length_Target_End<br>INS中间层新增YawTotalAngle/Pitch_dot，Chassis不再对Pitch差分，供十状态LQR使用<br>清零提示音改Chassis_Flag_Reset，Chassis_UpStep音效由两次改一次，落地缓冲135→160N，补齐Jump flag==4落地缓冲 |
| 2026-12-18 18:35 | 自动跳跃重做：进入校验当前障碍距离小于1.5m且在可信范围，ToF延迟补偿短时初始化后改用速度卡尔曼融合轮位移/Chassis_Speed/Acceleration_Y，4σ新息门限抑制轮端打滑，检测后退即停用ToF，分等级最高点时间0.27/0.38/0.50s，取消右摇杆连续向右条件<br>新增摇杆矢量全向平移/倒车与目标方向控制，SPIN改为变速小陀螺Wz=10-2cos(2Δ)，接入Robo_Chassis_Speed并移除Vx_Target<br>调整各等级蹬伸腿长、蹬腿力与收腿到位时间，重做离地后0.5s腿长缓冲与冷却，修正翻倒自起条件优先级及轮腿保护<br>修复裁判/图传非法帧递归、ToF解包越界、Acc_and_Dec零边界和底盘状态同步，CAN共享变量加volatile；清理旧INS双数据链<br>Keil Optim 0→2(ARMCLANG实际-O1)，同步hex、工程配置与构建日志 |
