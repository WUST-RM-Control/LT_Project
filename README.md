# LT_Project
轮腿上下板代码

## 本次提交说明

> 新增 `SJ_or_Zzz_LQR` 开关：十状态（移植自 SJ 十状态工程）与八状态两套 LQR 并存可切，切换同时联动加速度限幅与腿长上限；离地检测重做（支撑力去轮组重力、-7 m/s² 阈值 + 1 s 冷却、新增 `Cooldown_Time` / `Leg_Length_Target_End`）；`YawTotalAngle` / `Pitch_dot` 收进 INS 中间层，`Chassis_Task` 不再对 Pitch 差分；一键清零提示音改用 `Chassis_Flag_Reset`，落地缓冲 135 → 160 N 并补齐 Jump `case 4`。

### Down（轮腿底盘 / STM32H723）

**LQR 双模型可切换：`SJ_or_Zzz_LQR`**
- `Define.h` 新增 `#define SJ_or_Zzz_LQR 0`：0 = 原有八状态模型（当前在用），1 = 从 SJ 十状态工程移植的模型。同一个开关还联动 `Chassis_Acc/Dec/Slow`（15 → 3 m/s²）与 `Leg_Length_Max`（0.366 → 0.34）——换模型的同时换了加速度限幅与腿长上限，不是单一变量。
- `WheelLeg_LQR.h/.c` 用 `#if (SJ_or_Zzz_LQR) / #else / #endif` 各存一整套：十状态版有 `State[10]`、`Target/Error[10]`、`LQR_K[4][10]`、`LQR_Output[4]` 与 4 个 valid 标志；八状态版仍是 `State[9] + LQR_K_Left[12] + LQR_K_Right[12]`，原样保留未动。
- 十状态版的 240 个 `Poly_Coefficient` 与原 SJ 工程逐位一致；归一化对比 320 行只差 6 行，且都是等价替换或更严格：`Angle_to_Radain → Angle2Radain`（本工程已删旧宏）、yaw/yaw_dot/pitch_dot 改取 `Chassis_Control` 里的同源量、多判一个 `INS_Chassis_Data.If_Ready`。
- 十状态版自带保护：每拍先清零 `LQR_Wheel_Torque_Target`、腿长 clamp 0.12~0.36（越界直接 `ClearTarget`）、检查 6 个电机在线与 `isfinite`；八状态版保持原样（无 clamp）。
- 两套误差定义不同（十状态 `Error = Target - State`；八状态把“实际 − 目标”直接放进 `State[3]`），K 表与误差定义绑定，不能跨套拷贝系数。

**离地检测重做**
- 支撑力去掉轮组重力项，只保留沿杆力/摆角力矩在竖直方向的投影（`Leg_Left/Right_Support_Force`）。
- 判据收拢到一处：左右腿都判离地 + `Acceleration_Z < Chassis_Detect_Acceleration_Z` + `Cooldown_Time == 0` 才置 `Off_ground_Flag`；阈值 `-5.0 → -7.0 m/s²`。
- `WheelLeg_Chassis.h` 新增 `Cooldown_Time`（跳跃时置 1.0 s，按 `Chassis_Dt` 递减到 0）与 `Leg_Length_Target_End`（进入离地瞬间记录目标腿长）。
- 原来“降腿打到负向限幅会误判离地”的临时保护，改成“离地标志保持到两腿重新触地”。

**姿态数据链**
- `INS_Chassis_Data` 新增 `YawTotalAngle`（连续航向角）与 `Pitch_dot`（`-INS.Gyro[X]`，与 Pitch 同向）；`Chassis.h` 增加 `YawTotalAngle` 字段。
- `Chassis_Task` 的 `Pitch_dot` 不再对 Pitch 做差分（1 kHz 下差分噪声大），直接取 `INS_Chassis_Data.Pitch_dot`，同时补 `YawTotalAngle` 赋值——十状态 LQR 的 yaw / yaw_dot 两个状态就靠这两个量。

**蜂鸣器与落地缓冲**
- 一键清零的提示音由 `SystemStart` 换成新增的 `Chassis_Flag_Reset`。
- `Chassis_UpStep` 音效由“两次上扬”改为“一次”（去掉 `for` 循环）。
- `Soft_landing_Comp_F` 135 → 160 N；`WheelLeg_Output` 的 Jump 分支补齐 `case 4`（落地缓冲：沿杆力 = 弹簧 + 落地缓冲恒力 + 腿长速度环，轮力矩置 0）。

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
| 2026-12-02 03:12 | LQR新增SJ_or_Zzz_LQR开关：十状态(移植自SJ十状态工程，240个K系数逐位一致)与八状态两套并存可切，联动Chassis_Acc/Dec/Slow(15→3)与Leg_Length_Max(0.366→0.34)<br>离地检测重做：支撑力去掉轮组重力，判据合并为两腿离地+加速度<-7m/s²+冷却为0，跳跃置1s冷却，新增Cooldown_Time与Leg_Length_Target_End<br>INS中间层新增YawTotalAngle/Pitch_dot，Chassis不再对Pitch差分，供十状态LQR使用<br>清零提示音改Chassis_Flag_Reset，Chassis_UpStep音效由两次改一次，落地缓冲135→160N，补齐Jump flag==4落地缓冲 |
