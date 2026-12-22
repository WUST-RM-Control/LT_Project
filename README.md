# LT_Project
轮腿上下板代码

## 本次提交说明

> 重做 ToF：新增 STP-23L 二进制帧解析/校验/重同步与 12 点帧内线性回归，配合距离-速度卡尔曼滤波和 DWT 时戳外推输出障碍距离；USART10 改为 256 字节 DMA 接收并降到 230400 波特率。自动跳跃移除上一版的位移历史/速度卡尔曼融合状态机，改为使用 ToF 外推结果、底盘速度积分和近距 1 m 突变抑制的简化判据，最高点时间缩短为 0.17 / 0.25 / 0.33 s。新增 ADC1 电池电压 DMA 采样与低于 22 V 的欠压报警；右前/右后关节电机 CAN 通道互换，重标 Pitch 安装角，加速倒地缓自起收腿阶段并允许按当前摆角就近选择 ±90° 目标；同步 Keil 工程、hex 与调试配置。

### Down（轮腿底盘 / STM32H723）

**ToF：STP-23L 协议解析与距离/速度估计（新增 `Tof_Driver.c/.h`）**
- 按 STP-23L `0x02` 测距帧定义 `Tof_Frame_t` / `Tof_Point_t`：4 字节 `0xAA` 帧头、地址 `0x00`、命令 `0x02`、块偏移 `0`、数据长度 `0xB8`（184）、12 个 15 字节点（距离 mm、噪声、接收峰值、置信度、积分次数、温度表征值）、4 字节时间戳和 1 字节校验和，整帧 195 字节；校验和为地址字节到时间戳末字节的逐字节累加和低 8 位。
- `Tof_Feed()` 流式拼接跨 UART 回调的半帧/多帧：丢弃帧头前的杂散字节，凑齐固定字段后立即校验地址/命令/偏移/长度，不合法或整帧校验和错误时在缓冲区内寻找下一个 `0xAA` 帧头重同步，并保留末尾可能是半个帧头的字节。`Tof_Date_Unpack()` 校验长度、帧头、固定字段与校验和后解码，失败时保留上一次有效帧；`Tof_Reset()` 清空半帧缓存并使估计器失效，由 UART 错误回调调用。
- 共享帧使用 `Tof_FrameSeq` 奇偶序号 + `__DMB()` 在解码前后保护，并记录 `DWT->CYCCNT` 接收时戳；`Tof_Estimate()` 在 `Robo_Task` 中检测到偶数且更新的序号后拷贝快照、再次核对序号，避免任务与 UART 回调并发读到半帧。
- 每个点需 `confidence ≥ 80` 且距离在 `0.03～7.5 m` 内才有效；有效点少于 4 个时置 `Invalid_Points` 并使估计失效。帧内 12 点按约 `1/120 s` 间隔排列，对有效点做最小二乘直线拟合，用均值与斜率（斜率换算为距离变化速度）描述本帧，并补偿 `0.01834 s` 的测量延迟到帧到达时刻；航迹丢失时用两点候选搜索簇，要求至少 4 点、斜率不超过 `8 m/s`、候选残差 `≤ 0.020 m`、拟合 RMS `≤ 0.025 m`。
- 距离/速度二维卡尔曼滤波：过程噪声 `0.100`，位置方差下限 `(0.005 m)²`、速度方差下限 `(0.020 m/s)²`；已初始化时按各点年龄预测并以 `0.070 m` 位置门限筛内点，再剔除超出 `max(0.020 m, 4σ)` 的点后重拟合。候选一致点数 `≥ 8` 且与预测偏差 `≥ 0.120 m` 判为 `Jump` 并重锚，偏差在门限内判为 `Reacquire`；不足 8 点或无法找到直线则判 `No_Track` / `Incoherent` 并使估计失效。
- `Tof_Estimate()` 每周期用帧到达后经过的 DWT 周期数按速度外推当前距离，输出 `Tof_Displacement_M`（m）和 `Tof_Speed_M`（`d(distance)/dt`，m/s，接近障碍为负）；未初始化、帧间隔或外推龄期超过 `0.300 s`、距离越界或 `|速度| > 12 m/s` 时返回 `-1` 并把两个输出清零。`Tof_Estimate_State` 保留方差 `p00/p01/p11`、有效/无效帧数、`jumps`、`last_kind` 等调试量；`Tof_Estimate_Reset()` 可重置估计器。
- `USART_Driver.c` 删除旧的 `"d:...m"` ASCII 距离解包及 `Tof_Displacement/Tof_Displacement_M` 全局量，改为 `Tof_Feed(UART10_RX_Data, Size)`；USART10 接收缓冲由 128 扩到 256 字节，空闲接收与错误回调统一按 256 重装 DMA，错误回调额外调用 `Tof_Reset()`。`usart.c` 与 `Kawashiro_MC02.ioc` 中 USART10 波特率由 `921600 → 230400`。

**自动跳跃：改为 ToF 外推 + 底盘速度积分判据**
- `Robo_Task` 每周期先调用 `Tof_Estimate(&Tof_Displacement_M, &Tof_Speed_M)`，两个全局量改在 `RoboControl.c` 定义。`Jump_Automatic_Fun()` 删除上一版的 `Idle/Acquire/Track` 状态机、ToF 延迟标定与 1024 点融合位移历史、距离卡尔曼、轮端/`Chassis_Speed`/`Acceleration_Y` 速度卡尔曼及 `4σ` 新息门限，也移除进入时 `[0.16, 1.50) m` 距离校验、超限蜂鸣报警、后退停用 ToF 与 `0.25 s` 初始化阶段。
- 新逻辑仅在 `Jump_Automatic = 1` 且底盘处于 `Chassis_FOLLOW` 时工作，`Dt` 非法（非有限、`≤ 0` 或 `> 0.10 s`）或 `Chassis_Speed` 非有限时清零估计状态并退出；首个有效 ToF 作为距离锚点，之后每周期先按 `Obj_Dis_Est -= Chassis_Speed * Dt` 用底盘速度外推（前进使距离减小、倒车使距离增大）。ToF 为 0 或非有限时保持速度积分并置 `Jump_Auto_Using_Integration = 1`。
- ToF 有效时，若上一次接受的 ToF 与当前 ToF 都在 `3.50 m` 内且 `|Tof - Obj_Dis_Est| > 1.00 m`，视为近距突跳，丢弃新值继续用速度积分；其余情况（含任一方 `> 3.50 m` 的远距跳变）直接把 `Obj_Dis_Est` 重新锚定为新 ToF。新增/保留调试量 `Jump_Auto_Last_Tof_M`、`Jump_Auto_Has_Estimate`、`Jump_Auto_Using_Integration`；`Tof_Speed_M` 当前仅输出，未参与起跳判据。
- 起跳速度范围改为显式命名的 `Jump_Auto_Speed_Min_Mps = 0.40`、`Jump_Auto_Speed_Max_Mps = 3.00 m/s`；`Jump_Level` 1/2/3 的跳至最高点时间由 `0.27 / 0.38 / 0.50 s` 改为 `0.17 / 0.25 / 0.33 s`（默认仍取等级 1）。起跳判据保持 `0 < Obj_Dis_Est ≤ Chassis_Speed × T`。

**24 V 输入电压监测（`ErrorHandle.c`）**
- 新增 `float ADC_Battery_VCC(void)`：首次调用用 `ADC1`（`hadc1`）做 `ADC_CALIB_OFFSET` 单端校准并启动 16 位连续转换 + DMA 循环采样，64 个 `uint16_t` 样本写入 `static volatile` 缓冲区；启动后等待首次 `HAL_ADC_STATE_REG_EOC`，超过 `50 ms` 停止 DMA 并返回 `0.0f`，成功后置启动标志。
- 后续每次调用对 64 点求平均，按 `均值 × 3.3 / 65535 × 11` 换算电池电压（`ADC_2_VCC_K = 11`）。`ErrorHandle_Task` 每轮调用检测，低于 `22.0 V` 时触发 `Buzzer_SoundEffect_SuperCap_Undervoltage` 音效；`Robo_Stop()` 仍被注释，当前仅报警、不自动停机。

**CAN 映射、IMU 标定与倒地缓自起**
- `Define.h` 互换右腿两个关节电机的 FDCAN 通道：右腿车头 `Chassis_JointMotor3_CAN` 由 `hfdcan1 → hfdcan2`，右腿车尾 `Chassis_JointMotor4_CAN` 由 `hfdcan2 → hfdcan1`，发送/反馈 ID 不变；左腿仍为 `hfdcan1`。
- `INS_Chassis_Data.c` 的 Pitch 安装角补偿 `INS_CHASSIS_MOUNT_PITCH_DEG` 由 `+3.3660f` 重标为 `+2.58f`（度），Roll 保持 `-1.5°`。
- `WheelLeg_Chassis.c` 的倒地缓自起收腿阶段加速：摆角速度 `100 → 150 °/s`，腿长收拢速度 `0.4 → 0.9 m/s`。新增按进入时总角符号锁存的 `L_signed_Angle` / `R_signed_Angle`（左腿 `L_A0 > 0` 取 `+1` 否则 `-1`，右腿 `R_A0 < 0` 取 `+1` 否则 `-1`），目标总角改为从当前反馈沿最短弧分别摆向 `L_signed_Angle × 90°`、`R_signed_Angle × (-90°)`，摆腿到位判定也同步改用带符号的 ±90° 目标，使腿已处于反侧时也能按当前侧就近进入摆腿阶段。

### UP（云台上板 / STM32G474）

- 本次无改动。

### 工程文件
- `Kawashiro_MC02.uvprojx` 在 Hardware 组加入 `..\User\Hardware\Tof_Driver.c`，`Kawashiro_MC02.uvoptx` 同步加入该文件并重排后续 `FileNumber`；按上述改动重新生成 `Kawashiro_MC02/Kawashiro_MC02.hex`（构建日志 `0 Error(s), 2 Warning(s)`，两条均为 USB 库 `USBD_LPM_ENABLED` 宏重定义）。`Kawashiro_MC02.ioc` 的 USART10 波特率同步为 `230400`，`.mxproject` 仅把 `USB_DEVICE` 头文件路径大小写改为 `USB_Device`。
- 同步暂存了 `.vscode/uv4.log`、`uv4.log.lock`、`keil-assistant.log`、`Kawashiro_MC02.uvguix.33223` 的构建日志/窗口与标签布局变化，`.vscode/settings.json` 的本地 EmberProbe 地址 `emberprobe.xrEndpoint` 由 `192.168.137.244:3241` 改为 `10.252.97.52:3241`，以及 `.agents/skills/*/.emberprobe-skill.json` 的 `installedAt` 刷新和 `_emberprobe/agent-bridge.json` 删除；这些属于工程/调试工具状态，与固件逻辑无关。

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
