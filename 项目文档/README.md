# 项目文档索引

STM32C593RGT6 底盘 + 机械臂控制工程。本目录是方案与决策的唯一来源，原始方案已拆分为下列专题文档。待决定与验证事项统一记录在 [待确认问题.md](待确认问题.md)。

## 文档职责

| 文档 | 内容 | 什么时候改 |
|---|---|---|
| [面向对象架构.md](面向对象架构.md) | 分层、依赖规则、C 语言 OOP 规范、错误码、接收解析模型 | 架构规则或设备编码范式变化时 |
| [代码架构.md](代码架构.md) | 分层、目录、对象模型、数据结构、启动流程、硬件访问与 BSP、后续模块设计 | 分层或接口变化时 |
| [外设及硬件映射.md](外设及硬件映射.md) | CubeMX 已配外设、板级映射表、占位项、资源冲突、重生成注意事项 | 原理图到位、改 .ioc2 时 |
| [引脚速查_D08.27.md](引脚速查_D08.27.md) | D08.27 Control/Base 的最短引脚关系、初始化注意、连接器与跳线 | 换板或改原理图时 |
| [电机协议_ZDT_X.md](电机协议_ZDT_X.md) | 张大头 Emm / X 双固件帧格式、应答格式、CAN 映射、单位换算 | 协议核对或换驱动器时 |
| [电机设计_当前实现.md](电机设计_当前实现.md) | 电机 device 层当前代码结构与接收/读取流程 | 电机 device 接口或实现变化时 |
| [CAN驱动设计_当前实现.md](CAN驱动设计_当前实现.md) | CAN 驱动抽象：一个 Can 对应一路 FDCAN，订阅槽位、单缓冲/双缓冲/环形缓冲、`Can_Push_Rx_Frame` 中断入口 | CAN 驱动接口、槽位或缓冲模式变化时 |
| [通用缓冲区.md](通用缓冲区.md) | 通用 RingBuffer_t / DoubleBuffer_t：纯逻辑、调用方提供存储和临界区；CAN 槽位直接调用 | 缓冲区接口或并发约定变化时 |
| [IMU协议_ATK.md](IMU协议_ATK.md) | 正点原子陀螺仪的帧格式、校验算法、参考实现差异、待确认项 | 型号或协议核对后 |
| [IMU双缓冲实现.md](IMU双缓冲实现.md) | UART DMA + IDLE 收帧、原始帧双缓冲、读时解析、并发分析 | IMU 接收或缓冲实现调整时 |
| [PubSub设计.md](PubSub设计.md) | 通用发布订阅模块的数据结构、FreeRTOS API、并发、内存与项目用法 | PubSub 接口或策略变化时 |
| [电机协议_ZDT_X.md](电机协议_ZDT_X.md) | 张大头 X 固件帧格式、应答格式、CAN 映射推导、单位换算 | 协议核对或换驱动器时 |
| [FreeRTOS_CLI.md](FreeRTOS_CLI.md) | FreeRTOS-Plus-CLI 组件：来源、数据结构与 API、配置宏、依赖、接入清单、注意事项 | 接入 CLI 或升级组件时 |
| [待确认问题.md](待确认问题.md) | 未定项，按 P/H/S 编号，含影响面与当前处理方式 | 每次确认或推翻一条时 |
| [项目开发环境配置.md](项目开发环境配置.md) | 工具链版本与路径、编译命令、clangd/格式化配置、插件清单、已知环境问题 | 换机器、升级工具链、改构建配置时 |
| [Doxygen文档生成.md](Doxygen文档生成.md) | Doxygen 配置、入库策略（配置入库、生成物不入库）、收录范围、关键选项取舍、依赖安装 | 改 Doxyfile 或调整收录范围时 |
| [上位机遥控协议.md](上位机遥控协议.md) | 上位机→STM32 遥控命令逻辑字段：模式枚举（0~4）、各模式数值/单位/限幅、建议 8 字节编码、计数心跳/断连停车、与现有 C 接口对应及落地缺口 | 模式、字段或链路确定时 |
| [待确认问题.md](待确认问题.md) | 已确认决策、待决定问题、实现修正约束与台架验证清单 | 每次确认、推翻或验证一条时 |

## 状态标记

| 标记 | 含义 |
|---|---|
| `[已实现]` | 代码已存在且编译通过 |
| `[骨架]` | 代码存在，但协议或参数未经实物验证 |
| `[待实现]` | 只有设计，没有代码 |
| `[待确认]` | 缺少信息，不能擅自假设 |

## 当前基线（2026-12-25）

- 2026-12-27 全工程合并（BSP 真机接入 + 编码规范统一）：合并 `ddfc031`（D08.27 真机 BSP）与 `mzy`（规范整理），**命名统一按 `embedded-coding-standard`**：类型一律 `xxx_t`、枚举一律 `xxx_m`，`struct` 全部改为 typedef 匿名结构，不再以 `struct xxx` 作为类型名传参。
- `5_common/general/pubsub/` ：`PubSubTopic_t` / `PubSubSubscriber_t` 静态存储、FIFO/LATEST 策略，接口 `PubSub_Topic_Init` / `PubSub_Topic_Deinit` / `PubSub_Subscribe` / `PubSub_Publish` / `PubSub_Receive`；`PubSub_Publish` 保留投递统计出参 `PubSubResult_t *res`（可传 NULL）；FreeRTOS 开启 `configSUPPORT_STATIC_ALLOCATION=1`、堆 32768、栈溢出检测 2、malloc 失败钩子 1。
- `1_app/` 为**两个任务**：`command_task`（事件驱动：经 `HostLink_Read()` 取原帧解析并填充 `MotionCmd_t`、`seq` 计数心跳、仅在指令内容变化时发布 `MotionCmd_t`；每 20 ms 从 `g_feedback_topic` 取位姿并经 `HostLink_Write()` 回传上位机）和 `control_task`（5 ms 周期）。`control_task` 每拍按固定顺序执行：`ChassisOdometry_Get_Pose(&pose)` 在拍初消费上拍应答并更新位姿 → 收到 `MotionCmd_t` 调 `Motion_Set_Mode()` → 每拍调 `Motion_Calc(&pose, dt_s, &velocity, NULL)` 直接得到车体系速度（BODY 直通直接用命令速度）→ 通过唯一接口 `ChassisControl_Set_Body_Velocity()` 输出 → `ChassisOdometry_Request_Next()` 发下一次 0x36 查询 → 经 `g_feedback_topic` 发布 `MecanumPose_t` 位姿。Topic 对象只定义在 `topics.h`（无 `topics.c`），命令 Topic 由 `CommandTask_Init()` 初始化、反馈 Topic 由 `ControlTask_Init()` 初始化；两个任务入口各自创建 Subscriber 并 `PubSub_Subscribe()`，调用方直接使用 `PubSub_Publish()` / `PubSub_Receive()`。`chassis_task`、`motion_control_task`、`ChassisCmd_t`、`g_topic_chassis_cmd`、`topics.c`、`chassis_feedback.c`、`remote_cmd.c` 及 APP 自定义通信接口均已删除；`command_task` 心跳超时发布 `MOTION_CMD_STOP`，同内容心跳不重复发布。
- 代码根目录已按层编号：`1_app/`、`2_service/`、`3_device/`、`3_driver/`、`4_bsp/`、`5_common/`；**不设 `module` 层**，原先的整合类模块（运动学等）并入 `2_service/`；不设 `platform` 层。CAN 驱动归 `3_driver/can/`，device 通过 `Can_t *` 使用；device 子类的 UART 等运行期动作仍可直接调 HAL。
- `5_common/` 已分层：`error/`（`error_code.h`，统一错误码 `error_code_m`）、`general/`（与项目业务无关、可复用的基础组件/工具：`container_of.h`、`general/buffer/` 的 `RingBuffer_t`/`ByteRingBuffer_t`/`DoubleBuffer_t`、`general/math/math_utils/math_utils.h` 的 `Math_Clamp`/`Math_Wrap_Deg180`（以上仅依赖 C 标准库）、依赖 FreeRTOS 的 `general/pubsub/`）、`type/`（跨文件共享结构体，现有 `mecanum_types.h`）、`specific/`（项目专用公共模块）、`algorithm/`（通用算法，现有 `mecanum_kinematics.c/.h`、`pid.c/.h`）、`filter/`（通用滤波器：`kalman.c/.h` 一维角度+陀螺零偏卡尔曼、`lowpass.c/.h` 一阶/二阶低通）、`message/`（项目消息）；`7_cmake/user.cmake` 按子目录分别加 include 路径。
- 2026-12-23：在 `5_common/general/math/math_utils/math_utils.h` 抽出两个 header-only 通用数学工具：`Math_Clamp`（标量限幅）与 `Math_Wrap_Deg180`（角度折到 `[-180, 180]`）。motion 的本地限幅/折返、chassis_control 的 RPM 限幅、chassis_odometry 和 imu_atk 的角度折返全部改为复用这两个函数；π / `DEG2RAD` 常量暂不合并。
- 2026-12-21 新增 `3_driver/can/`（`can.c/.h`）：一个 `Can_t` 对应一路 FDCAN，提供 `Can_Init/Can_Write/Can_Read/Can_Subscribe`、槽位内单缓冲/双缓冲/环形缓冲（环形另有连续字节流 `ByteRingBuffer_t`）、中断入口 `Can_Push_Rx_Frame`；已接入 `Motor_CAN_t`、两个 ZDT 子类、host_link 与 BSP。详见 [CAN驱动设计_当前实现.md](CAN驱动设计_当前实现.md)。
- 2026-12-25：`3_device/host_link/` 为基类 + CAN 子类：`HostLink_t` 只持 `HostLinkOps_t`（`Read`/`Write`），`HostLink_Read/Write` 判空后转发；`HostLinkCAN_t` 持 `Can_t *` + `uint8_t slot`，由 BSP 调 `HostLink_CAN_Init` 后向上交 `HostLink_t *`。`App_Init(HostLink_t *)` 与 `command_task` 接口不变，仍不接触 Can 句柄/槽位。
- `3_device/motor/` 已接入 Can 抽象并编译通过：`Motor_t` 基类（`Set_Speed`/`Request_Position`/`Read_Position`/`Read_Delta` 全返回 `error_code_m`；内部 `int64_t total_counts` 连续累计，模 2^32 差分吸收回绕/跨零并输出每帧 `delta_rev`）、`Motor_CAN_t` 持有 `Can_t *can`/`rx_slot`/`node_id`（`Motor_CAN_Init` 调 `Motor_Init` + `Can_Subscribe`）、Emm/X 协议子类（自己组 `CanFrame_t` 直接调 `Can_Write`；`Read_Position`/`Read_Delta` 用 `Can_Read` 取 `CanFrame_t` 后做 ZDT 校验/连续计数）。详见 [电机设计_当前实现.md](电机设计_当前实现.md)。
- `3_device/imu/` 已实现并编译通过：`Imu_t` 基类（`Get_Angle`/`Set_Angle` 返回 `error_code_m`）、`Imu_ATK_t` 子类（`DoubleBuffer_t rx_buf` + `rx_storage[2][11]` 保存 11 字节**原始姿态帧**，中断侧 `Imu_ATK_On_Rx` 拆帧/校验后 `DoubleBuffer_Push`，读取侧在临界区 `DoubleBuffer_Read` 拷出并解析 int16 角度，缓存到 `raw_deg`/`raw_valid`，再叠加 `offset_deg` 并 wrap）。
- `2_service/chassis/` 已实现并编译通过：控制模块 `chassis_control.c/.h`（绑定四个 `Motor_t *`，车体速度→逆解→`Motor_Set_Speed`）；里程计模块 `chassis_odometry.c/.h`（绑定四个 `Motor_t *` 与 `Imu_t *`，`ChassisOdometry_Get_Pose(&pose)` 在 `Request_Next()` 后的首次调用里消费已到数据、读 IMU 并积分，后续同周期调用取缓存；`ChassisOdometry_Request_Next()` 供拍末发下一次查询）。世界航向零点由 IMU 的 `offset_deg`/`Imu_Set_Angle()` 唯一管理，里程计直接使用 `Imu_Get_Angle().z_deg`；`ChassisOdometry_Set_World_Pose()` 的 yaw 设置转调 `Imu_Set_Angle()`。
- `2_service/motion/` 已实现并编译通过：`motion.c/.h` + `motion_config.h`，对外仅 `Motion_Init()`、`Motion_Set_Mode()`、`Motion_Calc()` 三个接口：`Motion_Set_Mode()` 受理 IDLE / MOVE_TO_POSE（世界系平移 + 航向梯形参考轨迹，前馈 + 参考跟踪反馈，到位自动回 IDLE）/ HEADING_SPEED（车体 vx/vy 合速度限幅 + 目标航向 PID 保持）/ WORLD_VELOCITY（世界系 vx/vy/wz 每拍按当前航向旋转到车体系）；`Motion_Calc()` 接收 `control_task` 传入的位姿纯计算车体系速度与计算后的模式，不读里程计、不写电机。参考轨迹的规划与推进（`MotionTraj_t`、`MotionTraj_Plan()`、`MotionTraj_Step()`、`MotionTraj_Is_Done()`）保留在独立内部模块 `motion_traj.c/.h`；`5_common/algorithm/pid.c/.h` 为通用 PID。
- **接口变更提醒（2026-12-27）**：`2_service/motion` 对外接口收敛为 `Motion_Init` / `Motion_Set_Mode` / `Motion_Calc`。旧接口 `Motion_Update()`、`Motion_Stop()`、`Motion_Move_To_Pose()`、`Motion_Set_Heading_Speed()`、`Motion_Set_World_Velocity()`、`Motion_Update_Velocity()`、`Motion_Reset()`、`Motion_Is_Done()`、`Motion_Get_Mode()` 均已删除。**仓库外的 PC 端仿真工程或其它独立调用者必须同步修改**：收到命令时调 `Motion_Set_Mode(&setpoint)`，每周期调 `Motion_Calc(&pose, dt_s, &velocity, NULL)` 取得车体速度，再由调用者自己调用 `ChassisControl_Set_Body_Velocity()` 下发；停车改为 `Motion_Set_Mode(&(MotionSetpoint_t){.mode = MOTION_MODE_IDLE})`，零速度同样由调用者在下一周期下发。
- 设备层规则：Ops 只放任务侧运行时多态接口（不含 `Init`、不含中断入口）；`Init` 按类链式调用；中断入口是子类公开函数、由 BSP 调用；CubeMX 生成时钟/引脚/外设基础配置/DMA/NVIC/IRQHandler，device `Init` 只用传入句柄做运行期动作（启动总线/启动 ToIdle DMA）。
- `4_bsp/` 已实现：`board_init.c/.h` 只创建设备（CAN1/CAN2、四个 Emm 电机、IMU、`HostLink_CAN`），不 include APP/SERVICE；`board_callback.c` 分发 FDCAN FIFO0 帧并把 USART6 DMA/IDLE 字节交给 `Imu_ATK_OnRx` 后重挂。公开基类句柄放在 `3_device/device_handles.h`（weak/selectany 头文件单实例写法，`g_host_link`/`g_imu`/`g_motor[]`）；`g_host_rx_notify` 由 `CommandTask_Init()` 注册，BSP 只触发。`App_Init()` 负责 `ChassisControl_Init` / `ChassisOdometry_Init` / `Motion_Init` 及任务创建；`main.c` 为 `mx_system_init()` → `Board_Init()` → `App_Init(g_host_link)`。
- 原理图 D08.27 已确认：Control J31 ↔ Base J30；FDCAN2=PB6/PB5、STB=PA12；FDCAN1=PB9/PB8、STB=PB14；UART4=PC10/PC11、DE=PB2；UART5=PC12/PD2、ZP_OK=PB7；USART6=PC6(OD)/PC7；IMU 为 ATK-MS601M。IMU 已从 USART2 迁移到 USART6，FDCAN2 已从 PB13/PB12 迁移到 PB6/PB5。
- 电机链路仍为 FDCAN2 经典 CAN 1 Mbps、扩展帧 ID；`Can_Init`（BSP 调一次）在总线 IDLE 时调用 `HAL_FDCAN_Start()`（CubeMX 生成配置），`Motor_CAN_Init` 只做 `Motor_Init` + `Can_Subscribe`。CAN1 硬件为独立 TCAN1044V，当前暂配经典 CAN；CAN FD 参数和树莓派桥接协议仍待定。
- Emm_V5.0 为当前电机固件默认值，并保留 X 固件实现分支。IMU 型号/串口已确认；关节转换板与 ZP 舵机的应用层协议仍待手册。
- 已通过固件构建验证：`cmake --build --preset debug_GCC_STM32C593RGT6`。

## 维护约定

1. 改动的理由写进对应文档的变更记录，不另设总日志。
2. 任何新增的"不知道"，先写进 [待确认问题.md](待确认问题.md) 再写代码，不允许在代码里用魔法数字代替。
3. 只有 `4_bsp/board_init.c` 与 `4_bsp/board_config.h` 允许出现"哪个轮子挂哪个地址"这类板级信息。
4. `generated/` 下的文件都会被 CubeMX 覆盖，改动必须在 [外设及硬件映射.md](外设及硬件映射.md) 的"重生成检查清单"里登记。
