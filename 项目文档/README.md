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
| [CAN驱动设计_当前实现.md](CAN驱动设计_当前实现.md) | CAN 驱动抽象：一个 Can 对应一路 FDCAN，订阅槽位、单缓冲/双缓冲/环形缓冲、`Can_PushRxFrame` 中断入口 | CAN 驱动接口、槽位或缓冲模式变化时 |
| [通用缓冲区.md](通用缓冲区.md) | 通用 RingBuffer / DoubleBuffer：纯逻辑、调用方提供存储和临界区；CAN 槽位直接调用 | 缓冲区接口或并发约定变化时 |
| [IMU协议_ATK.md](IMU协议_ATK.md) | 正点原子陀螺仪的帧格式、校验算法、参考实现差异、待确认项 | 型号或协议核对后 |
| [IMU双缓冲实现.md](IMU双缓冲实现.md) | UART DMA + IDLE 收帧、原始帧双缓冲、读时解析、并发分析 | IMU 接收或缓冲实现调整时 |
| [PubSub设计.md](PubSub设计.md) | 通用发布订阅模块的数据结构、FreeRTOS API、并发、内存与项目用法 | PubSub 接口或策略变化时 |
| [电机协议_ZDT_X.md](电机协议_ZDT_X.md) | 张大头 X 固件帧格式、应答格式、CAN 映射推导、单位换算 | 协议核对或换驱动器时 |
| [FreeRTOS_CLI.md](FreeRTOS_CLI.md) | FreeRTOS-Plus-CLI 组件：来源、数据结构与 API、配置宏、依赖、接入清单、注意事项 | 接入 CLI 或升级组件时 |
| [待确认问题.md](待确认问题.md) | 未定项，按 P/H/S 编号，含影响面与当前处理方式 | 每次确认或推翻一条时 |
| [项目开发环境配置.md](项目开发环境配置.md) | 工具链版本与路径、编译命令、clangd/格式化配置、插件清单、已知环境问题 | 换机器、升级工具链、改构建配置时 |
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

- `5_common/general/pubsub/` 已实现并编译通过：`Topic_t`/`Subscriber_t` 静态存储、FIFO/LATEST 策略、`PubSub_TopicInit/Deinit`/`Subscribe`/`Publish`/`Receive`；FreeRTOS 开启 `configSUPPORT_STATIC_ALLOCATION=1`、堆 32768、栈溢出检测 2、malloc 失败钩子 1。
- `1_app/` 已重构为**两个任务**：`command_task`（事件驱动：经 `HostLink_Read()` 取原帧解析并填充 `MotionCmd_t`、`seq` 计数心跳、仅在指令内容变化时发布 `MotionCmd_t`；每 20 ms 从 `g_feedback_topic` 取位姿并经 `HostLink_Write()` 回传上位机）和 `control_task`（5 ms 周期）。`control_task` 每拍按固定顺序执行：`ChassisOdometry_GetPose(&pose)` 在拍初消费上拍应答并更新位姿 → 收到 `MotionCmd_t` 调 `Motion_SetMode()` → 每拍调 `Motion_Calc(&pose, dt_s, &velocity, NULL)` 直接得到车体系速度（BODY 直通直接用命令速度）→ 通过唯一接口 `ChassisControl_SetBodyVelocity()` 输出 → `ChassisOdometry_RequestNext()` 发下一次 0x36 查询 → 经 `g_feedback_topic` 发布 `MecanumPose_t` 位姿。Topic 对象只定义在 `topics.h`（无 `topics.c`），命令 Topic 由 `CommandTask_Init()` 初始化、反馈 Topic 由 `ControlTask_Init()` 初始化；两个任务入口各自创建 Subscriber 并 `PubSub_Subscribe()`，调用方直接使用 `PubSub_Publish()` / `PubSub_Receive()`。`chassis_task`、`motion_control_task`、`ChassisCmd_t`、`g_topic_chassis_cmd`、`topics.c`、`chassis_feedback.c`、`remote_cmd.c` 及 APP 自定义通信接口均已删除；`command_task` 心跳超时发布 `MOTION_CMD_STOP`，同内容心跳不重复发布。
- 代码根目录已按层编号：`1_app/`、`2_service/`、`3_device/`、`3_driver/`、`4_bsp/`、`5_common/`；**不设 `module` 层**，原先的整合类模块（运动学等）并入 `2_service/`；不设 `platform` 层。CAN 驱动归 `3_driver/can/`，device 可通过 `Can *` 使用；device 子类的 UART 等运行期动作仍可直接调 HAL。
- `5_common/` 已分层：`error/`（`error_code.h`，6 个通用错误码）、`general/`（与项目业务无关、可复用的基础组件/工具，不等同“所有通用代码”：`container_of.h`、`general/buffer/` 的 `RingBuffer`/`ByteRingBuffer`/`DoubleBuffer`、`general/math/math_utils/math_utils.h` 的 `Math_Clamp`/`Math_WrapDeg180`（以上仅依赖 C 标准库）、依赖 FreeRTOS 的 `general/pubsub/`）、`type/`（跨文件共享结构体，现有 `mecanum_types.h`）、`specific/`（项目专用公共模块）、`algorithm/`（通用算法，现有 `mecanum_kinematics.c/.h`、`pid.c/.h`）、`filter/`（通用滤波器：`kalman.c/.h` 一维角度+陀螺零偏卡尔曼、`lowpass.c/.h` 一阶/二阶低通）、`message/`（项目消息）；`7_cmake/user.cmake` 按子目录分别加 include 路径。
- 2026-12-23：在 `5_common/general/math/math_utils/math_utils.h` 抽出两个 header-only 通用数学工具：`Math_Clamp`（标量限幅）与 `Math_WrapDeg180`（角度折到 `[-180, 180]`）。motion 的本地 `motion_clamp`/`motion_wrap_deg`、chassis_control 的 RPM 限幅、chassis_odometry 和 imu_atk 的角度折返全部改为复用这两个函数；π / `DEG2RAD` 常量暂不合并。
- 2026-12-21 新增 `3_driver/can/`（`can.c/.h`）：一个 `Can` 对应一路 FDCAN，提供 `Can_Init/Can_Write/Can_Read/Can_Subscribe`、槽位内单缓冲/双缓冲/环形缓冲（环形另有连续字节流 `ByteRingBuffer`）、中断入口 `Can_PushRxFrame`；已接入 `Motor_CAN`、两个 ZDT 子类、host_link 与 BSP。详见 [CAN驱动设计_当前实现.md](CAN驱动设计_当前实现.md)。
- 2026-12-25：`3_device/host_link/` 改为基类 + CAN 子类：`HostLink` 只持 `HostLinkOps`（`Read`/`Write`），`HostLink_Read/Write` 判空后转发；`HostLink_CAN` 持 `Can *` + `uint8_t slot`，由 BSP 调 `HostLink_CAN_Init` 后向上交 `HostLink *`。`App_Init(HostLink *)` 与 `command_task` 接口不变，仍不接触 Can 句柄/槽位。
- `3_device/motor/` 已接入 Can 抽象并编译通过：`Motor` 基类（`SetSpeed`/`RequestPosition`/`ReadPosition`/`ReadDelta` 全返回 `error_code_t`；内部 `int64_t total_counts` 连续累计，模 2^32 差分吸收回绕/跨零并输出每帧 `delta_rev`）、`Motor_CAN` 持有 `Can *can`/`rx_slot`/`node_id`（`Motor_CAN_Init` 调 `Motor_Init` + `Can_Subscribe`）、Emm/X 协议子类（自己组 `CanFrame` 直接调 `Can_Write`；`ReadPosition`/`ReadDelta` 用 `Can_Read` 取 `CanFrame` 后做 ZDT 校验/连续计数；原 `rx_frame[7]`/`OnRxFrame` 已删除）。详见 [电机设计_当前实现.md](电机设计_当前实现.md)。
- `3_device/imu/` 已实现并编译通过：`IMU` 基类（`GetAngle`/`SetAngle` 返回 `error_code_t`）、`Imu_ATK` 子类（`DoubleBuffer rx_buf` + `rx_storage[2][11]` 保存 11 字节**原始姿态帧**，中断侧 `Imu_ATK_OnRx` 拆帧/校验后 `DoubleBuffer_Push`，读取侧在临界区 `DoubleBuffer_Read` 拷出并解析 int16 角度，缓存到 `raw_deg`/`raw_valid`，再叠加 `offset_deg` 并 wrap）。
- `2_service/chassis/` 已实现并编译通过：控制模块 `chassis_control.c/.h`（绑定四个 `Motor *`，车体速度→逆解→`Motor_SetSpeed`）；里程计模块 `chassis_odometry.c/.h`（绑定四个 `Motor *` 与 `IMU *`，`ChassisOdometry_GetPose(&pose)` 在 `RequestNext()` 后的首次调用里消费已到数据、读 IMU 并积分，后续同周期调用取缓存；`ChassisOdometry_RequestNext()` 供拍末发下一次查询；旧组合接口 `ChassisOdometry_Update()` 与独立 `UpdateReadings()` 均已删除）。世界航向零点由 IMU 的 `offset_deg`/`Imu_SetAngle()` 唯一管理，里程计直接使用 `Imu_GetAngle().z_deg`；`SetWorldPose()` 的 yaw 设置转调 `Imu_SetAngle()`，里程计不再有 `yaw_offset_deg`。
- `2_service/motion/` 已实现并编译通过：`motion.c/.h` + `motion_config.h`，对外仅 `Motion_Init()`、`Motion_SetMode()`、`Motion_Calc()` 三个接口：`Motion_SetMode()` 受理 IDLE / MOVE_TO_POSE（世界系平移 + 航向梯形参考轨迹，前馈 + 参考跟踪反馈，到位自动回 IDLE）/ HEADING_SPEED（车体 vx/vy 合速度限幅 + 目标航向 PID 保持）/ WORLD_VELOCITY（世界系 vx/vy/wz 每拍按当前航向旋转到车体系）；`Motion_Calc()` 接收 `control_task` 传入的位姿纯计算车体系速度与计算后的模式，不读里程计、不写电机；`5_common/algorithm/pid.c/.h` 为通用 PID。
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
