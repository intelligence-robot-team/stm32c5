# 项目文档索引

STM32C593RGT6 底盘 + 机械臂控制工程。本目录是方案与决策的唯一来源，原始方案已拆分为下列专题文档。待决定与验证事项统一记录在 [待确认问题.md](待确认问题.md)。

## 文档职责

| 文档 | 内容 | 什么时候改 |
|---|---|---|
| [面向对象架构.md](面向对象架构.md) | 分层、依赖规则、C 语言 OOP 规范、错误码、接收解析模型 | 架构规则或设备编码范式变化时 |
| [代码架构.md](代码架构.md) | 分层、目录、对象模型、数据结构、启动流程、硬件访问与 BSP、后续模块设计 | 分层或接口变化时 |
| [外设及硬件映射.md](外设及硬件映射.md) | CubeMX 已配外设、板级映射表、占位项、资源冲突、重生成注意事项 | 原理图到位、改 .ioc2 时 |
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
| [上位机遥控协议.md](上位机遥控协议.md) | 上位机→STM32 遥控命令逻辑字段：模式枚举（0~4）、各模式数值/单位/限幅、建议 8 字节编码、停止/命令保持、与现有 C 接口对应及落地缺口 | 模式、字段或链路确定时 |
| [待确认问题.md](待确认问题.md) | 已确认决策、待决定问题、实现修正约束与台架验证清单 | 每次确认、推翻或验证一条时 |

## 状态标记

| 标记 | 含义 |
|---|---|
| `[已实现]` | 代码已存在且编译通过 |
| `[骨架]` | 代码存在，但协议或参数未经实物验证 |
| `[待实现]` | 只有设计，没有代码 |
| `[待确认]` | 缺少信息，不能擅自假设 |

## 当前基线（2026-12-20）

- `5_common/general/pubsub/` 已实现并编译通过：`PubSubTopic_t`/`PubSubSubscriber_t` 静态存储、FIFO/LATEST 策略、`PubSub_TopicInit`/`Subscribe`/`Publish`/`Receive`；FreeRTOS 开启 `configSUPPORT_STATIC_ALLOCATION=1`、堆 32768、栈溢出检测 2、malloc 失败钩子 1。`Topic`/`Subscriber` 类型统一带 `PubSub` 前缀，避免与业务 Topic 混淆。
- `1_app/` 已实现（2026-12-21 重构后部分 TU 单独编译通过）：`app_init.c/.h`（初始化 + 调度器 + RTOS 钩子）、`topics/`（`g_topic_chassis_cmd`/`g_topic_motion_cmd` LATEST、`g_topic_remote_cmd` FIFO 预留）、`messages/`（`ChassisCmd_t`、`MotionCmd_t`、`RemoteCmdDto_t`、`Chassis_Feedback_t` 双缓冲）、`tasks/`（`chassis_task`、`motion_control_task`）。`chassis_task` 是唯一的电机命令执行者与唯一的 `ChassisOdometry_Update()` 调用者；`motion_control_task` 用 `Motion_UpdateVelocity()` 算车体速度后发布 `ChassisCmd_t`（BODY）给 `chassis_task`，不再直接驱动电机。**两个任务都不做心跳/命令超时判断**：`chassis_task` 持续执行最后一条命令，`motion_control_task` 持续执行直到新运动命令、STOP 或 MoveToPose 到位；只有显式 STOP/新命令才能改变输出。`MotionCmd_t.cmd_id` 为内部新命令编号：新一次执行意图 +1，同一执行意图的重复下发保持不变。内部消息不带外部 `seq`。**原 `command_task` 与 `app_control`（控制源/驱动路径仲裁、`motion_active`）均已删除**：通讯改由队友的 CLI 方案负责，`RemoteCmdDto_t`/`g_topic_remote_cmd` 预留保留。`chassis_control` 新增 `ChassisControl_SetWheelSpeed`（四轮直控）并按 `CHASSIS_MAX_MOTOR_RPM`（暂定 3000）限幅。
- 代码根目录已按层编号：`1_app/`、`2_service/`、`3_device/`、`4_bsp/`、`5_common/`；**不设 `module` 层**，原先的整合类模块（运动学等）并入 `2_service/`；不设 `platform` 层。
- `5_common/` 已分层：`error/`（`error_code.h`，6 个通用错误码）、`general/`（与项目业务无关、可复用的基础组件/工具，不等同“所有通用代码”：`container_of.h`、`general/buffer/` 的 `RingBuffer`/`ByteRingBuffer`/`DoubleBuffer`、`general/math/math_utils/math_utils.h` 的 `Math_Clamp`/`Math_WrapDeg180`（以上仅依赖 C 标准库）、依赖 FreeRTOS 的 `general/pubsub/`）、`type/`（跨文件共享结构体，现有 `mecanum_types.h`）、`specific/`（项目专用公共模块）、`algorithm/`（通用算法，现有 `mecanum_kinematics.c/.h`、`pid.c/.h`）、`filter/`（通用滤波器：`kalman.c/.h` 一维角度+陀螺零偏卡尔曼、`lowpass.c/.h` 一阶/二阶低通）、`message/`（项目消息）；`6_cmake/user.cmake` 按子目录分别加 include 路径。
- 2026-12-23：在 `5_common/general/math/math_utils/math_utils.h` 抽出两个 header-only 通用数学工具：`Math_Clamp`（标量限幅）与 `Math_WrapDeg180`（角度折到 `[-180, 180]`）。motion 的本地 `motion_clamp`/`motion_wrap_deg`、chassis_control 的 RPM 限幅、chassis_odometry 和 imu_atk 的角度折返全部改为复用这两个函数；π / `DEG2RAD` 常量暂不合并。
- 2026-12-21 新增 `3_device/can/`（`can.c/.h`）：一个 `Can` 对应一路 FDCAN，提供 `Can_Init/Can_Write/Can_Read/Can_Subscribe`、槽位内单缓冲/双缓冲/环形缓冲（环形另有连续字节流 `ByteRingBuffer`）、中断入口 `Can_PushRxFrame`；已接入 `Motor_CAN` 与两个 ZDT 子类，CLI/BSP 尚未接入。详见 [CAN驱动设计_当前实现.md](CAN驱动设计_当前实现.md)。
- `3_device/motor/` 已接入 Can 抽象并编译通过：`Motor` 基类（`SetSpeed`/`RequestPosition`/`ReadPosition`/`ReadDelta` 全返回 `error_code_t`；内部 `int64_t total_counts` 连续累计，模 2^32 差分吸收回绕/跨零并输出每帧 `delta_rev`）、`Motor_CAN` 持有 `Can *can`/`rx_slot`/`node_id`（`Motor_CAN_Init` 调 `Motor_Init` + `Can_Subscribe`）、Emm/X 协议子类（自己组 `CanFrame` 直接调 `Can_Write`；`ReadPosition`/`ReadDelta` 用 `Can_Read` 取 `CanFrame` 后做 ZDT 校验/连续计数；原 `rx_frame[7]`/`OnRxFrame` 已删除）。详见 [电机设计_当前实现.md](电机设计_当前实现.md)。
- `3_device/imu/` 已实现并编译通过：`IMU` 基类（`GetAngle`/`SetAngle` 返回 `error_code_t`）、`Imu_ATK` 子类（`DoubleBuffer rx_buf` + `rx_storage[2][11]` 保存 11 字节**原始姿态帧**，中断侧 `Imu_ATK_OnRx` 拆帧/校验后 `DoubleBuffer_Push`，读取侧在临界区 `DoubleBuffer_Read` 拷出并解析 int16 角度，缓存到 `raw_deg`/`raw_valid`，再叠加 `offset_deg` 并 wrap）。
- `2_service/chassis/` 已实现并编译通过：控制模块 `chassis_control.c/.h`（绑定四个 `Motor *`，车体速度→逆解→`Motor_SetSpeed`）；里程计模块 `chassis_odometry.c/.h`（绑定四个 `Motor *` 与 `IMU *`，`Motor_ReadDelta` 增量按 IMU z 轴航向旋转到世界系，支持 `SetWorldPose` 指定世界坐标、`GetPose` 读取位姿、`Update` 自动发起位置查询）。
- `2_service/motion/` 已实现并编译通过：`motion.c/.h` + `motion_config.h`，调用底盘控制与里程计实现三种模式：`Motion_MoveToPose()` 世界系 X/Y/yaw 三环 PID 到位、`Motion_SetHeadingSpeed()` 目标角度+前向速度（仿差速轮）、`Motion_SetWorldVelocity()` 世界系 vx/vy+wz（边走边转）；`5_common/algorithm/pid.c/.h` 为通用 PID。
- 设备层规则：Ops 只放任务侧运行时多态接口（不含 `Init`、不含中断入口）；`Init` 按类链式调用；中断入口是子类公开函数、由 BSP 调用；CubeMX 生成时钟/引脚/外设基础配置/DMA/NVIC/IRQHandler，device `Init` 只用传入句柄做运行期动作（启动总线/启动 ToIdle DMA）。
- `4_bsp/`（`board_init.c`、`board_config.h`、`board_callback.c`）仍待实现；`main.c` 仍为 `mx_system_init()` 后空循环，尚未调用 BSP/Service/App 初始化。
- 电机链路已定为 FDCAN2 经典 CAN 1 Mbps、扩展帧 ID；`Can_Init`（BSP 调一次）在总线 IDLE 时调用 `HAL_FDCAN_Start()`（CubeMX 生成配置），`Motor_CAN_Init` 只做 `Motor_Init` + `Can_Subscribe`。CAN1 规划为 CAN FD 且与电机总线物理独立，参数和树莓派桥接协议仍待定。
- Emm_V5.0 为当前电机固件默认值，并保留 X 固件实现分支。IMU UART/型号待原理图确认。
- 已通过构建验证：`cmake --build build/debug_GCC_STM32C593RGT6`。

## 维护约定

1. 改动的理由写进对应文档的变更记录，不另设总日志。
2. 任何新增的"不知道"，先写进 [待确认问题.md](待确认问题.md) 再写代码，不允许在代码里用魔法数字代替。
3. 只有 `4_bsp/board_init.c` 与 `4_bsp/board_config.h` 允许出现"哪个轮子挂哪个地址"这类板级信息。
4. `generated/` 下的文件都会被 CubeMX 覆盖，改动必须在 [外设及硬件映射.md](外设及硬件映射.md) 的"重生成检查清单"里登记。
