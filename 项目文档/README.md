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

## 当前基线（2026-12-24）

- 2026-12-26 全工程代码规范化（按 `embedded-工程注释规范` 与 `embedded-cstyle`，以 `3_device/motor/` 为样板）：① 类型统一 typedef 为 `xxx_t`、枚举为 `xxx_m`（含 `error_code_m`、`Can_t`、`Imu_t`、`CanFrame_t`、`Kalman_t`、`LowPass1_t/2_t`、`RingBuffer_t`、`PubSubTopic_t` 等）；② 公开函数统一 `Module_Action`（如 `Motor_Set_Speed`、`ChassisControl_Set_Body_Velocity`、`ChassisOdometry_Get_Pose`、`Motion_Move_To_Pose`、`Imu_Get_Angle`、`Pid_Update_Position`、`Time_Now_Us`、`Can_Push_Rx_Frame`、`PubSub_Topic_Init`、`Math_Wrap_Deg180`）；③ 文件头/`.h` 函数 Doxygen（`@brief/@param/@return`）、`.c` 函数仅 `@brief` + 编号逻辑注释、按成批内容分区；④ 固定位宽类型、`s_` 静态变量、宏加括号、魔数提成文件内具名宏。**所有接口语义、算术表达式、临界区与执行顺序不变**；`6_middleware/`（第三方 FreeRTOS-Plus-CLI）与 CubeMX 生成代码未改动。固件编译链接通过、0 警告。
- `5_common/general/pubsub/` 已实现并编译通过：`PubSubTopic_t`/`PubSubSubscriber_t` 静态存储、FIFO/LATEST 策略、`PubSub_Topic_Init`/`Subscribe`/`Publish`/`Receive`；FreeRTOS 开启 `configSUPPORT_STATIC_ALLOCATION=1`、堆 32768、栈溢出检测 2、malloc 失败钩子 1。
- `1_app/` 已重构为**两个任务**：`command_task`（事件驱动：`RemoteCmdSource_Pop()` 取 DTO、`seq` 计数心跳、发布统一 `MotionCmd_t`、按 `APP_TELEMETRY_PERIOD_MS` 调 `RemoteFeedback_Send()` 回传 `Chassis_Feedback_t` 快照）和 `control_task`（5 ms 周期）。`control_task` 每拍按固定顺序执行：`ChassisOdometry_Get_Pose(&pose)` 在拍初消费上拍应答并更新位姿（`RequestNext()` 后的首次调用才刷新，同拍后续调用只取同一份缓存）→ 取 `MotionCmd_t` 按 `cmd_id` 去重并设置模式/目标 → 按模式算一份 `MecanumVelocity_t`（STOP / MOVE_TO_POSE / HEADING_SPEED / WORLD_VELOCITY / BODY_VELOCITY）→ 通过唯一接口 `ChassisControl_Set_Body_Velocity()` 输出 → `ChassisOdometry_Request_Next()` 发下一次 0x36 查询 → 发布 `Chassis_Feedback_t` 快照。`chassis_task`、`motion_control_task`、`ChassisCmd_t`、`g_topic_chassis_cmd` 已删除；`command_task` 超时只发布一条 `MOTION_CMD_STOP`，不再直接写底盘。`command_task` 通过 `CommandTask_Notify_From_Isr()` 被 BSP RX 中断唤醒。`RemoteFeedback_Send()` 当前为 `remote_cmd.c` 的弱符号空实现，等待通讯层接管真实回传协议。
- 代码根目录已按层编号：`1_app/`、`2_service/`、`3_device/`、`4_bsp/`、`5_common/`；**不设 `module` 层**，原先的整合类模块（运动学等）并入 `2_service/`；不设 `platform` 层。
- `5_common/` 已分层：`error/`（`error_code.h`，6 个通用错误码）、`general/`（与项目业务无关、可复用的基础组件/工具，不等同“所有通用代码”：`container_of.h`、`general/buffer/` 的 `RingBuffer_t`/`ByteRingBuffer_t`/`DoubleBuffer_t`、`general/math/math_utils/math_utils.h` 的 `Math_Clamp`/`Math_Wrap_Deg180`（以上仅依赖 C 标准库）、依赖 FreeRTOS 的 `general/pubsub/`）、`type/`（跨文件共享结构体，现有 `mecanum_types.h`）、`specific/`（项目专用公共模块）、`algorithm/`（通用算法，现有 `mecanum_kinematics.c/.h`、`pid.c/.h`）、`filter/`（通用滤波器：`kalman.c/.h` 一维角度+陀螺零偏卡尔曼、`lowpass.c/.h` 一阶/二阶低通）、`message/`（项目消息）；`7_cmake/user.cmake` 按子目录分别加 include 路径。
- 2026-12-23：在 `5_common/general/math/math_utils/math_utils.h` 抽出两个 header-only 通用数学工具：`Math_Clamp`（标量限幅）与 `Math_Wrap_Deg180`（角度折到 `[-180, 180]`）。motion 的本地 `motion_clamp`/`motion_wrap_deg`、chassis_control 的 RPM 限幅、chassis_odometry 和 imu_atk 的角度折返全部改为复用这两个函数；π / `DEG2RAD` 常量暂不合并。
- 2026-12-21 新增 `3_device/can/`（`can.c/.h`）：一个 `Can` 对应一路 FDCAN，提供 `Can_Init/Can_Write/Can_Read/Can_Subscribe`、槽位内单缓冲/双缓冲/环形缓冲（环形另有连续字节流 `ByteRingBuffer_t`）、中断入口 `Can_Push_Rx_Frame`；已接入 `Motor_CAN_t` 与两个 ZDT 子类，CLI/BSP 尚未接入。详见 [CAN驱动设计_当前实现.md](CAN驱动设计_当前实现.md)。
- `3_device/motor/` 已接入 Can 抽象并编译通过：`Motor_t` 基类（`Set_Speed`/`Request_Position`/`Read_Position`/`Read_Delta` 全返回 `error_code_m`；内部 `int64_t total_counts` 连续累计，模 2^32 差分吸收回绕/跨零并输出每帧 `delta_rev`）、`Motor_CAN_t` 持有 `Can_t *can`/`rx_slot`/`node_id`（`Motor_CAN_Init` 调 `Motor_Init` + `Can_Subscribe`）、Emm/X 协议子类（自己组 `CanFrame_t` 直接调 `Can_Write`；`Read_Position`/`Read_Delta` 用 `Can_Read` 取 `CanFrame_t` 后做 ZDT 校验/连续计数；原 `rx_frame[7]`/`OnRxFrame` 已删除）。详见 [电机设计_当前实现.md](电机设计_当前实现.md)。
- `3_device/imu/` 已实现并编译通过：`IMU` 基类（`Get_Angle`/`Set_Angle` 返回 `error_code_m`）、`Imu_ATK_t` 子类（`DoubleBuffer_t rx_buf` + `rx_storage[2][11]` 保存 11 字节**原始姿态帧**，中断侧 `Imu_ATK_On_Rx` 拆帧/校验后 `DoubleBuffer_Push`，读取侧在临界区 `DoubleBuffer_Read` 拷出并解析 int16 角度，缓存到 `raw_deg`/`raw_valid`，再叠加 `offset_deg` 并 wrap）。
- `2_service/chassis/` 已实现并编译通过：控制模块 `chassis_control.c/.h`（绑定四个 `Motor_t *`，车体速度→逆解→`Motor_Set_Speed`）；里程计模块 `chassis_odometry.c/.h`（绑定四个 `Motor_t *` 与 `Imu_t *`，`ChassisOdometry_Get_Pose(&pose)` 在 `RequestNext()` 后的首次调用里消费已到数据、读 IMU 并积分，后续同周期调用取缓存；`ChassisOdometry_Request_Next()` 供拍末发下一次查询；旧组合接口 `ChassisOdometry_Update()` 与独立 `UpdateReadings()` 均已删除）。世界航向零点由 IMU 的 `offset_deg`/`Imu_Set_Angle()` 唯一管理，里程计直接使用 `Imu_Get_Angle().z_deg`；`SetWorldPose()` 的 yaw 设置转调 `Imu_Set_Angle()`，里程计不再有 `yaw_offset_deg`。
- `2_service/motion/` 已实现并编译通过：`motion.c/.h` + `motion_config.h`，调用底盘控制与里程计实现三种模式：`Motion_Move_To_Pose()` 世界系 X/Y/yaw 三环 PID 到位、`Motion_Set_Heading_Speed()` 目标角度+前向速度（仿差速轮）、`Motion_Set_World_Velocity()` 世界系 vx/vy+wz（边走边转）；纯状态复位 `Motion_Reset()` 供 `control_task` 使用；旧的直接输出接口 `Motion_Stop()`/`Motion_Update()` 已于 2026-12-27 删除（见下一条）；参考轨迹的规划与推进（`MotionTraj_t`、`MotionTraj_Plan()`、`MotionTraj_Step()`、`MotionTraj_Is_Done()`）已拆到内部模块 `motion_traj.c/.h`，`motion.c` 只做模式管理与前馈/反馈合成；`5_common/algorithm/pid.c/.h` 为通用 PID。
- **接口变更提醒（2026-12-27）**：`2_service/motion` 删除了旧的直接输出接口 `Motion_Update()`、`Motion_Stop()`（以及只被它们使用的内部函数 `motion_send`），本服务现在只计算车体速度、不再写电机。**仓库外的 PC 端仿真工程或其它独立调用者必须同步修改**：每周期改为调用 `Motion_Update_Velocity(dt_s, &velocity)` 取得车体速度，再由调用者自己调用 `ChassisControl_Set_Body_Velocity()` 下发；停车改为调用 `Motion_Reset()`，零速度同样由调用者在下一周期下发。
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
