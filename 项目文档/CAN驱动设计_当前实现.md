# CAN 驱动抽象（当前实现，2026-12-21）

> 对应代码：`Robot_Chassis_Arm/3_driver/can/can.h/.c`；槽位的读写逻辑在 `Robot_Chassis_Arm/5_common/general/buffer/`（见 [通用缓冲区.md](通用缓冲区.md)）。
> 状态：已实现并经交叉编译、链接通过；`Motor_CAN_t`、两个 ZDT 子类、`HostLinkCAN_t` 与 BSP 已调用本模块（发送用 `Can_Write`、读取用 `Can_Read`）。CLI 服务未建。
> 2026-12-25：CAN 已迁入独立 DRIVER 层 `3_driver/can/`；`HostLinkCAN_t` 子类同样通过 `Can_Subscribe` 分配槽位，并用 `Can_Read`/`Can_Write` 实现 `HostLink_t` 的 `Read`/`Write`。
> 2026-12-25：`4_bsp/board_init.c` 已初始化 `g_board_host_can`（FDCAN1）和 `g_board_motor_can`（FDCAN2）；`board_callback.c` 的 FDCAN RX 回调已按 handle 分发并调用 `Can_Push_Rx_Frame`。FDCAN1/FDCAN2 均已在 CubeMX 开 RX FIFO0 中断与 NVIC。

## 1. 定位

- 一个 `Can` 对象对应一路 FDCAN 控制器（一条 CAN 总线），由 BSP 静态创建并调一次 `Can_Init`。
- 目前只做**经典 CAN 数据帧**（`CAN_DATA_MAX = 8`），不区分标准/扩展之外的 FD 字段；`CanFrame_t` 为 `id`、`extended`、`len`、`data[8]`。
- 一条总线可被多个消费者共用：每个消费者调 `Can_Subscribe` 在自己的 `Can` 里分配一个槽位，槽位自带过滤条件和收件箱；`Can_Read` 只读自己的槽位。
- `Can` 只做帧级收发和槽位分发，**不认识 ZDT 的 `0x36`/`0x6B`/节点地址/单位换算**。
- 预期是两路独立总线：`g_can1` 给 CLI/上位机，`g_can2` 给电机；两路各自一个 `Can` 实例、各自槽位表，帧不会在两条总线间自动转发。

## 2. 类型与接口

```c
typedef struct { uint32_t id; uint8_t extended, len, data[8]; } CanFrame_t;

struct Can
{
    hal_fdcan_handle_t *hfdcan;     /* BSP 注入的 HAL 句柄；NULL = 尚未 Init 成功 */
    CanRxSlot_t rx[CAN_RX_SLOT_MAX];  /* CAN_RX_SLOT_MAX = 8 */
};
```

- **没有 Ops 表**：现在只有这一种 `Can` 实现，`Can_Write/Can_Read` 直接实现函数体，不再经过函数指针表或“wrapper → 静态函数”的转发；`Can_Init/Can_Subscribe/Can_Push_Rx_Frame` 同样是普通函数。
- `hfdcan == NULL` 表示尚未 `Can_Init` 成功：`Can_Write/Can_Subscribe` 返回 `ERR_STATE`，`Can_Read` 对未初始化/未分配槽位返回 `ERR_STATE`。
- `CanRxSlot_t` 是 `Can` 的内部成员（`can.h` 中定义以便 `Can` 可静态分配），外部只持有槽位号 `uint8_t`，不单独定义公开的 `CanRx` 类型。
- `CanRxDouble_t`/`CanRxRing_t` 只保存 `DoubleBuffer_t`/`RingBuffer_t` 控制块和 `CanFrame_t` 存储数组；下标交换、入队/出队、丢帧计数等逻辑都在 `5_common/general/buffer/`，`can.c` 只调用 `DoubleBuffer_Init/Push/Read`、`RingBuffer_Init/Push/Pop`。

## 3. 接口与行为

| 接口 | 调用者/上下文 | 行为 |
|---|---|---|
| `Can_Init(Can_t*, hal_fdcan_handle_t*)` | BSP，每路一次 | 绑定 `hfdcan`、清空槽位 `used`；HAL 状态 IDLE 时 `HAL_FDCAN_Start`，ACTIVE 复用，失败返回错误。不配置引脚/时钟/位时序/过滤器/NVIC |
| `Can_Subscribe(Can_t*, id, mask, ext_mode, len_filter, mode, &slot)` | BSP/服务初始化 | 在 `rx[]` 找空闲槽位，填过滤条件（ID/类型/长度）与缓冲模式（双缓冲/环形调 `DoubleBuffer_Init`/`RingBuffer_Init`，单缓冲只清 `single.fresh`），返回下标；槽满 `ERR_STATE`；操作期间用 PRIMASK 保护；必须在 `Can_Init` 之后 |
| `Can_Write(Can_t*, const CanFrame_t*)` | 电机叶子 / CLI（任务） | 校验 id 范围与 `len<=8`，组 `hal_fdcan_tx_header_t`（标准/扩展 ID、经典数据帧、BRS OFF、长度），用 PRIMASK 保存/关中断/恢复包住 `HAL_FDCAN_ReqTransmitMsgFromFIFOQ` |
| `Can_Push_Rx_Frame(Can_t*, id, extended, data, len)` | **BSP 的 HAL RX 回调（中断）** | 组 `CanFrame_t`；遍历 `used` 槽位，按 `(id^slot.id)&slot.mask==0`、`ext_mode`、`len_filter`（`CAN_RX_LEN_ANY=0xFF` 表示不限）匹配的**全部**槽位投递；双缓冲槽调 `DoubleBuffer_Push`、环形槽调 `RingBuffer_Push`、单缓冲槽直接拷 `single.frame` 并置 `single.fresh`；不延迟、不做 ZDT 解析。名字不用 OnRx，避免被当成事件回调注册 |
| `Can_Read(Can_t*, slot, CanFrame_t*)` | 电机叶子 / CLI（任务） | 只读自己的槽位：双缓冲在临界区调 `DoubleBuffer_Read`（交换下标并拷出）；环形在临界区调 `RingBuffer_Pop`；单缓冲在临界区判断 `single.fresh` 后拷出并清位。无新帧返回 `ERR_NO_DATA`，槽位未使用返回 `ERR_STATE` |

### 槽位配置与缓冲模式

- 过滤：`ext_mode` 为 0 标准帧 / 1 扩展帧 / 2 任意；`mask` 为 0 时接受全部 ID；`len_filter` 为 0..8 只收该长度，`CAN_RX_LEN_ANY = 0xFF` 不限长度。
- 电机当前配置：`id = node_id << 8`、`mask = 0x0000FFFF`、`ext_mode = 1`、`len_filter = 7`、`CAN_RX_MODE_SINGLE`（保持原单槽语义），对应原 `OnRxFrame` 对节点、包序号 0 和 7 字节长度的检查；`frame.data[0]==0x36`、`data[1]<=1`、`data[6]==0x6B` 等 ZDT 校验仍由叶子在读时做。`len_filter=7` 挡住同 ID 但只有 3 字节的 F6 速度应答，避免它覆盖未读的 0x36 位置应答。要换双缓冲只需把 `Motor_CAN_Init` 里的模式参数改成 `CAN_RX_MODE_DOUBLE`。
- CLI 预期配置（在 `g_can1` 上）：`mask = 0`、`ext_mode = 2` 或按上位机协议收窄。
- `CAN_RX_MODE_DOUBLE`：槽位内是 `DoubleBuffer_t` + `CanFrame_t frame[2]`。**最多保留最新一帧未读**，不是队列；下标与 `new_frame_pending` 由 `DoubleBuffer_t` 管理，读取用 `DoubleBuffer_Read` 在临界区里交换下标、清标志并拷出，详见 [通用缓冲区.md](通用缓冲区.md)。
- `CAN_RX_MODE_RING`：槽位内是 `RingBuffer_t` + `CanFrame_t frame[CAN_RX_RING_DEPTH]`（8）。满时**丢新帧**并递增 `dropped`；按到达顺序读出，适合 CLI 这种读得比中断慢的消费者。
- `CAN_RX_MODE_SINGLE`：槽位内是 `CanFrame_t frame` + `volatile bool fresh`；逻辑只有几行，直接在 `can.c` 的 `Can_Read`/`Can_Subscribe`/`Can_Push_Rx_Frame` 对应分支里用 `if` 写：push 覆盖 `frame` 并置 `fresh`，read 在临界区检查 `fresh`、拷出并清零。与现有电机单槽行为一致；不放进通用 buffer 模块。
- 三种模式可在同一 `Can` 的不同槽位混用；`rx[]`/缓冲全部静态存储，不 `malloc`。

### 接收链路

```text
HAL RX 中断 → HAL_FDCAN_RxFifo0Callback（BSP，board_callback.c）
  → 读 FIFO 得到 header + data（HAL_FDCAN_GetReceivedMessage）
  → Can_Push_Rx_Frame(&g_can2, id, extended, data, len)   ← 中断内直接拷贝
  → 按槽位过滤/模式写入 single、double 或 ring 缓冲
任务侧 叶子 Read_Position → Can_Read(...) 取 CanFrame_t → 做 ZDT 校验与换算
```

`Can_Push_Rx_Frame` 用一个 PRIMASK 保存/关中断/恢复包住 `rx[]` 遍历及其对 `DoubleBuffer_Push/RingBuffer_Push` 的调用；读侧 `Can_Read` 在临界区里调用 `DoubleBuffer_Read` / `RingBuffer_Pop` / 单缓冲检查。通用 buffer 自己不加锁；浮点与协议解析都在临界区之外。

## 4. 接入状态

已接入（2026-12-21 接入，2026-12-22 合并 `zdj` 的连续计数/`Read_Delta`）：

1. `Motor_CAN_t`：不再有 `hal_fdcan_handle_t *bus`、不再直接调 HAL。结构为 `Motor_t base; Can_t *can; uint8_t rx_slot; uint8_t node_id;`；`Motor_CAN_Init(self, can, node_id)` 调 `Motor_Init` + `Can_Subscribe(can, node<<8, 0x0000FFFF, 1, 7, CAN_RX_MODE_SINGLE, &rx_slot)`，**不调用 `Can_Init`**。`Motor_CAN_SendFrame` 已删除。
2. Emm/X 两个子类：`Init(self, Can_t *can, node_id, config)` 调 `Motor_CAN_Init(&self->base, can, node_id)` 后保存 config、绑定 `self->base.base.ops`；`Set_Speed`/`Request_Position` 自己组 `CanFrame_t` 后直接调 `Can_Write(self->base.can, &frame)`；`Read_Position`/`Read_Delta` 共用 `*_take_position` 调 `Can_Read(self->base.can, self->base.rx_slot, &frame)`，用 `*_decode_raw_code(const CanFrame_t *)` 校验 `len==7`、`0x36`、符号、`0x6B` 并转成 32 位补码 `raw_code`，再由各自叶子里的 `static emm_update_position_code()` / `static x_update_position_code()` 做模 2^32 差分和 int64 连续累计（分别使用 Emm 65536、X 3600 count/rev，不对外暴露）。`MotorOps_t` 现为 4 项。原来的 `rx_frame[7]`、`rx_frame_new`、`node_id`、`OnRxFrame` 都已删除。`container_of` 仍是 `base.base`（`Motor_t` 仍是 `Motor_CAN_t` 第一个成员）。

已落地（2026-12-25）：

3. **BSP**：`g_board_host_can`/`g_board_motor_can` 由 `Board_Init()` 分别用 `mx_fdcan1_gethandle()`/`mx_fdcan2_gethandle()` 调 `Can_Init`；FDCAN1 订阅 0x100/8 字节/环形槽，FDCAN2 由四个 Emm 电机订阅。`board_callback.c` 按 handle 分发，FDCAN1 另唤醒 `command_task`。
4. **仍待**：通用 CLI 服务未建；上位机 CAN FD 协议仍未定。
5. 旧的 `Motor_CAN_t bus`、叶子 `OnRxFrame`/单槽等历史描述见 [代码架构.md](代码架构.md) 顶部说明；最新结构见 [电机设计_当前实现.md](电机设计_当前实现.md)。

## 5. 层的归属

- `can.c/.h` 属于 `3_driver/can/`（DRIVER 层）：只做 FDCAN 帧收发、订阅槽位与缓冲，只依赖 HAL 与 `5_common`，不依赖 device。
- `HostLinkCAN_t`（`3_device/host_link/`）是链路设备子类：它持有 `Can_t *` 和槽位号，把基类的 `Read`/`Write` Ops 转发到 `Can_Read`/`Can_Write`；BSP 先 `Can_Init`、`Can_Subscribe`，再调 `HostLink_CAN_Init`。
