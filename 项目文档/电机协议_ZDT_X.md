# 电机协议：张大头 X42 系列（Emm / X 双固件）

> 适用范围：X42 / X42S / Y42 板卡的 Emm_V5.0 与 X 固件；本工程板卡 X42_V2.0，**默认 Emm_V5.0**，接 MCU 的 FDCAN2（经典 CAN 1 Mbps、扩展帧、节点 1~4），校验固定 `0x6B`。
> 依据官方手册串口自由协议/CAN 映射整理；当前代码只用速度 `F6` 和位置查询/应答 `0x36`。**★ 为尚未实物验证**。详细原始笔记和未采用命令见 Git 历史，协议变更以手册为准。

## 1. 先确认固件与驱动器菜单

| 项 | Emm（默认） | X |
|---|---|---|
| 固件判别 | 小屏第二行 `0.00err`、绿灯常亮 | `0.0°`、1 秒闪一次 |
| 速度 `F6` 数据域长度 | 7 字节 | 8 字节 |
| 速度值 | 1 RPM/count，或 `S_Vel_IS=Enable` 时 0.1 RPM/count | 固定 0.1 RPM/count |
| 速度帧字段顺序 | `F6 DIR VEL_H VEL_L ACC SYNC 6B` | `F6 DIR ACC_H ACC_L VEL_H VEL_L SYNC 6B` |
| `0x36` 位置比例 | 65536 count/rev | 3600 count/rev（0.1°/count） |

上电前核对驱动器菜单：

- `P_Serial=CAN1_MAP`（驱动器菜单名，**不是**让电机接 MCU 的 FDCAN1）；`CAN_Baud=1000000`；`ID_Addr` 分别为 1/2/3/4；`Checksum=0x6B`；`Response=Receive`（保持应答）。
- `S_Vel_IS` 必须与 `BOARD_MOTOR_S_VEL_IS_ENABLE` 一致。`Disable` 时 1 RPM/count，`Enable` 时 0.1 RPM/count。
- 电机节点地址 1~4；轮序 L0/L1/R0/R1 对应 1/2/3/4（L0 左前、L1 左后、R0 右前、R1 右后，见 `board_config.h`）。
- 总线两端各 120Ω，断电量 CANH-CANL 约 60Ω；驱动器 `Dir` 菜单只管脉冲方向，通讯方向由速度帧的 `DIR` 字节决定（仍需台架确认）。

## 2. CAN 封装

- 固定 **29 位扩展帧**；帧 ID = `(节点地址 << 8) | 包序号`。本工程只用单包命令，包序号 0：节点 1 的 ID 为 `0x0100`，节点 2 为 `0x0200`，依此类推。
- 数据域 = 串口帧去掉首字节地址，从功能码开始、末尾带 `0x6B`；多字节字段大端。
- 应答同规则：ID = `(节点地址 << 8)`，数据域 = `功能码 数据 6B`。例：速度应答 `F6 02 6B`（DLC=3，成功 `02`；`E2` 参数错、`EE` 格式错）。
- 位置应答 `36 SIGN POS[4] 6B`，DLC=7；`SIGN=00` 正、`01` 负；`POS[4]` 是 4 字节大端幅值。
- 只有超过 8 字节的命令才分包，每包首字节重复功能码、包序号递增；本工程的位置/速度模式未实现，也不需要分包。

## 3. 当前实现使用的命令

### 3.1 速度模式 `F6`

Emm 数据域（7 字节）：
```text
F6 | DIR | VEL_H | VEL_L | ACC | SYNC | 6B
```
X 数据域（8 字节）：
```text
F6 | DIR | ACC_H | ACC_L | VEL_H | VEL_L | SYNC | 6B
```

| 字段 | 当前实现 |
|---|---|
| `DIR` | `00=CW`、`01=CCW`；`Motor_Set_Speed()` 中正 RPM 用 CW，负 RPM 用 CCW，方向符号在底盘层另校 |
| `VEL` | Emm：`round(abs(RPM) × (S_Vel_IS ? 10 : 1))`，上限 3000/30000；X：`round(abs(RPM) × 10)`，上限 30000（0.1 RPM/count） |
| `ACC` | Emm：`Motor_StepperZDT_EmmConfig_t.acc_gear`（0~0xFF，0=直接启停）；X：`Motor_StepperZDT_XConfig_t.acc_rpm_per_s`（RPM/s，0=驱动器内部值） |
| `SYNC` | 当前始终 `00`（立即执行） |
| 绝对值上限 | 两个子类均把目标截到 ±3000 RPM；NaN 返回 `ERR_PARAM` |

Emm 的 `S_Vel_IS=Disable` 时例：节点 1、100 RPM、档位 0 → 数据 `F6 00 00 64 00 00 6B`；`Enable` 时 100 RPM → `F6 00 03 E8 00 00 6B`。

### 3.2 读取位置 `0x36`

发送数据 `36 6B`（DLC=2）。应答 7 字节如上；Emm 65536 count/rev，X 3600 count/rev。

- 当前驱动只用 CAN 槽位接 0x36 应答：`Motor_CAN_Init` 为该节点订阅扩展 ID `node<<8`、mask `0x0000FFFF`、长度 7、单槽模式；速度应答等其它长度不会覆盖未读位置帧。
- 读取 `Motor_Read_Encoder_Position()` / `Motor_Read_Encoder_Delta()` 时才从槽位取帧，校验长度=7、功能码=0x36、符号位≤1、校验=0x6B；不合法返回 `ERR_DATA`，不更新计数。
- 符号+幅值转为 32 位补码：正数=`mag`，负数=`0-mag`。首次有效帧建立 `total_counts` 基线、增量 0；之后每次差值 `(int32_t)(uint32_t)(raw-last)` 累加到 `int64_t total_counts`，Emm 除 65536、X 除 3600 得 rev；可吸收跨零和 32 位回绕（单次增量绝对值须 < 2^31 count）。无新帧时增量为 0、位置沿用缓存；从未有效返回 `ERR_NO_DATA`。
- 这些换算和校验只在 `motor_stepper_zdt_emm.c` / `motor_stepper_zdt_x.c` 内；上层只见 `Motor_t` 的 RPM/rev 接口。

## 4. 尚未实现但台架可能用到的命令（仅速查）

| 功能 | 数据域（CAN，地址省去） | 说明 |
|---|---|---|
| 使能/松轴 | `F3 AB EN 00 6B` | EN 01=锁轴，00=松轴；未实现 |
| 立即停止 | `FE 98 00 6B` | 两种固件相同；未实现，当前停车用速度 0 |
| 读实时转速 | `35 6B` → `35 SIGN VEL_H VEL_L 6B` ★ | 应答长度有资料矛盾，未实现 |
| 读状态 | `3A 6B` → `3A STATUS 6B` | bit2=堵转、bit3=堵转保护、bit0=使能、bit1=到位、bit7=掉电；未实现 |
| 位置清零 / 解除保护 | `0A 6D 6B` / `0E 52 6B` | 维护命令；未实现 |
| 位置/力矩/多机同步等 | 见官方手册 | 本工程未实现，勿按旧版笔记猜字节序 |

## 5. 上台架检查

1. 看屏幕确认固件是 Emm 还是 X；Emm 的 `S_Vel_IS` 与 `BOARD_MOTOR_S_VEL_IS_ENABLE` 一致。
2. 节点 1 用扩展帧 `ID=0x0100`、DLC=7，按第 3.1 节首帧发送；期望收 `F6 02 6B`。无应答检查 `P_Serial=CAN1_MAP`、1 Mbps、0x6B、接线、终端和标准/扩展帧类型。
3. 逐轮架空点动确认方向，校准 `chassis_config.h` 的逐轮方向符号；手动转多圈确认 0x36 跨圈累计和回绕。
4. 确认回复单位：Emm 的 1 RPM/0.1 RPM 由 `S_Vel_IS` 决定；X 固定 0.1 RPM。确认 X 的速度/位置比例不要与 Emm 混用。
5. 若实现 `35`/`3A`/`F3`/`FE` 等新命令，同步在 `MotorOps_t` 接口、子类协议代码和本文件增加验证结论。

任何步骤与文档不符，先改协议文档/待确认问题，再改代码。
