# IMU 原始帧双缓冲：思路与实现

> **实现更新（2026-12-22）**：`Imu_ATK_t` 的手写双缓冲已替换为 `5_common/general/buffer/double_buffer` 的 `DoubleBuffer_t`。当前结构是 `DoubleBuffer_t rx_buf; uint8_t rx_storage[2][IMU_ATK_ANGLE_FRAME_LEN];`：
> - `Imu_ATK_Init` 调 `DoubleBuffer_Init(&self->rx_buf, self->rx_storage, 11)`；
> - `Imu_ATK_On_Rx` 校验通过后调 `DoubleBuffer_Push(&self->rx_buf, &buf[i])`；
> - `imu_atk_read_raw` 在临界区调 `DoubleBuffer_Read(&self->rx_buf, frame)`（内部交换 read_idx/write_idx、清 `new_frame_pending` 并拷出 11 字节到局部），恢复中断后在临界区外解码/备份 `raw_deg`。
>
> `read_idx`/`write_idx`/`new_frame_pending` 现在都在通用 `DoubleBuffer_t` 内部，叶子不再直接访问。下面的手写结构、字段和代码段落保留作思路说明，**已不再对应当前 `imu_atk.c`**。

> 本文讲两个缓冲区如何保存**原始姿态帧**、发布和读取，不讲零位校准算法本身。
> 对应代码：`Robot_Chassis_Arm/3_device/imu/imu.h/.c`、`imu_atk.h/.c`（2026-12-19）。

---

## 1. 一句话

双缓冲的每个槽就是**一帧 11 字节的完整原始姿态角帧**；两个索引加一个待消费标记：中断只写 `write_idx` 槽并置 `new_frame_pending`，读取任务只在 `new_frame_pending` 为真时交换索引，然后拷出 `read_idx` 槽解析成角度并备份到 `raw_deg`；没有新帧时沿用 `raw_deg` 里的上一周期值。

## 2. 要求 → 具体做法

| 要求 | 实现 |
|---|---|
| 双缓冲区存的是**数据帧**，不是解析后的数值 | `uint8_t rx_frame[2][11]`，每槽 11 字节原始帧 |
| 中断里按下标把数据放缓冲区 | `Imu_ATK_On_Rx` 找到完整合法帧后整帧拷到 `rx_frame[write_idx]` |
| 加一层简单判断：残缺帧不放入、不置位 | 帧头/长度越界/窗口内残帧/校验不过 → 滑过，不写入也不置位 `new_frame_pending` |
| 正常帧放入并置位“数据已更新” | 拷完 11 字节后置 `new_frame_pending = true`；该标志用于读写速度不同时判断 |
| 读时按下标取帧再解析 | `imu_atk_read_raw` 在临界区检查 pending、交换下标，退出后拷出 `read_idx` 槽并解码 int16→角度 |
| 解析后返回外部，同时自己备份一份 | 解码结果先写 `raw_deg` 并置 `raw_valid = true`，再由 `Get_Angle` 叠加 `offset_deg` 输出 |
| 写比读快：不断更新旧槽 | 中断反复覆盖同一个 `write_idx` 槽，pending 保持 true，任务下次读到最新完整帧 |
| 读比写快：沿用上一周期拷贝值 | pending 为 false 时不交换、不读槽，直接用 `raw_deg` 缓存 |
| 槽里没有 valid 字段 | 整帧写完才置 pending，pending 为真即表示 `write_idx` 槽是完整帧 |

## 3. 数据与不变式

```c
#define IMU_ATK_DMA_BUF_SIZE     64U
#define IMU_ATK_ANGLE_FRAME_LEN  11U /* 55 55 | TYPE | LEN | 6 字节数据 | SUM */

struct Imu_ATK
{
    IMU base;

    /* 双缓冲槽就是 11 字节原始姿态角帧本身 */
    uint8_t          rx_frame[2][IMU_ATK_ANGLE_FRAME_LEN];
    volatile uint8_t read_idx;          /* 最近一次发布的完整帧槽 */
    volatile uint8_t write_idx;         /* 中断当前写入的槽 */
    volatile bool    new_frame_pending; /* write_idx 中有尚未被任务消费的新帧 */

    /* 最近一次解析成功的原始角度备份（未叠加 offset） */
    ImuAngle_t raw_deg;
    bool       raw_valid;

    hal_uart_handle_t *uart;
    uint8_t            dma_buf[IMU_ATK_DMA_BUF_SIZE];
};
```

初始 `read_idx = 0`、`write_idx = 1`、`new_frame_pending = false`、`raw_valid = false`。

- **不变式**：`read_idx != write_idx`。中断只碰 `write_idx`；任务只在临界区内交换索引，之后只读 `read_idx`。
- 槽没有 `valid` 字段：中断整帧拷贝完才置 `new_frame_pending`，读取侧只在 pending 为真时交换并读槽。
- `raw_valid` 与 `new_frame_pending` 职责不同：
  - `new_frame_pending`：缓冲区里有没有**没读过的新帧**；读一次交换后清掉。
  - `raw_valid`：解析缓存 `raw_deg` 里**有没有值**（从开机到现在是否成功解析过至少一帧）；首次成功后一直为 true，只有 `Imu_ATK_Init` 清零。

## 4. 三个动作（文字）

**① 中断收到一批 DMA 字节（`Imu_ATK_On_Rx`）**

滑动拆帧：不是 `55 55` 或长度非法（`LEN > 12`）或窗口内不完整（残帧）→ `i++` 继续找；逐字节累加校验和（前 `total-1` 字节）与末字节比对，不过也 `i++`。校验通过且 `TYPE=0x01, LEN=6` → 整帧 11 字节原样拷入 `rx_frame[write_idx]`，拷完置 `new_frame_pending = true`。其他合法类型跳过不占槽。**不做 int16→角度换算**。

**② 任务要读（`imu_atk_read_raw`）**

关中断临界区：若 `new_frame_pending` 为真，交换 `read_idx` 与 `write_idx` 并清 pending；记录 `idx = read_idx`；恢复中断。若有新帧：把 `rx_frame[idx]` 的 11 字节拷到局部数组（此时中断只写另一个槽，不会撕裂），调用 `imu_atk_decode_angle` 解析三个 int16 × `180/32768` 成三轴原始角度；解析成功更新 `raw_deg`、`raw_valid = true`。若无新帧或解码失败，沿用已有 `raw_deg`；`raw_valid == false` 时返回 `false`，上层得到 `ERR_NO_DATA`。

**③ 返回与备份**

`imu_atk_get_angle` 读 `raw_deg` 后逐轴 `Math_Wrap_Deg180(raw + offset_deg)`（通用数学工具）输出 `ImuAngle_t`；`imu_atk_set_angle` 读 `raw_deg` 后逐轴 `offset_deg = Math_Wrap_Deg180(target - raw)`。两者都经 `->base.ops` 的 `Get_Angle` / `Set_Angle` 返回 `error_code_m`（无有效数据时 `ERR_NO_DATA`，成功 `ERR_NONE`）。

## 5. 时序

```
初始：  read=0  write=1  pending=false  raw_valid=false
        中断：完整帧写 1（多次覆盖 1），每次置 pending=true
任务读：pending=true，交换 → read=1 write=0，清 pending，拷 1 解析→raw_deg
任务读：pending=false，不交换、不读槽 → 直接返回 raw_deg（读比写快）
        中断：完整帧写 0（多次覆盖 0），置 pending=true
任务读：pending=true，交换 → read=0 write=1，清 pending，拷 0 解析→raw_deg
```

任何时候读写指针指向不同槽。写比读快：先写的中间帧被后来的帧覆盖，任务只拿到最新完整帧；读比写快：pending 为假，宏返回上一份 `raw_deg`。

## 6. 代码

### 6.1 中断侧入口 `Imu_ATK_On_Rx`

```c
/* 中断侧：只拆帧、做格式/校验判断，完整姿态角帧原样写入 write_idx 槽；不做角度解析 */
void Imu_ATK_On_Rx(Imu_ATK_t *self, const uint8_t *buf, uint16_t len)
{
    uint16_t i = 0U;
    if ((self == NULL) || (buf == NULL) || (len == 0U)) return;

    while ((uint16_t)(i + 5U) <= len)
    {
        uint8_t type, dlen, sum = 0U;
        uint16_t total;

        if ((buf[i] != 0x55U) || (buf[i + 1U] != 0x55U)) { i++; continue; }

        type  = buf[i + 2U];
        dlen  = buf[i + 3U];
        total = (uint16_t)(dlen + 5U);

        /* 长度非法或窗口内残帧：滑动重同步，不跨窗口拼接，不写入缓冲 */
        if ((dlen > 12U) || ((uint16_t)(i + total) > len)) { i++; continue; }

        for (uint16_t k = 0U; k < (uint16_t)(total - 1U); k++) { sum = (uint8_t)(sum + buf[i + k]); }
        if (sum != buf[i + total - 1U]) { i++; continue; }

        if ((type == 0x01U) && (dlen == 6U))
        {
            uint8_t *dst = self->rx_frame[self->write_idx];
            for (uint16_t k = 0U; k < 11U; k++) { dst[k] = buf[i + k]; }
            self->new_frame_pending = true; /* 整帧写完后发布 */
        }
        i = (uint16_t)(i + total);
    }
}
```

### 6.2 读取侧解码与缓存

```c
/* 读取时解析原始姿态角帧：payload = roll/pitch/yaw 三个 int16（低字节先到） */
static bool imu_atk_decode_angle(const uint8_t *frame, ImuAngle_t *raw)
{
    const uint8_t *d;

    if ((frame == NULL) || (raw == NULL)) return false;
    if ((frame[2] != IMU_ATK_TYPE_ANGLE) || (frame[3] != IMU_ATK_ANGLE_LEN)) return false;

    d = &frame[4]; /* 跳过帧头 2 字节 + TYPE + LEN */
    raw->x_deg = (float)(int16_t)(((uint16_t)d[1] << 8) | (uint16_t)d[0]) * IMU_ATK_DEG_PER_COUNT;
    raw->y_deg = (float)(int16_t)(((uint16_t)d[3] << 8) | (uint16_t)d[2]) * IMU_ATK_DEG_PER_COUNT;
    raw->z_deg = (float)(int16_t)(((uint16_t)d[5] << 8) | (uint16_t)d[4]) * IMU_ATK_DEG_PER_COUNT;
    return true;
}

static bool imu_atk_read_raw(Imu_ATK_t *self, ImuAngle_t *raw)
{
    uint8_t idx;
    bool has_new = false;
    uint32_t primask;

    primask = __get_PRIMASK();
    __disable_irq();
    if (self->new_frame_pending)
    {
        uint8_t old_read = self->read_idx;
        self->read_idx          = self->write_idx;
        self->write_idx         = old_read;
        self->new_frame_pending = false;
        has_new                 = true;
    }
    idx = self->read_idx;
    __set_PRIMASK(primask);

    if (has_new)
    {
        uint8_t frame[11];          /* 中断此刻只写另一个槽 */
        ImuAngle_t parsed;
        for (uint8_t k = 0U; k < 11U; k++) frame[k] = self->rx_frame[idx][k];

        if (imu_atk_decode_angle(frame, &parsed))
        {
            self->raw_deg   = parsed; /* 解析结果备份，读比写快时沿用 */
            self->raw_valid = true;
        }
    }

    if (!self->raw_valid) return false;
    *raw = self->raw_deg;
    return true;
}
```

### 6.3 Get_Angle / Set_Angle（Ops 两项，返回 error_code_m）

```c
static error_code_m imu_atk_get_angle(Imu_t *base, ImuAngle_t *angle)
{
    Imu_ATK_t *self = container_of(base, Imu_ATK_t, base);
    ImuAngle_t raw;

    if (!imu_atk_read_raw(self, &raw)) return ERR_NO_DATA;

    angle->x_deg = Math_Wrap_Deg180(raw.x_deg + base->offset_deg.x_deg);
    angle->y_deg = Math_Wrap_Deg180(raw.y_deg + base->offset_deg.y_deg);
    angle->z_deg = Math_Wrap_Deg180(raw.z_deg + base->offset_deg.z_deg);
    return ERR_NONE;
}

static error_code_m imu_atk_set_angle(Imu_t *base, const ImuAngle_t *angle)
{
    Imu_ATK_t *self = container_of(base, Imu_ATK_t, base);
    ImuAngle_t raw;

    if (!imu_atk_read_raw(self, &raw)) return ERR_NO_DATA;

    base->offset_deg.x_deg = Math_Wrap_Deg180(angle->x_deg - raw.x_deg);
    base->offset_deg.y_deg = Math_Wrap_Deg180(angle->y_deg - raw.y_deg);
    base->offset_deg.z_deg = Math_Wrap_Deg180(angle->z_deg - raw.z_deg);
    return ERR_NONE;
}
```

常量 `IMU_ATK_DEG_PER_COUNT = 180.0f / 32768.0f`（单位是度/计数，旧名 `RAD_PER_COUNT` 已改名）。`pitch` 符号仍待 A-4 确认。

## 7. BSP 胶水

`Init` 不进 Ops；`Imu_ATK_On_Rx` 不进 Ops；时钟/GPIO/DMA/NVIC 归 CubeMX，**只使用传入的 UART 句柄**：

```c
/* imu.h */
error_code_m Imu_Init(Imu_t *self);              /* 基类独立 Init：清 ops 与 offset_deg */
error_code_m Imu_Get_Angle(Imu_t *self, ImuAngle_t *angle);
error_code_m Imu_Set_Angle(Imu_t *self, const ImuAngle_t *angle);

/* imu_atk.c */
error_code_m Imu_ATK_Init(Imu_ATK_t *self, hal_uart_handle_t *uart)
{
    if ((self == NULL) || (uart == NULL)) return ERR_PARAM;
    if (Imu_Init(&self->base) != ERR_NONE) return ERR_FAIL;

    self->read_idx          = 0U;
    self->write_idx         = 1U;
    self->new_frame_pending = false;
    self->raw_deg           = (ImuAngle_t){0};
    self->raw_valid         = false;
    self->uart              = uart;

    if (HAL_UART_ReceiveToIdle_DMA(uart, self->dma_buf, IMU_ATK_DMA_BUF_SIZE) != HAL_OK)
        return ERR_FAIL;

    self->base.ops = &imu_atk_ops;
    return ERR_NONE;
}
```

`board_init.c` 创建 static 实例、注入 CubeMX 句柄并调 `Imu_ATK_Init(&s_imu, huart)`，检查返回 `ERR_NONE` 后向上转型赋给 `Imu_t *g_imu`；`board_callback.c` 的 UART 空闲回调调用 `Imu_ATK_On_Rx(atk, atk->dma_buf, len)` 后重挂 DMA（尚未实现）。

## 8. 边界

| 情况 | 结果 |
|---|---|
| 上电还没收到姿态帧 | `new_frame_pending=false`、`raw_valid=false`，Get_Angle/Set_Angle 返回 `ERR_NO_DATA` |
| 一窗口多帧 | 循环拆完，都写同一个 `write_idx` 槽，保留最后一帧 |
| 残帧 / 校验错 / 非姿态帧 | 不写缓冲、不置位，滑动重同步 |
| 任务读得比数据快 | pending 为假，不交换不读槽，沿用 `raw_deg` |
| 数据到得比任务读快 | `write_idx` 槽保留最新完整帧，中间帧允许覆盖 |
| 新帧解码失败（理论不会，ISR 已校验） | 保留旧 `raw_deg`；从未成功过仍 `ERR_NO_DATA` |
| 多个任务同时读/校准 | 交换在临界区，但 `offset_deg`/`raw_deg` 读改写没有跨任务保护 → **只允许单一任务上下文调用 `Get_Angle`/`Set_Angle`** |

## 9. 与上一版实现的差异（已删除/改名）

| 上一版 | 现在 |
|---|---|
| 槽存解析后的 `ImuAtkSample_t { roll,pitch,yaw,valid }` | 槽直接存 11 字节原始帧 `rx_frame[2][11]`，读取时才解析 |
| `ImuAtkFrame_t` 带 `valid`、`len` 字段 | 删掉 `valid`/`len`；是否新帧只看 `new_frame_pending`，帧长固定 11 |
| 中断里做 int16 拼装和角度换算 | 中断只拆帧/校验/存原始帧；换算在 `imu_atk_read_raw` |
| 无解析结果备份，每次从槽重读 | 解析成功后备份到 `raw_deg`/`raw_valid`，读比写快沿用缓存 |
| 函数名 `Imu_ATK_Parse` | 改名 `Imu_ATK_On_Rx`（职责是收帧，不是完整解析） |
| 返回 `bool` | 对外接口返回 `error_code_m`（`ERR_NONE`/`ERR_PARAM`/`ERR_FAIL`/`ERR_NO_DATA`） |
| `IMU_ATK_RAD_PER_COUNT` | 改名 `IMU_ATK_DEG_PER_COUNT`（值仍是 `180/32768`） |
