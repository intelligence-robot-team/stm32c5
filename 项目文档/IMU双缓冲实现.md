# IMU 双缓冲：思路与实现

> 本文只讲"两个缓冲区怎么轮换"，不讲角度换算、零位校准、滤波——那些属于 `imu.h` 与 `Imu_SetYaw()`，与缓冲机制无关。

---

## 1. 一句话

两个缓冲区、两个索引：中断只写 `write_idx`，任务只读 `read_idx`，任务每次读之前把两个索引交换一次。

## 2. 你的要求 → 具体做法

| 你的描述 | 本文的实现 |
|---|---|
| `IMU_Data imu_buffer[2]`，索引访问 | 两个槽 + `read_idx` / `write_idx` 两个索引 |
| 中断收帧、解析、校验，成功后才写入 | 校验通过才写槽；校验失败一个字节都不写 |
| 任务读 A 时中断写 B | 不变式：`read_idx != write_idx`，中断只写 `write_idx` |
| 任务读完释放 A，中断仍写 B | 读函数返回即释放；返回后不交换，中断继续写 B |
| 下次读切换到 B，中断转写 A | 读函数开头交换两个索引 |
| 未读取时中断覆盖旧数据 | 中断一直写同一个槽，覆盖即丢弃 |
| 读一个就写另一个，切换要同步 | 不变式 + 交换放在临界区 |

## 3. 两个索引与一条不变式

```c
IMU_Data imu_buffer[2];
volatile uint8_t read_idx;    /* 任务下一次要读的槽 */
volatile uint8_t write_idx;   /* 中断当前要写的槽 */

/* 不变式：read_idx != write_idx，永远成立 */
```

初始 `read_idx = 0`、`write_idx = 1`。

- **中断**：`dst = &imu_buffer[write_idx]`，只碰这一个槽。
- **任务**：交换索引后 `src = &imu_buffer[read_idx]`，只碰这一个槽。
- 两个索引互补，所以两边永远不碰同一个槽。

## 4. 三个动作（文字）

**① 中断收到一帧**

拆包 → 校验。校验不过就丢弃，不动任何缓冲区。校验通过才把该帧的字段写进 `imu_buffer[write_idx]`。

**② 任务要读**

关中断 → 交换 `read_idx` 和 `write_idx` → 开中断。此时 `read_idx` 指向的正是中断上一刻还在写的那个槽（数据最新、且已完整），而 `write_idx` 指向任务上一次读过的槽。中断恢复后自动改写新的 `write_idx`，也就是任务刚读完的那个。

**③ 任务读完**

把 `imu_buffer[read_idx]` 拷到调用者的结构体里，函数返回。**返回就是释放**：任务不持有缓冲区指针，中断也不需要等待什么信号。中断继续写 `write_idx`，直到下一次读再交换。

## 5. 时序

```
初始：  read=0  write=1
        中断：写 1 写 1 写 1 写 1 写 1 写 1
任务读：交换 → read=1 write=0 → 读 1（最新）→ 返回
        中断：写 0 写 0 写 0 写 0
任务读：交换 → read=0 write=1 → 读 0（最新）→ 返回
        中断：写 1 写 1 写 1
```

任何一个时刻，读指针和写指针都指向不同的槽。

## 6. 代码

### 6.1 数据

```c
typedef struct
{
    int16_t roll;
    int16_t pitch;
    int16_t yaw;
    int16_t gyro_z;
    bool    valid;          /* 收到过姿态帧 */
} IMU_Data;

typedef struct
{
    IMU       base;              /* 基类：ops / yaw_offset_deg */
    IMU_Data  imu_buffer[2];
    volatile uint8_t read_idx;
    volatile uint8_t write_idx;
} Imu_ATK;
```

### 6.2 中断侧：校验通过才写

```c
/* 只在中断里调用；调用前已通过校验 */
static void imu_atk_store(Imu_ATK *self, uint8_t type, const uint8_t *d)
{
    IMU_Data *dst = &self->imu_buffer[self->write_idx];   /* 只写 write_idx */

    if (type == 0x01U)                 /* 姿态角：数据域 6 字节 */
    {
        dst->roll  = (int16_t)(((uint16_t)d[1] << 8) | d[0]);
        dst->pitch = (int16_t)(((uint16_t)d[3] << 8) | d[2]);
        dst->yaw   = (int16_t)(((uint16_t)d[5] << 8) | d[4]);
        dst->valid = true;
    }
    else if (type == 0x03U)            /* 加计 + 陀螺：陀螺 Z 在最后 2 字节 */
    {
        dst->gyro_z = (int16_t)(((uint16_t)d[11] << 8) | d[10]);
    }
}

/* 中断里对一批字节拆包 */
static void imu_atk_feed(Imu_ATK *self, const uint8_t *buf, uint16_t len)
{
    uint16_t i = 0U;

    while ((uint16_t)(i + 5U) <= len)
    {
        if ((buf[i] != 0x55U) || (buf[i + 1U] != 0x55U)) { i++; continue; }

        uint8_t  type  = buf[i + 2U];
        uint8_t  dlen  = buf[i + 3U];
        uint16_t total = (uint16_t)dlen + 5U;
        uint8_t  sum   = 0U;

        if ((dlen > 12U) || ((uint16_t)(i + total) > len)) { i++; continue; }

        for (uint16_t k = 0U; k < (uint16_t)(total - 1U); k++) { sum += buf[i + k]; }
        if (sum != buf[i + total - 1U]) { i++; continue; }   /* 校验不过：不写缓冲区 */

        imu_atk_store(self, type, &buf[i + 4U]);
        i = (uint16_t)(i + total);
    }
}
```

### 6.3 任务侧：交换后读

```c
/* 取一份原始快照：交换索引后拷贝。
 * 公开的 Imu_ATK_Read() 拿到快照后按 raw × 180 / 32768 换算成度，产出 ImuSample_t。 */
bool Imu_ATK_Take(Imu_ATK *self, IMU_Data *out)
{
    uint8_t idx;

    taskENTER_CRITICAL();
    idx             = self->read_idx;      /* 交换 */
    self->read_idx  = self->write_idx;
    self->write_idx = idx;
    idx             = self->read_idx;      /* 交换后要读的槽 */
    taskEXIT_CRITICAL();

    *out = self->imu_buffer[idx];          /* 中断此刻在写另一个槽 */

    return out->valid;
}
```

读取时中断写的是 `write_idx`（刚被换过去的旧读槽），与 `idx` 不同，所以这次拷贝不会被中断打断成半帧。

### 6.4 HAL 胶水（放 `bsp/board_init.c`，不放设备层）

```c
static uint8_t  s_dma_buf[64];
static Imu_ATK *s_imu;

static void imu_uart_rx_cb(hal_uart_handle_t *h, uint32_t size,
                           hal_uart_rx_event_types_t ev)
{
    if ((ev == HAL_UART_RX_EVENT_IDLE) || (ev == HAL_UART_RX_EVENT_TC))
    {
        imu_atk_feed(s_imu, s_dma_buf, (uint16_t)size);
        (void)HAL_UART_ReceiveToIdle_DMA(h, s_dma_buf, sizeof(s_dma_buf));
    }
}

void Imu_ATK_Start(Imu_ATK *self, hal_uart_handle_t *huart)
{
    s_imu = self;
    (void)HAL_UART_RegisterRxCpltCallback(huart, imu_uart_rx_cb);
    (void)HAL_UART_ReceiveToIdle_DMA(huart, s_dma_buf, sizeof(s_dma_buf));
}
```

## 7. 边界

| 情况 | 结果 |
|---|---|
| 上电还没收到帧 | `valid == false`，交换照常发生，无副作用 |
| 只收到陀螺帧 | 只更新 `gyro_z`，`valid` 仍为 false |
| 一窗口多帧 | 循环拆完，都写同一个 `write_idx`，保留最后一帧 |
| 残帧 / 校验错 | 不写任何字段，滑动重同步 |
| 任务读得比数据快 | 同一份数据可能被读两次，`valid` 仍为 true |
| 两个任务同时读 | 索引会被交换两次，可能读到同一槽 → **只允许一个读者** |

## 8. 上一版多加的逻辑（已删除）

| 上一版 | 问题 | 现在 |
|---|---|---|
| `stage` 组装区 | 多一个缓冲、多一次拷贝，你的思路里没有 | 删掉，解析后直接写 `write_idx` |
| `read_idx ^ 1` 推导写槽 | 只用一个索引，掩盖了"切到 B、中断转 A"的动作 | 改成两个显式索引 + 一次交换 |
| `seq` / `tick_ms` | 与双缓冲无关 | 删掉 |
| `flags` 两位 | 过度设计 | 合并为 `valid` |
| 在读函数里做角度换算、零位叠加 | 混入另一层逻辑，看不清缓冲机制 | 移出本文，归 `imu.h` |
| 隐式"没有 release"未说明 | 与你的描述对不上 | 明确写清：拷贝式读取，返回即释放 |
