/**
 ******************************************************************************
 * @file    imu_atk.c
 * @brief   正点原子 ATK IMU 子类实现：DMA+IDLE 接收、原始帧双缓冲、读时解析与置偏。
 *
 * 协议帧：55 55 TYPE LEN DATA... SUM
 * 整帧长度 = LEN + 5；当前只接收 TYPE=0x01、LEN=6 的姿态角帧。
 ******************************************************************************
 */

#include "imu_atk.h"

#define IMU_ATK_HEADER_0        0x55U
#define IMU_ATK_HEADER_1        0x55U
#define IMU_ATK_TYPE_ANGLE      0x01U
#define IMU_ATK_ANGLE_LEN       6U
#define IMU_ATK_MAX_DATA_LEN    12U
#define IMU_ATK_FRAME_OVERHEAD  5U
#define IMU_ATK_DEG_PER_COUNT   (180.0f / 32768.0f)

static uint32_t imu_atk_irq_save(void)
{
    uint32_t primask = __get_PRIMASK();

    __disable_irq();
    return primask;
}

static void imu_atk_irq_restore(uint32_t primask)
{
    __set_PRIMASK(primask);
}

static float imu_atk_wrap_deg(float deg)
{
    while (deg > 180.0f)
    {
        deg -= 360.0f;
    }
    while (deg < -180.0f)
    {
        deg += 360.0f;
    }
    return deg;
}

/* 中断侧：只做拆帧与简单格式判断（帧头/长度/校验和），完整姿态角帧原样写入 write_idx 槽。
 * 写比读快时反复覆盖同一个 write_idx 槽；槽没有 valid 字段，整帧拷完才置位 pending，
 * pending 为真就代表 write_idx 槽里是一帧完整数据。 */
void Imu_ATK_OnRx(Imu_ATK *self, const uint8_t *buf, uint16_t len)
{
    uint16_t i = 0U;

    if ((self == NULL) || (buf == NULL) || (len == 0U))
    {
        return;
    }

    while ((uint16_t)(i + IMU_ATK_FRAME_OVERHEAD) <= len)
    {
        uint8_t  type;
        uint8_t  dlen;
        uint16_t total;
        uint8_t  sum = 0U;

        if ((buf[i] != IMU_ATK_HEADER_0) || (buf[i + 1U] != IMU_ATK_HEADER_1))
        {
            i++;
            continue;
        }

        type  = buf[i + 2U];
        dlen  = buf[i + 3U];
        total = (uint16_t)(dlen + IMU_ATK_FRAME_OVERHEAD);

        /* 长度非法或该窗口内是残帧：滑动重同步，不跨窗口拼接，也不写入缓冲 */
        if ((dlen > IMU_ATK_MAX_DATA_LEN) || ((uint16_t)(i + total) > len))
        {
            i++;
            continue;
        }

        for (uint16_t k = 0U; k < (uint16_t)(total - 1U); k++)
        {
            sum = (uint8_t)(sum + buf[i + k]);
        }
        if (sum != buf[i + total - 1U])
        {
            i++;
            continue;
        }

        if ((type == IMU_ATK_TYPE_ANGLE) && (dlen == IMU_ATK_ANGLE_LEN))
        {
            uint8_t *dst = self->rx_frame[self->write_idx];
            uint16_t k;

            /* 整帧长度固定为 IMU_ATK_ANGLE_FRAME_LEN，不需要另存 len */
            for (k = 0U; k < IMU_ATK_ANGLE_FRAME_LEN; k++)
            {
                dst[k] = buf[i + k];
            }
            self->new_frame_pending = true; /* 整帧写完后发布 */
        }
        i = (uint16_t)(i + total);
    }
}

/* 读取时解析原始姿态角帧：payload = roll/pitch/yaw 三个 int16（低字节先到）。 */
static bool imu_atk_decode_angle(const uint8_t *frame, ImuAngle_t *raw)
{
    const uint8_t *d;

    if ((frame == NULL) || (raw == NULL))
    {
        return false;
    }
    if ((frame[2] != IMU_ATK_TYPE_ANGLE) || (frame[3] != IMU_ATK_ANGLE_LEN))
    {
        return false;
    }

    d = &frame[4]; /* 跳过帧头 2 字节 + TYPE + LEN */
    raw->x_deg = (float)(int16_t)(((uint16_t)d[1] << 8) | (uint16_t)d[0]) * IMU_ATK_DEG_PER_COUNT;
    raw->y_deg = (float)(int16_t)(((uint16_t)d[3] << 8) | (uint16_t)d[2]) * IMU_ATK_DEG_PER_COUNT;
    raw->z_deg = (float)(int16_t)(((uint16_t)d[5] << 8) | (uint16_t)d[4]) * IMU_ATK_DEG_PER_COUNT;
    return true;
}

/* 读取侧：有新帧才交换下标并拷出 read_idx 槽解析，解析结果备份到 raw_deg；
 * 读比写快（无新帧）或首次尚无有效帧时沿用 raw_deg 里的上一周期值。 */
static bool imu_atk_read_raw(Imu_ATK *self, ImuAngle_t *raw)
{
    uint8_t  idx;
    bool     has_new = false;
    uint32_t primask;

    primask = imu_atk_irq_save();
    if (self->new_frame_pending)
    {
        uint8_t old_read = self->read_idx;

        self->read_idx          = self->write_idx;
        self->write_idx         = old_read;
        self->new_frame_pending = false;
        has_new                 = true;
    }
    idx = self->read_idx;
    imu_atk_irq_restore(primask);

    if (has_new)
    {
        uint8_t    frame[IMU_ATK_ANGLE_FRAME_LEN]; /* 中断此刻只写另一个槽 */
        ImuAngle_t parsed;
        uint8_t    k;

        for (k = 0U; k < IMU_ATK_ANGLE_FRAME_LEN; k++)
        {
            frame[k] = self->rx_frame[idx][k];
        }

        if (imu_atk_decode_angle(frame, &parsed))
        {
            self->raw_deg   = parsed;
            self->raw_valid = true;
        }
    }

    if (!self->raw_valid)
    {
        return false;
    }

    *raw = self->raw_deg;
    return true;
}

static error_code_t imu_atk_get_angle(IMU *base, ImuAngle_t *angle)
{
    Imu_ATK   *self = container_of(base, Imu_ATK, base);
    ImuAngle_t raw;

    if (!imu_atk_read_raw(self, &raw))
    {
        return ERR_NO_DATA;
    }

    angle->x_deg = imu_atk_wrap_deg(raw.x_deg + base->offset_deg.x_deg);
    angle->y_deg = imu_atk_wrap_deg(raw.y_deg + base->offset_deg.y_deg);
    angle->z_deg = imu_atk_wrap_deg(raw.z_deg + base->offset_deg.z_deg);
    return ERR_NONE;
}

static error_code_t imu_atk_set_angle(IMU *base, const ImuAngle_t *angle)
{
    Imu_ATK   *self = container_of(base, Imu_ATK, base);
    ImuAngle_t raw;

    if (!imu_atk_read_raw(self, &raw))
    {
        return ERR_NO_DATA;
    }

    base->offset_deg.x_deg = imu_atk_wrap_deg(angle->x_deg - raw.x_deg);
    base->offset_deg.y_deg = imu_atk_wrap_deg(angle->y_deg - raw.y_deg);
    base->offset_deg.z_deg = imu_atk_wrap_deg(angle->z_deg - raw.z_deg);
    return ERR_NONE;
}

static const ImuOps imu_atk_ops =
{
    .GetAngle = imu_atk_get_angle,
    .SetAngle = imu_atk_set_angle,
};

error_code_t Imu_ATK_Init(Imu_ATK *self, hal_uart_handle_t *uart)
{
    if ((self == NULL) || (uart == NULL))
    {
        return ERR_PARAM;
    }

    if (Imu_Init(&self->base) != ERR_NONE)
    {
        return ERR_FAIL;
    }

    self->read_idx          = 0U;
    self->write_idx         = 1U;
    self->new_frame_pending = false;
    self->raw_deg.x_deg     = 0.0f;
    self->raw_deg.y_deg     = 0.0f;
    self->raw_deg.z_deg     = 0.0f;
    self->raw_valid         = false;
    self->uart              = uart;

    /* UART/DMA/时钟/NVIC 由 CubeMX 生成配置，这里只启动 ToIdle DMA 接收 */
    if (HAL_UART_ReceiveToIdle_DMA(uart, self->dma_buf,
                                   IMU_ATK_DMA_BUF_SIZE) != HAL_OK)
    {
        return ERR_FAIL;
    }

    self->base.ops = &imu_atk_ops;
    return ERR_NONE;
}
