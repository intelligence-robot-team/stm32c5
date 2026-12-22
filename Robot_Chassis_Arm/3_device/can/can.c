/**
 ******************************************************************************
 * @file    can.c
 * @brief   CAN 驱动抽象实现：HAL FDCAN 收发、订阅槽位与双缓冲/环形缓冲。
 ******************************************************************************
 */

#include "can.h"
#include <string.h>

static uint32_t can_irq_save(void)
{
    uint32_t primask = __get_PRIMASK();

    __disable_irq();
    return primask;
}

static void can_irq_restore(uint32_t primask)
{
    __set_PRIMASK(primask);
}

error_code_t Can_Write(Can *self, const CanFrame *frame)
{
    hal_fdcan_tx_header_t header;
    uint32_t             primask;
    hal_status_t         status;

    if ((self == NULL) || (frame == NULL))
    {
        return ERR_PARAM;
    }
    if (self->hfdcan == NULL)
    {
        return ERR_STATE;
    }
    if ((frame->extended > 1U) || (frame->len > CAN_DATA_MAX))
    {
        return ERR_PARAM;
    }
    if ((frame->extended != 0U) ? (frame->id > 0x1FFFFFFFUL) : (frame->id > 0x7FFUL))
    {
        return ERR_PARAM;
    }

    header.d64 = 0U;
    header.b.identifier         = frame->id;
    header.b.identifier_type    = (frame->extended != 0U) ? HAL_FDCAN_ID_EXTENDED
                                                          : HAL_FDCAN_ID_STANDARD;
    header.b.frame_type         = HAL_FDCAN_FRAME_DATA;
    header.b.frame_format       = HAL_FDCAN_HEADER_FRAME_FORMAT_CAN;
    header.b.bit_rate_switch    = HAL_FDCAN_BIT_RATE_SWITCH_OFF;
    header.b.data_length        = (hal_fdcan_data_length_code_t)frame->len;
    header.b.event_fifo_control = HAL_FDCAN_TX_EVENTS_FIFO_DISCARD;

    primask = can_irq_save();
    status  = HAL_FDCAN_ReqTransmitMsgFromFIFOQ(self->hfdcan, &header, frame->data);
    can_irq_restore(primask);

    return (status == HAL_OK) ? ERR_NONE : ERR_FAIL;
}

error_code_t Can_Read(Can *self, uint8_t slot, CanFrame *out)
{
    CanRxSlot *s;
    uint32_t   primask;
    bool       ok;

    if ((self == NULL) || (out == NULL) || (slot >= CAN_RX_SLOT_MAX))
    {
        return ERR_PARAM;
    }
    if (self->hfdcan == NULL)
    {
        return ERR_STATE;
    }

    s = &self->rx[slot];
    if (s->used == 0U)
    {
        return ERR_STATE;
    }

    if (s->mode == CAN_RX_MODE_SINGLE)
    {
        primask = can_irq_save();
        ok      = s->buf.single.fresh;
        if (ok)
        {
            *out                = s->buf.single.frame;
            s->buf.single.fresh = false;
        }
        can_irq_restore(primask);
        return ok ? ERR_NONE : ERR_NO_DATA;
    }

    if (s->mode == CAN_RX_MODE_DOUBLE)
    {
        primask = can_irq_save();
        ok      = DoubleBuffer_Read(&s->buf.dbl.ctrl, out);
        can_irq_restore(primask);
        return ok ? ERR_NONE : ERR_NO_DATA;
    }

    if (s->mode == CAN_RX_MODE_RING)
    {
        primask = can_irq_save();
        ok      = RingBuffer_Pop(&s->buf.ring.ctrl, out);
        can_irq_restore(primask);
        return ok ? ERR_NONE : ERR_NO_DATA;
    }

    return ERR_STATE;
}

error_code_t Can_Init(Can *self, hal_fdcan_handle_t *hfdcan)
{
    hal_fdcan_state_t state;
    uint8_t           i;

    if ((self == NULL) || (hfdcan == NULL))
    {
        return ERR_PARAM;
    }

    self->hfdcan = NULL;
    for (i = 0U; i < CAN_RX_SLOT_MAX; i++)
    {
        self->rx[i].used = 0U;
    }

    state = HAL_FDCAN_GetState(hfdcan);
    if (state == HAL_FDCAN_STATE_ACTIVE)
    {
        self->hfdcan = hfdcan;
        return ERR_NONE;
    }
    if (state != HAL_FDCAN_STATE_IDLE)
    {
        return ERR_STATE;
    }
    if (HAL_FDCAN_Start(hfdcan) != HAL_OK)
    {
        return ERR_FAIL;
    }

    self->hfdcan = hfdcan;
    return ERR_NONE;
}

error_code_t Can_Subscribe(Can *self, uint32_t id, uint32_t mask,
                          uint8_t ext_mode, uint8_t len_filter,
                          CanRxMode mode, uint8_t *slot_out)
{
    uint8_t  i;
    uint32_t primask;

    if ((self == NULL) || (slot_out == NULL))
    {
        return ERR_PARAM;
    }
    if ((ext_mode > 2U) ||
        ((len_filter > CAN_DATA_MAX) && (len_filter != CAN_RX_LEN_ANY)) ||
        ((mode != CAN_RX_MODE_DOUBLE) && (mode != CAN_RX_MODE_RING) &&
         (mode != CAN_RX_MODE_SINGLE)))
    {
        return ERR_PARAM;
    }
    if (self->hfdcan == NULL)
    {
        return ERR_STATE;
    }

    primask = can_irq_save();
    for (i = 0U; i < CAN_RX_SLOT_MAX; i++)
    {
        CanRxSlot *s = &self->rx[i];

        if (s->used != 0U)
        {
            continue;
        }

        s->id       = id;
        s->mask     = mask;
        s->ext_mode = ext_mode;
        s->len_filter = len_filter;
        s->mode     = mode;
        if (mode == CAN_RX_MODE_SINGLE)
        {
            s->buf.single.fresh = false;
        }
        else if (mode == CAN_RX_MODE_DOUBLE)
        {
            DoubleBuffer_Init(&s->buf.dbl.ctrl, s->buf.dbl.frame,
                              (uint16_t)sizeof(CanFrame));
        }
        else
        {
            RingBuffer_Init(&s->buf.ring.ctrl, s->buf.ring.frame,
                            (uint16_t)sizeof(CanFrame), (uint16_t)CAN_RX_RING_DEPTH);
        }
        s->used = 1U;

        can_irq_restore(primask);
        *slot_out = i;
        return ERR_NONE;
    }
    can_irq_restore(primask);

    return ERR_STATE;
}

void Can_PushRxFrame(Can *self, uint32_t id, uint8_t extended,
                     const uint8_t *data, uint8_t len)
{
    CanFrame frame;
    uint8_t  i;
    uint32_t primask;

    if ((self == NULL) || (len > CAN_DATA_MAX) || (extended > 1U) ||
        ((len > 0U) && (data == NULL)))
    {
        return;
    }

    memset(&frame, 0, sizeof(frame));
    frame.id       = id;
    frame.extended = extended;
    frame.len      = len;
    if (len > 0U)
    {
        memcpy(frame.data, data, len);
    }

    primask = can_irq_save();
    for (i = 0U; i < CAN_RX_SLOT_MAX; i++)
    {
        CanRxSlot *s = &self->rx[i];

        if (s->used == 0U)
        {
            continue;
        }
        if (((frame.id ^ s->id) & s->mask) != 0U)
        {
            continue;
        }
        if ((s->ext_mode != 2U) && (s->ext_mode != frame.extended))
        {
            continue;
        }
        if ((s->len_filter != CAN_RX_LEN_ANY) && (s->len_filter != frame.len))
        {
            continue;
        }

        if (s->mode == CAN_RX_MODE_DOUBLE)
        {
            DoubleBuffer_Push(&s->buf.dbl.ctrl, &frame);
        }
        else if (s->mode == CAN_RX_MODE_RING)
        {
            (void)RingBuffer_Push(&s->buf.ring.ctrl, &frame);
        }
        else if (s->mode == CAN_RX_MODE_SINGLE)
        {
            s->buf.single.frame = frame;
            s->buf.single.fresh = true;
        }
    }
    can_irq_restore(primask);
}
