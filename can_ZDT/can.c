#include "can.h"
#include "../SYSTEM/delay/delay.h"

/**
 * @file can.c
 * @brief CAN1 接收中断、收发软件队列和 ZDT 扩展帧发送实现。
 */

uint8_t can_RxFlag = 0;
__IO CAN_t can = {0};

/* 单生产者/单消费者环形队列：中断写入，主循环读取。 */
static volatile CAN_RxFrame_t s_rx_queue[CAN_RX_QUEUE_SIZE];
static volatile uint8_t s_rx_read = 0;
static volatile uint8_t s_rx_write = 0;

/* 主循环生产、CAN_TxPoll() 消费的发送队列。 */
static volatile CAN_TxFrame_t s_tx_queue[CAN_TX_QUEUE_SIZE];
static volatile uint8_t s_tx_read = 0;
static volatile uint8_t s_tx_write = 0;
static volatile uint32_t s_tx_rejected = 0;
static volatile uint32_t s_tx_timeouts = 0;
/* 周期为单位的溢出观察窗口：只有连续多个周期都发生溢出才判定持续故障。 */
static volatile uint8_t s_tx_period_rejected = 0U;
static volatile uint8_t s_tx_bad_periods = 0U;

/* CAN 发送邮箱全部空闲时，TSR 中对应标志位同时置位。 */
#define CAN_TX_ALL_MAILBOX_EMPTY \
    (CAN_TSR_TME0 | CAN_TSR_TME1 | CAN_TSR_TME2)

/* 初始化、启动和停车阶段的轮询间隔。 */
#define CAN_TX_FLUSH_POLL_US 100U

/**
 * @brief 进入短临界区，并返回进入前的中断屏蔽状态。
 */
static uint32_t CAN_TxEnterCritical(void)
{
    uint32_t primask = __get_PRIMASK();
    __disable_irq();
    return primask;
}

/**
 * @brief 恢复进入临界区前的中断屏蔽状态。
 */
static void CAN_TxExitCritical(uint32_t primask)
{
    __set_PRIMASK(primask);
}

/**
 * @brief 把一个完整 CAN 帧加入发送队列。
 * @return 入队成功返回 1，队列已满返回 0。
 */
static uint8_t CAN_TxEnqueueFrame(const CAN_TxFrame_t *frame)
{
    uint8_t next;
    uint8_t i;
    uint32_t primask;

    if (frame == 0)
    {
        return 0;
    }

    primask = CAN_TxEnterCritical();
    next = (uint8_t)((s_tx_write + 1U) % CAN_TX_QUEUE_SIZE);
    if (next == s_tx_read)
    {
        if (s_tx_rejected < 0xFFFFFFFFU)
        {
            s_tx_rejected++;
        }
        /* 标记本周期发生过溢出，是否构成故障由周期边界统一裁决。 */
        s_tx_period_rejected = 1U;
        CAN_TxExitCritical(primask);
        return 0;
    }

    s_tx_queue[s_tx_write].ext_id = frame->ext_id;
    s_tx_queue[s_tx_write].dlc = frame->dlc;
    for (i = 0; i < 8U; i++)
    {
        s_tx_queue[s_tx_write].data[i] = frame->data[i];
    }
    s_tx_write = next;
    CAN_TxExitCritical(primask);
    return 1;
}

/**
 * @brief 复制队首帧，但不移动读指针。
 */
static uint8_t CAN_TxPeekFrame(CAN_TxFrame_t *frame)
{
    uint8_t i;

    if ((frame == 0) || (s_tx_read == s_tx_write))
    {
        return 0;
    }

    frame->ext_id = s_tx_queue[s_tx_read].ext_id;
    frame->dlc = s_tx_queue[s_tx_read].dlc;
    for (i = 0; i < 8U; i++)
    {
        frame->data[i] = s_tx_queue[s_tx_read].data[i];
    }
    return 1;
}

void CAN1_RX0_IRQHandler(void)
{
    uint8_t next;
    uint8_t i;

    /* 从 CAN1 FIFO0 读取一帧，并保存到软件队列。 */
    CAN_Receive(CAN1, CAN_FIFO0, (CanRxMsg *)(&can.CAN_RxMsg));

    next = (uint8_t)((s_rx_write + 1U) % CAN_RX_QUEUE_SIZE);
    if (next != s_rx_read)
    {
        s_rx_queue[s_rx_write].ext_id = can.CAN_RxMsg.ExtId;
        s_rx_queue[s_rx_write].dlc = can.CAN_RxMsg.DLC;
        for (i = 0; i < 8U; i++)
        {
            s_rx_queue[s_rx_write].data[i] = can.CAN_RxMsg.Data[i];
        }
        s_rx_write = next;
    }
    /* 队列满时丢弃新帧，避免覆盖尚未处理的旧数据。 */

    can.rxFrameFlag = true;
    CAN_ClearITPendingBit(CAN1, CAN_IT_FMP0);
}

void can_SendCmd(__IO uint8_t *cmd, uint8_t len)
{
    uint8_t i = 0;
    uint8_t j;
    uint8_t k;
    uint8_t l;
    uint8_t packNum = 0;
    CAN_TxFrame_t frame;

    /*
     * cmd 格式为：地址、命令、参数...、0x6B。
     * 扩展帧 ID 高字节放电机地址，低字节放分包编号。
     */
    j = len - 2U;
    while (i < j)
    {
        k = j - i;
        frame.ext_id = ((uint32_t)cmd[0] << 8) | packNum;
        for (l = 0; l < 8U; l++)
        {
            frame.data[l] = 0;
        }
        frame.data[0] = cmd[1];

        if (k < 8U)
        {
            /* 最后一包不足 7 个参数时按实际长度发送。 */
            for (l = 0; l < k; l++, i++)
            {
                frame.data[l + 1U] = cmd[i + 2U];
            }
            frame.dlc = k + 1U;
        }
        else
        {
            /* 长命令拆成多个 CAN 数据包，每包最多 7 个参数字节。 */
            for (l = 0; l < 7U; l++, i++)
            {
                frame.data[l + 1U] = cmd[i + 2U];
            }
            frame.dlc = 8U;
        }

        if (!CAN_TxEnqueueFrame(&frame))
        {
            break;
        }
        packNum++;
    }
}

uint8_t can_GetRxFlag(void)
{
    /* 读取即清除软件接收标志。 */
    if (can_RxFlag == 1U)
    {
        can_RxFlag = 0;
        return 1;
    }
    return 0;
}

void CAN_ResetRxQueue(void)
{
    /* 队列索引读写都在临界区内完成，避免与接收中断冲突。 */
    __disable_irq();
    s_rx_read = 0;
    s_rx_write = 0;
    __enable_irq();
}

void CAN_ResetTxQueue(void)
{
    /* 丢弃尚未发出的旧帧（如过期的速度指令），供紧急停车使用。 */
    uint32_t primask = CAN_TxEnterCritical();
    s_tx_read = 0;
    s_tx_write = 0;
    CAN_TxExitCritical(primask);
}

uint8_t CAN_TryReceiveFrame(CAN_RxFrame_t *frame)
{
    uint8_t available = 0;
    uint8_t i;
    uint32_t primask;

    if (frame == 0)
    {
        return 0;
    }

    /* 与中断共享读写索引，因此复制帧和移动读指针必须在临界区内完成。 */
    primask = CAN_TxEnterCritical();
    if (s_rx_read != s_rx_write)
    {
        frame->ext_id = s_rx_queue[s_rx_read].ext_id;
        frame->dlc = s_rx_queue[s_rx_read].dlc;
        for (i = 0; i < 8U; i++)
        {
            frame->data[i] = s_rx_queue[s_rx_read].data[i];
        }
        s_rx_read = (uint8_t)((s_rx_read + 1U) % CAN_RX_QUEUE_SIZE);
        available = 1;
    }
    CAN_TxExitCritical(primask);
    return available;
}

uint8_t CAN_TxPoll(void)
{
    CAN_TxFrame_t frame;
    CanTxMsg tx_message;
    uint8_t mailbox;
    uint8_t sent = 0;
    uint8_t i;

    /*
     * 每次最多填写当前可用邮箱。没有空闲邮箱时立即返回，
     * 不在控制周期内等待发送完成。
     */
    while (CAN_TxPeekFrame(&frame))
    {
        if ((CAN1->TSR & CAN_TX_ALL_MAILBOX_EMPTY) == 0U)
        {
            break;
        }

        tx_message.StdId = 0;
        tx_message.ExtId = frame.ext_id;
        tx_message.IDE = CAN_Id_Extended;
        tx_message.RTR = CAN_RTR_Data;
        tx_message.DLC = frame.dlc;
        for (i = 0; i < 8U; i++)
        {
            tx_message.Data[i] = frame.data[i];
        }

        mailbox = CAN_Transmit(CAN1, &tx_message);
        if (mailbox == CAN_TxStatus_NoMailBox)
        {
            break;
        }

        s_tx_read = (uint8_t)((s_tx_read + 1U) % CAN_TX_QUEUE_SIZE);
        sent++;
    }

    return sent;
}

uint8_t CAN_TxIsIdle(void)
{
    uint32_t mailbox_flags;

    mailbox_flags = CAN1->TSR & CAN_TX_ALL_MAILBOX_EMPTY;
    return ((s_tx_read == s_tx_write)
         && (mailbox_flags == CAN_TX_ALL_MAILBOX_EMPTY)) ? 1U : 0U;
}

/**
 * @brief 结算一个控制周期的 CAN 发送状态，并判断是否需要停车。
 *
 * 本函数由 PathPlayer_Update() 在每个控制周期开头调用一次。偶发的单次
 * 队列溢出只计入 s_tx_rejected 供统计，不再直接停车；只有在连续的
 * CAN_TX_BAD_PERIOD_LIMIT 个周期内都发生溢出，才判定为持续拥塞故障。
 * 这样既避免一次性拥塞锁死整车，又能在持续发送失败时及时保护。
 * CAN 总线关闭（BOFF）属于硬故障，不受周期宽限影响，立即返回错误。
 */
uint8_t CAN_TxHasError(void)
{
    uint8_t faulty = 0U;

    /* 结算刚刚结束的上一个控制周期。 */
    if (s_tx_period_rejected != 0U)
    {
        s_tx_period_rejected = 0U;
        if (s_tx_bad_periods < CAN_TX_BAD_PERIOD_LIMIT)
        {
            s_tx_bad_periods++;
        }
    }
    else
    {
        /* 本周期发送正常，清除连续坏周期累计。 */
        s_tx_bad_periods = 0U;
    }

    if (s_tx_bad_periods >= CAN_TX_BAD_PERIOD_LIMIT)
    {
        faulty = 1U;
    }
    if ((CAN1->ESR & CAN_ESR_BOFF) != 0U)
    {
        faulty = 1U;
    }
    return faulty;
}

uint8_t CAN_TxGetBadPeriods(void)
{
    return s_tx_bad_periods;
}

uint16_t CAN_TxGetQueueDepth(void)
{
    uint16_t depth;
    uint32_t primask;

    primask = CAN_TxEnterCritical();
    if (s_tx_write >= s_tx_read)
    {
        depth = (uint16_t)(s_tx_write - s_tx_read);
    }
    else
    {
        depth = (uint16_t)(CAN_TX_QUEUE_SIZE - s_tx_read + s_tx_write);
    }
    CAN_TxExitCritical(primask);
    return depth;
}

uint32_t CAN_TxGetRejectedCount(void)
{
    return s_tx_rejected;
}

uint32_t CAN_TxGetTimeoutCount(void)
{
    return s_tx_timeouts;
}

uint8_t CAN_TxFlush(uint16_t timeout_ms)
{
    uint32_t attempts;

    /*
     * 只用于初始化、启动等待和停车路径。实时控制周期应使用
     * CAN_TxPoll()，不能调用本函数等待 CAN 硬件。
     */
    attempts = ((uint32_t)timeout_ms * 1000U) / CAN_TX_FLUSH_POLL_US;
    if (attempts == 0U)
    {
        attempts = 1U;
    }

    while (attempts > 0U)
    {
        CAN_TxPoll();
        if (CAN_TxIsIdle())
        {
            return 1U;
        }
        delay_us(CAN_TX_FLUSH_POLL_US);
        attempts--;
    }

    if (s_tx_timeouts < 0xFFFFFFFFU)
    {
        s_tx_timeouts++;
    }
    return CAN_TxIsIdle();
}
