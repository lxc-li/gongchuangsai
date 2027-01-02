#ifndef __CAN_H
#define __CAN_H

#include "board.h"
#include "fifo.h"

/**
 * @file can.h
 * @brief CAN1 收发缓存和帧队列接口。
 */

typedef struct {
    __IO CanRxMsg CAN_RxMsg;
    __IO CanTxMsg CAN_TxMsg;
    __IO bool rxFrameFlag;
} CAN_t;

/* [调试参数] 软件接收队列深度，必须小于 256，避免 uint8_t 回绕。 */
#define CAN_RX_QUEUE_SIZE 16U

/* [调试参数] 软件发送队列深度，必须小于 256，避免 uint8_t 回绕。 */
#define CAN_TX_QUEUE_SIZE 32U

/* [调试参数] 连续多少个控制周期发生队列溢出才判定为持续拥塞故障。 */
#define CAN_TX_BAD_PERIOD_LIMIT 3U

/* 软件队列中保存的一帧 CAN 数据。 */
typedef struct {
    uint32_t ext_id;
    uint8_t dlc;
    uint8_t data[8];
} CAN_RxFrame_t;

/* 发送队列中保存的完整 CAN 帧。 */
typedef struct {
    uint32_t ext_id;
    uint8_t dlc;
    uint8_t data[8];
} CAN_TxFrame_t;

void can_SendCmd(__IO uint8_t *cmd, uint8_t len);
uint8_t can_GetRxFlag(void);

/**
 * @brief 清空软件接收队列。
 */
void CAN_ResetRxQueue(void);

/**
 * @brief 清空软件发送队列（丢弃尚未发出的旧帧）。
 */
void CAN_ResetTxQueue(void);

/**
 * @brief 从软件接收队列取出一帧。
 * @return 成功取出返回 1，队列为空返回 0。
 */
uint8_t CAN_TryReceiveFrame(CAN_RxFrame_t *frame);

/**
 * @brief 非阻塞发送队列服务，把空闲邮箱尽可能填满。
 * @return 本次成功提交到发送邮箱的帧数。
 */
uint8_t CAN_TxPoll(void);

/**
 * @brief 等待发送队列和发送邮箱全部清空。
 * @param timeout_ms 最长等待时间，单位：毫秒。
 * @return 清空成功返回 1，超时返回 0。
 *
 * 该函数只允许在初始化、启动等待和停车等非实时路径调用。
 */
uint8_t CAN_TxFlush(uint16_t timeout_ms);

uint8_t CAN_TxIsIdle(void);
uint8_t CAN_TxHasError(void);
uint8_t CAN_TxGetBadPeriods(void);
uint16_t CAN_TxGetQueueDepth(void);
uint32_t CAN_TxGetRejectedCount(void);
uint32_t CAN_TxGetTimeoutCount(void);

extern __IO CAN_t can;

#endif
