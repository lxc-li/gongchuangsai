#ifndef __MOTOR_FEEDBACK_H
#define __MOTOR_FEEDBACK_H

#include "stm32f4xx.h"

/**
 * @file motor_feedback.h
 * @brief ZDT 电机位置请求、应答解析和反馈新鲜度接口。
 */

#define MOTOR_FEEDBACK_COUNT 4U

/* [调试参数] 允许位置反馈落后的最大控制周期数。 */
#define MOTOR_FEEDBACK_MAX_AGE 5U

void MotorFeedback_Init(void);

/**
 * @brief 请求四个 ZDT 电机返回当前位置，并增加未应答计数。
 */
void MotorFeedback_RequestAll(void);

/**
 * @brief 从 CAN 接收队列解析所有 S_CPOS 应答。
 * @return 本周期成功解析的应答数量。
 */
uint8_t MotorFeedback_Process(void);

/**
 * @brief 获取最近一次四轮位置。全部地址有效时返回 1。
 */
uint8_t MotorFeedback_GetPositions(int32_t positions[MOTOR_FEEDBACK_COUNT]);

/**
 * @brief 判断四轮位置是否全部存在且未超过最大允许周期数。
 */
uint8_t MotorFeedback_IsFresh(void);

/**
 * @brief 调试用：读取有效位掩码和每个地址的未更新周期数。
 */
void MotorFeedback_GetDebug(uint8_t *valid_mask, uint8_t ages[MOTOR_FEEDBACK_COUNT]);

#endif
