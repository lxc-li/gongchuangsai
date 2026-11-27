#ifndef __PATH_SCHEDULER_H
#define __PATH_SCHEDULER_H

#include "stm32f4xx.h"

/**
 * @file path_scheduler.h
 * @brief 基于 TIM7 的固定 20 ms 控制节拍接口。
 */

void PathScheduler_Init(void);
void PathScheduler_Start(void);
void PathScheduler_Stop(void);

/**
 * @brief 读取并清除一个待处理节拍。
 * @return 有节拍时返回 1，否则返回 0。
 */
uint8_t PathScheduler_TakeTick(void);

#endif
