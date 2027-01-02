#ifndef __STRAIGHT_TEST_H
#define __STRAIGHT_TEST_H

#include "stm32f4xx.h"

/**
 * @file straight_test.h
 * @brief 直线行驶与到点停止测试（PC9 按键触发）。
 *
 * 模拟轨迹直线段的速度曲线：
 *   巡航 STRAIGHT_CRUISE_MM_S，加速度 STRAIGHT_ACCEL_MM_S2，
 *   距离目标 STRAIGHT_APPROACH_DIST_MM 时按减速度 STRAIGHT_DECEL_MM_S2
 *   降到 STRAIGHT_APPROACH_SPEED_MM_S 爬行，到计划距离后停稳。
 * 第 1 次按 PC9：前进 STRAIGHT_DISTANCE_MM；
 * 第 2 次按 PC9：后退 STRAIGHT_DISTANCE_MM；循环。
 * 每次停稳后打印计划距离/实际距离/过冲量/横向偏差。
 */

#define STRAIGHT_DISTANCE_MM        1000.0f
#define STRAIGHT_CRUISE_MM_S        950.0f
#define STRAIGHT_ACCEL_MM_S2        1700.0f
#define STRAIGHT_DECEL_MM_S2        1700.0f
#define STRAIGHT_APPROACH_SPEED_MM_S 350.0f
#define STRAIGHT_APPROACH_DIST_MM   50.0f
#define STRAIGHT_STEER_KP_DEG_PER_MM  0.05f  /* 横向偏差 -> 目标航向修正角 (deg/mm) */
#define STRAIGHT_STEER_KD_DEG_PER_MMS 0.0f   /* 横向速度阻尼 */
#define STRAIGHT_STEER_LIMIT_DEG      8.0f   /* 最大修正航向角 */
#define STRAIGHT_LAT_FILTER_ALPHA     0.10f  /* 横向偏差低通滤波系数（滤掉里程计毛刺） */
#define STRAIGHT_SETTLE_MS          400U
#define STRAIGHT_TIMEOUT_MS         12000U

void StraightTest_Init(void);

/**
 * @brief PC9 触发一次直线测试：前进/后退 1000mm 交替。
 */
void StraightTest_Trigger(void);

void StraightTest_Update(void);
void StraightTest_Abort(void);
uint8_t StraightTest_IsActive(void);

#endif
