#ifndef __SPIN_TEST_H
#define __SPIN_TEST_H

#include "stm32f4xx.h"

/**
 * @file spin_test.h
 * @brief 原地快速自转诊断测试（PC9 按键触发）。
 *
 * 每次按下 PC9（下降沿）触发一次自转：
 *   第 1 次 +90° -> 第 2 次 +180° -> 第 3 次 +90°……循环交替。
 * 用 IMU 航向闭环，每次自转结束通过串口打印目标角度、实际角度与误差，
 * 用于排查轨迹跑偏是否来自自转/航向环。
 */

#define SPIN_ANGLE_1_DEG      90.0f   /* 奇数次数自转角度 */
#define SPIN_ANGLE_2_DEG      180.0f  /* 偶数次数自转角度 */
#define SPIN_TOLERANCE_DEG    0.8f    /* 到位角度容差 */
#define SPIN_CONFIRM_TICKS    3U      /* 连续满足容差的周期数（60ms） */
#define SPIN_TIMEOUT_MS       8000U   /* 单次自转超时保护 */
#define SPIN_SETTLE_MS        100U    /* 急停后静置再测量角度的等待时间 */

/* 快速自转 + 按刹车距离平滑减速：速度上限 = sqrt(2 * A * 剩余角度)，
 * 远离目标时高速转，接近目标自动连续降速，既快又能稳稳停住不过冲。
 * 自转期间临时提高电机加速度档位，提高加/减速响应。 */
#define SPIN_MAX_OMEGA_RPM    130.0f  /* 自转最大差速 RPM（快速段上限） */
#define SPIN_MIN_OMEGA_RPM    8.0f    /* 最小差速 RPM（防低速堵转） */
#define SPIN_BRAKE_DEG_S2     120.0f  /* 规划制动减速度 (deg/s^2)，越大越快、越小越稳 */
#define SPIN_MOTOR_ACC        200U    /* 自转时电机加速度档位（默认 PATH_MOTOR_ACC=100） */

void SpinTest_Init(void);

/**
 * @brief PC9 触发一次自转：按计数交替 90° / 180°。
 */
void SpinTest_Trigger(void);

void SpinTest_Update(void);
void SpinTest_Abort(void);
uint8_t SpinTest_IsActive(void);

#endif
