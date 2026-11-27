#ifndef __DEBUG_DRIVE_H
#define __DEBUG_DRIVE_H

#include "stm32f4xx.h"

/*
 * Build C 自动正方形位置闭环测试：
 *   PC9 -> 依次追踪四个角点 (0,L) -> (L,L) -> (L,0) -> (0,0)。
 *   每个 20 ms 周期计算目标角点 X/Y 误差，使用二维位置 PI 修正速度；
 *   到点后原地旋转 90°，全程使用 IMU 航向 PID 和 Flash 日志。
 *   运行中再按 PC9 立即中止。
 */
void DebugDrive_Start(void);
void DebugDrive_Update(void);
void DebugDrive_Abort(void);
uint8_t DebugDrive_IsActive(void);

#endif