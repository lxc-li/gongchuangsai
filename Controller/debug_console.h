#ifndef __DEBUG_CONSOLE_H
#define __DEBUG_CONSOLE_H

#include "stm32f4xx.h"

/* Build A：1 = PC9 启动后自动跑四轮点动自检。 */
#define DEBUG_AUTO_WHEEL_TEST 0

/* Build B：1 = 里程计手推自检模式，不启动路径。 */
#define DEBUG_ODOM_MODE 0

/* Build D：1 = PC9 启动编译期参数配置的自动移动校准测试。 */
#define DEBUG_CALIB_TEST 0

/* Build C：1 = PC9 自动跑 1 m 四角点位置闭环正方形，Flash 记录。 */
#define DEBUG_DRIVE_TEST 0

/* Build E：1 = PC9 触发/循环快速自转 90° / 180°（诊断跑偏）。 */
#define DEBUG_SPIN_TEST 0

/* Build F：1 = PC9 触发直线测试（前进/后退 1000mm，轨迹同款速度曲线，测量停止过冲）。 */
#define DEBUG_STRAIGHT_TEST 0

/**
 * @file debug_console.h
 * @brief UART5 115200 调试控制台：状态查看、电机使能、单轮点动。
 */

void DebugConsole_Init(void);
void DebugConsole_Poll(void);

/**
 * @brief PC9 启动后执行的自动四轮点动自检。
 *
 * 依次对 ID1~ID4 执行 +5 RPM 2 s、-5 RPM 2 s，
 * 打印每次的 CPOS 前后值和 delta，供填写轮位/符号表。
 */
void DebugConsole_AutoWheelTest(void);

/* Build B：里程计手推自检。返回 1 表示清零成功且 odom 服务已启动。 */
uint8_t DebugConsole_OdomZero(void);
void DebugConsole_OdomService(void);
void DebugConsole_OdomStat(void);

#endif
