#ifndef __CALIB_DRIVE_H
#define __CALIB_DRIVE_H

#include "stm32f4xx.h"

/**
 * @file calib_drive.h
 * @brief 底盘移动精度校准测试接口。
 *
 * 支持：
 *   - 前进/后退距离测试；
 *   - 左移/右移距离测试；
 *   - 原地角度转向测试；
 *   - 中途停止和状态查询。
 *
 * 运动过程中使用 IMU 航向保持，距离由四轮 CPOS 里程计判断。
 */

/*
 * ============================================================================
 * PC9 一键校准测试参数
 * ============================================================================
 *
 * 修改下面四个宏后重新编译并无线烧录，按 PC9 即可自动运行。
 *
 * CALIB_AUTO_TEST_MODE：
 *   0 = 前进
 *   1 = 后退
 *   2 = 左移
 *   3 = 右移
 *   4 = 原地转向
 */
#define CALIB_AUTO_TEST_MODE       3U
#define CALIB_AUTO_DISTANCE_MM     380.0f
#define CALIB_AUTO_SPEED_MM_S      100.0f
#define CALIB_AUTO_TURN_DEG        90.0f

uint8_t CalibDrive_StartAuto(void);
typedef enum
{
    CALIB_DIR_FORWARD = 0,
    CALIB_DIR_BACKWARD,
    CALIB_DIR_LEFT,
    CALIB_DIR_RIGHT
} CalibDriveDirection_t;

/**
 * @brief 启动直线移动测试。
 * @param direction 移动方向。
 * @param distance_mm 目标距离，建议 100..3000 mm。
 * @param speed_mm_s 平移速度上限，建议 20..200 mm/s。
 * @return 1 启动成功，0 启动失败。
 */
uint8_t CalibDrive_StartLinear(
    CalibDriveDirection_t direction,
    float distance_mm,
    float speed_mm_s
);

/**
 * @brief 启动原地转向测试。
 * @param angle_deg 目标角度，正负均可，建议 -360..360 度。
 * @return 1 启动成功，0 启动失败。
 */
uint8_t CalibDrive_StartTurn(float angle_deg);

/**
 * @brief 每 20 ms 调用一次的校准测试状态机。
 */
void CalibDrive_Update(void);

/**
 * @brief 中止当前校准测试。
 */
void CalibDrive_Abort(void);

/**
 * @brief 当前是否有校准测试正在运行。
 */
uint8_t CalibDrive_IsActive(void);

/**
 * @brief 通过 USART1 打印当前状态或上一次测试结果。
 */
void CalibDrive_PrintStatus(void);

#endif