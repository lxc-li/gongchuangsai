#ifndef __PATH_ODOMETRY_H
#define __PATH_ODOMETRY_H

#include "stm32f4xx.h"

/**
 * @file path_odometry.h
 * @brief 四轮位置反馈到 X/Y 车体里程计的转换接口。
 */

/* [调试参数] ZDT S_CPOS 每圈计数。X42S V2.0.6 实测/手册为 65536。 */
#define PATH_CPOS_COUNTS_PER_REV    65536.0f

/*
 * [调试参数] 里程计有效轮径，单位：mm。
 * 物理轮：天府之星 3 英寸麦克纳姆轮，D=76.2 mm，C=239.4 mm。
 * 本轮低速标定：里程计 989.6 mm 时卷尺实际 980 mm。
 * 修正：78.85 * 980 / 989.6 = 78.08 mm。
 * 该参数是全局里程计比例，路径模式和正方形测试都会使用。
 */
#define PATH_WHEEL_DIAMETER_MM      78.08f

/*
 * [调试参数] X/Y 里程计比例修正。
 *
 * X_SCALE 用于修正左右横移的麦轮滑移；
 * Y_SCALE 用于在轮径校准之外再做前进/后退比例修正。
 *
 * 2026-12-02 左移标定：
 *   目标 300 mm，里程计 295.1 mm，卷尺实际 291 mm。
 *   X_SCALE = 291 / 295.1 = 0.9861。
 *
 * 2027-01-02 左/右平移复标：
 *   目标 1000/2000 mm，实际 990/1980 mm，长距离比例均为 0.99。
 *   新比例 = 0.9861 * 0.99 = 0.976239，取 0.9762。
 *   100~600 mm 的差异还包含 CALIB_ARRIVE_MM=5 mm 的到达容差。
 */
#define PATH_ODOM_X_SCALE           0.9762f
#define PATH_ODOM_Y_SCALE           1.0f
/* [调试参数] 用于统一 CPOS 回读方向与底盘轮速方向的单轮符号（按 ID1..ID4）。 */
#define PATH_ODOM_WHEEL1_SIGN      -1.0f
#define PATH_ODOM_WHEEL2_SIGN       1.0f
#define PATH_ODOM_WHEEL3_SIGN       1.0f
#define PATH_ODOM_WHEEL4_SIGN      -1.0f

/*
 * 物理轮位与电机 ID（与作者开源代码一致）：
 *   ID1 = 右上 FR = 逻辑轮 1
 *   ID2 = 左上 FL = 逻辑轮 0
 *   ID3 = 左下 BL = 逻辑轮 2
 *   ID4 = 右下 BR = 逻辑轮 3
 *
 * 里程计按 ID1..ID4 顺序收位置，所以 X/Y 正运动学前要把 ID1/ID2 交换。
 */

/* [调试参数] 里程计整体方向；手推前进 X 为负时改为 -1.0。 */
extern volatile float g_cal_odom_forward_sign;

/* [调试参数] 运行时轮径，默认 111.0 mm，可用 set wheel 修改。 */
extern volatile float g_cal_wheel_d_mm;

/* [DEBUG] 四轮带符号位移和车体增量，供 odom stat 使用。 */
extern volatile float g_dbg_odom_ds_mm[4];
extern volatile float g_dbg_odom_body_dx_mm;
extern volatile float g_dbg_odom_body_dy_mm;

void PathOdometry_Reset(
    const int32_t motor_positions[4],
    float x_mm,
    float y_mm,
    float heading_deg,
    uint8_t valid
);

/**
 * @brief 根据四轮位置增量和当前航向更新里程计。
 * @param motor_positions 四个电机位置，单位：0.1 度。
 * @param valid 位置数据是否完整有效。
 * @param heading_deg 当前地图航向，单位：度。
 */
void PathOdometry_Update(
    const int32_t motor_positions[4],
    uint8_t valid,
    float heading_deg
);

/**
 * @brief 读取当前里程计位姿。任一输出指针可传 0 表示不读取该值。
 */
void PathOdometry_GetPose(float *x_mm, float *y_mm, float *heading_deg);
uint8_t PathOdometry_IsReady(void);

#endif
