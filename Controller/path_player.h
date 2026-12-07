#ifndef __PATH_PLAYER_H
#define __PATH_PLAYER_H

#include "stm32f4xx.h"

/**
 * @file path_player.h
 * @brief 路径播放器接口和需要现场调试的主要参数。
 */

/*
 * [调试参数] 底盘速度标定。
 *
 * PATH_LINEAR_RPM_PER_MM_S：
 *   底盘线速度每 1 mm/s 对应的电机 RPM。
 * PATH_OMEGA_RPM_PER_RAD_S：
 *   底盘角速度每 1 rad/s 对应的差速 RPM。
 * PATH_YAW_SIGN：
 *   IMU 航向正方向与底盘正转方向一致时取 +1.0，相反时取 -1.0。
 */
/*
 * 3 英寸麦克纳姆轮物理周长 239.4 mm，理论 0.2506。
 * 150 mm/s 以上会明显打滑，先按 0.2506 在 100 mm/s 做低速标定。
 */
#define PATH_LINEAR_RPM_PER_MM_S (0.2506f) // 线速度幅值换算系数
#define PATH_OMEGA_RPM_PER_RAD_S (40.0f)   // 角速度幅值换算系数
#define PATH_YAW_SIGN (1.0f)               //	IMU、地图、底盘旋转方向统一

/* [调试参数] 当前后或左右运动方向与定义相反时，将对应符号改为 -1.0。 */
#define PATH_BODY_X_SIGN (1.0f)
#define PATH_BODY_Y_SIGN (1.0f)

#define PATH_CHASSIS_SWAP_XY 1
#define PATH_SPEED_SCALE (1.0f)
#define PATH_USE_S_TEST 1

/* Generic speed planner: look ahead and slow down before turns. */
#define PATH_MAX_LINEAR_MM_S (120.0f)
#define PATH_MAX_ANGULAR_DEG_S (60.0f)
#define PATH_LOOKAHEAD_MS 1000U

/*
 * [调试参数] 小车初始前向与路径起点切线之间的机械安装偏差，单位：度。
 */
#define PATH_START_ORIENTATION_OFFSET_DEG (0.0f)

/* [调试参数] 航向 PID 增益，修正输出单位为电机 RPM。 */
#define PATH_YAW_KP (1.20f)
#define PATH_YAW_KI (0.02f)
#define PATH_YAW_KD (0.10f)

/* [调试参数] 航向 PID 的积分限幅和输出限幅。 */
#define PATH_YAW_I_LIMIT (35.0f)          // 积分限幅
#define PATH_YAW_CORRECTION_LIMIT (85.0f) // 输出限幅

/*
 * [调试参数] X/Y 位置 PI。
 *
 * KP/KI 将位置误差（mm）转换为修正速度（mm/s）。
 * 输出限幅作用在 X/Y 修正向量的总幅值上。
 */
#define PATH_POS_KP (1.20f)
#define PATH_POS_KI (0.08f)
#define PATH_POS_I_LIMIT_MM_S (80.0f)
#define PATH_POS_CORRECTION_LIMIT_MM_S (250.0f)

/* [KEIL WATCH] 导出到全局的实时调试变量。 */
extern volatile uint16_t g_path_index;
extern volatile float g_path_yaw_error_deg;
extern volatile float g_path_vx_cmd;
extern volatile float g_path_vy_cmd;
extern volatile float g_path_omega_cmd;
extern volatile float g_odom_x_mm;
extern volatile float g_odom_y_mm;
extern volatile float g_path_position_error_mm;
extern volatile uint8_t g_motor_feedback_ok;

/* [DEBUG] 只读镜像，供串口 stat 和 Keil Watch 使用。 */
extern volatile float g_dbg_imu_yaw_deg;
extern volatile float g_dbg_heading_current_deg;
extern volatile float g_dbg_heading_target_deg;

void PathPlayer_Init(void);
void PathPlayer_Start(void);

/**
 * @brief 执行一次固定周期控制。
 *
 * 控制顺序为：
 * 路径点 -> IMU -> 四轮反馈 -> 里程计 -> 位置 PI -> 航向 PID
 * -> 车体速度 -> 四轮分配 -> CAN -> 请求下一次反馈。
 */
void PathPlayer_Update(float dt_seconds);

void PathPlayer_Stop(void);
uint8_t PathPlayer_IsRunning(void);

#endif
