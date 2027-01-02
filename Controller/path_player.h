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
#define PATH_LINEAR_RPM_PER_MM_S (0.2465f) // 线速度幅值换算系数（按 750mm/s 实测校准）
#define PATH_OMEGA_RPM_PER_RAD_S (40.0f)   // 角速度幅值换算系数
#define PATH_YAW_SIGN (1.0f)               //	IMU、地图、底盘旋转方向统一

/* [调试参数] 当前后或左右运动方向与定义相反时，将对应符号改为 -1.0。 */
#define PATH_BODY_X_SIGN (1.0f)
#define PATH_BODY_Y_SIGN (1.0f)

#define PATH_CHASSIS_SWAP_XY 1
#define PATH_SPEED_SCALE (1.0f)
#define PATH_USE_S_TEST 1

/* Generic speed planner: look ahead and slow down before turns. */
#define PATH_MAX_LINEAR_MM_S (950.0f)
#define PATH_MAX_ANGULAR_DEG_S (200.0f)
#define PATH_LOOKAHEAD_MS 1000U

/*
 * [调试参数] 小车初始前向与路径起点切线之间的机械安装偏差，单位：度。
 */
#define PATH_START_ORIENTATION_OFFSET_DEG (0.0f)

/* [调试参数] 航向 PID 增益，修正输出单位为电机 RPM。 */
#define PATH_YAW_KP (0.90f)
#define PATH_YAW_KI (0.05f)
#define PATH_YAW_KD (0.00f)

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

/* ===== 轨迹直角转向闭环（按误差刹车曲线）：识别轨迹中的原地旋转段（vx=vy=0 且 omega≠0），
 * 改为用 IMU 航向误差闭环控制，v = sqrt(2*A*|err|)，像自转测试那样又快又稳 ===== */
#define PATH_TURN_BRAKE_DEG_S2     120.0f  /* 规划制动减速度 (deg/s^2) */
#define PATH_TURN_MAX_OMEGA_RPM    130.0f  /* 转向最大差速 RPM */
#define PATH_TURN_MIN_OMEGA_RPM    8.0f    /* 转向最小差速 RPM（防低速堵转） */
#define PATH_TURN_TOLERANCE_DEG    0.8f    /* 转向到位角度容差 */
#define PATH_TURN_CONFIRM_TICKS    3U      /* 连续满足容差的周期数（60ms） */
#define PATH_TURN_TIMEOUT_MS       8000U   /* 单次转向超时保护 */
#define PATH_TURN_MOTOR_ACC        200U    /* 转向期间电机加速度档位（结束后恢复 PATH_MOTOR_ACC） */
#define PATH_TURN_OMEGA_THRESHOLD_MRAD_S 100 /* 判定旋转帧的 |omega| 阈值 (mrad/s) */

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
