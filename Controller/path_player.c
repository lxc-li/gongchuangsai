#include "path_player.h"                    // 引入路径播放器公开接口和调试参数。
#if PATH_USE_S_TEST
#include "path_task_s_test.h"               // 引入上位机生成的全场测试轨迹。
#define PATH_PLAYBACK_POINT_COUNT PATH_POINT_COUNT
#else
#include "path_task_156_123_516_231.h"      // 引入当前固定路径点数组定义。
#define PATH_PLAYBACK_POINT_COUNT PATH_POINT_COUNT
#endif
#include "path_chassis.h"                   // 引入四轮速度分配和 CAN 下发接口。
#include "path_odometry.h"                  // 引入轮式里程计更新接口。
#include "motor_feedback.h"                 // 引入 ZDT 位置反馈请求和解析接口。
#include "imu.h"                            // 引入 IMU 姿态读取接口。
#include "LED.h"                            // 引入 PA8 状态灯控制接口。
#include "path_pid.h"                       // 引入 PID 和二维 PI 算法接口。
#include "can.h"                            // 引入非阻塞 CAN 发送故障状态。
#include <math.h>                           // 引入三角函数、平方根等数学函数。

/**
 * @file path_player.c
 * @brief 路径播放与底盘闭环控制主模块。
 *
 * 本文件负责按固定周期组织完整控制流程，具体的 PID/PI 数学计算、
 * 里程计更新和底盘逆运动学分别由独立模块完成。
 */

#define PATH_PI 3.14159265358979323846f                       // 定义单精度圆周率常量。
#define PATH_RAD_TO_DEG (180.0f / PATH_PI)                   // 定义弧度转角度系数。
#define PATH_DEG_TO_RAD (PATH_PI / 180.0f)                   // 定义角度转弧度系数。

/**
 * @brief 单个控制周期的中间数据。
 *
 * 将路径点、传感器、里程计、PID 输出和轮速命令集中在一个结构体中，
 * 便于观察完整控制链路，也便于在 Keil 中调试单个周期。
 */
typedef struct                                                // 定义单周期控制数据工作区。
{
    const path_point_t *point;                                // 当前控制周期使用的路径点。
    path_point_t point_storage;                               // 运行时生成的路径点存储。
    float dt_seconds;                                         // 当前控制周期，单位：秒。

    float target_heading_deg;                                 // 展开后的目标航向，单位：度。
    float current_heading_deg;                                // IMU 计算得到的当前航向，单位：度。
    float current_heading_rad;                                // 当前航向对应的弧度值。
    float yaw_error_deg;                                      // 目标航向与当前航向的误差，单位：度。
    float yaw_correction_rpm;                                 // 航向 PID 输出的差速修正量，单位：RPM。

    int32_t motor_positions[MOTOR_FEEDBACK_COUNT];            // 四个 ZDT 电机的位置反馈。
    uint8_t motor_valid;                                      // 四轮位置是否全部收到过有效数据。
    uint8_t motor_fresh;                                      // 四轮位置是否仍在允许的新鲜度范围内。

    float odom_x_mm;                                          // 里程计 X 坐标，单位：mm。
    float odom_y_mm;                                          // 里程计 Y 坐标，单位：mm。
    float position_error_x_mm;                                // 路径点与里程计的 X 误差，单位：mm。
    float position_error_y_mm;                                // 路径点与里程计的 Y 误差，单位：mm。
    float position_correction_world_x_mm_s;                   // 地图坐标系 X 修正速度，单位：mm/s。
    float position_correction_world_y_mm_s;                   // 地图坐标系 Y 修正速度，单位：mm/s。
    float position_correction_body_x_mm_s;                    // 车体坐标系 X 修正速度，单位：mm/s。
    float position_correction_body_y_mm_s;                    // 车体坐标系 Y 修正速度，单位：mm/s。

    float body_vx_mm_s;                                       // 车体坐标系 X 方向速度，单位：mm/s。
    float body_vy_mm_s;                                       // 车体坐标系 Y 方向速度，单位：mm/s。
    float vx_rpm;                                             // 底盘 X 速度对应的 RPM 指令。
    float vy_rpm;                                             // 底盘 Y 速度对应的 RPM 指令。
    float omega_rpm;                                          // 底盘角速度对应的差速 RPM 指令。
    int32_t wheel_rpm[PATH_WHEEL_COUNT];                      // 最终发送给四个逻辑轮的速度。
    float speed_scale;                                        // 当前周期的动态速度比例。
} PathPlayerCycle_t;                                          // 单周期控制数据工作区类型名。

static uint8_t s_running = 0U;                                // 路径播放器运行标志。
static float s_path_point_phase = 0.0f;                       // 路径点推进的分数累积。
static float s_effective_speed_scale = 1.0f;                  // 当前周期的有效速度比例。
static float s_imu_start_deg = 0.0f;                          // 启动瞬间的 IMU 原始航向基准。
static float s_initial_map_heading_deg = 0.0f;                // 启动瞬间对应的地图目标航向。
static float s_path_heading_unwrapped_deg = 0.0f;             // 连续展开后的路径目标航向。
static float s_last_path_heading_raw_deg = 0.0f;              // 上一路径点的原始目标航向。
static float s_imu_acc[3];                                    // IMU 三轴加速度缓存。
static float s_imu_gyro[3];                                   // IMU 三轴角速度缓存。
static float s_imu_angle[3];                                  // IMU 三轴角度缓存。

/* PID 状态与路径播放状态分开保存，便于独立复位和调参。 */
static PathPid_t s_yaw_pid;                                   // 航向 PID 控制器运行状态。
static PathPiVector_t s_position_pi;                          // X/Y 位置 PI 控制器运行状态。

/* 轨迹原地转向闭环状态（按误差刹车曲线）。 */
static uint8_t s_turn_active = 0U;                            // 1 = 正在进行转向闭环。
static uint16_t s_turn_end_index = 0U;                        // 旋转块最后一个路径点索引。
static float s_turn_target_deg = 0.0f;                        // 展开后的转向目标航向 (deg)。
static float s_turn_target_raw_deg = 0.0f;                    // 转向目标原始路径航向 (deg)。
static uint32_t s_turn_tick_ms = 0U;                          // 转向已持续毫秒数。
static uint8_t s_turn_confirm_cnt = 0U;                       // 连续满足到位容差的周期数。
static uint8_t s_turn_acc_boosted = 0U;                       // 电机加速度档位是否已临时提升。

/* [KEIL WATCH] 以下变量导出到全局，便于在 Keil 中实时观察。 */
volatile uint16_t g_path_index = 0U;                          // 当前执行的路径点索引。
volatile float g_path_yaw_error_deg = 0.0f;                   // 当前航向误差，供 Keil 观察。
volatile float g_path_vx_cmd = 0.0f;                          // 当前 X 速度指令，供 Keil 观察。
volatile float g_path_vy_cmd = 0.0f;                          // 当前 Y 速度指令，供 Keil 观察。
volatile float g_path_omega_cmd = 0.0f;                       // 当前角速度指令，供 Keil 观察。
volatile float g_odom_x_mm = 0.0f;                            // 当前里程计 X 坐标，供 Keil 观察。
volatile float g_odom_y_mm = 0.0f;                            // 当前里程计 Y 坐标，供 Keil 观察。
volatile float g_path_position_error_mm = 0.0f;               // 当前位置误差幅值，供 Keil 观察。
volatile uint8_t g_motor_feedback_ok = 0U;                    // 四轮位置闭环是否正在工作的标志。
volatile float g_dbg_imu_yaw_deg = 0.0f;                      // IMU 原始 Yaw，单位：度。
volatile float g_dbg_heading_current_deg = 0.0f;              // 当前地图航向，单位：度。
volatile float g_dbg_heading_target_deg = 0.0f;               // 展开后的目标航向，单位：度。

/**
 * @brief 将角度归一化到 [-180, 180] 度。
 *
 * 路径航向从 179 度跨越到 -179 度时，应按 2 度转向处理，
 * 而不是按 358 度反向旋转处理。
 */
static float PathPlayer_Wrap180(float angle)                  // 将角度归一化到 [-180, 180] 度。
{
    while (angle > 180.0f)                                    // 处理大于 180 度的角度。
    {
        angle -= 360.0f;                                      // 大于 180 度时减去一整圈。
    }
    while (angle < -180.0f)                                   // 处理小于 -180 度的角度。
    {
        angle += 360.0f;                                      // 小于 -180 度时加上一整圈。
    }
    return angle;                                             // 返回归一化后的角度。
}

static float PathPlayer_ChassisHeadingForOdometry(float heading_deg)
{
#if PATH_CHASSIS_SWAP_XY
    return PathPlayer_Wrap180(heading_deg - 90.0f);
#else
    return heading_deg;
#endif
}

/**
 * @brief 将地图坐标系向量转换到当前底盘坐标系。
 *
 * 路径前馈速度和位置修正量都定义在地图坐标系中，因此需要按当前
 * IMU 航向统一旋转到底盘坐标系。
 */
static void PathPlayer_WorldToBody(                           // 将地图坐标向量转换为车体坐标向量。
    float world_x,                                            // 地图坐标系 X 分量。
    float world_y,                                            // 地图坐标系 Y 分量。
    float heading_rad,                                        // 当前航向，单位：弧度。
    float *body_x,                                            // 车体坐标系 X 分量输出地址。
    float *body_y                                             // 车体坐标系 Y 分量输出地址。
)                                                             // 结束 WorldToBody 参数列表。
{
    float cos_heading = cosf(heading_rad);                     // 预先计算航向余弦值。
    float sin_heading = sinf(heading_rad);                     // 预先计算航向正弦值。

    *body_x = cos_heading * world_x + sin_heading * world_y;  // 计算车体 X 分量。正交分解，前馈速度
    *body_y = -sin_heading * world_x + cos_heading * world_y; // 计算车体 Y 分量。
}

static void PathPlayer_ResetControllers(void)                 // 复位所有闭环控制器状态。
{
    /* 一次复位航向 PID 积分和位置 PI 积分。 */
    PathPid_Reset(&s_yaw_pid);                                // 清空航向 PID 的运行状态。
    PathPiVector_Reset(&s_position_pi);                       // 清空位置 PI 的 X/Y 积分。
}

static void PathPlayer_LoadPoint(uint16_t index, path_point_t *point)
{
#if PATH_USE_S_TEST
    *point = g_path_task_s_test[index];
#else
    *point = g_path_task_156_123_516_231[index];
#endif
}

static void PathPlayer_ComputeSpeedScale(PathPlayerCycle_t *cycle)
{
    uint16_t lookahead_points;
    uint16_t last_index;
    uint16_t index;
    path_point_t lookahead_point;
    float current_linear_mm_s;
    float max_linear_mm_s;
    float max_angular_deg_s;
    float angular_deg_s;
    float scale;

    lookahead_points = (uint16_t)(PATH_LOOKAHEAD_MS / 20U);
    last_index = (g_path_index + lookahead_points < PATH_PLAYBACK_POINT_COUNT)
        ? (uint16_t)(g_path_index + lookahead_points)
        : (uint16_t)(PATH_PLAYBACK_POINT_COUNT - 1U);

    current_linear_mm_s = sqrtf(
        (float)cycle->point->vx_mm_s * (float)cycle->point->vx_mm_s
        + (float)cycle->point->vy_mm_s * (float)cycle->point->vy_mm_s);
    max_linear_mm_s = current_linear_mm_s;
    max_angular_deg_s = fabsf(
        (float)cycle->point->omega_mrad_s * 0.001f * PATH_RAD_TO_DEG);

    for (index = g_path_index; index <= last_index; index++)
    {
        PathPlayer_LoadPoint(index, &lookahead_point);
        current_linear_mm_s = sqrtf(
            (float)lookahead_point.vx_mm_s * (float)lookahead_point.vx_mm_s
            + (float)lookahead_point.vy_mm_s * (float)lookahead_point.vy_mm_s);
        if (current_linear_mm_s > max_linear_mm_s)
        {
            max_linear_mm_s = current_linear_mm_s;
        }
        angular_deg_s = fabsf(
            (float)lookahead_point.omega_mrad_s * 0.001f * PATH_RAD_TO_DEG);
        if (angular_deg_s > max_angular_deg_s)
        {
            max_angular_deg_s = angular_deg_s;
        }
        if (index == PATH_PLAYBACK_POINT_COUNT - 1U)
        {
            break;
        }
    }

    scale = PATH_SPEED_SCALE;
    if ((max_linear_mm_s > 0.0f)
        && ((PATH_MAX_LINEAR_MM_S / max_linear_mm_s) < scale))
    {
        scale = PATH_MAX_LINEAR_MM_S / max_linear_mm_s;
    }
    if ((max_angular_deg_s > 0.0f)
        && ((PATH_MAX_ANGULAR_DEG_S / max_angular_deg_s) < scale))
    {
        scale = PATH_MAX_ANGULAR_DEG_S / max_angular_deg_s;
    }
    if (scale < 0.0f)
    {
        scale = 0.0f;
    }

    cycle->speed_scale = scale;
    s_effective_speed_scale = scale;
}

/**
 * @brief 读取当前路径点并展开目标航向。
 */
static void PathPlayer_ReadPathPoint(PathPlayerCycle_t *cycle) // 读取当前路径点并展开目标航向。
{
    float raw_heading_deg;                                    // 当前路径点的原始目标航向。
    float heading_delta_deg;                                  // 相邻路径点之间的最短航向差。

    PathPlayer_LoadPoint(g_path_index, &cycle->point_storage);
    cycle->point = &cycle->point_storage;
    PathPlayer_ComputeSpeedScale(cycle);

    raw_heading_deg = ((float)cycle->point->theta_mrad)       // 将路径点航向从 mrad 转为浮点值。
                    * 0.001f                                  // 将 mrad 换算为 rad。
                    * PATH_RAD_TO_DEG;                        // 将 rad 换算为角度。
    heading_delta_deg = PathPlayer_Wrap180(                   // 计算相邻航向的最短角度差。
        raw_heading_deg - s_last_path_heading_raw_deg         // 原始航向减去上一次原始航向。
    );
    s_path_heading_unwrapped_deg += heading_delta_deg;        // 累加角度差得到连续目标航向。
    s_last_path_heading_raw_deg = raw_heading_deg;            // 上一次航向角。
    cycle->target_heading_deg = s_path_heading_unwrapped_deg; // 输出展开后的目标航向。
}

/**
 * @brief 读取 IMU 航向并计算当前航向误差。
 */
static void PathPlayer_ReadImuHeading(PathPlayerCycle_t *cycle) // 读取 IMU 并计算航向误差。
{
    imu_scan(s_imu_acc, s_imu_gyro, s_imu_angle);             // 读取 IMU 加速度、角速度和角度。
    g_dbg_imu_yaw_deg = s_imu_angle[2];                       // 发布 IMU 原始 Yaw。

    cycle->current_heading_deg =                              // 由 IMU 相对变化得到当前地图航向。
        s_initial_map_heading_deg                            // 加入启动时的地图航向基准。
        + PATH_YAW_SIGN * (s_imu_angle[2] - s_imu_start_deg); // 叠加按符号修正后的 IMU 航向变化。当前航向角 - 启动时的 IMU 航向基准
    cycle->current_heading_rad =                              // 将当前航向换算为弧度。
        cycle->current_heading_deg * PATH_DEG_TO_RAD;         // 角度乘以角度转弧度系数。
    cycle->yaw_error_deg = PathPlayer_Wrap180(                // 计算目标航向与当前航向误差。
        cycle->target_heading_deg - cycle->current_heading_deg // 目标航向减当前航向。
    );

    g_dbg_heading_current_deg = cycle->current_heading_deg;   // 发布当前地图航向。
    g_dbg_heading_target_deg = cycle->target_heading_deg;     // 发布展开后的目标航向。
}

/**
 * @brief 解析四个 ZDT 电机返回的位置反馈。
 */
static void PathPlayer_ParseMotorFeedback(PathPlayerCycle_t *cycle) // 解析四轮位置反馈。
{
    /* 这里收到的应答对应上一控制周期发出的位置请求。 */
    MotorFeedback_Process();                                  // 解析 CAN 队列中的位置应答。
    cycle->motor_valid =                                      // 读取四轮位置是否全部有效。
        MotorFeedback_GetPositions(cycle->motor_positions);   // 同时复制最近一次四轮位置。motor_positions：四个电机的当前位置
    cycle->motor_fresh = MotorFeedback_IsFresh();             // 判断四轮反馈是否仍然新鲜。
}

/**
 * @brief 使用四轮位置增量更新 X/Y 里程计。
 */
static void PathPlayer_UpdateOdometry(PathPlayerCycle_t *cycle) // 更新 X/Y 轮式里程计。
{
    float odometry_heading_deg;

    if (!cycle->motor_valid)                                  // 没有完整四轮位置时不更新里程计。
    {
        return;                                               // 直接返回，保留上一次有效里程计。
    }

    odometry_heading_deg = PathPlayer_ChassisHeadingForOdometry(
        cycle->current_heading_deg
    );

    PathOdometry_Update(                                      // 使用四轮位置增量更新里程计。
        cycle->motor_positions,                               // 传入四个电机的当前位置。
        cycle->motor_valid,                                   // 传入位置有效标志。
        odometry_heading_deg                                  // 传入换轴后的里程计航向。
    );
    PathOdometry_GetPose(                                     // 读取更新后的里程计位姿。
        &cycle->odom_x_mm,                                    // 输出里程计 X 坐标。当前x位置存于odom_x_mm
        &cycle->odom_y_mm,                                    // 输出里程计 Y 坐标。
        0                                                     // 本周期不需要读取航向。
    );

    /* [KEIL WATCH] 仅在四轮位置反馈完整时更新全局里程计坐标。 */
    g_odom_x_mm = cycle->odom_x_mm;                           // 更新全局 X 调试变量。
    g_odom_y_mm = cycle->odom_y_mm;                           // 更新全局 Y 调试变量。
}

/**
 * @brief 计算地图坐标系下的 X/Y 位置 PI 修正速度。
 *
 * 位置反馈不完整或过期时只关闭位置修正，路径前馈速度仍保持原逻辑。
 */
static void PathPlayer_UpdatePositionPi(PathPlayerCycle_t *cycle) // 计算 X/Y 位置 PI 修正量。
{
    if (cycle->motor_valid                                     // 四轮位置数据全部有效。
        && cycle->motor_fresh                                 // 位置反馈未超过最大允许周期。
        && PathOdometry_IsReady())                            // 里程计已经完成初始化。
    {
        PathOdometry_GetPose(                                 // 获取当前位置用于位置闭环。
            &cycle->odom_x_mm,                                // 输出当前里程计 X 坐标。实际 X
            &cycle->odom_y_mm,                                // 输出当前里程计 Y 坐标。实际 y
            0                                                 // 不需要读取航向。
        );

        cycle->position_error_x_mm =                          // 计算路径点与当前位置的 X 误差。
            (float)cycle->point->x_mm - cycle->odom_x_mm;     // 目标 X 减实际 X。
        cycle->position_error_y_mm =                          // 计算路径点与当前位置的 Y 误差。
            (float)cycle->point->y_mm - cycle->odom_y_mm;     // 目标 Y 减实际 Y。

        g_path_position_error_mm = sqrtf(                     // 计算位置误差向量的幅值。
            cycle->position_error_x_mm * cycle->position_error_x_mm // X 误差平方。
            + cycle->position_error_y_mm * cycle->position_error_y_mm // Y 误差平方。
        );

        PathPiVector_Update(                                  // 调用二维 PI 算法计算 X/Y 修正速度。
            &s_position_pi,                                   // 传入位置 PI 状态。
            cycle->position_error_x_mm,                       // 传入 X 方向位置误差。
            cycle->position_error_y_mm,                       // 传入 Y 方向位置误差。
            cycle->dt_seconds,                                // 传入控制周期。
            &cycle->position_correction_world_x_mm_s,         // 输出地图 X 修正速度。
            &cycle->position_correction_world_y_mm_s          // 输出地图 Y 修正速度。
        );
        g_motor_feedback_ok = 1U;                             // 标记位置闭环当前有效。
    }
    else                                                       // 反馈不完整或过期时关闭位置修正。
    {
        PathPiVector_Reset(&s_position_pi);                   // 清除位置 PI 积分状态。
        cycle->position_error_x_mm = 0.0f;                    // 清空 X 位置误差。
        cycle->position_error_y_mm = 0.0f;                    // 清空 Y 位置误差。
        cycle->position_correction_world_x_mm_s = 0.0f;       // 关闭地图 X 修正速度。
        cycle->position_correction_world_y_mm_s = 0.0f;       // 关闭地图 Y 修正速度。
        g_path_position_error_mm = 0.0f;                      // 清空全局位置误差调试值。
        g_motor_feedback_ok = 0U;                             // 标记位置闭环当前无效。
    }
}

/**
 * @brief 调用 PID 算法计算航向修正角速度。
 */
static void PathPlayer_UpdateHeadingPid(PathPlayerCycle_t *cycle) // 计算航向 PID 修正量。
{
    cycle->yaw_correction_rpm = PathPid_Update(                // 调用 PID 计算航向修正量。
        &s_yaw_pid,                                            // 传入航向 PID 数据。
        cycle->yaw_error_deg,                                  // 传入航向误差，单位：度。
        cycle->dt_seconds                                      // 传入控制周期，单位：秒。
    );
}

/**
 * @brief 将路径前馈速度从地图坐标系转换到底盘坐标系。
 */
static void PathPlayer_ConvertWorldVelocityToBody(PathPlayerCycle_t *cycle) // 转换路径前馈速度到车体坐标。
{
    PathPlayer_WorldToBody(                                   // 将路径前馈速度旋转到车体坐标系。
        (float)cycle->point->vx_mm_s,                         // 输入地图 X 方向速度。
        (float)cycle->point->vy_mm_s,                         // 输入地图 Y 方向速度。
        cycle->current_heading_rad,                           // 输入当前航向弧度。
        &cycle->body_vx_mm_s,                                 // 输出车体 X 速度。
        &cycle->body_vy_mm_s                                  // 输出车体 Y 速度。
    );
}

/**
 * @brief 将位置 PI 修正量叠加到车体前馈速度。
 */
static void PathPlayer_AddPositionCorrection(PathPlayerCycle_t *cycle) // 将位置修正叠加到车体速度。
{
    PathPlayer_WorldToBody(                                   // 将位置修正向量旋转到车体坐标系。
        cycle->position_correction_world_x_mm_s,              // 输入地图 X 修正速度。
        cycle->position_correction_world_y_mm_s,              // 输入地图 Y 修正速度。
        cycle->current_heading_rad,                           // 输入当前航向弧度。
        &cycle->position_correction_body_x_mm_s,              // 输出车体 X 修正速度。
        &cycle->position_correction_body_y_mm_s               // 输出车体 Y 修正速度。
    );

    cycle->body_vx_mm_s += cycle->position_correction_body_x_mm_s; // 将 X 修正量叠加到前馈速度。
    cycle->body_vy_mm_s += cycle->position_correction_body_y_mm_s; // 将 Y 修正量叠加到前馈速度。
}

/**
 * @brief 将车体线速度和角速度换算为底盘模块使用的 RPM 指令。
 */
static void PathPlayer_ConvertBodyVelocityToChassisRpm(       // 将车体速度换算为底盘 RPM。
    PathPlayerCycle_t *cycle                                  // 当前控制周期数据。
)                                                             // 结束 RPM 换算函数参数列表。
{
#if PATH_CHASSIS_SWAP_XY
    cycle->vx_rpm =
        -cycle->body_vy_mm_s
        * PATH_LINEAR_RPM_PER_MM_S
        * cycle->speed_scale
        * PATH_BODY_Y_SIGN;
    cycle->vy_rpm =
        cycle->body_vx_mm_s
        * PATH_LINEAR_RPM_PER_MM_S
        * cycle->speed_scale
        * PATH_BODY_X_SIGN;
#else
    cycle->vx_rpm =                                           // 计算底盘 X 方向 RPM。
        cycle->body_vx_mm_s                                   // 使用车体 X 线速度。
        * PATH_LINEAR_RPM_PER_MM_S                            // 使用线速度到 RPM 的标定系数。
        * cycle->speed_scale
        * PATH_BODY_X_SIGN;                                   // 应用 X 方向符号修正。
    cycle->vy_rpm =                                           // 计算底盘 Y 方向 RPM。
        cycle->body_vy_mm_s                                   // 使用车体 Y 线速度。
        * PATH_LINEAR_RPM_PER_MM_S                            // 使用线速度到 RPM 的标定系数。
        * cycle->speed_scale
        * PATH_BODY_Y_SIGN;                                   // 应用 Y 方向符号修正。
#endif

    cycle->omega_rpm =                                        // 先计算路径角速度前馈。
        ((float)cycle->point->omega_mrad_s)                   // 读取路径点角速度。
        * 0.001f                                              // 将 mrad/s 换算为 rad/s。
        * PATH_OMEGA_RPM_PER_RAD_S                            // 将角速度换算为差速 RPM。
        * cycle->speed_scale
        * PATH_YAW_SIGN;                                      // 应用航向符号修正。
    cycle->omega_rpm += PATH_YAW_SIGN
        * cycle->yaw_correction_rpm * cycle->speed_scale;     // 叠加航向 PID 修正量。
}

/* 第 8 步：将车体速度分配到四个逻辑轮速。 */
static void PathPlayer_CalculateWheelSpeeds(PathPlayerCycle_t *cycle) // 计算四个逻辑轮速。
{
    Chassis_CalculateWheelRpm(                                // 调用底盘逆运动学计算四轮速度。
        cycle->vx_rpm,                                        // 输入车体 X RPM。
        cycle->vy_rpm,                                        // 输入车体 Y RPM。
        cycle->omega_rpm,                                     // 输入车体角速度 RPM。
        cycle->wheel_rpm                                      // 输出四个逻辑轮速。
    );
}

static void PathPlayer_PublishDebugValues(const PathPlayerCycle_t *cycle) // 发布 Keil 调试变量。
{
    /* 在 CAN 下发前更新调试变量，保证观测量与本周期的控制量一致。 */
    g_path_vx_cmd = cycle->vx_rpm;                            // 发布 X 速度调试值。
    g_path_vy_cmd = cycle->vy_rpm;                            // 发布 Y 速度调试值。
    g_path_omega_cmd = cycle->omega_rpm;                      // 发布角速度调试值。
    g_path_yaw_error_deg = cycle->yaw_error_deg;              // 发布航向误差调试值。
}

/* 第 9 步：通过 CAN 将四个轮速命令发送给 ZDT 电机。 */
static void PathPlayer_SendChassisCommand(const PathPlayerCycle_t *cycle) // 下发四个轮速命令。
{
    Chassis_ApplyWheelRpm(cycle->wheel_rpm);                  // 通过 CAN 下发四个轮速命令。
}

/* 第 10 步：请求下一次控制周期需要的位置反馈。 */
static void PathPlayer_RequestNextMotorFeedback(void)         // 请求下一周期四轮位置反馈。
{
    MotorFeedback_RequestAll();                               // 请求下一周期的四轮位置反馈。
}

static void PathPlayer_ExecuteAction(const path_point_t *point) // 处理路径点动作提示。事件处理
{
    if (point->action != PATH_ACTION_NONE)                    // 判断当前路径点是否带机械臂动作。
    {
        /* 当前版本只控制底盘，机械臂动作仅通过状态灯提示。 */
        LED_Toggle2();                                        // 翻转 PA8 状态灯作为动作提示。
    }
}

/**
 * @brief 前进到下一个路径点，到终点后停车。
 */
static void PathPlayer_AdvancePoint(void)                     // 前进到下一个路径点。
{
    s_path_point_phase += s_effective_speed_scale;
    while (s_path_point_phase >= 1.0f)
    {
        s_path_point_phase -= 1.0f;
        g_path_index++;
    }
    if (g_path_index >= PATH_PLAYBACK_POINT_COUNT)            // 判断是否已经到达路径末尾。
    {
        PathPlayer_Stop();                                    // 到达末尾后停止底盘。
    }
}

static float PathPlayer_PointThetaDeg(const path_point_t *point)
{
    return ((float)point->theta_mrad) * 0.001f * PATH_RAD_TO_DEG;
}

static uint8_t PathPlayer_IsRotationPoint(const path_point_t *point)
{
    return ((point->vx_mm_s == 0) && (point->vy_mm_s == 0)
        && (fabsf((float)point->omega_mrad_s) > (float)PATH_TURN_OMEGA_THRESHOLD_MRAD_S)) ? 1U : 0U;
}

static void PathPlayer_ResetTurnState(void)
{
    if (s_turn_acc_boosted)
    {
        Chassis_SetAcceleration(PATH_MOTOR_ACC);
        s_turn_acc_boosted = 0U;
    }
    s_turn_active = 0U;
    s_turn_confirm_cnt = 0U;
    s_turn_tick_ms = 0U;
}

/* 发现旋转帧块的第一个点时调用：扫描整个旋转块并得到最终目标航向。 */
static void PathPlayer_BeginTurn(PathPlayerCycle_t *cycle)
{
    path_point_t pt;
    float prev_theta;
    float cur_theta;
    float delta_deg = 0.0f;

    PathPlayer_LoadPoint(g_path_index, &pt);
    prev_theta = PathPlayer_PointThetaDeg(&pt);
    s_turn_end_index = g_path_index;

    while ((uint16_t)(s_turn_end_index + 1U) < (uint16_t)PATH_PLAYBACK_POINT_COUNT)
    {
        PathPlayer_LoadPoint((uint16_t)(s_turn_end_index + 1U), &pt);
        if (!PathPlayer_IsRotationPoint(&pt))
        {
            break;
        }
        s_turn_end_index++;
        cur_theta = PathPlayer_PointThetaDeg(&pt);
        delta_deg += PathPlayer_Wrap180(cur_theta - prev_theta);
        prev_theta = cur_theta;
    }

    PathPlayer_LoadPoint(s_turn_end_index, &pt);
    s_turn_target_raw_deg = PathPlayer_PointThetaDeg(&pt);
    s_turn_target_deg = s_path_heading_unwrapped_deg + delta_deg;
    s_turn_tick_ms = 0U;
    s_turn_confirm_cnt = 0U;
    s_turn_active = 1U;
    if (!s_turn_acc_boosted)
    {
        Chassis_SetAcceleration(PATH_TURN_MOTOR_ACC);
        s_turn_acc_boosted = 1U;
    }
    cycle->target_heading_deg = s_turn_target_deg;
}

/* 转向到位：恢复加速度档位，并把路径索引跳到旋转块之后继续播放。 */
static void PathPlayer_FinishTurn(void)
{
    if (s_turn_acc_boosted)
    {
        Chassis_SetAcceleration(PATH_MOTOR_ACC);
        s_turn_acc_boosted = 0U;
    }
    s_turn_active = 0U;
    s_turn_confirm_cnt = 0U;
    s_turn_tick_ms = 0U;
    s_path_point_phase = 0.0f;
    s_last_path_heading_raw_deg = s_turn_target_raw_deg;
    s_path_heading_unwrapped_deg = s_turn_target_deg;
    PathPid_Reset(&s_yaw_pid);
    Chassis_SetBodyVelocity(0.0f, 0.0f, 0.0f);
    if ((uint16_t)(s_turn_end_index + 1U) < (uint16_t)PATH_PLAYBACK_POINT_COUNT)
    {
        g_path_index = (uint16_t)(s_turn_end_index + 1U);
    }
    else
    {
        g_path_index = (uint16_t)PATH_PLAYBACK_POINT_COUNT;
    }
}

/* 转向闭环周期：按航向误差刹车曲线 v = sqrt(2*A*|err|) 输出原地角速度。 */
static void PathPlayer_RunTurn(PathPlayerCycle_t *cycle)
{
    float turn_err = cycle->yaw_error_deg;
    float abs_err = fabsf(turn_err);
    float omega_rpm = 0.0f;
    uint8_t finished = 0U;

    PathPlayer_ParseMotorFeedback(cycle);
    PathPlayer_UpdateOdometry(cycle);

    s_turn_tick_ms += 20U;

    if (abs_err <= PATH_TURN_TOLERANCE_DEG)
    {
        s_turn_confirm_cnt++;
        if (s_turn_confirm_cnt >= PATH_TURN_CONFIRM_TICKS)
        {
            finished = 1U;
        }
    }
    else
    {
        s_turn_confirm_cnt = 0U;
        if (s_turn_tick_ms >= PATH_TURN_TIMEOUT_MS)
        {
            finished = 1U;
        }
        else
        {
            omega_rpm = sqrtf(2.0f * PATH_TURN_BRAKE_DEG_S2 * abs_err)
                / (PATH_RAD_TO_DEG / PATH_OMEGA_RPM_PER_RAD_S);
            if (omega_rpm > PATH_TURN_MAX_OMEGA_RPM)
            {
                omega_rpm = PATH_TURN_MAX_OMEGA_RPM;
            }
            if (omega_rpm < PATH_TURN_MIN_OMEGA_RPM)
            {
                omega_rpm = PATH_TURN_MIN_OMEGA_RPM;
            }
            if (turn_err < 0.0f)
            {
                omega_rpm = -omega_rpm;
            }
            omega_rpm *= PATH_YAW_SIGN;
        }
    }

    if (finished)
    {
        PathPlayer_FinishTurn();
        return;
    }

    Chassis_SetBodyVelocity(0.0f, 0.0f, omega_rpm);
    g_path_vx_cmd = 0.0f;
    g_path_vy_cmd = 0.0f;
    g_path_omega_cmd = omega_rpm;
    g_path_yaw_error_deg = turn_err;
    PathPlayer_RequestNextMotorFeedback();
}

void PathPlayer_Init(void)                                    // 初始化控制器、反馈和底盘状态。
{
    /* 初始化航向 PID：输入为角度误差，输出为差速修正 RPM。 */
    PathPid_Init(                                             // 初始化航向 PID 参数和状态。
        &s_yaw_pid,                                           // 传入航向 PID 状态对象。
        PATH_YAW_KP,                                          // 设置比例增益。
        PATH_YAW_KI,                                          // 设置积分增益。
        PATH_YAW_KD,                                          // 设置微分增益。
        PATH_YAW_I_LIMIT,                                     // 设置积分限幅。
        PATH_YAW_CORRECTION_LIMIT                             // 设置输出限幅。
    );
    PathPiVector_Init(                                        // 初始化 X/Y 位置 PI 参数和状态。
        &s_position_pi,                                       // 传入位置 PI 状态对象。
        PATH_POS_KP,                                          // 设置比例增益。
        PATH_POS_KI,                                          // 设置积分增益。
        PATH_POS_I_LIMIT_MM_S,                                // 设置积分限幅。
        PATH_POS_CORRECTION_LIMIT_MM_S                        // 设置向量输出限幅。
    );

    s_running = 0U;                                           // 初始化时禁止路径播放。
    PathPlayer_ResetTurnState();
    s_path_point_phase = 0.0f;
    s_effective_speed_scale = PATH_SPEED_SCALE;
    g_path_index = 0U;                                        // 路径索引从第一个点开始。
    g_odom_x_mm = 0.0f;                                       // 清零调试用里程计 X 坐标。
    g_odom_y_mm = 0.0f;                                       // 清零调试用里程计 Y 坐标。
    g_path_position_error_mm = 0.0f;                          // 清零位置误差调试值。
    g_motor_feedback_ok = 0U;                                 // 清除位置闭环有效标志。

    /* 清空 CAN 接收队列并初始化四轮位置反馈。 */
    MotorFeedback_Init();                                     // 初始化四轮位置反馈模块。
    Chassis_Stop();                                           // 初始化后立即发送零速度。
}

/**
 * @brief 初始化路径起点、IMU 基准航向和里程计基准位置。
 */
void PathPlayer_Start(void)                                   // 初始化路径起点和控制器基准状态。
{
    path_point_t start_point;                                 // 当前路径播放源的起点。
    float start_heading;                                      // 路径起点目标航向，单位：度。
    float initial_odom_x;                                     // 初始化后的里程计 X 坐标。
    float initial_odom_y;                                     // 初始化后的里程计 Y 坐标。
    int32_t motor_positions[MOTOR_FEEDBACK_COUNT];            // 启动时的四个电机位置。
    uint8_t motor_valid;                                      // 启动时四轮位置是否全部有效。

    Chassis_Stop();                                           // 启动前确保底盘保持零速度。
    imu_scan(s_imu_acc, s_imu_gyro, s_imu_angle);             // 读取启动时的 IMU 姿态。
    g_dbg_imu_yaw_deg = s_imu_angle[2];                       // 发布启动时的 IMU Yaw。

    PathPlayer_LoadPoint(0U, &start_point);
    start_heading =                                           // 计算路径起点的目标航向。
        ((float)start_point.theta_mrad)                       // 读取第一个路径点航向。
        * 0.001f                                              // 将 mrad 换算为 rad。
        * PATH_RAD_TO_DEG;                                    // 将 rad 换算为角度。

    s_imu_start_deg = s_imu_angle[2];                         // 保存启动时的 IMU 航向基准。
    s_initial_map_heading_deg =                               // 保存启动时的地图航向基准。
        start_heading + PATH_START_ORIENTATION_OFFSET_DEG;    // 叠加起点机械安装偏差。
    s_path_heading_unwrapped_deg = start_heading;             // 初始化展开后的目标航向。
    s_last_path_heading_raw_deg = start_heading;              // 初始化上一路径点原始航向。
    g_dbg_heading_current_deg = s_initial_map_heading_deg;    // 发布启动时的地图航向。
    g_dbg_heading_target_deg = start_heading;                 // 发布启动时的目标航向。

    PathPlayer_ResetControllers();                            // 清空 PID/PI 的历史状态。
    PathPlayer_ResetTurnState();                              // 复位转向闭环状态与加速度档位。

    g_path_index = 0U;                                        // 从第一个路径点重新开始播放。
    s_path_point_phase = 0.0f;
    s_effective_speed_scale = PATH_SPEED_SCALE;
    g_path_yaw_error_deg = 0.0f;                              // 清零航向误差调试值。
    g_path_vx_cmd = 0.0f;                                     // 清零 X 速度调试值。
    g_path_vy_cmd = 0.0f;                                     // 清零 Y 速度调试值。
    g_path_omega_cmd = 0.0f;                                  // 清零角速度调试值。

    motor_valid = MotorFeedback_GetPositions(motor_positions); // 读取并复制当前四轮位置。
    PathOdometry_Reset(                                       // 以路径起点初始化里程计。
        motor_positions,                                      // 输入启动时四个电机位置。
        (float)start_point.x_mm,                              // 输入路径起点 X 坐标。
        (float)start_point.y_mm,                              // 输入路径起点 Y 坐标。
        PathPlayer_ChassisHeadingForOdometry(start_heading),  // 输入换轴后的里程计起点航向。
        motor_valid                                           // 输入位置数据有效标志。
    );
    PathOdometry_GetPose(                                     // 读取初始化后的里程计位姿。
        &initial_odom_x,                                      // 输出初始 X 坐标。
        &initial_odom_y,                                      // 输出初始 Y 坐标。
        0                                                     // 不需要读取航向。
    );
    g_odom_x_mm = initial_odom_x;                             // 发布初始 X 坐标供调试。
    g_odom_y_mm = initial_odom_y;                             // 发布初始 Y 坐标供调试。
    s_running = 1U;                                           // 允许路径播放器开始运行。
}

/**
 * @brief 执行一个固定周期的路径控制流程。
 *
 * 调用顺序与实际信号流一致：
 * 路径点 -> 传感器 -> 里程计 -> PI/PID -> 底盘运动学 -> CAN。
 */
void PathPlayer_Update(float dt_seconds)                      // 执行一个完整控制周期。
{
    PathPlayerCycle_t cycle;                                  // 创建本控制周期的数据工作区。

    if ((!s_running) || (dt_seconds <= 0.0f))                 // 检查运行状态和控制周期是否有效。
    {
        return;                                               // 条件无效时不执行控制。
    }
    if (CAN_TxHasError())                                     // CAN 发送队列溢出或总线离线时禁止继续行驶。
    {
        PathPlayer_Stop();                                    // 立即停止路径和底盘。
        return;                                               // 结束本次控制周期。
    }
    if (g_path_index >= PATH_PLAYBACK_POINT_COUNT)            // 检查是否已经越过最后一个路径点。
    {
        PathPlayer_Stop();                                    // 越界时主动停止底盘。
        return;                                               // 结束本次控制周期。
    }

    cycle.dt_seconds = dt_seconds;                            // 保存本周期时间步长。

    /* 1. 读取当前路径点。 */
    PathPlayer_ReadPathPoint(&cycle);                         // 读取路径并更新目标航向。

    /* 轨迹原地旋转段改为航向闭环（按误差刹车曲线），不再用预排的匀速 omega 帧。 */
    if ((!s_turn_active) && PathPlayer_IsRotationPoint(cycle.point))
    {
        PathPlayer_BeginTurn(&cycle);
    }
    if (s_turn_active)
    {
        cycle.target_heading_deg = s_turn_target_deg;
    }

    /* 2. 读取 IMU 航向并计算目标航向误差。 */
    PathPlayer_ReadImuHeading(&cycle);                        // 读取 IMU 并计算航向误差。

    if (s_turn_active)
    {
        PathPlayer_RunTurn(&cycle);                           // 转向闭环一周期，完成后再继续路径
        return;
    }

    /* 3. 解析四个 ZDT 电机的位置应答。 */
    PathPlayer_ParseMotorFeedback(&cycle);                    // 解析四轮位置反馈。

    /* 4. 更新 X/Y 轮式里程计。 */
    PathPlayer_UpdateOdometry(&cycle);                        // 更新当前 X/Y 里程计。

    /* 5. 计算 X/Y 位置 PI 修正量。 */
    PathPlayer_UpdatePositionPi(&cycle);                      // 计算位置 PI 修正速度。

    /* 6. 计算航向 PID 修正量。 */
    PathPlayer_UpdateHeadingPid(&cycle);                      // 计算航向 PID 修正量。

    /* 7. 将路径速度从地图坐标系转换到底盘坐标系。 */
    PathPlayer_ConvertWorldVelocityToBody(&cycle);            // 转换路径前馈速度。
    PathPlayer_AddPositionCorrection(&cycle);                 // 叠加位置修正速度。
    PathPlayer_ConvertBodyVelocityToChassisRpm(&cycle);       // 转换为底盘 RPM 指令。

    /* 8. 将车体控制量分配到四个轮速。 */
    PathPlayer_CalculateWheelSpeeds(&cycle);                  // 计算四个逻辑轮速。

    /* 在 CAN 下发前发布调试变量，便于 Keil Watch 观察。 */
    PathPlayer_PublishDebugValues(&cycle);                    // 更新 Keil 调试变量。

    /* 9. 通过 CAN 发送四个电机速度命令。 */
    PathPlayer_SendChassisCommand(&cycle);                    // 下发四轮速度命令。

    /* 10. 请求下一控制周期使用的位置反馈。 */
    PathPlayer_RequestNextMotorFeedback();                    // 请求下一周期四轮位置。

    PathPlayer_ExecuteAction(cycle.point);                    // 处理路径点动作提示。
    PathPlayer_AdvancePoint();                                // 前进到下一个路径点。
}

void PathPlayer_Stop(void)                                    // 停止路径播放并停车。
{
    /* 先停止路径状态，再向四个电机发送立即停止命令。 */
    s_running = 0U;                                           // 清除路径运行标志。
    PathPlayer_ResetTurnState();                              // 恢复加速度档位并清除转向状态。
    Chassis_EmergencyStop();                                  // 向四个电机发送立即停止命令。
}

uint8_t PathPlayer_IsRunning(void)                            // 返回路径播放器运行状态。
{
    return s_running;                                         // 返回路径播放器运行状态。
}
