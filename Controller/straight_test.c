#include "straight_test.h"
#include "path_chassis.h"
#include "path_player.h"
#include "path_odometry.h"
#include "motor_feedback.h"
#include "path_pid.h"
#include "imu.h"
#include "can.h"
#include "Serial.h"
#include <math.h>

/**
 * @file straight_test.c
 * @brief 直线行驶与到点停止测试实现（PC9 触发）。
 *
 * 第 1 次按 PC9 前进 1000mm，第 2 次按 PC9 后退 1000mm，循环。
 * 速度曲线与轨迹直线段一致：按计划距离给出巡航/减速/爬行速度，
 * 到达计划距离后发零速，停稳后统计实际里程与过冲量。
 */

typedef enum
{
    STRAIGHT_STATE_IDLE = 0,
    STRAIGHT_STATE_RUN,
    STRAIGHT_STATE_SETTLE
} StraightState_t;

static StraightState_t s_state = STRAIGHT_STATE_IDLE;
static uint8_t s_active = 0U;
static float s_dir = 1.0f;                 /* +1 前进，-1 后退 */
static uint32_t s_tick_ms = 0U;            /* 状态内计时 */
static uint32_t s_elapsed_ms = 0U;         /* 触发到停车的运行时间 */
static float s_plan_mm = 0.0f;             /* 计划已行驶距离 */
static float s_speed_mm_s = 0.0f;          /* 当前命令速度幅值 */
static float s_start_yaw_deg = 0.0f;       /* 起始 IMU yaw */
static float s_actual_at_stop_mm = 0.0f;   /* 发出停止命令时的实际里程 */
static float s_max_lateral_mm = 0.0f;      /* 行驶全程最大横向偏差绝对值 */
static float s_lat_filt_mm = 0.0f;         /* 横向偏差低通滤波值 */
static float s_trace_x[24];                /* 横向轨迹采样（每200ms） */
static float s_trace_h[24];                /* 航向偏差采样（每200ms, deg） */
static uint8_t s_trace_n = 0U;             /* 已采集样本数 */
static uint32_t s_next_trace_ms = 0U;      /* 下一次采样时间 */
static uint32_t s_last_ms = 0U;            /* 上周期时间戳，用于真实 dt */
static int32_t s_latest_positions[4];      /* 最近一次有效轮位置 */
static uint8_t s_fb_valid = 0U;            /* 反馈是否有效 */
static PathPid_t s_yaw_pid;                /* 航向 PID（含横向纠偏的航向目标偏置） */

static float Straight_Wrap180(float angle)
{
    while (angle > 180.0f)
    {
        angle -= 360.0f;
    }
    while (angle < -180.0f)
    {
        angle += 360.0f;
    }
    return angle;
}

void StraightTest_Init(void)
{
    s_state = STRAIGHT_STATE_IDLE;
    s_active = 0U;
    s_dir = 1.0f;
    s_tick_ms = 0U;
    s_elapsed_ms = 0U;
    s_plan_mm = 0.0f;
    s_speed_mm_s = 0.0f;
    s_fb_valid = 0U;
    PathPid_Init(
        &s_yaw_pid,
        PATH_YAW_KP,
        PATH_YAW_KI,
        PATH_YAW_KD,
        PATH_YAW_I_LIMIT,
        PATH_YAW_CORRECTION_LIMIT
    );
}

void StraightTest_Trigger(void)
{
    if (s_active)
    {
        return;
    }
    if (!s_fb_valid)
    {
        Serial_DebugPrintf("STRAIGHT ERR: no motor feedback\r\n");
        return;
    }

    Chassis_Enable(1U);
    Chassis_SetAcceleration(PATH_MOTOR_ACC); /* 与轨迹直线段相同的加速度档位 */

    s_start_yaw_deg = imu_get_yaw_deg();
    PathPid_Reset(&s_yaw_pid);
    PathOdometry_Reset(s_latest_positions, 0.0f, 0.0f, 0.0f, 1U);

    s_plan_mm = 0.0f;
    s_speed_mm_s = 0.0f;
    s_tick_ms = 0U;
    s_elapsed_ms = 0U;
    s_actual_at_stop_mm = 0.0f;
    s_max_lateral_mm = 0.0f;
    s_lat_filt_mm = 0.0f;
    s_trace_n = 0U;
    s_next_trace_ms = 0U;
    s_last_ms = Serial_DebugGetMs();
    s_state = STRAIGHT_STATE_RUN;
    s_active = 1U;

    Serial_DebugPrintf("STRAIGHT TRIGGER dir=%s target=%.0f mm start_yaw=%.1f deg\r\n",
        (s_dir >= 0.0f) ? "FWD" : "BWD",
        STRAIGHT_DISTANCE_MM,
        s_start_yaw_deg);
}

void StraightTest_Abort(void)
{
    s_active = 0U;
    s_state = STRAIGHT_STATE_IDLE;
    Chassis_EmergencyStop();
    Chassis_SetAcceleration(PATH_MOTOR_ACC);
    Serial_DebugPrintf("STRAIGHT ABORT\r\n");
}

uint8_t StraightTest_IsActive(void)
{
    return s_active;
}

static float Straight_ProfileSpeed(float remain_mm)
{
    float v_cap;

    if (remain_mm <= 0.0f)
    {
        return 0.0f;
    }
    if (remain_mm <= STRAIGHT_APPROACH_DIST_MM)
    {
        v_cap = sqrtf(2.0f * STRAIGHT_DECEL_MM_S2 * remain_mm);
        if (v_cap > STRAIGHT_APPROACH_SPEED_MM_S)
        {
            v_cap = STRAIGHT_APPROACH_SPEED_MM_S;
        }
    }
    else
    {
        v_cap = sqrtf(
            STRAIGHT_APPROACH_SPEED_MM_S * STRAIGHT_APPROACH_SPEED_MM_S
            + 2.0f * STRAIGHT_DECEL_MM_S2 * (remain_mm - STRAIGHT_APPROACH_DIST_MM)
        );
    }
    if (v_cap > STRAIGHT_CRUISE_MM_S)
    {
        v_cap = STRAIGHT_CRUISE_MM_S;
    }
    return v_cap;
}

void StraightTest_Update(void)
{
    int32_t positions[4];
    uint8_t valid;
    float yaw_now;
    float yaw_err_deg;
    float omega_rpm;
    float odom_x;
    float odom_y;
    float actual_mm;
    float lateral_mm;
    float remain_mm;
    float v_cap;
    float dt;
    uint32_t now_ms;
    uint32_t dt_ms;
    float steer_bias_deg;
    uint8_t ti;

    /* 每个周期解析电机反馈并请求下一周期反馈（空闲时也维护，保证触发时数据有效）。 */
    MotorFeedback_Process();
    valid = MotorFeedback_GetPositions(positions);
    if (valid)
    {
        uint8_t i;
        for (i = 0U; i < 4U; i++)
        {
            s_latest_positions[i] = positions[i];
        }
        s_fb_valid = 1U;
    }

    if (s_active)
    {
        /* 使用真实经过时间作为 dt（CAN 排空会让循环周期略大于 20ms） */
        now_ms = Serial_DebugGetMs();
        dt_ms = now_ms - s_last_ms;
        s_last_ms = now_ms;
        if (dt_ms > 100U)
        {
            dt_ms = 100U;
        }
        dt = (float)dt_ms * 0.001f;
        if (dt <= 0.0f)
        {
            dt = 0.02f;
        }

        yaw_now = imu_get_yaw_deg();
        if (valid)
        {
            PathOdometry_Update(
                positions,
                1U,
                PATH_YAW_SIGN * (yaw_now - s_start_yaw_deg)
            );
        }
        PathOdometry_GetPose(&odom_x, &odom_y, 0);
        actual_mm = s_dir * odom_y;
        lateral_mm = odom_x;

        /* 横向偏差低通滤波后 -> 目标航向偏置（温和转向纠偏） */
        s_lat_filt_mm += STRAIGHT_LAT_FILTER_ALPHA * (lateral_mm - s_lat_filt_mm);
        steer_bias_deg = STRAIGHT_STEER_KP_DEG_PER_MM * s_dir * s_lat_filt_mm;
        if (steer_bias_deg > STRAIGHT_STEER_LIMIT_DEG)
        {
            steer_bias_deg = STRAIGHT_STEER_LIMIT_DEG;
        }
        else if (steer_bias_deg < -STRAIGHT_STEER_LIMIT_DEG)
        {
            steer_bias_deg = -STRAIGHT_STEER_LIMIT_DEG;
        }

        /* 航向保持 + 纠偏：目标航向 = 起始航向 + 偏置 */
        yaw_err_deg = Straight_Wrap180(
            steer_bias_deg - PATH_YAW_SIGN * (yaw_now - s_start_yaw_deg)
        );
        omega_rpm = PATH_YAW_SIGN * PathPid_Update(&s_yaw_pid, yaw_err_deg, dt);

        if (s_state == STRAIGHT_STATE_RUN)
        {
            float abs_lat = fabsf(lateral_mm);
            if (abs_lat > s_max_lateral_mm)
            {
                s_max_lateral_mm = abs_lat;
            }
        }

        if (s_state == STRAIGHT_STATE_RUN)
        {
            s_tick_ms += dt_ms;
            s_elapsed_ms += dt_ms;
            if ((s_elapsed_ms >= s_next_trace_ms) && (s_trace_n < 24U))
            {
                s_trace_x[s_trace_n] = lateral_mm;
                s_trace_h[s_trace_n] = PATH_YAW_SIGN * (yaw_now - s_start_yaw_deg);
                s_trace_n++;
                s_next_trace_ms += 200U;
            }
            remain_mm = STRAIGHT_DISTANCE_MM - s_plan_mm;
            v_cap = Straight_ProfileSpeed(remain_mm);
            if (v_cap > s_speed_mm_s + STRAIGHT_ACCEL_MM_S2 * dt)
            {
                v_cap = s_speed_mm_s + STRAIGHT_ACCEL_MM_S2 * dt;
            }
            s_speed_mm_s = v_cap;

            /* 沿车头/车尾方向前进或后退（不横移），靠航向纠偏保持在直线上 */
            Chassis_SetBodyVelocity(
                0.0f,
                s_dir * s_speed_mm_s * PATH_LINEAR_RPM_PER_MM_S * PATH_BODY_X_SIGN,
                omega_rpm
            );

            s_plan_mm += s_speed_mm_s * dt;
            if (s_plan_mm >= STRAIGHT_DISTANCE_MM - 0.01f)
            {
                /* 到达计划距离：停车并记录此刻实际里程 */
                s_actual_at_stop_mm = actual_mm;
                Chassis_SetBodyVelocity(0.0f, 0.0f, 0.0f);
                s_tick_ms = 0U;
                s_state = STRAIGHT_STATE_SETTLE;
            }
            else if (s_elapsed_ms >= STRAIGHT_TIMEOUT_MS)
            {
                Serial_DebugPrintf("STRAIGHT TIMEOUT plan=%.1f actual=%.1f\r\n",
                    s_plan_mm, actual_mm);
                s_actual_at_stop_mm = actual_mm;
                Chassis_SetBodyVelocity(0.0f, 0.0f, 0.0f);
                s_tick_ms = 0U;
                s_state = STRAIGHT_STATE_SETTLE;
            }
        }
        else if (s_state == STRAIGHT_STATE_SETTLE)
        {
            /* 停稳保持，等待惯性滑行结束测量最终位置 */
            Chassis_SetBodyVelocity(0.0f, 0.0f, 0.0f);
            s_tick_ms += dt_ms;
            if (s_tick_ms >= STRAIGHT_SETTLE_MS)
            {
                Serial_DebugPrintf(
                    "STRAIGHT DONE dir=%s plan=%.0f at_stop=%.1f final=%.1f overshoot=%.1f lateral=%.1f maxlat=%.1f time=%lu ms\r\n",
                    (s_dir >= 0.0f) ? "FWD" : "BWD",
                    STRAIGHT_DISTANCE_MM,
                    s_actual_at_stop_mm,
                    actual_mm,
                    actual_mm - STRAIGHT_DISTANCE_MM,
                    lateral_mm,
                    s_max_lateral_mm,
                    (unsigned long)s_elapsed_ms);
                Serial_DebugPrintf("STRAIGHT TRACE x(mm) every200ms:");
                for (ti = 0U; ti < s_trace_n; ti++)
                {
                    Serial_DebugPrintf(" %.0f", s_trace_x[ti]);
                }
                Serial_DebugPrintf("\r\nSTRAIGHT TRACE h(deg) every200ms:");
                for (ti = 0U; ti < s_trace_n; ti++)
                {
                    Serial_DebugPrintf(" %.1f", s_trace_h[ti]);
                }
                Serial_DebugPrintf("\r\n");
                s_dir = -s_dir;
                s_state = STRAIGHT_STATE_IDLE;
                s_active = 0U;
                Chassis_SetBodyVelocity(0.0f, 0.0f, 0.0f);
            }
        }
    }

    MotorFeedback_RequestAll();
    if (s_active)
    {
        /* 每周期把 4 帧速度命令 + 4 帧反馈请求全部发出，避免 TX 队列积压导致丢帧 */
        CAN_TxFlush(5U);
    }
}
