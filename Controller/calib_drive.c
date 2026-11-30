#include "calib_drive.h"
#include "debug_console.h"
#include "debug_log.h"
#include "debug_drive.h"
#include "path_chassis.h"
#include "path_player.h"
#include "path_pid.h"
#include "Serial.h"
#include "can.h"
#include "imu.h"
#include <math.h>

/**
 * @file calib_drive.c
 * @brief 底盘移动精度校准测试实现。
 *
 * 直线测试采用目标点位置闭环：
 *   目标点 -> 里程计位置 -> 二维位置控制器 -> 车体速度 -> 四轮
 *
 * 同时使用 IMU 航向 PID 保持起始航向。
 */

#define CALIB_ARRIVE_MM            5.0f
#define CALIB_STALL_MM             2.0f
#define CALIB_STALL_MS             2000U
#define CALIB_TURN_TOLERANCE_DEG   1.0f

#define CALIB_POS_KP               1.0f
#define CALIB_POS_KI               0.0f
#define CALIB_POS_I_LIMIT          0.0f

#define CALIB_YAW_KP               2.0f
#define CALIB_YAW_KI               0.0f
#define CALIB_YAW_KD               0.0f
#define CALIB_YAW_I_LIMIT          0.0f
#define CALIB_YAW_OUTPUT_LIMIT     30.0f

#define CALIB_PI                   3.14159265358979323846f
#define CALIB_DEG_TO_RAD           (CALIB_PI / 180.0f)

typedef enum
{
    CALIB_STATE_IDLE = 0,
    CALIB_STATE_LINEAR,
    CALIB_STATE_TURN
} CalibDriveState_t;

typedef enum
{
    CALIB_RESULT_NONE = 0,
    CALIB_RESULT_LINEAR,
    CALIB_RESULT_TURN
} CalibDriveResultType_t;

static CalibDriveState_t s_state = CALIB_STATE_IDLE;
static CalibDriveDirection_t s_direction = CALIB_DIR_FORWARD;
static uint32_t s_state_ms = 0U;
static uint32_t s_timeout_ms = 0U;
static uint32_t s_stall_ms = 0U;
static float s_best_distance_mm = 0.0f;
static float s_start_x_mm = 0.0f;
static float s_start_y_mm = 0.0f;
static float s_start_yaw_deg = 0.0f;
static float s_target_x_mm = 0.0f;
static float s_target_y_mm = 0.0f;
static float s_target_yaw_deg = 0.0f;
static float s_target_distance_mm = 0.0f;
static float s_turn_angle_deg = 0.0f;
static uint8_t s_log_started_by_calib = 0U;
static PathPiVector_t s_position_pi;
static PathPid_t s_yaw_pid;

static CalibDriveResultType_t s_result_type = CALIB_RESULT_NONE;
static float s_result_target_mm = 0.0f;
static float s_result_odom_mm = 0.0f;
static float s_result_dx_mm = 0.0f;
static float s_result_dy_mm = 0.0f;
static float s_result_yaw_start_deg = 0.0f;
static float s_result_yaw_end_deg = 0.0f;
static float s_result_turn_deg = 0.0f;

static float CalibDrive_Wrap180(float angle)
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

static const char *CalibDrive_DirectionName(CalibDriveDirection_t direction)
{
    switch (direction)
    {
    case CALIB_DIR_FORWARD:  return "FWD";
    case CALIB_DIR_BACKWARD: return "BACK";
    case CALIB_DIR_LEFT:     return "LEFT";
    case CALIB_DIR_RIGHT:    return "RIGHT";
    default:                 return "UNKNOWN";
    }
}

static void CalibDrive_StopMotors(void)
{
    Chassis_Stop();
    CAN_TxFlush(20U);
}

static void CalibDrive_FinishCommon(void)
{
    CalibDrive_StopMotors();
    Chassis_Enable(0U);
    if (s_log_started_by_calib && DebugLog_IsRunning())
    {
        DebugLog_Stop();
    }
    s_log_started_by_calib = 0U;
    s_state = CALIB_STATE_IDLE;
    GPIO_ResetBits(GPIOA, GPIO_Pin_8);
}

static uint8_t CalibDrive_Prepare(void)
{
    uint8_t log_was_running;

    if (CalibDrive_IsActive() || DebugDrive_IsActive() || PathPlayer_IsRunning())
    {
        Serial_DebugPrintf("CALIB ERR: another test is running\r\n");
        return 0U;
    }

    if (!DebugConsole_OdomZero())
    {
        Serial_DebugPrintf("CALIB ERR: odom zero / feedback failed\r\n");
        return 0U;
    }

    log_was_running = DebugLog_IsRunning();
    if (!log_was_running)
    {
        DebugLog_Start();
        s_log_started_by_calib = DebugLog_IsRunning() ? 1U : 0U;
    }
    else
    {
        s_log_started_by_calib = 0U;
    }

    Chassis_Enable(1U);
    PathPid_Init(&s_yaw_pid, CALIB_YAW_KP, CALIB_YAW_KI, CALIB_YAW_KD,
        CALIB_YAW_I_LIMIT, CALIB_YAW_OUTPUT_LIMIT);

    s_start_x_mm = g_odom_x_mm;
    s_start_y_mm = g_odom_y_mm;
    s_start_yaw_deg = imu_get_yaw_deg();
    s_target_yaw_deg = s_start_yaw_deg;
    s_state_ms = 0U;
    s_stall_ms = 0U;
    GPIO_SetBits(GPIOA, GPIO_Pin_8);
    return 1U;
}

uint8_t CalibDrive_StartLinear(
    CalibDriveDirection_t direction,
    float distance_mm,
    float speed_mm_s
)
{
    if ((direction > CALIB_DIR_RIGHT)
        || (distance_mm < 100.0f) || (distance_mm > 3000.0f)
        || (speed_mm_s < 20.0f) || (speed_mm_s > 200.0f))
    {
        Serial_DebugPrintf("CALIB ERR: distance=100..3000, speed=20..200\r\n");
        return 0U;
    }

    if (!CalibDrive_Prepare())
    {
        return 0U;
    }

    s_direction = direction;
    s_target_distance_mm = distance_mm;

    {
        float local_x_mm = 0.0f;
        float local_y_mm = 0.0f;
        float heading_rad = s_start_yaw_deg * CALIB_DEG_TO_RAD;
        float c = cosf(heading_rad);
        float s = sinf(heading_rad);

        switch (direction)
        {
        case CALIB_DIR_FORWARD:
            local_y_mm = distance_mm;
            break;
        case CALIB_DIR_BACKWARD:
            local_y_mm = -distance_mm;
            break;
        case CALIB_DIR_RIGHT:
            local_x_mm = distance_mm;
            break;
        case CALIB_DIR_LEFT:
            local_x_mm = -distance_mm;
            break;
        default:
            CalibDrive_Abort();
            return 0U;
        }

        /* 车体局部目标按启动时的 IMU 航向旋转到里程计地图坐标。 */
        s_target_x_mm = s_start_x_mm + c * local_x_mm - s * local_y_mm;
        s_target_y_mm = s_start_y_mm + s * local_x_mm + c * local_y_mm;
    }

    PathPiVector_Init(&s_position_pi, CALIB_POS_KP, CALIB_POS_KI,
        CALIB_POS_I_LIMIT, speed_mm_s);

    s_best_distance_mm = distance_mm;
    s_timeout_ms = (uint32_t)(distance_mm / speed_mm_s * 2000.0f) + 5000U;
    s_state = CALIB_STATE_LINEAR;

    Serial_DebugPrintf("CALIB START %s target=%ld mm speed=%ld mm/s\r\n",
        CalibDrive_DirectionName(direction),
        (long)(int32_t)distance_mm,
        (long)(int32_t)speed_mm_s);
    return 1U;
}

uint8_t CalibDrive_StartAuto(void)
{
    uint8_t started;

    /* 自动测试每次从新的 Flash 日志开始，便于跑完后离线 dump。 */
    DebugLog_Clear();

#if (CALIB_AUTO_TEST_MODE == 0U)
    started = CalibDrive_StartLinear(CALIB_DIR_FORWARD,
        CALIB_AUTO_DISTANCE_MM, CALIB_AUTO_SPEED_MM_S);
#elif (CALIB_AUTO_TEST_MODE == 1U)
    started = CalibDrive_StartLinear(CALIB_DIR_BACKWARD,
        CALIB_AUTO_DISTANCE_MM, CALIB_AUTO_SPEED_MM_S);
#elif (CALIB_AUTO_TEST_MODE == 2U)
    started = CalibDrive_StartLinear(CALIB_DIR_LEFT,
        CALIB_AUTO_DISTANCE_MM, CALIB_AUTO_SPEED_MM_S);
#elif (CALIB_AUTO_TEST_MODE == 3U)
    started = CalibDrive_StartLinear(CALIB_DIR_RIGHT,
        CALIB_AUTO_DISTANCE_MM, CALIB_AUTO_SPEED_MM_S);
#elif (CALIB_AUTO_TEST_MODE == 4U)
    started = CalibDrive_StartTurn(CALIB_AUTO_TURN_DEG);
#else
    Serial_DebugPrintf("CALIB AUTO ERR: invalid CALIB_AUTO_TEST_MODE\r\n");
    started = 0U;
#endif

    if (started)
    {
        Serial_DebugPrintf("CALIB AUTO armed: mode=%u distance=%ld speed=%ld turn=%ld\r\n",
            (unsigned)CALIB_AUTO_TEST_MODE,
            (long)(int32_t)CALIB_AUTO_DISTANCE_MM,
            (long)(int32_t)CALIB_AUTO_SPEED_MM_S,
            (long)(int32_t)CALIB_AUTO_TURN_DEG);
    }
    return started;
}
uint8_t CalibDrive_StartTurn(float angle_deg)
{
    float abs_angle = fabsf(angle_deg);

    if ((abs_angle < 1.0f) || (abs_angle > 360.0f))
    {
        Serial_DebugPrintf("CALIB ERR: turn angle must be 1..360 deg\r\n");
        return 0U;
    }

    if (!CalibDrive_Prepare())
    {
        return 0U;
    }

    s_turn_angle_deg = angle_deg;
    s_target_yaw_deg = CalibDrive_Wrap180(s_start_yaw_deg + angle_deg);
    s_timeout_ms = 10000U + (uint32_t)(abs_angle * 30.0f);
    s_state = CALIB_STATE_TURN;

    Serial_DebugPrintf("CALIB START TURN target=%ld deg start_yaw=%ld deg\r\n",
        (long)(int32_t)angle_deg,
        (long)(int32_t)s_start_yaw_deg);
    return 1U;
}

static void CalibDrive_ApplyLinearControl(void)
{
    float ex = s_target_x_mm - g_odom_x_mm;
    float ey = s_target_y_mm - g_odom_y_mm;
    float vx_map_mm_s;
    float vy_map_mm_s;
    float yaw_error;
    float omega_rpm;
    float heading_rad;
    float c;
    float s;
    float vx_body_mm_s;
    float vy_body_mm_s;

    PathPiVector_Update(&s_position_pi, ex, ey, 0.02f,
        &vx_map_mm_s, &vy_map_mm_s);

    yaw_error = CalibDrive_Wrap180(s_target_yaw_deg - imu_get_yaw_deg());
    omega_rpm = PATH_YAW_SIGN * PathPid_Update(&s_yaw_pid, yaw_error, 0.02f);

    heading_rad = imu_get_yaw_deg() * CALIB_DEG_TO_RAD;
    c = cosf(heading_rad);
    s = sinf(heading_rad);

    vx_body_mm_s = c * vx_map_mm_s + s * vy_map_mm_s;
    vy_body_mm_s = -s * vx_map_mm_s + c * vy_map_mm_s;

    Chassis_SetBodyVelocity(
        vx_body_mm_s * PATH_LINEAR_RPM_PER_MM_S,
        vy_body_mm_s * PATH_LINEAR_RPM_PER_MM_S,
        omega_rpm
    );
    CAN_TxPoll();
}

static void CalibDrive_ApplyTurnControl(void)
{
    float yaw_error = CalibDrive_Wrap180(s_target_yaw_deg - imu_get_yaw_deg());
    float omega_rpm = PATH_YAW_SIGN * PathPid_Update(&s_yaw_pid, yaw_error, 0.02f);

    Chassis_SetBodyVelocity(0.0f, 0.0f, omega_rpm);
    CAN_TxPoll();
}

static void CalibDrive_RecordLinearResult(void)
{
    s_result_type = CALIB_RESULT_LINEAR;
    s_result_target_mm = s_target_distance_mm;
    s_result_dx_mm = g_odom_x_mm - s_start_x_mm;
    s_result_dy_mm = g_odom_y_mm - s_start_y_mm;
    s_result_odom_mm = sqrtf(
        s_result_dx_mm * s_result_dx_mm + s_result_dy_mm * s_result_dy_mm);
    s_result_yaw_start_deg = s_start_yaw_deg;
    s_result_yaw_end_deg = imu_get_yaw_deg();
    s_result_turn_deg = 0.0f;

    CalibDrive_FinishCommon();

    Serial_DebugPrintf("CALIB DONE %s target=%ld odom=%.1f dx=%.1f dy=%.1f yaw0=%.1f yaw1=%.1f\r\n",
        CalibDrive_DirectionName(s_direction),
        (long)(int32_t)s_result_target_mm,
        s_result_odom_mm,
        s_result_dx_mm,
        s_result_dy_mm,
        s_result_yaw_start_deg,
        s_result_yaw_end_deg);
    Serial_DebugPrintf("CALIB RATIO = actual_tape_mm / %.1f\r\n", s_result_odom_mm);
}

static void CalibDrive_RecordTurnResult(void)
{
    s_result_type = CALIB_RESULT_TURN;
    s_result_target_mm = s_turn_angle_deg;
    s_result_odom_mm = 0.0f;
    s_result_dx_mm = g_odom_x_mm - s_start_x_mm;
    s_result_dy_mm = g_odom_y_mm - s_start_y_mm;
    s_result_yaw_start_deg = s_start_yaw_deg;
    s_result_yaw_end_deg = imu_get_yaw_deg();
    s_result_turn_deg = CalibDrive_Wrap180(s_result_yaw_end_deg - s_result_yaw_start_deg);

    CalibDrive_FinishCommon();

    Serial_DebugPrintf("CALIB DONE TURN target=%.1f actual_imu=%.1f err=%.1f deg dx=%.1f dy=%.1f\r\n",
        s_turn_angle_deg,
        s_result_turn_deg,
        CalibDrive_Wrap180(s_result_turn_deg - s_turn_angle_deg),
        s_result_dx_mm,
        s_result_dy_mm);
}

void CalibDrive_Update(void)
{
    float ex;
    float ey;
    float distance_mm;
    float yaw_error;

    if (s_state == CALIB_STATE_IDLE)
    {
        return;
    }

    s_state_ms += 20U;

    if (s_state == CALIB_STATE_LINEAR)
    {
        ex = s_target_x_mm - g_odom_x_mm;
        ey = s_target_y_mm - g_odom_y_mm;
        distance_mm = sqrtf(ex * ex + ey * ey);

        if (distance_mm <= CALIB_ARRIVE_MM)
        {
            CalibDrive_RecordLinearResult();
            return;
        }

        if (distance_mm < (s_best_distance_mm - CALIB_STALL_MM))
        {
            s_best_distance_mm = distance_mm;
            s_stall_ms = 0U;
        }
        else
        {
            s_stall_ms += 20U;
        }

        if (s_stall_ms >= CALIB_STALL_MS)
        {
            Serial_DebugPrintf("CALIB ABORT: stall, remaining=%.1f mm\r\n", distance_mm);
            CalibDrive_Abort();
            return;
        }

        if (s_state_ms >= s_timeout_ms)
        {
            Serial_DebugPrintf("CALIB ABORT: timeout, remaining=%.1f mm\r\n", distance_mm);
            CalibDrive_Abort();
            return;
        }

        CalibDrive_ApplyLinearControl();
    }
    else if (s_state == CALIB_STATE_TURN)
    {
        yaw_error = CalibDrive_Wrap180(s_target_yaw_deg - imu_get_yaw_deg());

        if (fabsf(yaw_error) <= CALIB_TURN_TOLERANCE_DEG)
        {
            CalibDrive_RecordTurnResult();
            return;
        }

        if (s_state_ms >= s_timeout_ms)
        {
            Serial_DebugPrintf("CALIB ABORT: turn timeout, yaw_err=%.1f deg\r\n", yaw_error);
            CalibDrive_Abort();
            return;
        }

        CalibDrive_ApplyTurnControl();
    }
}

void CalibDrive_Abort(void)
{
    if (s_state == CALIB_STATE_IDLE)
    {
        return;
    }

    CalibDrive_FinishCommon();
    Serial_DebugPrintf("CALIB ABORT\r\n");
}

uint8_t CalibDrive_IsActive(void)
{
    return (s_state != CALIB_STATE_IDLE) ? 1U : 0U;
}

void CalibDrive_PrintStatus(void)
{
    float ex;
    float ey;
    float distance_mm;
    float yaw_error;

    if (s_state == CALIB_STATE_LINEAR)
    {
        ex = s_target_x_mm - g_odom_x_mm;
        ey = s_target_y_mm - g_odom_y_mm;
        distance_mm = sqrtf(ex * ex + ey * ey);
        yaw_error = CalibDrive_Wrap180(s_target_yaw_deg - imu_get_yaw_deg());
        Serial_DebugPrintf("CALIB ACTIVE LINEAR dir=%s target=%ld remaining=%.1f pos=%.1f,%.1f yaw_err=%.1f\r\n",
            CalibDrive_DirectionName(s_direction),
            (long)(int32_t)s_target_distance_mm,
            distance_mm,
            g_odom_x_mm,
            g_odom_y_mm,
            yaw_error);
    }
    else if (s_state == CALIB_STATE_TURN)
    {
        yaw_error = CalibDrive_Wrap180(s_target_yaw_deg - imu_get_yaw_deg());
        Serial_DebugPrintf("CALIB ACTIVE TURN target=%.1f yaw=%.1f err=%.1f\r\n",
            s_turn_angle_deg,
            imu_get_yaw_deg(),
            yaw_error);
    }
    else if (s_result_type == CALIB_RESULT_LINEAR)
    {
        Serial_DebugPrintf("CALIB LAST LINEAR dir=%s target=%.1f odom=%.1f dx=%.1f dy=%.1f yaw0=%.1f yaw1=%.1f\r\n",
            CalibDrive_DirectionName(s_direction),
            s_result_target_mm,
            s_result_odom_mm,
            s_result_dx_mm,
            s_result_dy_mm,
            s_result_yaw_start_deg,
            s_result_yaw_end_deg);
    }
    else if (s_result_type == CALIB_RESULT_TURN)
    {
        Serial_DebugPrintf("CALIB LAST TURN target=%.1f actual=%.1f yaw0=%.1f yaw1=%.1f\r\n",
            s_result_target_mm,
            s_result_turn_deg,
            s_result_yaw_start_deg,
            s_result_yaw_end_deg);
    }
    else
    {
        Serial_DebugPrintf("CALIB IDLE, no result\r\n");
    }
}