#include "spin_test.h"
#include "path_chassis.h"
#include "path_player.h"
#include "can.h"
#include "imu.h"
#include "Serial.h"
#include "delay.h"
#include <math.h>

/**
 * @file spin_test.c
 * @brief 原地快速自转诊断测试实现（PC9 按键触发）。
 *
 * 每次按下 PC9 触发一次自转：
 *   第 1 次 +90° -> 第 2 次 +180° -> 第 3 次 +90°……循环交替。
 * 自转采用 IMU 航向闭环，到位后停稳并打印目标/实际/误差角度。
 */

typedef enum
{
    SPIN_STATE_IDLE = 0,
    SPIN_STATE_TURN
} SpinState_t;

static SpinState_t s_state = SPIN_STATE_IDLE;
static uint8_t s_active = 0U;
static uint8_t s_phase = 0U;          /* 0 = 下一次转 90°，1 = 下一次转 180° */
static uint32_t s_tick_ms = 0U;       /* 当前状态已持续时间 */
static uint8_t s_confirm_cnt = 0U;    /* 连续满足到位容差的周期数 */
static float s_start_yaw_deg = 0.0f;
static float s_target_angle_deg = 0.0f;

static float Spin_Wrap180(float angle)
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

void SpinTest_Init(void)
{
    s_state = SPIN_STATE_IDLE;
    s_active = 0U;
    s_phase = 0U;
    s_tick_ms = 0U;
    s_confirm_cnt = 0U;
}

void SpinTest_Trigger(void)
{
    if (s_active)
    {
        return; /* 自转进行中，忽略新的按键 */
    }

    Chassis_Enable(1U);
    Chassis_SetAcceleration(SPIN_MOTOR_ACC);

    s_target_angle_deg = (s_phase == 0U) ? SPIN_ANGLE_1_DEG : SPIN_ANGLE_2_DEG;
    s_start_yaw_deg = imu_get_yaw_deg();
    s_tick_ms = 0U;
    s_confirm_cnt = 0U;
    s_state = SPIN_STATE_TURN;
    s_active = 1U;

    Serial_DebugPrintf("SPIN TRIGGER target=%.1f deg start_yaw=%.1f deg\r\n",
        s_target_angle_deg, s_start_yaw_deg);
}

void SpinTest_Abort(void)
{
    s_active = 0U;
    s_state = SPIN_STATE_IDLE;
    /* 特急停止：清空发送队列后直接发 Stop_Now，避免 0 速度帧被队列丢弃导致轮子继续转 */
    Chassis_EmergencyStop();
    Chassis_SetAcceleration(PATH_MOTOR_ACC);
    Serial_DebugPrintf("SPIN ABORT\r\n");
}

uint8_t SpinTest_IsActive(void)
{
    return s_active;
}

static void Spin_FinishTurn(void)
{
    float actual;
    float err;

    /* 立即停稳：清空发送队列并发 Stop_Now，确保四个轮子一定停下 */
    Chassis_EmergencyStop();
    Chassis_SetAcceleration(PATH_MOTOR_ACC);
    /* 等机械惯性完全静止后再读最终角度，避免把滑行算进误差 */
    delay_ms(SPIN_SETTLE_MS);

    actual = Spin_Wrap180(imu_get_yaw_deg() - s_start_yaw_deg);
    err = Spin_Wrap180(actual - s_target_angle_deg);

    Serial_DebugPrintf("SPIN DONE target=%.1f actual=%.1f err=%.1f deg\r\n",
        s_target_angle_deg, actual, err);

    /* 切换下一次按键的目标角度：90° <-> 180° 交替 */
    s_phase = (s_phase == 0U) ? 1U : 0U;
    s_tick_ms = 0U;
    s_confirm_cnt = 0U;
    s_state = SPIN_STATE_IDLE;
    s_active = 0U;
}

void SpinTest_Update(void)
{
    float current_rel;
    float yaw_error;
    float omega_rpm;

    if (!s_active)
    {
        return;
    }

    s_tick_ms += 20U;

    if (s_state != SPIN_STATE_TURN)
    {
        return;
    }

    /* 相对起始角计算误差：180° 时始终按 +180° 方向，避免 ±180 边界方向抖动 */
    current_rel = Spin_Wrap180(imu_get_yaw_deg() - s_start_yaw_deg);
    yaw_error = Spin_Wrap180(s_target_angle_deg - current_rel);

    if (fabsf(yaw_error) <= SPIN_TOLERANCE_DEG)
    {
        s_confirm_cnt++;
        if (s_confirm_cnt >= SPIN_CONFIRM_TICKS)
        {
            Spin_FinishTurn();
            return;
        }
        /* 确认期间保持零速，不继续下发转向指令 */
        Chassis_SetBodyVelocity(0.0f, 0.0f, 0.0f);
        CAN_TxFlush(3U);
        return;
    }
    s_confirm_cnt = 0U;

    if (s_tick_ms >= SPIN_TIMEOUT_MS)
    {
        Serial_DebugPrintf("SPIN TIMEOUT yaw_err=%.1f deg\r\n", yaw_error);
        Spin_FinishTurn();
        return;
    }

    /* 按刹车距离连续限速：v = sqrt(2 * A * |误差|)，
     * 误差大时接近最大转速，越接近目标自动降速，平滑且不过冲 */
    omega_rpm = sqrtf(2.0f * SPIN_BRAKE_DEG_S2 * fabsf(yaw_error));
    omega_rpm /= (180.0f / 3.14159265f) / PATH_OMEGA_RPM_PER_RAD_S; /* deg/s 转 RPM */
    if (omega_rpm > SPIN_MAX_OMEGA_RPM)
    {
        omega_rpm = SPIN_MAX_OMEGA_RPM;
    }
    if (omega_rpm < SPIN_MIN_OMEGA_RPM)
    {
        omega_rpm = SPIN_MIN_OMEGA_RPM;
    }
    omega_rpm *= (yaw_error >= 0.0f) ? 1.0f : -1.0f;
    omega_rpm *= PATH_YAW_SIGN;

    Chassis_SetBodyVelocity(0.0f, 0.0f, omega_rpm);
    /* 每个周期把刚才的 4 帧速度指令发完，避免 TX 队列积压导致延迟/丢帧（REJ） */
    CAN_TxFlush(3U);
}
