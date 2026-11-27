#include "path_pid.h"
#include <math.h>

/**
 * @file path_pid.c
 * @brief PID 和二维 PI 算法的独立实现。
 *
 * 本模块只负责数学计算，不访问路径、IMU、电机或 CAN，
 * 便于控制器复用和单独验证。
 */

/**
 * @brief 将数值限制在指定闭区间内。
 */
static float PathPid_Clamp(float value, float minimum, float maximum)
{
    if (value < minimum)
    {
        return minimum;
    }
    if (value > maximum)
    {
        return maximum;
    }
    return value;
}

void PathPid_Init(
    PathPid_t *pid,
    float kp,
    float ki,
    float kd,
    float integral_limit,
    float output_limit
)
{
    if (pid == 0)
    {
        return;
    }

    /* 保存增益和限幅，并清空运行状态。 */
    pid->kp = kp;
    pid->ki = ki;
    pid->kd = kd;
    pid->integral_limit = integral_limit;
    pid->output_limit = output_limit;
    PathPid_Reset(pid);
}

void PathPid_Reset(PathPid_t *pid)
{
    if (pid == 0)
    {
        return;
    }

    pid->integral = 0.0f;
    pid->previous_error = 0.0f;
    pid->initialized = 0U;
}

float PathPid_Update(PathPid_t *pid, float error, float dt_seconds)
{
    float derivative;
    float output;

    if ((pid == 0) || (dt_seconds <= 0.0f))
    {
        return 0.0f;
    }

    /* 首次运行时将上次误差设为当前值，使微分项从 0 开始。 */
    if (!pid->initialized)
    {
        pid->previous_error = error;
        pid->initialized = 1U;
    }

    /* 先累计并限制积分项，避免积分饱和。 */
    pid->integral += error * dt_seconds;
    pid->integral = PathPid_Clamp(
        pid->integral,
        -pid->integral_limit,
        pid->integral_limit
    );

    derivative = (error - pid->previous_error) / dt_seconds;
    pid->previous_error = error;

    /* 标准位置式 PID：P + I + D。 */
    output = pid->kp * error;
    output += pid->ki * pid->integral;
    output += pid->kd * derivative;
    output = PathPid_Clamp(    //输出限幅
        output,
        -pid->output_limit,
        pid->output_limit
    );

    return output;
}

void PathPiVector_Init(
    PathPiVector_t *pi,
    float kp,
    float ki,
    float integral_limit,
    float output_limit
)
{
    if (pi == 0)
    {
        return;
    }

    pi->kp = kp;
    pi->ki = ki;
    pi->integral_limit = integral_limit;
    pi->output_limit = output_limit;
    PathPiVector_Reset(pi);
}

void PathPiVector_Reset(PathPiVector_t *pi)
{
    if (pi == 0)
    {
        return;
    }

    pi->integral_x = 0.0f;
    pi->integral_y = 0.0f;
}

void PathPiVector_Update(
    PathPiVector_t *pi,
    float error_x,
    float error_y,
    float dt_seconds,
    float *output_x,
    float *output_y
)
{
    float output_magnitude;

    if ((pi == 0) || (output_x == 0) || (output_y == 0)
        || (dt_seconds <= 0.0f))
    {
        return;
    }

    /* 分别累计 X/Y 积分，并对每个轴执行积分限幅。 */
    pi->integral_x += error_x * dt_seconds;
    pi->integral_y += error_y * dt_seconds;
    pi->integral_x = PathPid_Clamp(
        pi->integral_x,
        -pi->integral_limit,
        pi->integral_limit
    );
    pi->integral_y = PathPid_Clamp(
        pi->integral_y,
        -pi->integral_limit,
        pi->integral_limit
    );

    /* 计算二维 PI 输出。 */
    *output_x = pi->kp * error_x + pi->ki * pi->integral_x;
    *output_y = pi->kp * error_y + pi->ki * pi->integral_y;

    /* 按输出向量幅值限幅，保持 X/Y 修正方向不变。 */
    output_magnitude = sqrtf((*output_x) * (*output_x)
                           + (*output_y) * (*output_y));
    if (output_magnitude > pi->output_limit)
    {
        float scale = pi->output_limit / output_magnitude;
        *output_x *= scale;
        *output_y *= scale;
    }
}
