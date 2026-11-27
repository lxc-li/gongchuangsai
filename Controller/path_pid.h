#ifndef __PATH_PID_H
#define __PATH_PID_H

#include <stdint.h>

/**
 * @file path_pid.h
 * @brief 路径控制器使用的 PID 和二维 PI 算法接口。
 */

/*
 * [调试参数] 通用 PID 状态。
 *
 * integral_limit：积分项绝对值的最大限制。
 * output_limit：PID 输出的绝对最大值。
 * 状态成员保持公开，便于在 Keil 中观察积分量和上次误差。
 */
typedef struct
{
    float kp;
    float ki;
    float kd;
    float integral;
    float previous_error;
    float integral_limit;
    float output_limit;
    uint8_t initialized;
} PathPid_t;

/*
 * [调试参数] 二维位置 PI 状态。
 *
 * 输出限幅按 (output_x, output_y) 的向量幅值执行，因此达到限幅时
 * 不会改变修正方向，只会等比例缩小 X/Y 分量。
 */
typedef struct
{
    float kp;
    float ki;
    float integral_x;
    float integral_y;
    float integral_limit;
    float output_limit;
} PathPiVector_t;

void PathPid_Init(
    PathPid_t *pid,
    float kp,
    float ki,
    float kd,
    float integral_limit,
    float output_limit
);

void PathPid_Reset(PathPid_t *pid);

/**
 * @brief 执行一步 PID 计算。
 * @param pid PID 状态。
 * @param error 当前误差。
 * @param dt_seconds 控制周期，单位：秒，必须大于 0。
 * @return 限幅后的 PID 输出。
 *
 * 第一次计算时把上次误差初始化为当前误差，使微分项为 0，
 * 避免控制器启动瞬间产生微分冲击。
 */
float PathPid_Update(PathPid_t *pid, float error, float dt_seconds);

void PathPiVector_Init(
    PathPiVector_t *pi,
    float kp,
    float ki,
    float integral_limit,
    float output_limit
);

void PathPiVector_Reset(PathPiVector_t *pi);

/**
 * @brief 执行 X/Y 位置 PI 计算并应用向量限幅。
 */
void PathPiVector_Update(
    PathPiVector_t *pi,
    float error_x,
    float error_y,
    float dt_seconds,
    float *output_x,
    float *output_y
);

#endif
