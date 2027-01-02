#ifndef __PATH_CHASSIS_H
#define __PATH_CHASSIS_H

#include "stm32f4xx.h"

/**
 * @file path_chassis.h
 * @brief 四轮底盘逆运动学和 ZDT 速度输出接口。
 */

/* [调试参数] 底盘允许使用的最大轮速，单位：RPM。 */
#define PATH_MOTOR_MAX_RPM 300

/* [调试参数] ZDT 电机加速度档位，有效范围：0~255。 */
#define PATH_MOTOR_ACC     255

#define PATH_WHEEL_COUNT   4U

void Chassis_Init(void);

/**
 * @brief 将车体 vx/vy/omega 指令转换为四个逻辑轮速。
 * @param wheel_rpm 输出数组，顺序由底盘几何关系确定。
 */
void Chassis_CalculateWheelRpm(
    float vx_rpm,
    float vy_rpm,
    float omega_rpm,
    int32_t wheel_rpm[PATH_WHEEL_COUNT]
);

/**
 * @brief 将四个逻辑轮速发送到 ZDT 地址 2、1、3、4。
 */
void Chassis_ApplyWheelRpm(const int32_t wheel_rpm[PATH_WHEEL_COUNT]);

/**
 * @brief 兼容旧接口：计算轮速后立即通过 CAN 下发。
 */
void Chassis_SetBodyVelocity(float vx_rpm, float vy_rpm, float omega_rpm);
void Chassis_SetAcceleration(uint8_t acc);
void Chassis_Stop(void);
void Chassis_EmergencyStop(void);
void Chassis_Enable(uint8_t enable);

#endif
