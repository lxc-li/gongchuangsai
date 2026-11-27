#ifndef __IMU_H
#define __IMU_H

/**
 * @file imu.h
 * @brief WIT IMU 初始化和姿态读取接口。
 */

void imu_init();

/**
 * @brief 读取最近一帧加速度、角速度和角度。
 * @param fAcc 三轴加速度。
 * @param fGyro 三轴角速度。
 * @param fAngle 三轴角度，其中 fAngle[2] 为航向角。
 */
void imu_scan(float* fAcc,float* fGyro,float* fAngle);

/**
 * @brief 调试用：直接返回最近一帧的 Yaw 角，单位：度。
 */
float imu_get_yaw_deg(void);

void Uart2Send(unsigned char *p_data, unsigned int uiSize);
void Usart2Init(unsigned int uiBaud);

#endif
