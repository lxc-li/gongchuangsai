#include "path_chassis.h"
#include "Emm_V5.h"
#include "can.h"
#include "delay.h"

/**
 * @file path_chassis.c
 * @brief 四轮底盘逆运动学和 ZDT 电机速度输出。
 */

/* 运行时可调的电机加速度档位（自转测试可临时提高，默认 PATH_MOTOR_ACC）。 */
static uint8_t s_motor_acc = PATH_MOTOR_ACC;

void Chassis_SetAcceleration(uint8_t acc)
{
    s_motor_acc = acc;
}

/**
 * @brief 对单个轮速执行最大 RPM 限幅。
 */
static int32_t Chassis_ClampMotor(float value)
{
    if (value > PATH_MOTOR_MAX_RPM)
    {
        return PATH_MOTOR_MAX_RPM;
    }
    if (value < -PATH_MOTOR_MAX_RPM)
    {
        return -PATH_MOTOR_MAX_RPM;
    }
    return (int32_t)value;
}

/**
 * @brief 向一个 ZDT 电机发送带方向的转速命令。
 * @param reverse 为 1 时表示该电机安装方向与逻辑方向相反。
 */
static void Chassis_ApplyMotor(uint8_t address, uint8_t reverse, int32_t speed)
{
    uint16_t magnitude;
    uint8_t direction;

    if (speed >= 0)
    {
        direction = reverse ? 1 : 0;
        magnitude = (uint16_t)speed;
    }
    else
    {
        direction = reverse ? 0 : 1;
        magnitude = (uint16_t)(-speed);
    }
    Emm_V5_Vel_Control(address, direction, magnitude, s_motor_acc, false);//电机地址 方向 速度 加速度 多机同步标志
}

void Chassis_Enable(uint8_t enable)
{
    /* 依次使能或关闭四个电机，短延时用于保证 CAN 命令顺序。 */
    uint8_t address;

    for (address = 1; address <= 4; address++)
    {
        Emm_V5_En_Control(address, enable ? true : false, false);
        CAN_TxPoll();
        delay_ms(5);
    }
    CAN_TxFlush(5U);
}

void Chassis_Init(void)
{
    /* 上电后先使能电机，再主动发送零速度。 */
    Chassis_Enable(1);
    Chassis_Stop();
}

void Chassis_CalculateWheelRpm(
    float vx_rpm,
    float vy_rpm,
    float omega_rpm,
    int32_t wheel_rpm[PATH_WHEEL_COUNT]
)
{
    if (wheel_rpm == 0)
    {
        return;
    }

    /*
     * 保留原 yyb_move.c 中已经验证的轮速组合关系：
     * wheel_rpm[0] = +vx + vy - omega
     * wheel_rpm[1] = -vx + vy + omega
     * wheel_rpm[2] = -vx + vy - omega
     * wheel_rpm[3] = +vx + vy + omega
     */
    //单轮的轮速
    wheel_rpm[0] = Chassis_ClampMotor(vx_rpm + vy_rpm - omega_rpm);  //对单个轮速执行最大 RPM 限幅。
    wheel_rpm[1] = Chassis_ClampMotor(-vx_rpm + vy_rpm + omega_rpm);
    wheel_rpm[2] = Chassis_ClampMotor(-vx_rpm + vy_rpm - omega_rpm);
    wheel_rpm[3] = Chassis_ClampMotor(vx_rpm + vy_rpm + omega_rpm);
}

void Chassis_ApplyWheelRpm(const int32_t wheel_rpm[PATH_WHEEL_COUNT])
{
    if (wheel_rpm == 0)
    {
        return;
    }

    /* 逻辑轮序与物理电机地址之间保留原工程的映射关系。 */
    Chassis_ApplyMotor(2, 0, wheel_rpm[0]);
    Chassis_ApplyMotor(1, 1, wheel_rpm[1]);
    Chassis_ApplyMotor(3, 0, wheel_rpm[2]);
    Chassis_ApplyMotor(4, 1, wheel_rpm[3]);
}

void Chassis_SetBodyVelocity(float vx_rpm, float vy_rpm, float omega_rpm)
{
    int32_t wheel_rpm[PATH_WHEEL_COUNT];

    Chassis_CalculateWheelRpm(vx_rpm, vy_rpm, omega_rpm, wheel_rpm);
    Chassis_ApplyWheelRpm(wheel_rpm);
}

void Chassis_Stop(void)
{
    /* 零速度命令仍经过相同运动学路径，确保停车逻辑一致。 */
    Chassis_SetBodyVelocity(0.0f, 0.0f, 0.0f);
    CAN_TxFlush(5U);
}

void Chassis_EmergencyStop(void)
{
    uint8_t address;

    /* 丢弃队列里积压的旧速度帧，避免停止帧被拒绝或旧速度被延迟发出。 */
    CAN_ResetTxQueue();
    for (address = 1U; address <= 4U; address++)
    {
        Emm_V5_Stop_Now(address, false);
        CAN_TxPoll();
    }
    CAN_TxFlush(20U);
}
