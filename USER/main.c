#include "stm32f4xx.h"
#include "delay.h"
#include "board.h"
#include "can.h"
#include "imu.h"
#include "LED.h"
#include "swith.h"
#include "path_chassis.h"
#include "path_player.h"
#include "path_scheduler.h"
#include "motor_feedback.h"
#include "path_task_156_123_516_231.h"
#include "debug_console.h"
#include "debug_log.h"
#include "debug_drive.h"
#include "calib_drive.h"

/**
 * @file main.cc
 * @brief 工程主入口：完成初始化、等待启动条件并运行固定周期路径播放。
 */

/**
 * @brief 初始化系统时钟、CAN、IMU、定时器、底盘和路径控制器。
 */
static void System_ClockAndHardwareInit(void)
{
    delay_init(168);
    board_init();
    LED_Init();
    Swith_Init();
    imu_init();
    PathScheduler_Init();
    Chassis_Init();
    PathPlayer_Init();
    DebugConsole_Init();
}

#if !DEBUG_ODOM_MODE && !DEBUG_DRIVE_TEST && !DEBUG_CALIB_TEST
static void WaitForStartSwitch(void)
{
    /* PC9 输入为高电平时等待；拉低后进入启动流程。 */
    while (swith_out() == 1)
    {
        /* 等待期间允许串口调试命令（jog/stat/stop 等）。 */
        DebugConsole_Poll();
        /* 等待期间持续查询电机位置，但不输出底盘速度。 */
        MotorFeedback_RequestAll();
        CAN_TxFlush(5U);
        delay_ms(20);
        MotorFeedback_Process();
        LED_Toggle2();
        delay_ms(30);
    }
}

static void WaitForMotorFeedback(void)
{
    /* X/Y 位置闭环必须有完整的四轮位置反馈，否则禁止启动底盘。 */
    while (!MotorFeedback_IsFresh())
    {
        DebugConsole_Poll();
        MotorFeedback_RequestAll();
        CAN_TxFlush(5U);
        delay_ms(20);
        MotorFeedback_Process();
        LED_Toggle2();
        delay_ms(80);
    }
}
#endif

#if !DEBUG_AUTO_WHEEL_TEST && !DEBUG_ODOM_MODE && !DEBUG_DRIVE_TEST && !DEBUG_CALIB_TEST
static void ShowFinishedState(void)
{
    uint8_t stop_retry = 0U;

    /* 路径播放结束后持续维护 CAN，并周期性重发立即停止命令。 */
    while (1)
    {
        DebugConsole_Poll();
        CAN_TxPoll();
        stop_retry++;
        if (stop_retry >= 4U)
        {
            stop_retry = 0U;
            Chassis_EmergencyStop();
        }
        LED_Toggle2();
        delay_ms(250);
    }
}
#endif

int main(void)
{
#if DEBUG_ODOM_MODE || DEBUG_DRIVE_TEST || DEBUG_CALIB_TEST
    uint8_t prev_switch;
    uint8_t current_switch;
#endif

    /* 初始化顺序不能随意调整：CAN 必须先于电机通信，IMU 必须先于路径控制。 */
    System_ClockAndHardwareInit();

#if DEBUG_AUTO_WHEEL_TEST
    /* PC9 仍是启动键：按下后自动逐个点动 ID1~ID4。 */
    while (1)
    {
        WaitForStartSwitch();
        WaitForMotorFeedback();
        DebugConsole_AutoWheelTest();

        /* 等 PC9 释放，避免按住时重复启动。 */
        while (swith_out() == 0)
        {
            DebugConsole_Poll();
            delay_ms(20);
        }
    }
#elif DEBUG_CALIB_TEST
    /* Build D：PC9 启动编译期配置的单步校准测试。 */
    Chassis_Enable(0U);
    prev_switch = swith_out();
    while (1)
    {
        DebugConsole_Poll();
        DebugConsole_OdomService();
        DebugLog_Service();
        CalibDrive_Update();

        current_switch = swith_out();
        if ((prev_switch == 1U) && (current_switch == 0U))
        {
            if (CalibDrive_IsActive())
            {
                CalibDrive_Abort();
            }
            else
            {
                CalibDrive_StartAuto();
            }
        }
        prev_switch = current_switch;
        delay_ms(20);
    }
#elif DEBUG_DRIVE_TEST
    /* Build C：PC9 启动 1 m 四角点位置闭环正方形测试，Flash 记录。 */
    Chassis_Enable(0U);
    prev_switch = swith_out();
    while (1)
    {
        DebugConsole_Poll();
        DebugConsole_OdomService();
        DebugLog_Service();
        DebugDrive_Update();
        CalibDrive_Update();

        current_switch = swith_out();
        if ((prev_switch == 1U) && (current_switch == 0U))
        {
            if (CalibDrive_IsActive())
            {
                CalibDrive_Abort();
            }
            else if (DebugDrive_IsActive())
            {
                DebugDrive_Abort();
            }
            else if (DebugLog_IsRunning())
            {
                DebugLog_Stop();
            }
            else
            {
                DebugDrive_Start();
            }
        }
        prev_switch = current_switch;
        delay_ms(20);
    }
#elif DEBUG_ODOM_MODE
    /* Build B：电机失能，手推里程计自检；PC9 下降沿清零。 */
    Chassis_Enable(0U);
    prev_switch = swith_out();
    while (1)
    {
        DebugConsole_Poll();
        DebugConsole_OdomService();
        DebugLog_Service();
        current_switch = swith_out();
        if ((prev_switch == 1U) && (current_switch == 0U))
        {
            if (DebugLog_IsRunning())
            {
                DebugLog_Stop();
            }
            else
            {
                DebugConsole_OdomZero();
                DebugLog_Clear();
                DebugLog_Start();
            }
        }
        prev_switch = current_switch;
        delay_ms(20);
    }
#else
    /* PC9 是原车启动开关：默认上拉为高电平，拉低后启动路径。 */
    WaitForStartSwitch();
    WaitForMotorFeedback();

    /* 锁定路径起点、IMU 基准航向和里程计基准位置。 */
    PathPlayer_Start();

    /* 先执行第 0 个路径点，再启动 20 ms 周期调度器。 */
    PathPlayer_Update((float)PATH_POINT_DT_MS / 1000.0f);
    PathScheduler_Start(); // 启动定时器7，开启20Ms中断一次

    /* 每次 TIM7 节拍执行一次完整控制周期。 */
    while (PathPlayer_IsRunning())
    {
        /* 路径运行期间允许 stat/stop，jog 会被拒绝。 */
        DebugConsole_Poll();
        /* 实时控制路径（速度命令、位置查询命令）只入队；这里利用空闲时间持续填充 CAN 发送邮箱。 */
        CAN_TxPoll();
        if (PathScheduler_TakeTick())
        {
            PathPlayer_Update((float)PATH_POINT_DT_MS / 1000.0f);
        }
    }

    /* 路径结束后停止节拍，并再次向底盘发送零速度。 */
    PathScheduler_Stop();
    PathPlayer_Stop();
    ShowFinishedState();
#endif
}
