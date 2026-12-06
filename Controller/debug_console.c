#include "debug_console.h"
#include "Serial.h"
#include "path_player.h"
#include "path_chassis.h"
#include "path_odometry.h"
#include "debug_log.h"
#include "debug_drive.h"
#include "calib_drive.h"
#include "path_task_156_123_516_231.h"
#if PATH_USE_S_TEST
#include "path_task_s_test.h"
#endif
#include "motor_feedback.h"
#include "Emm_V5.h"
#include "can.h"
#include "imu.h"
#include "delay.h"
#include <string.h>
#include <stdio.h>

/**
 * @file debug_console.c
 * @brief 调试控制台：串口命令、状态打印和单轮点动。
 *
 * 本模块只在等待/调试阶段使用；正常路径逻辑保持不变。
 */

#define DBG_JOG_ACC          100U
#define DBG_JOG_MAX_RPM      30
#define DBG_JOG_MAX_MS       5000
#define DBG_STAT_PERIOD_MS   200U

static uint8_t s_stat_on = 0U;
static uint32_t s_last_stat_ms = 0U;
static volatile uint8_t s_in_jog = 0U;
static volatile uint8_t s_jog_abort = 0U;
static uint8_t s_odom_srv_on = 0U;

static void DebugConsole_PrintHelp(void);
static void DebugConsole_PrintStat(void);
static void DebugConsole_StopAll(void);
static void DebugConsole_DoJog(int32_t id, int32_t rpm, int32_t ms);
static void DebugConsole_JogPoll(void);
static void DebugConsole_HandleLine(char *line);
static uint8_t DebugConsole_HandleCalib(char *line);
static void DebugConsole_Tick(void);

static int32_t DebugConsole_Abs32(int32_t value)
{
    return (value < 0) ? -value : value;
}

void DebugConsole_Init(void)
{
    Serial_InitDebug(115200U);
    s_stat_on = 0U;
    s_last_stat_ms = 0U;
    s_in_jog = 0U;
    s_jog_abort = 0U;

    Serial_DebugPrintf("\r\n[DBG] chassis debug console, UART5 115200 8N1 (PC12 TX / PD2 RX)\r\n");
#if PATH_USE_S_TEST
    Serial_DebugPrintf("[DBG] PATH TEST: S FILE = SQUARE, points=%u time=%lu ms\r\n",
        (unsigned)PATH_S_POINT_COUNT,
        (unsigned long)PATH_S_TOTAL_TIME_MS);
#endif
#if DEBUG_AUTO_WHEEL_TEST
    Serial_DebugPrintf("[DBG] PC9 low -> AUTO wheel ID test (ID1..4 +5/-5 RPM)\r\n");
#elif DEBUG_CALIB_TEST
    Serial_DebugPrintf("[DBG] CALIB AUTO: PC9 -> mode=%u distance=%ld speed=%ld turn=%ld\r\n",
        (unsigned)CALIB_AUTO_TEST_MODE,
        (long)(int32_t)CALIB_AUTO_DISTANCE_MM,
        (long)(int32_t)CALIB_AUTO_SPEED_MM_S,
        (long)(int32_t)CALIB_AUTO_TURN_DEG);
    Serial_DebugPrintf("[DBG] connect UART5 after run: calib stat / log dump 1\r\n");
#elif DEBUG_DRIVE_TEST
    Serial_DebugPrintf("[DBG] DRIVE TEST: PC9 -> square position loop\r\n");
    Serial_DebugPrintf("[DBG] calibration: calib fwd|back|left|right|turn ...\r\n");
#elif DEBUG_ODOM_MODE
    Serial_DebugPrintf("[DBG] ODOM MODE: motors disabled, PC9 or 'odom zero' clears\r\n");
    Serial_DebugPrintf("[DBG] push car by hand, then 'odom stat' or 'stat on'\r\n");
#else
    Serial_DebugPrintf("[DBG] PC9 low -> normal path playback\r\n");
#endif
    Serial_DebugPrintf("[DBG] wheels off ground. type help\r\n");
}

void DebugConsole_Poll(void)
{
    char line[80];

    if (Serial_DebugReadLine(line, sizeof(line)))
    {
        DebugConsole_HandleLine(line);
    }
    DebugConsole_Tick();
}

static void DebugConsole_PrintHelp(void)
{
    Serial_DebugPrintf("help\r\n");
    Serial_DebugPrintf("  stat | stat on | stat off   show status / periodic 5Hz\r\n");
    Serial_DebugPrintf("  enable | disable            motor enable / free wheels\r\n");
    Serial_DebugPrintf("  jog <id 1-4> <rpm -30..30> <ms 100-5000>\r\n");
    Serial_DebugPrintf("  stop                        stop path and all motors\r\n");
    Serial_DebugPrintf("  yaw                         print raw IMU yaw (deg x100)\r\n");
    Serial_DebugPrintf("  odom zero|start|stop|stat   odometry service / status\r\n");
    Serial_DebugPrintf("  set wheel <mm>              set runtime wheel diameter\r\n");
    Serial_DebugPrintf("  set odomsign <1|-1>         set odometry forward sign\r\n");
    Serial_DebugPrintf("  show cal                    show runtime calibration\r\n");
    Serial_DebugPrintf("  log clear|start|stop|info   flash log control\r\n");
    Serial_DebugPrintf("  log dump [stride]           dump flash log as CSV\r\n");
    Serial_DebugPrintf("  calib fwd|back|left|right <mm> [speed mm/s]\r\n");
    Serial_DebugPrintf("  calib turn <deg> | calib stop | calib stat\r\n");
    Serial_DebugPrintf("  during jog: only stop / stat\r\n");
}

static void DebugConsole_PrintStat(void)
{
    int32_t pos[MOTOR_FEEDBACK_COUNT];
    uint8_t ages[MOTOR_FEEDBACK_COUNT];
    uint8_t mask = 0U;
    int32_t yaw100;
    int32_t cur10;
    int32_t tgt10;
    int32_t yerr10;
    int32_t px;
    int32_t py;
    int32_t perr;
    int32_t vx10;
    int32_t vy10;
    int32_t w10;
    uint32_t path_ms;

    MotorFeedback_GetPositions(pos);
    MotorFeedback_GetDebug(&mask, ages);

    yaw100 = (int32_t)(imu_get_yaw_deg() * 100.0f);
    cur10 = (int32_t)(g_dbg_heading_current_deg * 10.0f);
    tgt10 = (int32_t)(g_dbg_heading_target_deg * 10.0f);
    yerr10 = (int32_t)(g_path_yaw_error_deg * 10.0f);
    px = (int32_t)g_odom_x_mm;
    py = (int32_t)g_odom_y_mm;
    perr = (int32_t)g_path_position_error_mm;
    vx10 = (int32_t)(g_path_vx_cmd * 10.0f);
    vy10 = (int32_t)(g_path_vy_cmd * 10.0f);
    w10 = (int32_t)(g_path_omega_cmd * 10.0f);
#if PATH_USE_S_TEST
    path_ms = (uint32_t)g_path_index * (uint32_t)PATH_S_POINT_DT_MS;
#else
    path_ms = (uint32_t)g_path_index * (uint32_t)PATH_POINT_DT_MS;
#endif

    Serial_DebugPrintf("IDX=%u T=%lu RUN=%u ODOM=%ld,%ld ERR=%ld YAW100=%ld CUR10=%ld TGT10=%ld YERR10=%ld\r\n",
        (unsigned)g_path_index,
        (unsigned long)path_ms,
        (unsigned)PathPlayer_IsRunning(),
        (long)px,
        (long)py,
        (long)perr,
        (long)yaw100,
        (long)cur10,
        (long)tgt10,
        (long)yerr10);
    Serial_DebugPrintf("P1=%ld P2=%ld P3=%ld P4=%ld MASK=%02X AGE=%u,%u,%u,%u\r\n",
        (long)pos[0],
        (long)pos[1],
        (long)pos[2],
        (long)pos[3],
        (unsigned)mask,
        (unsigned)ages[0],
        (unsigned)ages[1],
        (unsigned)ages[2],
        (unsigned)ages[3]);
    Serial_DebugPrintf("VX10=%ld VY10=%ld W10=%ld FB=%u CANBAD=%u REJ=%lu TO=%lu\r\n",
        (long)vx10,
        (long)vy10,
        (long)w10,
        (unsigned)g_motor_feedback_ok,
        (unsigned)CAN_TxGetBadPeriods(),
        (unsigned long)CAN_TxGetRejectedCount(),
        (unsigned long)CAN_TxGetTimeoutCount());
}

static void DebugConsole_StopAll(void)
{
    if (CalibDrive_IsActive())
    {
        CalibDrive_Abort();
    }
    if (PathPlayer_IsRunning())
    {
        PathPlayer_Stop();
    }
    Chassis_EmergencyStop();
}

uint8_t DebugConsole_OdomZero(void)
{
    int32_t positions[MOTOR_FEEDBACK_COUNT];
    uint8_t valid;

    Chassis_Enable(0U);
    MotorFeedback_RequestAll();
    CAN_TxFlush(20U);
    delay_ms(20U);
    MotorFeedback_RequestAll();
    CAN_TxFlush(20U);
    MotorFeedback_Process();
    valid = MotorFeedback_GetPositions(positions);

    if (!valid)
    {
        Serial_DebugPrintf("ERR odom zero: feedback not valid\r\n");
        return 0U;
    }

    PathOdometry_Reset(positions, 0.0f, 0.0f, imu_get_yaw_deg(), 1U);
    g_odom_x_mm = 0.0f;
    g_odom_y_mm = 0.0f;
    s_odom_srv_on = 1U;
    Serial_DebugPrintf("ODOM ZERO. push by hand; 'odom stat' or 'stat on'\r\n");
    return 1U;
}

void DebugConsole_OdomService(void)
{
    int32_t positions[MOTOR_FEEDBACK_COUNT];
    uint8_t valid;
    float odom_x;
    float odom_y;

    if (s_odom_srv_on == 0U)
    {
        return;
    }

    MotorFeedback_RequestAll();
    CAN_TxFlush(5U);
    MotorFeedback_Process();
    valid = MotorFeedback_GetPositions(positions);
    if (!valid)
    {
        return;
    }

    PathOdometry_Update(positions, 1U, imu_get_yaw_deg());
    PathOdometry_GetPose(&odom_x, &odom_y, 0);
    g_odom_x_mm = odom_x;
    g_odom_y_mm = odom_y;
}

void DebugConsole_OdomStat(void)
{
    int32_t ds10[4];
    int32_t body_dx10;
    int32_t body_dy10;
    int32_t wheel_d10;
    int32_t sign100;
    uint8_t i;

    for (i = 0U; i < 4U; i++)
    {
        ds10[i] = (int32_t)(g_dbg_odom_ds_mm[i] * 10.0f);
    }
    body_dx10 = (int32_t)(g_dbg_odom_body_dx_mm * 10.0f);
    body_dy10 = (int32_t)(g_dbg_odom_body_dy_mm * 10.0f);
    wheel_d10 = (int32_t)(g_cal_wheel_d_mm * 10.0f);
    sign100 = (int32_t)(g_cal_odom_forward_sign * 100.0f);

    Serial_DebugPrintf("ODOM X=%ld Y=%ld SERVO=%u WHEEL_D10=%ld SIGN100=%ld\r\n",
        (long)(int32_t)g_odom_x_mm,
        (long)(int32_t)g_odom_y_mm,
        (unsigned)s_odom_srv_on,
        (long)wheel_d10,
        (long)sign100);
    Serial_DebugPrintf("DS10 ID1=%ld ID2=%ld ID3=%ld ID4=%ld BODY_DX10=%ld BODY_DY10=%ld\r\n",
        (long)ds10[0],
        (long)ds10[1],
        (long)ds10[2],
        (long)ds10[3],
        (long)body_dx10,
        (long)body_dy10);
}

static void DebugConsole_JogPoll(void)
{
    char line[80];

    while (Serial_DebugReadLine(line, sizeof(line)))
    {
        if (strcmp(line, "stop") == 0)
        {
            s_jog_abort = 1U;
        }
        else if (strcmp(line, "stat") == 0)
        {
            DebugConsole_PrintStat();
        }
        else if (strcmp(line, "help") == 0)
        {
            Serial_DebugPrintf("JOG BUSY: only stop / stat\r\n");
        }
        else
        {
            Serial_DebugPrintf("JOG BUSY: only stop / stat\r\n");
        }
    }
}

static void DebugConsole_JogMeasure(
    int32_t id,
    int32_t rpm,
    int32_t ms,
    int32_t *before,
    int32_t *after,
    int32_t *delta,
    uint8_t *mask,
    uint8_t ages[MOTOR_FEEDBACK_COUNT]
)
{
    int32_t positions[MOTOR_FEEDBACK_COUNT];
    uint8_t local_mask = 0U;
    uint8_t local_ages[MOTOR_FEEDBACK_COUNT];
    uint8_t dir;
    uint16_t magnitude;
    uint32_t elapsed_ms;
    uint32_t since_req_ms;
    uint8_t i;

    DebugConsole_StopAll();
    Chassis_Enable(1U);

    MotorFeedback_RequestAll();
    CAN_TxFlush(20U);
    delay_ms(20U);
    MotorFeedback_RequestAll();
    CAN_TxFlush(20U);
    MotorFeedback_Process();
    MotorFeedback_GetPositions(positions);

    *before = positions[id - 1];

    dir = (rpm >= 0) ? 0U : 1U;
    magnitude = (uint16_t)DebugConsole_Abs32(rpm);
    s_jog_abort = 0U;
    s_in_jog = 1U;

    Emm_V5_Vel_Control((uint8_t)id, dir, magnitude, DBG_JOG_ACC, false);
    CAN_TxPoll();
    CAN_TxFlush(5U);

    /*
     * 不在这里使用 DWT 毫秒差：32 位 CYCCNT 约 25.6 s 回绕，
     * (now - start) 跨回绕会变成巨大值，导致点动提前退出。
     * 用 5 ms 循环计数，避免回绕。
     */
    elapsed_ms = 0U;
    since_req_ms = 0U;
    while ((s_jog_abort == 0U) && (elapsed_ms < (uint32_t)ms))
    {
        delay_ms(5U);
        elapsed_ms += 5U;
        since_req_ms += 5U;
        CAN_TxPoll();

        if (since_req_ms >= 20U)
        {
            MotorFeedback_RequestAll();
            CAN_TxFlush(2U);
            MotorFeedback_Process();
            since_req_ms = 0U;
        }

        DebugConsole_JogPoll();
    }

    Emm_V5_Stop_Now((uint8_t)id, false);
    CAN_TxPoll();
    CAN_TxFlush(20U);
    s_in_jog = 0U;

    delay_ms(20U);
    MotorFeedback_RequestAll();
    CAN_TxFlush(20U);
    MotorFeedback_Process();
    MotorFeedback_GetPositions(positions);
    MotorFeedback_GetDebug(&local_mask, local_ages);

    *after = positions[id - 1];
    *delta = *after - *before;
    if (mask != 0)
    {
        *mask = local_mask;
    }
    if (ages != 0)
    {
        for (i = 0U; i < MOTOR_FEEDBACK_COUNT; i++)
        {
            ages[i] = local_ages[i];
        }
    }
}

static void DebugConsole_DoJog(int32_t id, int32_t rpm, int32_t ms)
{
    int32_t before;
    int32_t after;
    int32_t delta;
    uint8_t ages[MOTOR_FEEDBACK_COUNT];
    uint8_t mask = 0U;

    DebugConsole_JogMeasure(id, rpm, ms, &before, &after, &delta, &mask, ages);

    Serial_DebugPrintf("JOG id=%ld rpm=%ld ms=%ld abort=%u\r\n",
        (long)id, (long)rpm, (long)ms, (unsigned)s_jog_abort);
    Serial_DebugPrintf("  before=%ld after=%ld delta=%ld mask=%02X age=%u,%u,%u,%u\r\n",
        (long)before,
        (long)after,
        (long)delta,
        (unsigned)mask,
        (unsigned)ages[0],
        (unsigned)ages[1],
        (unsigned)ages[2],
        (unsigned)ages[3]);
}

void DebugConsole_AutoWheelTest(void)
{
    int32_t plus_delta[MOTOR_FEEDBACK_COUNT] = {0, 0, 0, 0};
    int32_t minus_delta[MOTOR_FEEDBACK_COUNT] = {0, 0, 0, 0};
    uint8_t ages[MOTOR_FEEDBACK_COUNT][MOTOR_FEEDBACK_COUNT];
    uint8_t mask[MOTOR_FEEDBACK_COUNT] = {0U, 0U, 0U, 0U};
    uint8_t measured[MOTOR_FEEDBACK_COUNT] = {0U, 0U, 0U, 0U};
    int32_t before;
    int32_t after;
    int32_t delta;
    int32_t id;

    Serial_DebugPrintf("\r\nAUTO WHEEL TEST START (PC9)\r\n");
    Serial_DebugPrintf("EXPECT |delta| ~10922 for 5 RPM x 2 s (65536/rev)\r\n");
    s_jog_abort = 0U;

    for (id = 1; id <= 4; id++)
    {
        Serial_DebugPrintf("AUTO ID=%ld +5RPM 2s ... watch wheel\r\n", (long)id);
        DebugConsole_JogMeasure(id, 5, 2000, &before, &after, &delta,
            &mask[id - 1], ages[id - 1]);
        plus_delta[id - 1] = delta;
        if (s_jog_abort)
        {
            break;
        }

        delay_ms(300U);
        Serial_DebugPrintf("AUTO ID=%ld -5RPM 2s ...\r\n", (long)id);
        DebugConsole_JogMeasure(id, -5, 2000, &before, &after, &delta,
            &mask[id - 1], ages[id - 1]);
        minus_delta[id - 1] = delta;
        measured[id - 1] = 1U;

        Serial_DebugPrintf("AUTO ID=%ld PLUS=%ld MINUS=%ld MASK=%02X AGE=%u,%u,%u,%u\r\n",
            (long)id,
            (long)plus_delta[id - 1],
            (long)minus_delta[id - 1],
            (unsigned)mask[id - 1],
            (unsigned)ages[id - 1][0],
            (unsigned)ages[id - 1][1],
            (unsigned)ages[id - 1][2],
            (unsigned)ages[id - 1][3]);

        if (s_jog_abort)
        {
            break;
        }
        delay_ms(300U);
    }

    DebugConsole_StopAll();
    Serial_DebugPrintf("AUTO SUMMARY\r\n");
    for (id = 1; id <= 4; id++)
    {
        if (measured[id - 1])
        {
            Serial_DebugPrintf("  ID%ld PLUS=%ld MINUS=%ld\r\n",
                (long)id,
                (long)plus_delta[id - 1],
                (long)minus_delta[id - 1]);
        }
    }
    Serial_DebugPrintf("AUTO DONE abort=%u. release PC9, press again to repeat\r\n",
        (unsigned)s_jog_abort);
}

static uint8_t DebugConsole_HandleCalib(char *line)
{
    long distance_mm;
    long speed_mm_s;
    long angle_deg;
    int parsed;

    if ((strcmp(line, "calib") == 0) || (strcmp(line, "calib help") == 0))
    {
        Serial_DebugPrintf("calib fwd|back|left|right <100..3000 mm> [20..200 mm/s]\r\n");
        Serial_DebugPrintf("calib turn <-360..360 deg>\r\n");
        Serial_DebugPrintf("calib stop\r\n");
        Serial_DebugPrintf("calib stat\r\n");
        return 1U;
    }

    if (strcmp(line, "calib stat") == 0)
    {
        CalibDrive_PrintStatus();
        return 1U;
    }

    if (strcmp(line, "calib stop") == 0)
    {
        if (CalibDrive_IsActive())
        {
            CalibDrive_Abort();
        }
        else
        {
            Serial_DebugPrintf("CALIB IDLE\r\n");
        }
        return 1U;
    }

    if (strncmp(line, "calib fwd", 9) == 0)
    {
        speed_mm_s = 100L;
        parsed = sscanf(line, "calib fwd %ld %ld", &distance_mm, &speed_mm_s);
        if (parsed >= 1)
        {
            CalibDrive_StartLinear(CALIB_DIR_FORWARD,
                (float)distance_mm, (float)speed_mm_s);
        }
        return 1U;
    }

    if (strncmp(line, "calib back", 10) == 0)
    {
        speed_mm_s = 100L;
        parsed = sscanf(line, "calib back %ld %ld", &distance_mm, &speed_mm_s);
        if (parsed >= 1)
        {
            CalibDrive_StartLinear(CALIB_DIR_BACKWARD,
                (float)distance_mm, (float)speed_mm_s);
        }
        return 1U;
    }

    if (strncmp(line, "calib left", 10) == 0)
    {
        speed_mm_s = 100L;
        parsed = sscanf(line, "calib left %ld %ld", &distance_mm, &speed_mm_s);
        if (parsed >= 1)
        {
            CalibDrive_StartLinear(CALIB_DIR_LEFT,
                (float)distance_mm, (float)speed_mm_s);
        }
        return 1U;
    }

    if (strncmp(line, "calib right", 11) == 0)
    {
        speed_mm_s = 100L;
        parsed = sscanf(line, "calib right %ld %ld", &distance_mm, &speed_mm_s);
        if (parsed >= 1)
        {
            CalibDrive_StartLinear(CALIB_DIR_RIGHT,
                (float)distance_mm, (float)speed_mm_s);
        }
        return 1U;
    }

    if (strncmp(line, "calib turn", 10) == 0)
    {
        parsed = sscanf(line, "calib turn %ld", &angle_deg);
        if (parsed >= 1)
        {
            CalibDrive_StartTurn((float)angle_deg);
        }
        return 1U;
    }

    if (strncmp(line, "calib", 5) == 0)
    {
        Serial_DebugPrintf("ERR unknown calib command\r\n");
        return 1U;
    }

    return 0U;
}
static void DebugConsole_HandleLine(char *line)
{
    long id;
    long rpm;
    long ms;
    long value;

    if (line[0] == '\0')
    {
        return;
    }

    if (CalibDrive_IsActive())
    {
        if (strcmp(line, "stop") == 0)
        {
            CalibDrive_Abort();
        }
        else if (strcmp(line, "stat") == 0)
        {
            CalibDrive_PrintStatus();
        }
        else if (strcmp(line, "yaw") == 0)
        {
            Serial_DebugPrintf("YAW100=%ld\r\n",
                (long)(int32_t)(imu_get_yaw_deg() * 100.0f));
        }
        else
        {
            Serial_DebugPrintf("CALIB BUSY: stop / stat / yaw only\r\n");
        }
        return;
    }

    if (DebugDrive_IsActive())
    {
        if (strcmp(line, "stop") == 0)
        {
            DebugDrive_Abort();
        }
        else if (strcmp(line, "stat") == 0)
        {
            DebugConsole_PrintStat();
        }
        else
        {
            Serial_DebugPrintf("DRIVE BUSY: stop / stat only\r\n");
        }
        return;
    }

    if (DebugConsole_HandleCalib(line))
    {
        return;
    }

    if (strcmp(line, "help") == 0)
    {
        DebugConsole_PrintHelp();
    }
    else if (strcmp(line, "stat") == 0)
    {
        DebugConsole_PrintStat();
    }
    else if (strcmp(line, "stat on") == 0)
    {
        s_stat_on = 1U;
        s_last_stat_ms = Serial_DebugGetMs();
        DebugConsole_PrintStat();
    }
    else if (strcmp(line, "stat off") == 0)
    {
        s_stat_on = 0U;
        Serial_DebugPrintf("STAT OFF\r\n");
    }
    else if (strcmp(line, "enable") == 0)
    {
        Chassis_Enable(1U);
        Serial_DebugPrintf("MOTORS ENABLED\r\n");
    }
    else if (strcmp(line, "disable") == 0)
    {
        Chassis_Enable(0U);
        Serial_DebugPrintf("MOTORS DISABLED (free wheels)\r\n");
    }
    else if (strcmp(line, "stop") == 0)
    {
        DebugConsole_StopAll();
        Serial_DebugPrintf("STOP\r\n");
    }
    else if (strcmp(line, "yaw") == 0)
    {
        Serial_DebugPrintf("YAW100=%ld\r\n", (long)(int32_t)(imu_get_yaw_deg() * 100.0f));
    }
    else if (strcmp(line, "odom zero") == 0)
    {
        DebugConsole_OdomZero();
    }
    else if (strcmp(line, "odom start") == 0)
    {
        s_odom_srv_on = 1U;
        Serial_DebugPrintf("ODOM SERVICE ON\r\n");
    }
    else if (strcmp(line, "odom stop") == 0)
    {
        s_odom_srv_on = 0U;
        Serial_DebugPrintf("ODOM SERVICE OFF\r\n");
    }
    else if (strcmp(line, "odom stat") == 0)
    {
        DebugConsole_OdomStat();
    }
    else if (sscanf(line, "set wheel %ld", &value) == 1)
    {
        if ((value < 50L) || (value > 200L))
        {
            Serial_DebugPrintf("ERR wheel must be 50..200 mm\r\n");
            return;
        }
        g_cal_wheel_d_mm = (float)value;
        Serial_DebugPrintf("WHEEL_D=%ld mm (odom zero to apply cleanly)\r\n", (long)value);
    }
    else if (sscanf(line, "set odomsign %ld", &value) == 1)
    {
        if ((value != 1L) && (value != -1L))
        {
            Serial_DebugPrintf("ERR odomsign must be 1 or -1\r\n");
            return;
        }
        g_cal_odom_forward_sign = (float)value;
        Serial_DebugPrintf("ODOMSIGN=%ld\r\n", (long)value);
    }
    else if (strcmp(line, "show cal") == 0)
    {
        Serial_DebugPrintf("CAL wheel_d_mm=%ld odomsign=%ld\r\n",
            (long)(int32_t)g_cal_wheel_d_mm,
            (long)(int32_t)g_cal_odom_forward_sign);
    }
    else if (strcmp(line, "log clear") == 0)
    {
        DebugLog_Clear();
    }
    else if (strcmp(line, "log start") == 0)
    {
        DebugLog_Start();
    }
    else if (strcmp(line, "log stop") == 0)
    {
        DebugLog_Stop();
    }
    else if (strcmp(line, "log info") == 0)
    {
        DebugLog_Info();
    }
    else if (strncmp(line, "log dump", 8) == 0)
    {
        if (sscanf(line, "log dump %ld", &value) != 1)
        {
            value = 1L;
        }
        if (value < 1L)
        {
            value = 1L;
        }
        if (value > 1000L)
        {
            value = 1000L;
        }
        DebugLog_Dump((uint16_t)value);
    }
    else if (sscanf(line, "jog %ld %ld %ld", &id, &rpm, &ms) == 3)
    {
        if ((id < 1L) || (id > 4L))
        {
            Serial_DebugPrintf("ERR id must be 1..4\r\n");
            return;
        }
        if ((rpm == 0L) || (DebugConsole_Abs32((int32_t)rpm) > DBG_JOG_MAX_RPM))
        {
            Serial_DebugPrintf("ERR rpm must be -30..30, not 0\r\n");
            return;
        }
        if ((ms < 100L) || (ms > DBG_JOG_MAX_MS))
        {
            Serial_DebugPrintf("ERR ms must be 100..5000\r\n");
            return;
        }
        if (PathPlayer_IsRunning())
        {
            Serial_DebugPrintf("ERR path running, send stop first\r\n");
            return;
        }
        DebugConsole_DoJog((int32_t)id, (int32_t)rpm, (int32_t)ms);
    }
    else
    {
        Serial_DebugPrintf("ERR unknown command: %s\r\n", line);
        Serial_DebugPrintf("type help\r\n");
    }
}

static void DebugConsole_Tick(void)
{
    uint32_t now_ms;

    if (s_stat_on == 0U)
    {
        return;
    }
    now_ms = Serial_DebugGetMs();
    if ((uint32_t)(now_ms - s_last_stat_ms) >= DBG_STAT_PERIOD_MS)
    {
        s_last_stat_ms = now_ms;
        DebugConsole_PrintStat();
    }
}
