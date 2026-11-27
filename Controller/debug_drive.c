/**
 * @file debug_drive.c
 * @brief PC9 自动正方形位置闭环测试。
 *
 * 当前测试由四个角点组成一个正方形：
 *   P1 -> P2 -> P3 -> P4 -> P1 航向
 *
 * 控制链路：
 *   1. 四轮 S_CPOS 编码值 -> 轮式里程计 -> 实时 X/Y 位置；
 *   2. 目标角点 - 实时位置 -> 二维位置控制器 -> 地图坐标速度；
 *   3. 地图坐标速度按 IMU 航向旋转到底盘坐标；
 *   4. 底盘速度换算为 RPM 后分配给四个 ZDT 电机；
 *   5. IMU Yaw + 航向 PID 同时负责直行保向和原地 90° 转向。
 *
 * 注意：
 *   - 底盘代码坐标：+Y 为车头前进，+X 为车体横移；
 *   - 地图坐标原点由 DebugConsole_OdomZero() 在启动时建立；
 *   - 位置闭环控制的是“里程计估算位置”，不是外部绝对定位；
 *   - 若轮子打滑，编码器仍会累计位移，因此里程计会有累计误差。
 */

#include "debug_drive.h"
#include "debug_console.h"
#include "debug_log.h"
#include "path_chassis.h"
#include "path_player.h"
#include "path_pid.h"
#include "Serial.h"
#include "can.h"
#include "imu.h"
#include <math.h>

/*
 * ============================================================================
 * 正方形测试参数
 * ============================================================================
 */

/*
 * 正方形边长，单位：mm。
 * 当前设置为 1500 mm，即每边 1.5 m。
 * 四个角点坐标会直接根据该值生成。
 */
#define SQUARE_SIDE_MM                 1500.0f

/* 每次到角点后原地转向的角度，单位：度。正方形每角为 90°。 */
#define SQUARE_TURN_DEG                90.0f

/*
 * 转向方向。
 * -1.0f：目标航向递减，通常对应右转；
 * +1.0f：目标航向递增，通常对应左转。
 * 如果实车转向方向与预期相反，只修改该符号即可。
 */
#define SQUARE_TURN_DIRECTION          (-1.0f)

/* 航向误差小于该值时，认为 90° 转向完成，单位：度。 */
#define SQUARE_TURN_TOLERANCE_DEG      1.2f

/*
 * ============================================================================
 * X/Y 位置闭环参数
 * ============================================================================
 */

/* 位置环比例增益。误差单位 mm，输出速度单位 mm/s。 */
#define SQUARE_POS_KP                  1.0f

/* 位置环积分增益。当前为 0，因此实际是纯 P 位置闭环。 */
#define SQUARE_POS_KI                  0.0f

/* 位置环积分限幅。KI=0 时该项暂不产生作用。 */
#define SQUARE_POS_I_LIMIT             0.0f

/*
 * 位置环输出的平移速度向量限幅，单位：mm/s。
 * 该限制作用在 sqrt(vx^2 + vy^2) 上，不会改变速度方向。
 */
#define SQUARE_POS_OUTPUT_LIMIT_MM_S   300.0f

/*
 * 到点判定半径，单位：mm。
 * 当前位置距离目标角点小于该值时，认为已经到达并停车。
 */
#define SQUARE_ARRIVE_MM               15.0f

/*
 * ============================================================================
 * 状态机超时与保护参数
 * ============================================================================
 */

/* 到达角点并停车后，等待一段时间再开始原地转向，单位：ms。 */
#define SQUARE_PAUSE_MS                500U

/* 单条边移动到目标角点的最大允许时间，单位：ms。 */
#define SQUARE_MOVE_TIMEOUT_MS         20000U

/* 单次原地转向的最大允许时间，单位：ms。 */
#define SQUARE_TURN_TIMEOUT_MS         8000U

/* 连续多久没有明显接近目标，判定为堵转，单位：ms。 */
#define SQUARE_STALL_MS                2000U

/* 连续 SQUARE_STALL_MS 时间内，目标距离至少需要缩短该值，单位：mm。 */
#define SQUARE_STALL_MM                5.0f

/*
 * ============================================================================
 * IMU 航向 PID 参数
 * ============================================================================
 */

/* 航向 PID 比例增益。输入为角度误差，输出为差速 RPM。 */
#define DRIVE_YAW_KP                   2.0f

/* 航向 PID 积分增益。当前为 0。 */
#define DRIVE_YAW_KI                   0.0f

/* 航向 PID 微分增益。当前为 0。 */
#define DRIVE_YAW_KD                   0.0f

/* 航向 PID 积分限幅。KI=0 时暂不产生作用。 */
#define DRIVE_YAW_I_LIMIT              0.0f

/* 航向 PID 输出的 omega RPM 限幅。 */
#define DRIVE_YAW_OUTPUT_LIMIT         30.0f

/* 圆周率，用于角度和弧度转换。 */
#define DRIVE_PI                       3.14159265358979323846f

/* 角度转弧度系数。 */
#define DRIVE_DEG_TO_RAD               (DRIVE_PI / 180.0f)

/*
 * 正方形测试状态机。
 */
typedef enum
{
    /* 空闲状态，等待 PC9 启动。 */
    DRIVE_IDLE = 0,

    /* 正在使用 X/Y 位置闭环驶向当前目标角点。 */
    DRIVE_SQUARE_MOVE,

    /* 已到达角点，短暂停车并等待开始转向。 */
    DRIVE_SQUARE_PAUSE,

    /* 原地转向下一个边的目标航向。 */
    DRIVE_SQUARE_TURN,

    /* 四个角点和四次转向全部完成。 */
    DRIVE_DONE
} DebugDriveState_t;

/* 当前状态机状态。 */
static DebugDriveState_t s_state = DRIVE_IDLE;

/* 当前状态已经持续的时间，单位：ms。Update 每 20 ms 增加一次。 */
static uint32_t s_state_ms = 0U;

/* 堵转检测中，距离目标没有明显缩短的累计时间，单位：ms。 */
static uint32_t s_progress_ms = 0U;

/* 本次移动过程中，距离目标角点的最近距离，单位：mm。 */
static float s_best_distance_mm = 0.0f;

/* 启动时记录的里程计起点 X/Y，用于最后计算闭合误差。 */
static float s_start_x = 0.0f;
static float s_start_y = 0.0f;

/* 当前目标角点的地图坐标，单位：mm。 */
static float s_target_x_mm = 0.0f;
static float s_target_y_mm = 0.0f;

/* 启动时的 IMU Yaw，用作正方形坐标系的基准航向，单位：度。 */
static float s_base_yaw_deg = 0.0f;

/* 当前目标航向，单位：度。 */
static float s_target_yaw_deg = 0.0f;

/* 当前正在前往的角点索引：0 对应 P1，3 对应 P4。 */
static uint8_t s_corner_index = 0U;

/* IMU 航向 PID 控制器状态。 */
static PathPid_t s_yaw_pid;

/* X/Y 二维位置控制器状态。 */
static PathPiVector_t s_position_pi;

/*
 * 四个角点在“启动车体坐标系”中的 X 坐标：
 *   P1=(0,L), P2=(L,L), P3=(L,0), P4=(0,0)
 */
static const float s_corner_local_x[4] =
{
    0.0f,
    SQUARE_SIDE_MM,
    SQUARE_SIDE_MM,
    0.0f
};

/*
 * 四个角点在“启动车体坐标系”中的 Y 坐标。
 * 底盘 +Y 是车头前进方向，因此第一目标 P1 在 +Y 方向。
 */
static const float s_corner_local_y[4] =
{
    SQUARE_SIDE_MM,
    SQUARE_SIDE_MM,
    0.0f,
    0.0f
};

/**
 * @brief 将角度归一化到 [-180, 180] 度。
 *
 * 航向误差跨越 ±180° 时，必须取最短角度差。
 * 例如 179° 到 -179° 的误差应为 +2°，而不是 -358°。
 */
static float DebugDrive_Wrap180(float angle)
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

/**
 * @brief 将启动时车体坐标系中的局部坐标转换到里程计地图坐标。
 *
 * 正方形角点是相对于启动朝向定义的，而里程计坐标以 IMU 世界航向
 * 为基准，因此需要用启动时的 Yaw 做一次旋转。
 */
static void DebugDrive_LocalToMap(float local_x, float local_y,
    float *map_x, float *map_y)
{
    float heading_rad = s_base_yaw_deg * DRIVE_DEG_TO_RAD;
    float c = cosf(heading_rad);
    float s = sinf(heading_rad);

    /* 标准二维旋转：局部坐标系 -> 里程计地图坐标系。 */
    *map_x = c * local_x - s * local_y;
    *map_y = s * local_x + c * local_y;
}

/**
 * @brief 向底盘发送零速度，并等待 CAN 发送队列清空。
 *
 * 这里的 CAN_TxFlush() 只保证零速度命令进入 CAN 总线，
 * 不保证电机机械上已经瞬间停止。
 */
static void DebugDrive_Stop(void)
{
    Chassis_Stop();
    CAN_TxFlush(20U);
}

/**
 * @brief 开始前往当前 corner_index 对应的目标角点。
 *
 * 函数会完成：
 *   1. 从局部坐标数组取得目标角点；
 *   2. 转换成里程计地图坐标；
 *   3. 计算本边目标航向；
 *   4. 复位位置和航向控制器；
 *   5. 进入 DRIVE_SQUARE_MOVE 状态。
 */
static void DebugDrive_BeginMove(void)
{
    float local_x = s_corner_local_x[s_corner_index];
    float local_y = s_corner_local_y[s_corner_index];

    /* 目标点从启动车体坐标系转换到里程计地图坐标系。 */
    DebugDrive_LocalToMap(local_x, local_y, &s_target_x_mm, &s_target_y_mm);

    /*
     * 每走完一条边，目标航向按转向方向旋转 90°。
     * corner_index=0 时保持 base_yaw，作为第一条边的方向。
     */
    s_target_yaw_deg = DebugDrive_Wrap180(
        s_base_yaw_deg + SQUARE_TURN_DIRECTION * SQUARE_TURN_DEG
        * (float)s_corner_index
    );

    /* 每条边开始时清除积分和上一周期误差，避免旧状态影响新边。 */
    PathPiVector_Reset(&s_position_pi);
    PathPid_Reset(&s_yaw_pid);

    /* 清零本状态的计时和保护变量。 */
    s_state_ms = 0U;
    s_progress_ms = 0U;

    /* 记录起始距离，供堵转检测判断距离是否在持续减小。 */
    s_best_distance_mm = sqrtf(
        (s_target_x_mm - g_odom_x_mm) * (s_target_x_mm - g_odom_x_mm)
        + (s_target_y_mm - g_odom_y_mm) * (s_target_y_mm - g_odom_y_mm)
    );

    /* 开始执行位置闭环移动。 */
    s_state = DRIVE_SQUARE_MOVE;

    Serial_DebugPrintf("MOVE corner %u/4 target=%ld,%ld yaw=%ld deg\r\n",
        (unsigned)(s_corner_index + 1U),
        (long)(int32_t)s_target_x_mm,
        (long)(int32_t)s_target_y_mm,
        (long)(int32_t)s_target_yaw_deg);
}

/**
 * @brief 到达一个角点后，准备原地转向下一条边的目标航向。
 */
static void DebugDrive_BeginTurn(void)
{
    /* 转向使用新的目标航向，先复位航向 PID 历史状态。 */
    PathPid_Reset(&s_yaw_pid);

    /*
     * 第一个角点转完后目标航向为 base-90°，
     * 第二个角点转完后为 base-180°，依次累加。
     */
    s_target_yaw_deg = DebugDrive_Wrap180(
        s_base_yaw_deg + SQUARE_TURN_DIRECTION * SQUARE_TURN_DEG
        * (float)(s_corner_index + 1U)
    );

    s_state_ms = 0U;
    s_state = DRIVE_SQUARE_TURN;

    Serial_DebugPrintf("TURN corner %u/4 target yaw=%ld deg\r\n",
        (unsigned)(s_corner_index + 1U),
        (long)(int32_t)s_target_yaw_deg);
}

/**
 * @brief 计算一次 X/Y 位置闭环和航向闭环控制。
 *
 * 完整计算过程：
 *   1. 目标角点 - 当前里程计位置 = ex/ey；
 *   2. 二维位置控制器把 ex/ey 转成地图坐标速度 vx_map/vy_map；
 *   3. IMU 航向 PID 计算 omega；
 *   4. 地图速度根据当前 IMU 航向旋转到底盘坐标；
 *   5. 底盘速度换算成 RPM 并通过 CAN 下发。
 */
static void DebugDrive_ApplyPositionControl(void)
{
    /* 位置误差：目标 - 当前里程计位置，单位 mm。 */
    float ex = s_target_x_mm - g_odom_x_mm;
    float ey = s_target_y_mm - g_odom_y_mm;

    /* 位置控制器输出的地图坐标速度，单位 mm/s。 */
    float vx_map_mm_s;
    float vy_map_mm_s;

    /* 航向误差和航向 PID 输出。 */
    float yaw_error;
    float omega_rpm;

    /* 当前 IMU 航向及其三角函数，用于地图坐标 -> 车体坐标。 */
    float heading_rad;
    float c;
    float s;

    /* 转换到底盘代码坐标后的平移速度，单位 mm/s。 */
    float vx_body_mm_s;
    float vy_body_mm_s;

    /*
     * 二维位置控制器：
     *   输入 ex/ey，输出地图坐标速度 vx_map/vy_map。
     * 当前 KI=0，所以本质上是按位置误差成比例的 P 控制。
     */
    PathPiVector_Update(
        &s_position_pi,
        ex,
        ey,
        0.02f,
        &vx_map_mm_s,
        &vy_map_mm_s
    );

    /* 计算相对当前边目标航向的误差，并调用航向 PID。 */
    yaw_error = DebugDrive_Wrap180(s_target_yaw_deg - imu_get_yaw_deg());
    omega_rpm = PATH_YAW_SIGN * PathPid_Update(&s_yaw_pid, yaw_error, 0.02f);

    /* 取出当前 IMU 航向，用于旋转坐标。 */
    heading_rad = imu_get_yaw_deg() * DRIVE_DEG_TO_RAD;
    c = cosf(heading_rad);
    s = sinf(heading_rad);

    /*
     * 地图坐标速度 -> 当前车体坐标速度：
     *   车体 X 是横移，车体 Y 是前进。
     * 这是旋转矩阵 R(-yaw) 的二维形式。
     */
    vx_body_mm_s = c * vx_map_mm_s + s * vy_map_mm_s;
    vy_body_mm_s = -s * vx_map_mm_s + c * vy_map_mm_s;

    /*
     * mm/s 换算成电机 RPM，并同时下发航向 PID 的 omega 修正。
     * Chassis_SetBodyVelocity() 内部会完成四轮运动学分配。
     */
    Chassis_SetBodyVelocity(
        vx_body_mm_s * PATH_LINEAR_RPM_PER_MM_S,
        vy_body_mm_s * PATH_LINEAR_RPM_PER_MM_S,
        omega_rpm
    );

    /* 尽快把本轮生成的四路速度命令送入 CAN 邮箱。 */
    CAN_TxPoll();
}

/**
 * @brief 原地转向控制。
 *
 * 平移速度强制为 0，只保留 IMU 航向 PID 输出的 omega，
 * 避免转向过程中主动平移。
 */
static void DebugDrive_ApplyTurnControl(void)
{
    float yaw_error = DebugDrive_Wrap180(s_target_yaw_deg - imu_get_yaw_deg());
    float omega_rpm = PATH_YAW_SIGN * PathPid_Update(&s_yaw_pid, yaw_error, 0.02f);

    Chassis_SetBodyVelocity(0.0f, 0.0f, omega_rpm);
    CAN_TxPoll();
}

/**
 * @brief 四次移动和四次转向全部完成后的收尾处理。
 *
 * 停车、关闭电机使能、停止 Flash 日志、关闭 PA8，
 * 并打印最终里程计终点及相对起点的闭合误差。
 */
static void DebugDrive_Finish(void)
{
    float closure_x = g_odom_x_mm - s_start_x;
    float closure_y = g_odom_y_mm - s_start_y;
    float closure_mm = sqrtf(closure_x * closure_x + closure_y * closure_y);

    DebugDrive_Stop();
    Chassis_Enable(0U);
    if (DebugLog_IsRunning())
    {
        DebugLog_Stop();
    }
    s_state = DRIVE_DONE;
    GPIO_ResetBits(GPIOA, GPIO_Pin_8);

    Serial_DebugPrintf("SQUARE DONE: end=%ld,%ld mm closure=%ld mm\r\n",
        (long)(int32_t)closure_x,
        (long)(int32_t)closure_y,
        (long)(int32_t)closure_mm);
}

/**
 * @brief 启动正方形位置闭环测试。
 *
 * 该函数由 main.c 在检测到 PC9 下降沿且当前没有测试运行时调用。
 * 启动前会清零里程计、擦除并启动 Flash 日志、使能电机和初始化控制器。
 */
void DebugDrive_Start(void)
{
    /* 已经有测试在运行时不重复启动。 */
    if ((s_state != DRIVE_IDLE) && (s_state != DRIVE_DONE))
    {
        return;
    }

    /*
     * 读取四轮当前 CPOS，并把里程计原点设为 (0,0)。
     * 如果四轮反馈不完整，直接拒绝启动。
     */
    if (!DebugConsole_OdomZero())
    {
        Serial_DebugPrintf("SQUARE ERR: odom zero / feedback failed\r\n");
        s_state = DRIVE_IDLE;
        return;
    }

    /* 清空并启动 Flash 日志，用于记录本次正方形运行数据。 */
    DebugLog_Clear();
    DebugLog_Start();
    if (!DebugLog_IsRunning())
    {
        Serial_DebugPrintf("SQUARE ERR: flash log not started\r\n");
        s_state = DRIVE_IDLE;
        return;
    }

    /* 使能四个 ZDT 电机。 */
    Chassis_Enable(1U);

    /* 初始化航向 PID 和二维位置控制器。 */
    PathPid_Init(&s_yaw_pid, DRIVE_YAW_KP, DRIVE_YAW_KI, DRIVE_YAW_KD,
        DRIVE_YAW_I_LIMIT, DRIVE_YAW_OUTPUT_LIMIT);
    PathPiVector_Init(&s_position_pi, SQUARE_POS_KP, SQUARE_POS_KI,
        SQUARE_POS_I_LIMIT, SQUARE_POS_OUTPUT_LIMIT_MM_S);

    /* 以启动瞬间的 IMU Yaw 作为正方形坐标系的基准航向。 */
    s_base_yaw_deg = imu_get_yaw_deg();
    s_target_yaw_deg = s_base_yaw_deg;

    /* 记录里程计起点，用于最终闭合误差。 */
    s_start_x = g_odom_x_mm;
    s_start_y = g_odom_y_mm;

    /* 从第一个角点开始。 */
    s_corner_index = 0U;
    s_state_ms = 0U;
    s_progress_ms = 0U;

    /* PA8 点亮表示测试和 Flash 记录正在运行。 */
    GPIO_SetBits(GPIOA, GPIO_Pin_8);
    Serial_DebugPrintf("SQUARE POSITION LOOP START: side=%ld mm\r\n",
        (long)(int32_t)SQUARE_SIDE_MM);

    /* 进入第一条边的位置闭环，并立即发送第一轮控制命令。 */
    DebugDrive_BeginMove();
    DebugDrive_ApplyPositionControl();
    CAN_TxFlush(20U);
}

/**
 * @brief 正方形状态机周期更新函数。
 *
 * main.c 在 DEBUG_DRIVE_TEST 模式下每 20 ms 调用一次。
 * 该函数负责状态切换、到点判断、堵转保护、超时保护和控制器调用。
 */
void DebugDrive_Update(void)
{
    float ex;
    float ey;
    float distance;
    float yaw_error;

    /* 空闲或已完成时不执行控制。 */
    if ((s_state == DRIVE_IDLE) || (s_state == DRIVE_DONE))
    {
        return;
    }

    /* 状态机按固定 20 ms 节拍累计时间。 */
    s_state_ms += 20U;

    if (s_state == DRIVE_SQUARE_MOVE)
    {
        /*
         * 位置闭环移动阶段：
         * 每周期计算当前位置与目标角点的二维距离。
         */
        ex = s_target_x_mm - g_odom_x_mm;
        ey = s_target_y_mm - g_odom_y_mm;
        distance = sqrtf(ex * ex + ey * ey);

        /*
         * 堵转检测：
         * 如果本次最近距离比历史最近距离至少缩短 5 mm，则说明有进展；
         * 否则累计无进展时间。
         */
        if (distance < (s_best_distance_mm - SQUARE_STALL_MM))
        {
            s_best_distance_mm = distance;
            s_progress_ms = 0U;
        }
        else
        {
            s_progress_ms += 20U;
        }

        if (distance <= SQUARE_ARRIVE_MM)
        {
            /* 进入 15 mm 到点半径：停车并准备转向。 */
            DebugDrive_Stop();
            s_state = DRIVE_SQUARE_PAUSE;
            s_state_ms = 0U;
            Serial_DebugPrintf("ARRIVE corner %u/4 err=%ld mm pos=%ld,%ld\r\n",
                (unsigned)(s_corner_index + 1U),
                (long)(int32_t)distance,
                (long)(int32_t)g_odom_x_mm,
                (long)(int32_t)g_odom_y_mm);
        }
        else if (s_progress_ms >= SQUARE_STALL_MS)
        {
            /* 连续 2 秒没有明显接近目标，判定为堵转并中止。 */
            Serial_DebugPrintf("SQUARE STALL corner=%u err=%ld mm\r\n",
                (unsigned)(s_corner_index + 1U),
                (long)(int32_t)distance);
            DebugDrive_Abort();
        }
        else if (s_state_ms >= SQUARE_MOVE_TIMEOUT_MS)
        {
            /* 单条边移动超过 20 秒仍未到点，判定为超时。 */
            Serial_DebugPrintf("SQUARE move timeout corner=%u\r\n",
                (unsigned)(s_corner_index + 1U));
            DebugDrive_Abort();
        }
        else
        {
            /* 正常情况：继续执行一次位置闭环和航向闭环控制。 */
            DebugDrive_ApplyPositionControl();
        }
    }
    else if (s_state == DRIVE_SQUARE_PAUSE)
    {
        /* 到点停车 500 ms 后，开始转向下一条边。 */
        if (s_state_ms >= SQUARE_PAUSE_MS)
        {
            DebugDrive_BeginTurn();
        }
    }
    else if (s_state == DRIVE_SQUARE_TURN)
    {
        /* 计算当前 IMU Yaw 与目标航向之间的最短角度差。 */
        yaw_error = DebugDrive_Wrap180(s_target_yaw_deg - imu_get_yaw_deg());

        if (fabsf(yaw_error) <= SQUARE_TURN_TOLERANCE_DEG)
        {
            /* 航向误差进入 ±1.2°：本次 90° 转向完成。 */
            DebugDrive_Stop();

            if (s_corner_index >= 3U)
            {
                /* 第四个角点后的最终转向也完成，正方形结束。 */
                DebugDrive_Finish();
            }
            else
            {
                /* 切换到下一个角点，开始下一轮 X/Y 位置闭环。 */
                s_corner_index++;
                DebugDrive_BeginMove();
            }
        }
        else if (s_state_ms >= SQUARE_TURN_TIMEOUT_MS)
        {
            /* 单次转向超过 8 秒仍未完成，判定为超时。 */
            Serial_DebugPrintf("SQUARE turn timeout yaw_err=%ld deg\r\n",
                (long)(int32_t)yaw_error);
            DebugDrive_Abort();
        }
        else
        {
            /* 正常情况：只输出 omega，继续原地转向。 */
            DebugDrive_ApplyTurnControl();
        }
    }
}

/**
 * @brief 中止正方形测试。
 *
 * 可由运行中再次按下 PC9 触发。
 * 执行顺序：停车、失能电机、停止日志、清状态、关闭 PA8。
 */
void DebugDrive_Abort(void)
{
    if ((s_state == DRIVE_IDLE) || (s_state == DRIVE_DONE))
    {
        return;
    }

    DebugDrive_Stop();
    Chassis_Enable(0U);
    if (DebugLog_IsRunning())
    {
        DebugLog_Stop();
    }
    s_state = DRIVE_IDLE;
    GPIO_ResetBits(GPIOA, GPIO_Pin_8);
    Serial_DebugPrintf("SQUARE ABORT\r\n");
}

/**
 * @brief 返回当前是否正在执行正方形测试。
 * @return 1 表示运行中，0 表示空闲或已完成。
 */
uint8_t DebugDrive_IsActive(void)
{
    return ((s_state == DRIVE_IDLE) || (s_state == DRIVE_DONE)) ? 0U : 1U;
}