#include "path_odometry.h"
#include <math.h>

/**
 * @file path_odometry.c
 * @brief 使用四个 ZDT 电机位置增量计算车体 X/Y 里程计。
 */

#define PATH_PI_ODOM 3.14159265358979323846f

static int32_t s_last_positions[4];
static float s_x_mm = 0.0f;
static float s_y_mm = 0.0f;
static float s_heading_deg = 0.0f;
static uint8_t s_ready = 0;

volatile float g_cal_odom_forward_sign = 1.0f;
volatile float g_cal_wheel_d_mm = PATH_WHEEL_DIAMETER_MM;
volatile float g_dbg_odom_ds_mm[4] = {0.0f, 0.0f, 0.0f, 0.0f};
volatile float g_dbg_odom_body_dx_mm = 0.0f;
volatile float g_dbg_odom_body_dy_mm = 0.0f;

/**
 * @brief 计算两个角度之间的最短差值，范围为 [-180, 180] 度。
 */
static float PathOdometry_AngleDelta(float from_deg, float to_deg)
{
    float delta = to_deg - from_deg;
    while (delta > 180.0f)
    {
        delta -= 360.0f;
    }
    while (delta < -180.0f)
    {
        delta += 360.0f;
    }
    return delta;
}

void PathOdometry_Reset(
    const int32_t motor_positions[4],
    float x_mm,
    float y_mm,
    float heading_deg,
    uint8_t valid
)
{
    uint8_t i;

    /* 记录起点电机位置，并将里程计坐标初始化为路径起点。 */
    for (i = 0; i < 4U; i++)
    {
        s_last_positions[i] = motor_positions[i];
    }
    s_x_mm = x_mm;
    s_y_mm = y_mm;
    s_heading_deg = heading_deg;
    s_ready = valid ? 1U : 0U;

    for (i = 0; i < 4U; i++)
    {
        g_dbg_odom_ds_mm[i] = 0.0f;
    }
    g_dbg_odom_body_dx_mm = 0.0f;
    g_dbg_odom_body_dy_mm = 0.0f;
}

//该函数负责把四个 ZDT 电机的位置回读，换算成小车在地图中的 X/Y 位移。
void PathOdometry_Update(
    const int32_t motor_positions[4],
    uint8_t valid,
    float heading_deg
)
{
    float wheel_mm[4];
    float wheel_sign[4];
    float ds1;
    float ds2;
    float ds3;
    float ds4;
    float body_dx;
    float body_dy;
    float middle_heading_deg;
    float middle_heading_rad;
    uint8_t i;

    if (!valid)
    {
        return;
    }
    if (!s_ready)
    {
        /* 首次收到完整反馈时只建立基准，不计算位移增量。 */
        for (i = 0; i < 4U; i++)
        {
            s_last_positions[i] = motor_positions[i];
        }
        s_heading_deg = heading_deg;
        s_ready = 1U;
        return;
    }

    wheel_sign[0] = PATH_ODOM_WHEEL1_SIGN; //轮速方向的单轮符号
    wheel_sign[1] = PATH_ODOM_WHEEL2_SIGN;
    wheel_sign[2] = PATH_ODOM_WHEEL3_SIGN;
    wheel_sign[3] = PATH_ODOM_WHEEL4_SIGN;

    /*
     * ZDT X42S V2.0.6 的 S_CPOS 为每圈 65536 counts（0~65535 对应 0~360°），
     * 先换算成轮面线位移，再按单轮安装方向修正符号。
     */
    for (i = 0; i < 4U; i++)
    {
        int32_t delta_units = motor_positions[i] - s_last_positions[i]; //计算每个轮子的位置增量，当前 - 上一次
        wheel_mm[i] = (float)delta_units / PATH_CPOS_COUNTS_PER_REV
                    * PATH_PI_ODOM * g_cal_wheel_d_mm
                    * wheel_sign[i];
        g_dbg_odom_ds_mm[i] = wheel_mm[i];
        s_last_positions[i] = motor_positions[i];
    }

    /*
     * ID 顺序：ID1=FR、ID2=FL、ID3=BL、ID4=BR。
     * 逻辑轮顺序：L0=FL、L1=FR、L2=BL、L3=BR。
     * 因此把 ID2/ID1 换回 L0/L1，后面的正运动学公式才成立。
     */
    ds1 = wheel_mm[1]; /* ID2 = 左上 FL = L0 */
    ds2 = wheel_mm[0]; /* ID1 = 右上 FR = L1 */
    ds3 = wheel_mm[2]; /* ID3 = 左下 BL = L2 */
    ds4 = wheel_mm[3]; /* ID4 = 右下 BR = L3 */

    /* 四轮全向底盘正运动学：合成车体 X/Y 位移。 */
    body_dx = (ds1 - ds2 - ds3 + ds4) * 0.25f
            * g_cal_odom_forward_sign * PATH_ODOM_X_SCALE;
    body_dy = (ds1 + ds2 + ds3 + ds4) * 0.25f
            * g_cal_odom_forward_sign * PATH_ODOM_Y_SCALE;
    g_dbg_odom_body_dx_mm = body_dx;
    g_dbg_odom_body_dy_mm = body_dy;

    /*
     * 使用本周期起始与结束航向的中间值旋转位移，
     * 降低底盘转向过程中积分产生的坐标误差。
     */
    //角度计算
    middle_heading_deg = s_heading_deg
                       + PathOdometry_AngleDelta(s_heading_deg, heading_deg) * 0.5f;
    middle_heading_rad = middle_heading_deg * PATH_PI_ODOM / 180.0f;

    s_x_mm += cosf(middle_heading_rad) * body_dx  //小车现在在地图中的 X 坐标
            - sinf(middle_heading_rad) * body_dy; // X/Y 位移
    s_y_mm += sinf(middle_heading_rad) * body_dx
            + cosf(middle_heading_rad) * body_dy; //小车现在在地图中的 Y 坐标
    s_heading_deg = heading_deg;  //本周期起始航向
}

void PathOdometry_GetPose(float *x_mm, float *y_mm, float *heading_deg)
{
    if (x_mm != 0)
    {
        *x_mm = s_x_mm;
    }
    if (y_mm != 0)
    {
        *y_mm = s_y_mm;
    }
    if (heading_deg != 0)
    {
        *heading_deg = s_heading_deg;
    }
}

uint8_t PathOdometry_IsReady(void)
{
    return s_ready;
}
