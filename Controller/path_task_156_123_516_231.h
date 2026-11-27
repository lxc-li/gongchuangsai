/**
 * @file path_task_156_123_516_231.h
 * @brief 自动生成的物流路径数据接口，任务代号：156+123+516+231。
 *
 * 路径采用固定时间轴：time_ms = 路径点索引 * 20 ms。
 */
#ifndef PATH_TASK_156_123_516_231_H
#define PATH_TASK_156_123_516_231_H

#include <stdint.h>

#define PATH_POINT_DT_MS 20
#define PATH_POINT_COUNT 5359U
#define PATH_TOTAL_TIME_MS 107160U
#define PATH_TOTAL_DISTANCE_MM 24323U

/* 路径点中的机械臂动作编号；当前底盘工程仅用其触发状态灯。 */
typedef enum {
    PATH_ACTION_NONE = 0,
    PATH_ACTION_READ_QR = 1,
    PATH_ACTION_PICK = 2,
    PATH_ACTION_PLACE_ROUGH = 3,
    PATH_ACTION_PLACE_BUFFER = 4,
    PATH_ACTION_STACK = 5
} path_action_t;

/**
 * @brief 单个固定周期路径点。
 *
 * 坐标和速度使用地图坐标系；theta 为目标航向，单位 mrad。
 */
typedef struct {
    int32_t x_mm;          /* 地图 X 坐标，单位：mm。 */
    int32_t y_mm;          /* 地图 Y 坐标，单位：mm。 */
    int16_t theta_mrad;    /* 目标航向，单位：mrad。 */
    int16_t vx_mm_s;       /* 地图 X 方向前馈速度，单位：mm/s。 */
    int16_t vy_mm_s;       /* 地图 Y 方向前馈速度，单位：mm/s。 */
    int16_t omega_mrad_s;  /* 目标角速度，单位：mrad/s。 */
    uint32_t time_ms;      /* 相对路径起点的绝对时间，单位：ms。 */
    uint8_t action;        /* 机械臂动作编号。 */
} path_point_t;

extern const path_point_t g_path_task_156_123_516_231[PATH_POINT_COUNT];

#endif
