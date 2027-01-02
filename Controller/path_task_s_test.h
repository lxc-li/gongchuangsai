/* Auto-generated logistics path. Task code: 156+123+516+231. */
/* Fixed timeline: time_ms = point_index * 20 ms. */
#ifndef PATH_TASK_S_TEST_H
#define PATH_TASK_S_TEST_H

#include <stdint.h>

#define PATH_POINT_DT_MS 20
#define PATH_POINT_COUNT 2343U
#define PATH_TOTAL_TIME_MS 46840U
#define PATH_TOTAL_DISTANCE_MM 17494U

typedef enum
{
    PATH_ACTION_NONE = 0,
    PATH_ACTION_READ_QR = 1,
    PATH_ACTION_PICK = 2,
    PATH_ACTION_PLACE_ROUGH = 3,
    PATH_ACTION_PLACE_BUFFER = 4,
    PATH_ACTION_STACK = 5
} path_action_t;

typedef struct
{
    int32_t x_mm;
    int32_t y_mm;
    int16_t theta_mrad;
    int16_t vx_mm_s;
    int16_t vy_mm_s;
    int16_t omega_mrad_s;
    uint32_t time_ms;
    uint8_t action;
} path_point_t;

extern const path_point_t g_path_task_s_test[PATH_POINT_COUNT];

#endif
