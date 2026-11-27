# STM32F407 物流小车底盘轨迹复现工程详解

## 1. 工程用途

该工程用于读取路径规划软件生成的固定周期轨迹，并通过原物流小车的四轮 ZDT 闭环步进底盘复现轨迹。

当前只控制底盘，不控制机械臂。路径中的 `action` 字段会触发状态灯，但不会启动抓取或放置机构。

工程入口：

```text
D:\PathPlanning\pj\USER\Template.uvprojx
```

烧录文件：

```text
D:\PathPlanning\pj\PathChassis.hex
```

## 2. 硬件接口

| 功能 | 接口 |
|---|---|
| MCU | STM32F407ZG |
| 四个 ZDT 电机 | CAN1，PA11/PA12，500 kbit/s |
| 电机地址 | 1、2、3、4 |
| IMU | USART2，PD5/PD6，115200 bit/s |
| 启动开关 | PC9，低电平启动 |
| 状态灯 | PA8 |

原工程使用 PA11/PA12 连接 CAN。官方 ZDT 例程可能使用 PB8/PB9，但协议相同，不能仅根据例程改引脚，必须按实际 PCB 接线确定。

## 3. 工程目录

```text
pj/
├─ Controller/
│  ├─ path_task_156_123_516_231.c/.h   路径数据
│  ├─ path_player.c/.h                 路径控制流程和闭环状态
│  ├─ path_pid.c/.h                    PID、二维 PI 通用算法
│  ├─ path_chassis.c/.h                四轮速度分解和 CAN 输出
│  ├─ path_scheduler.c/.h              20 ms 定时调度
│  ├─ motor_feedback.c/.h              ZDT 位置读取和 CAN 应答解析
│  └─ path_odometry.c/.h               四轮位置合成车体里程计
├─ can_ZDT/
│  ├─ can.c/.h                         CAN 收发和接收队列
│  ├─ Emm_V5.c/.h                      ZDT 命令封装
│  ├─ board.c/.h                       CAN1 初始化
│  └─ fifo.c/.h
├─ imu/                                WIT IMU 驱动
├─ Hardware/                           开关等硬件
├─ LED/                                状态灯
├─ SYSTEM/                             延时和系统基础函数
├─ FWLIB/                              STM32F4 标准外设库
├─ CORE/                               启动文件和 CMSIS
└─ USER/
   ├─ main.c                           主流程
   └─ Template.uvprojx                 Keil 工程
```

## 4. 运行总流程

```text
上电
→ 初始化延时、CAN、LED、开关、IMU
→ 初始化 20 ms 定时器
→ 使能四个电机并发送零速度
→ 请求四个电机位置
→ 等待 PC9 启动
→ 等待四个电机位置反馈全部有效
→ 读取路径点
→ 每 20 ms 更新一次路径、里程计、位置环、航向环
→ 向四个电机发送速度
→ 最后一个路径点完成后停车
→ PA8 慢闪
```

主流程在 `USER/main.c`。

## 5. 20 ms 定时结构

`Controller/path_scheduler.c` 使用 TIM7：

```text
TIM7 时钟 = 84 MHz
预分频 = 8400
计数周期 = 200
中断周期 = 84 MHz / 8400 / 200 = 50 Hz
控制周期 = 20 ms
```

TIM7 中断不直接发送 CAN，只设置一个 pending 标志：

```c
void TIM7_IRQHandler(void)
{
    if (TIM_GetITStatus(TIM7, TIM_IT_Update) != RESET)
    {
        s_tick_pending = 1;
        TIM_ClearITPendingBit(TIM7, TIM_IT_Update);
    }
}
```

主循环通过 `PathScheduler_TakeTick()` 消费节拍。

这样做可以避免在中断中执行 CAN 发送、IMU 解析和浮点计算。

## 6. 规划器生成的 C/H 文件

当前路径文件：

```text
Controller/path_task_156_123_516_231.c
Controller/path_task_156_123_516_231.h
```

### 6.1 头文件内容

头文件主要包含：

```c
#define PATH_POINT_DT_MS 20
#define PATH_POINT_COUNT 5359U
#define PATH_TOTAL_TIME_MS 107160U
#define PATH_TOTAL_DISTANCE_MM 24323U
```

含义：

| 宏 | 含义 |
|---|---|
| `PATH_POINT_DT_MS` | 固定采样周期，当前为 20 ms |
| `PATH_POINT_COUNT` | 轨迹点数量 |
| `PATH_TOTAL_TIME_MS` | 总播放时间 |
| `PATH_TOTAL_DISTANCE_MM` | 规划轨迹总里程 |

正常情况下：

```text
PATH_TOTAL_TIME_MS = (PATH_POINT_COUNT - 1) × PATH_POINT_DT_MS
```

### 6.2 路径点结构

```c
typedef struct {
    int32_t x_mm;
    int32_t y_mm;
    int16_t theta_mrad;
    int16_t vx_mm_s;
    int16_t vy_mm_s;
    int16_t omega_mrad_s;
    uint32_t time_ms;
    uint8_t action;
} path_point_t;
```

字段含义：

| 字段 | 单位 | 含义 |
|---|---|---|
| `x_mm` | mm | 地图坐标系 X 位置 |
| `y_mm` | mm | 地图坐标系 Y 位置 |
| `theta_mrad` | mrad | 地图坐标系目标航向 |
| `vx_mm_s` | mm/s | 地图坐标系 X 方向速度 |
| `vy_mm_s` | mm/s | 地图坐标系 Y 方向速度 |
| `omega_mrad_s` | mrad/s | 目标角速度 |
| `time_ms` | ms | 相对于路径起点的绝对时间 |
| `action` | 枚举 | 机械臂动作编号 |

`theta_mrad` 换算为角度：

```text
角度 = theta_mrad × 0.001 × 180 / PI
```

例如：

```text
theta_mrad = -2235
角度 = -2235 × 0.001 × 57.2958 = -128.06°
```

### 6.3 action 编号

```c
PATH_ACTION_NONE = 0
PATH_ACTION_READ_QR = 1
PATH_ACTION_PICK = 2
PATH_ACTION_PLACE_ROUGH = 3
PATH_ACTION_PLACE_BUFFER = 4
PATH_ACTION_STACK = 5
```

当前底盘工程不控制机械臂。`action != 0` 时只翻转 PA8。

## 7. 怎么查看 C 文件中的数据

C 文件中的数据是一张结构体初始化表：

```c
const path_point_t g_path_task_156_123_516_231[PATH_POINT_COUNT] = {
    { 2250, 2250, -2235, 0, 0, 0, 0U, 0 },
    { 2250, 2250, -2235, -19, -25, 0, 20U, 0 },
    ...
};
```

每一行格式：

```c
{ x_mm, y_mm, theta_mrad, vx_mm_s, vy_mm_s, omega_mrad_s, time_ms, action }
```

### 7.1 正常运动点

```c
{ 2249, 2249, -2235, -22, -28, 0, 40U, 0 }
```

表示：

- 当前规划位置约 `(2249, 2249) mm`
- 目标航向约 `-128°`
- X 速度 `-22 mm/s`
- Y 速度 `-28 mm/s`
- 不旋转
- 时间为 `40 ms`
- 无机械臂动作

### 7.2 动作点与停车帧

动作点本身通常速度为 0：

```c
{ 1200, 2225, 2810, 0, 0, 0, 10900U, 2 }
```

随后会出现若干坐标、航向完全不变且速度为零的点：

```c
{ 1200, 2225, 2810, 0, 0, 0, 10920U, 0 }
{ 1200, 2225, 2810, 0, 0, 0, 10940U, 0 }
```

这些点就是停车等待帧。

### 7.3 原地旋转点

```c
{ 2225, 1200, -1279, 0, 0, -1598, 3540U, 0 }
```

表示：

- 位置不变
- 线速度为 0
- 以约 `-1.598 rad/s` 原地旋转
- 每个旋转点都间隔 20 ms

### 7.4 最后一个点

终点通常为：

```c
{ 2250, 2250, 842, 0, 0, 0, 107160U, 0 }
```

末点速度和角速度必须为 0。

### 7.5 检查时间轴

第 `i` 个点应满足：

```text
time_ms[i] = i × 20
```

例如：

```text
索引 0    -> 0 ms
索引 1    -> 20 ms
索引 2    -> 40 ms
索引 5358 -> 107160 ms
```

如果出现重复时间、0 ms 间隔或不是 20 ms 的间隔，说明路径文件生成有问题。

## 8. 更换新的路径文件

### 8.1 文件名不变

直接用新生成的文件覆盖：

```text
Controller/path_task_156_123_516_231.c
Controller/path_task_156_123_516_231.h
```

然后重新编译。

### 8.2 文件名改变

例如新文件为：

```text
path_task_145_312_263_123.c/.h
```

需要：

1. 将新文件放入 `Controller/`。
2. 修改 `path_player.c` 中的头文件引用：
   ```c
   #include "path_task_145_312_263_123.h"
   ```
3. 将所有 `g_path_task_156_123_516_231` 替换为新数组名。
4. 在 Keil `CONTROLLER` 分组中添加新的 `.c` 文件。
5. 删除旧路径 `.c` 文件，避免重复链接或浪费 Flash。
6. 重新编译。

## 9. 控制器模块结构

### 9.1 `main.c`

负责初始化、等待启动和主循环。

```c
System_ClockAndHardwareInit();
WaitForStartSwitch();
WaitForMotorFeedback();
PathPlayer_Start();
PathPlayer_Update(0.02f);
PathScheduler_Start();
```

运行过程中：

```c
while (PathPlayer_IsRunning())
{
    if (PathScheduler_TakeTick())
    {
        PathPlayer_Update(0.02f);
    }
}
```

### 9.2 `PathPlayer_Update()`

这是控制器的核心函数，每个 20 ms 执行一次。函数体只负责按顺序组织控制步骤，PID/PI 数学计算位于 `path_pid.c`。

主要步骤：

1. `PathPlayer_ReadPathPoint()`：读取当前路径点。
2. `PathPlayer_ReadImuHeading()`：读取 IMU 航向。
3. `PathPlayer_ParseMotorFeedback()`：解析四个 ZDT 位置。
4. `PathPlayer_UpdateOdometry()`：更新 X/Y 里程计。
5. `PathPlayer_UpdatePositionPi()`：调用 `PathPiVector_Update()`。
6. `PathPlayer_UpdateHeadingPid()`：调用 `PathPid_Update()`。
7. `PathPlayer_ConvertWorldVelocityToBody()`：地图速度转车体速度。
8. `PathPlayer_CalculateWheelSpeeds()`：分配四轮 RPM。
9. `PathPlayer_SendChassisCommand()`：通过 CAN 下发速度。
10. `PathPlayer_RequestNextMotorFeedback()`：请求下一周期位置。
11. `PathPlayer_ExecuteAction()` 和 `PathPlayer_AdvancePoint()`：处理动作并前进路径点。

### 9.3 `MotorFeedback_RequestAll()`

向地址 1 到 4 分别发送：

```c
Emm_V5_Read_Sys_Params(address, S_CPOS);
```

位置应答格式：

```text
CAN 扩展帧 ID = 电机地址 << 8
Data[0] = 0x36
Data[1] = 符号，0 正、1 负
Data[2..5] = 32 位大端位置，单位 0.1°
Data[6] = 0x6B
DLC = 7
```

### 9.4 `MotorFeedback_Process()`

从 CAN 接收队列中读取所有应答：

```c
address = ExtId >> 8
sign = Data[1]
position = Data[2] << 24
         | Data[3] << 16
         | Data[4] << 8
         | Data[5]
```

如果符号位为 1，则位置取反。

### 9.5 `PathOdometry_Update()`

把电机位置增量转为轮面位移：

```text
轮面位移 = 位置增量 × 0.1° / 360° × PI × 轮径
```

然后使用四轮逆运动学：

```text
body_dx = (ds1 - ds2 - ds3 + ds4) / 4
body_dy = (ds1 + ds2 + ds3 + ds4) / 4
```

最后按当前 IMU 航向旋转到地图坐标：

```text
map_dx = cos(h) × body_dx - sin(h) × body_dy
map_dy = sin(h) × body_dx + cos(h) × body_dy
```

### 9.6 `Chassis_CalculateWheelRpm()` 和 `Chassis_ApplyWheelRpm()`

将车体三自由度速度分解到四轮：

```c
speed1 = +vx + vy - omega;
speed2 = -vx + vy + omega;
speed3 = -vx + vy - omega;
speed4 = +vx + vy + omega;
```

`Chassis_CalculateWheelRpm()` 只计算结果，`Chassis_ApplyWheelRpm()` 再通过 CAN
将四路速度分别发送到电机地址 2、1、3、4。`Chassis_SetBodyVelocity()` 保留为
兼容包装函数。

### 9.7 `Emm_V5_Vel_Control()`

最终 CAN 速度命令：

```c
Emm_V5_Vel_Control(address, direction, rpm, acceleration, false);
```

参数含义：

- `address`：电机地址
- `direction`：0 为 CW，1 为 CCW
- `rpm`：目标转速
- `acceleration`：加速度档位

## 10. 输入和输出

### 输入

| 输入 | 来源 |
|---|---|
| 路径点 | `path_task_156_123_516_231.c` |
| 目标 X/Y | 当前路径点 `x_mm/y_mm` |
| 前馈速度 | 当前路径点 `vx_mm_s/vy_mm_s` |
| 前馈角速度 | 当前路径点 `omega_mrad_s` |
| 航向反馈 | WIT IMU |
| 四轮位置反馈 | ZDT `S_CPOS` |
| 启动信号 | PC9 |

### 输出

| 输出 | 用途 |
|---|---|
| 电机 RPM 和方向 | CAN1 控制四个电机 |
| PA8 | 动作提示和结束提示 |

## 11. 数据流

```text
路径 .c 数组
      │
      ▼
PathPlayer_Update
      │
      ├── IMU Yaw ───────────────┐
      │                           │
      ├── S_CPOS 四轮位置         │
      │        │                 │
      │        ▼                 │
      │   PathOdometry_Update    │
      │        │                 │
      ├── 位置误差 PI <───────────┘
      ├── 航向误差 PID
      │
      ▼
地图速度 → 车体速度
      │
      ▼
Chassis_SetBodyVelocity
      │
      ▼
Emm_V5_Vel_Control
      │
      ▼
CAN1 → 四个 ZDT 电机
```

## 12. 位置闭环

路径点中的 `x_mm/y_mm` 作为位置目标。

位置误差：

```text
ex = target_x - odom_x
ey = target_y - odom_y
```

PI 输出：

```text
correction_x = KP × ex + KI × integral(ex)
correction_y = KP × ey + KI × integral(ey)
```

修正量限幅后，与前馈速度相加。

位置反馈超过 5 个控制周期未更新时，位置修正自动关闭，避免使用过期位置。

启动前如果四个电机位置始终无效，控制器不会启动。

## 13. 航向闭环

目标航向来自路径 `theta_mrad`。

IMU 提供当前航向变化：

```text
current_map_heading =
    initial_map_heading
    + yaw_sign × (imu_yaw - imu_start_yaw)
```

航向误差：

```text
error = normalize(target_heading - current_heading)
```

航向 PID：

```text
omega_correction =
    KP × error
    + KI × integral(error)
    + KD × derivative(error)
```

最终角速度：

```text
omega_cmd = path_omega_feedforward + omega_correction
```

## 14. 主要校准参数

### 14.1 底盘速度和方向

文件：

```text
Controller/path_player.h
```

```c
#define PATH_LINEAR_RPM_PER_MM_S   (0.195f)
#define PATH_OMEGA_RPM_PER_RAD_S   (40.0f)
#define PATH_YAW_SIGN              (1.0f)
#define PATH_BODY_X_SIGN           (1.0f)
#define PATH_BODY_Y_SIGN           (1.0f)
```

### 14.2 位置闭环

```c
#define PATH_POS_KP                     (1.20f)
#define PATH_POS_KI                     (0.08f)
#define PATH_POS_I_LIMIT_MM_S           (80.0f)
#define PATH_POS_CORRECTION_LIMIT_MM_S  (250.0f)
```

### 14.3 里程计

文件：

```text
Controller/path_odometry.h
```

```c
#define PATH_WHEEL_DIAMETER_MM      111.0f
#define PATH_ODOM_WHEEL1_SIGN      -1.0f
#define PATH_ODOM_WHEEL2_SIGN       1.0f
#define PATH_ODOM_WHEEL3_SIGN       1.0f
#define PATH_ODOM_WHEEL4_SIGN      -1.0f
```

## 15. Keil 调试变量

| 变量 | 含义 |
|---|---|
| `g_path_index` | 当前执行的路径点索引 |
| `g_odom_x_mm` | 里程计 X |
| `g_odom_y_mm` | 里程计 Y |
| `g_path_position_error_mm` | 当前路径位置误差 |
| `g_motor_feedback_ok` | 位置反馈有效时为 1 |
| `g_path_yaw_error_deg` | IMU 航向误差 |
| `g_path_vx_cmd` | 最终车体 X 速度指令 |
| `g_path_vy_cmd` | 最终车体 Y 速度指令 |
| `g_path_omega_cmd` | 最终角速度指令 |

## 16. 首次调试步骤

1. 架空车轮。
2. 烧录 HEX。
3. 检查 PA11/PA12 CAN 通信。
4. 检查四个电机地址是否分别为 1、2、3、4。
5. 检查 `g_motor_feedback_ok` 是否能变为 1。
6. 手动短距离前进，检查 `g_odom_x_mm/g_odom_y_mm`。
7. 实测 1000 mm，校准轮径。
8. 检查 IMU 正方向和 `PATH_YAW_SIGN`。
9. 检查四个轮子的直线和旋转方向。
10. 从短路径开始，最后跑完整路径。

## 17. 常见问题

### 17.1 按 PC9 后不启动

先检查：

```text
g_motor_feedback_ok
```

如果一直为 0，可能原因：

- CAN 没有接收到位置应答
- 电机地址不是 1 到 4
- `S_CPOS` 返回 DLC 不是 7
- CAN 接线或 500 kbit/s 配置错误
- 电机未上电

### 17.2 小车后退或横移方向相反

修改：

```c
PATH_BODY_X_SIGN
PATH_BODY_Y_SIGN
```

### 17.3 转向修正越来越大

通常是 IMU 方向与底盘方向相反：

```c
PATH_YAW_SIGN
```

改为 `-1.0f`。

### 17.4 里程计距离偏大或偏小

校准：

```c
PATH_WHEEL_DIAMETER_MM
```

实际走得比里程计多，增大轮径。

实际走得比里程计少，减小轮径。

### 17.5 位置环方向相反

检查四个轮子的位置方向：

```c
PATH_ODOM_WHEEL1_SIGN
PATH_ODOM_WHEEL2_SIGN
PATH_ODOM_WHEEL3_SIGN
PATH_ODOM_WHEEL4_SIGN
```

必须先保证手动前进时里程计 X/Y 方向正确，再启用完整路径。

## 18. 编译与烧录

Keil 编译：

```text
Project -> Rebuild all target files
```

成功后生成：

```text
OBJ/Template.hex
```

根目录中的：

```text
PathChassis.hex
```

是同一个烧录文件的副本。

## 19. 当前限制

- 机械臂动作未接入。
- 四轮里程计仍然会因轮胎打滑产生累计误差。
- 位置闭环需要正确的轮径和轮子方向参数。
- 当前路径固定为 `156+123+516+231`。
- 更换任务码后必须重新生成路径文件并重新编译。
