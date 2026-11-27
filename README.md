# STM32F407 底盘轨迹复现工程

本工程由 `D:\工创赛\yyb_stm32\yyb_stm32` 的底盘硬件层移植，并接入路径规划软件生成的严格 `20 ms` 轨迹。

## 硬件接口

- MCU：STM32F407ZG
- 底盘电机：4 个 ZDT Emm_V5 闭环步进电机
- CAN：CAN1，PA11/PA12，500 kbit/s
- 电机地址：1、2、3、4
- IMU：USART2，PD5/PD6，115200 bit/s
- 启动开关：PC9，低电平启动
- 状态灯：PA8

## 工程入口

- Keil 工程：`USER/Template.uvprojx`
- 主控制入口：`USER/main.c`
- 路径播放器：`Controller/path_player.c`
- PID/PI 算法：`Controller/path_pid.c`
- 底盘速度层：`Controller/path_chassis.c`
- 20 ms 定时器：`Controller/path_scheduler.c`
- 路径数据：`Controller/path_task_156_123_516_231.c/.h`
- 编译输出：`OBJ/Template.hex`

工程使用 Keil MDK ARMCC 5.06 编译，原始工程依赖的 STM32F4 标准外设库、CAN、IMU 和启动文件均已保留。

## 控制方式

控制器每 `20 ms` 读取一个路径点，直接使用路径点中的 `vx_mm_s`、`vy_mm_s` 和 `omega_mrad_s`。

1. 每 `20 ms` 向四个 ZDT 电机查询一次 `S_CPOS` 实时位置。
2. 电机位置按 `0.1°` 单位转换为四轮轮面位移。
3. 四轮位移通过麦克纳姆轮逆运动学合成车体 X/Y 里程计。
4. IMU 航向角用于航向闭环，同时用于里程计的坐标旋转。
5. 控制器计算路径 `x_mm/y_mm` 与里程计位置的误差。
6. 位置误差调用二维 PI 算法，修正路径前馈速度。
7. 航向误差调用 PID 算法，修正路径前馈角速度。
8. 路径速度从地图坐标系转换到底盘坐标系，再转换为 ZDT 电机 RPM。
9. 动作点的后续停车帧仍然执行，因此底盘会按路径文件停车。
10. 原地旋转帧使用 `vx=0、vy=0、omega!=0` 执行。
11. 机械臂动作被忽略，`action` 非零时只闪烁 PA8。

## 启动步骤

1. 将小车放在轨迹起点位置。
2. 将小车前进方向对准起点的路径切线方向。
3. 上电，等待 IMU 初始化完成。
4. 拉低 PC9 启动开关。
5. 控制器等待四个电机位置反馈全部有效后才允许启动。
6. 小车开始播放路径，完成后 PA8 慢闪。

如果起点朝向无法机械对准，可修改 `Controller/path_player.h` 中的：

```c
#define PATH_START_ORIENTATION_OFFSET_DEG (0.0f)
```

该值表示小车实际前进方向相对路径起点切线的角度偏移。

## 首次调试参数

相关参数位于 `Controller/path_player.h`：

```c
#define PATH_LINEAR_RPM_PER_MM_S   (0.195f)
#define PATH_OMEGA_RPM_PER_RAD_S   (40.0f)
#define PATH_YAW_SIGN              (1.0f)
#define PATH_BODY_X_SIGN           (1.0f)
#define PATH_BODY_Y_SIGN           (1.0f)
#define PATH_POS_KP                (1.20f)
#define PATH_POS_KI                (0.08f)
```

- `PATH_LINEAR_RPM_PER_MM_S`：路径线速度到电机 RPM 的比例。
- `PATH_OMEGA_RPM_PER_RAD_S`：路径角速度到差速分量的比例。
- `PATH_YAW_SIGN`：IMU 正方向和底盘正转向一致时设为 `1`，相反时设为 `-1`。
- `PATH_BODY_X_SIGN/PATH_BODY_Y_SIGN`：底盘前后、左右方向反向时修改。
- `PATH_POS_KP/PATH_POS_KI`：路径 X/Y 位置误差的 PI 修正增益。

里程计参数位于 `Controller/path_odometry.h`：

```c
#define PATH_WHEEL_DIAMETER_MM      111.0f
#define PATH_ODOM_WHEEL1_SIGN      -1.0f
#define PATH_ODOM_WHEEL2_SIGN       1.0f
#define PATH_ODOM_WHEEL3_SIGN       1.0f
#define PATH_ODOM_WHEEL4_SIGN      -1.0f
```

- 实测前进 `1000 mm` 后里程计明显偏短，需要增大轮径。
- 实测前进 `1000 mm` 后里程计明显偏长，需要减小轮径。
- 单个轮子的正方向与底盘速度定义相反时，修改对应轮子的符号。
- 四个轮子方向全部错误时，通常应检查电机安装方向和 `PATH_BODY_X_SIGN/PATH_BODY_Y_SIGN`。

## 安全测试

首次运行必须架空车轮：

1. 确认四个电机都能使能。
2. 检查直线运动时四个轮子的转向。
3. 检查原地旋转时四个轮子的转向。
4. 检查 IMU 航向误差符号。
5. 确认方向正确后再落地运行。

## 当前定位方式

当前版本使用固定时间速度前馈、IMU 航向闭环和四轮位置里程计 X/Y 位置闭环。电机反馈连续超过 `5` 个控制周期未更新时，位置修正会自动停用并退回速度前馈，避免使用过期位置继续修正。

全局位置由轮式里程计推算，长时间跑图仍会有累计误差，但比纯时间速度播放稳定。首次运行必须确认四轮位置返回方向正确，否则位置环会主动放大误差。

## 调试变量

可在 Keil Debug Watch 中观察：

- `g_path_index`：当前执行的路径点索引。
- `g_odom_x_mm/g_odom_y_mm`：四轮位置积分得到的当前 X/Y 坐标。
- `g_path_position_error_mm`：当前位置与路径目标点的距离误差。
- `g_motor_feedback_ok`：四轮位置反馈有效且位置环正在参与控制时为 `1`。
- `g_path_yaw_error_deg`：IMU 航向误差。
- `g_path_vx_cmd/g_path_vy_cmd/g_path_omega_cmd`：最终发送给底盘速度层的指令。

如果 `g_motor_feedback_ok` 始终为 `0`，控制器会停在启动等待阶段，不会带位置误差运行。此时应检查 CAN 返回帧、电机地址和 `S_CPOS` 读取。
