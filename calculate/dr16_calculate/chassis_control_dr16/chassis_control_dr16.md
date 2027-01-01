# chassis_control_dr16

> 底盘控制计算模块（DR16 遥控器、双板角色区分）

## 概述

本模块从 `app/control/control.c` 中拆出，重新回到 `calculate/` 控制计算层。两块板编译同一份源码，通过 `BOARD_IS_MAIN` / `BOARD_IS_SLAVE` 区分职责：

- **主板**：读取 DR16 左摇杆和左开关，生成底盘速度指令 `(vx, vy, wz)`，不直接驱动底盘电机；
- **从板**：通过 CAN3 读取主板速度指令，完成麦克纳姆逆解、四路 M3508 速度闭环和小陀螺。

电机由 `app/can_device` 在调度器启动前注册，本模块不再负责 CAN 注册。

## 电机配置（从板）

FDCAN2，四路 M3508，控制组 `0x200`：

| 轮位 / 索引 | 设备 ID | 方向取反 |
| --- | :---: | :---: |
| 左前 `FL` (`[0]`) | 1 | 是 |
| 右前 `FR` (`[1]`) | 2 | 否 |
| 左后 `RL` (`[2]`) | 4 | 是 |
| 右后 `RR` (`[3]`) | 3 | 否 |

更换电机或重装底盘后，在 `app/can_device/can_device.c` 中核对 CAN ID 和 `reversed`。

## 坐标系与量纲

`chassis_control_command_t` 为机体坐标系速度，量纲是 **M3508 转子 RPM**（不是 m/s）：

- `+vx` 前进（`+X`）、`+vy` 左移（`+Y`）、`+wz` 俯视**逆时针**；
- 主板生成：`vx = -ch.l.y * CHASSIS_MAX_LINEAR_SPEED`、`vy = -ch.l.x * CHASSIS_MAX_LINEAR_SPEED`；`wz` 按模式取云台跟随值、小陀螺固定值或 0。

## 控制流程

1. 主板由 `component/robot_mode` 根据左开关产生权限：中档 = 跟随、下档 = 小陀螺、上档 = 停；DR16 离线时 `robot_mode` 回 ESTOP。`Chassis_Mode()` 先检查 DR16 在线与 `perm->chassis_en`，不满足直接停；
2. 跟随时用 `chassis_set_gimbal_yaw_norm()` 接收云台下发的归一化 Yaw，只做死区和比例换算；小陀螺只输出固定 `wz`；
3. 主板把 `(vx, vy, wz)` 与 `ARMED/SPIN` 等标志交给 `board_comm_task`（CAN3 `0x300`）；
4. 从板 `Chassis_Mode()` 读取命令，用 `chassis_dynamics_inverse()` 做 `[FL, FR, RL, RR]` 逆解；
5. 小陀螺：仅当 `ARMED && SPIN` 时，用四轮逻辑轮速 `speed_rpm` 平均值作为反馈、`command.wz` 作为前馈/目标，经 `spin_pid` 得到修正量后叠加到 `wz`；平移项在四轮平均中自然抵消，因此边转边平移不影响自转闭环；
6. 四路 M3508 通过 `app/pid_device` 位置式 PID 速度闭环，`20 ms` 内无反馈视为离线；
7. 未 armed、CAN3 链路丢失、任一电机离线或控制失败时，重置四路 PID 并 `dj_motor_zero_and_flush()` 发全零帧（四轮整体停机）。

## API

| 接口 | 说明 |
| --- | --- |
| `void chassis_control_init(void)` | 初始化本模块状态；电机已在 `can_device` 注册 |
| `void chassis_speed_pid_init(void)` | 从板初始化四路 M3508 速度环 PID；主板为空实现 |
| `void Chassis_Mode(void)` | 2 ms 周期入口，主板生成指令，从板执行控制 |
| `void chassis_set_gimbal_yaw_norm(float yaw_norm)` | 云台跟随接口：接收归一化 Yaw |
| `void chassis_control_get_state(chassis_control_state_t*)` | 主板读取最新底盘状态 |
| `bool chassis_control_is_armed(void)` | 主板读取底盘是否允许行驶 |

## 参数位置

- 主板速度映射：`CHASSIS_MAX_LINEAR_SPEED`、`CHASSIS_MAX_ANGULAR_RATE`；跟随：`CHASSIS_FOLLOW_GAIN`、`CHASSIS_FOLLOW_DEADBAND`；
- 小陀螺（从板）：`CHASSIS_SPIN_PID_KP`（5）、`CHASSIS_SPIN_PID_KI`（0.5）、`CHASSIS_SPIN_PID_MAX`（1500）、`CHASSIS_SPIN_PID_IMAX`（1000）；
- 统一斜坡：`CHASSIS_WZ_SLEW`（150000 rpm/s，2 ms 一步约 300）；
- 速度环 PID：`chassis_pid_kp={10,10,10,10}`、`chassis_pid_ki={0.5,0.5,0.5,0.5}`、`chassis_pid_kd={0,0,0,0}`，`MaxOut=12000`、`IntegralLimit=3000`、`Output/Derivative RC=0.0002`；
- 电机离线判定：`CHASSIS_MOTOR_TIMEOUT_MS`（20）。
