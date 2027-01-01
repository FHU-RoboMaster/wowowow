# chassis_control_vt13

> 底盘控制计算模块（VT13 遥控器）

## 状态说明（按当前代码）

本目录源码已恢复，根 `CMakeLists.txt` 的 `vt13_calculate_legacy` 静态库会编译三个控制模块，但**不链接进固件，也不创建 VT13 控制任务**。旧控制与 DR16 版导出同名接口，同时加入固件会符号冲突；且 `chassis_control.c` 仍会自行注册四路底盘电机，与单板/从板 `can_device` 的注册逻辑重复。`can_device_get_fdcan2_dj_bus()` 已补回，主板因没有 FDCAN2 电机总线返回 `NULL`，仅用于保证旧源码可编译。真正启用 VT13 控制前，需改为复用 `can_device_get_chassis(index)`、避免重复注册，并单独接入任务/构建。

## 概述

麦克纳姆四轮底盘控制，复用 `modules/motor` 的 `dj_motor` 与 `app/chassis/chassis_dynamics` 的逆解。底盘速度量纲为 **M3508 转子 RPM**。

## 电机配置

FDCAN2，四路 M3508，控制组 `0x200`：

| 轮位 / 索引 | 设备 ID | 方向取反 |
| --- | :---: | :---: |
| 左前 `FL` (`[0]`) | 1 | 是 |
| 右前 `FR` (`[1]`) | 2 | 否 |
| 左后 `RL` (`[2]`) | 4 | 是 |
| 右后 `RR` (`[3]`) | 3 | 否 |

与 DR16 变体一致，`reversed=[true,false,true,false]` 与 `chassis_dynamics_inverse()` 配套，**不可全部改成 `false`**。

## 控制流程

1. 遥控器离线（`vt13 == NULL || !vt13->online_`）→ `chassis_stop()` 停底盘；
2. `mode_sw == vt13_CMD_SW_MID` → 正常控制：`vx = -l.y * 3000`、`vy = -l.x * 3000`、`wz = r.x * 3000`；
3. 其他档位 → 停底盘；**当前实现没有小陀螺分支**；
4. 逆解后四路 PID 速度闭环：`kp={12,8,8,14}`、`ki={0,0,0,2}`、`kd=0`，`MaxOut=12000`、`IntegralLimit=3000`、`RC=0.0002`；
5. `torque_ff_current` 来自 `chassis_dynamics_feedforward()`，但从未调用 `chassis_dynamics_set_attitude()`，因此前馈恒为 0；
6. 停机走 `dj_motor_zero_and_flush(bus, DJ_MOTOR_GROUP_200)`。

## 运动学

```
FL = -s·vx - s·vy + wz
FR =  s·vx - s·vy + wz
RL = -s·vx + s·vy + wz
RR =  s·vx + s·vy + wz        (s = √2/2)
```

坐标系 `+X` 前、`+Y` 左、`+wz` 俯视**逆时针**；输出顺序 `[FL, FR, RL, RR]`。本式与 `reversed=[T,F,T,F]` 配套，四轮全不取反时 `vx` 前进会变自转。

## 依赖模块

- `modules/motor/dj_motor`、`app/chassis/chassis_dynamics`、`arithmetic/pid/pid_location`、`modules/vt13`。

## API

| 接口 | 说明 |
| --- | --- |
| `err_t chassis_control_init(void)` | 初始化总线与四路 M3508（**会重复注册电机，启用前需改造**） |
| `void chassis_speed_pid_init(void)` | 初始化四路速度环 PID |
| `void Chassis_Mode(void)` | 周期入口，按 VT13 在线/档位控制底盘 |
