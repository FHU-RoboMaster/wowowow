# 星归步兵主板固件说明（`BOARD_IS_MAIN=1`）

本目录为 STM32H723 双板步兵的**主板工程**，与从板工程 [xing-guibu-congban](../xing-guibu-congban) 按硬件分工独立裁剪，共享底层库（`component/`、`tool/`、`arithmetic/`、`bsp/{dwt,bsp_uart,bsp_fdcan,bsp_gpio,log}`、`modules/motor/`、`app/board_comm/`、`app/pid_device/`）需保持双板同步。

## 主板硬件与职责

| 外设 / 总线 | 连接对象 | 模块与任务 |
| --- | --- | --- |
| `FDCAN1` | 左/右 M3508 摩擦轮（ID 1/2） | `app/can_device`、`calculate/dr16_calculate/shoot_control_dr16` |
| `FDCAN3` | CAN FD 双板通信（`0x300` 下发命令，`0x301` 接收从板状态） | `app/board_comm`、`task/board_comm_task`（1 ms） |
| `UART5` | DR16 遥控器接收（离线超时 60 ms，含拨轮范围校验与临界区快照） | `modules/DR16`、`task/dr16_task` |
| `USART2` | DM-IMU-L1 RS485（2 Mbps，GYRO + EULER 交替轮询各 500 Hz） | `modules/dm_imu`、`task/imu_485_task`（1 ms `vTaskDelayUntil`） |
| `USB_OTG_HS` (FS PHY) | 视觉主机 USB CDC 链路（47B 上报 / 29B 接收，20 ms IN 卡死 Abort+Flush 自恢复） | `bsp/bsp_usb`、`modules/vision`、`task/vision_task`（500 Hz） |
| `PC15`（`POWER_5V`） | PWM 接口 5V 电源使能（高有效） | `Core/Src/main.c` 上电拉高，日志 `PWM 接口 5V 电源已使能（PC15）` |

### FreeRTOS 任务清单（`Core/Src/freertos.c`）

- `dr16`（Normal）、`imu`（High）、`vision`（BelowNormal）、`chassis`（Normal，2 ms）、`shoot`（Normal，2 ms）、`board_comm`（Normal，1 ms）。
- 堆 `ucHeap[65536]` 位于 `.axi_ram`，Timer Task 栈 `512` words（2 KB）；已实现 `vApplicationStackOverflowHook`、`vApplicationMallocFailedHook` 及任务创建失败停机保护。

> 本工程已移除云台控制层：`gimbal_task`、`gimbal_control_dr16` / `gimbal_control_vt13`、YAW/pitch 电机注册，以及旧的本地 YAW 跟随、折叠联锁、视觉目标注入与视觉开火均已删除。底盘保留 `chassis_set_gimbal_yaw_norm()` 接口，由后续云台层下发归一化 Yaw；小陀螺为固定 `wz`，发射只由 DR16 控制。

## 控制与保护机制

1. **视觉通信**（`task/vision_task`）：
   - 500 Hz 上报 IMU 姿态与实时弹速；实时弹速由从板经 CAN3 转发并在裁判系统离线后清零；
   - 接收帧按 `rx_ok_count` 去重（同毫秒不丢帧）；视觉目标与开火指令不再参与任何控制环。
2. **发射控制**（`calculate/dr16_calculate/shoot_control_dr16`）：
   - 两路 M3508 摩擦轮速度闭环（`1600 RPM` 连续 10 拍就绪，低于 `1000 RPM` 掉速保护）；摩擦轮在 `armed` 时启动；
   - 发射模式由 DR16 右拨轮生成（正向单发、反向连发），需 `armed`、摩擦轮 ready 与拨盘在线。
3. **CAN3 双板命令帧（`0x300`，1 ms，超时 20 ms）**：
   - 字段：`vx/vy/wz`、`shoot_mode`、`flags`（`ARMED`、`FRICTION_READY`、`SPIN`）；
   - 从板状态帧（`0x301`）：`flags`（`DIAL_ONLINE`）、`bullet_speed`。
4. **底盘**：
   - 模式由 `component/robot_mode` 根据左开关统一给出底盘权限，`Chassis_Mode()` 只查权限；
   - 主板生成 `(vx, vy, wz)` 与模式标志，从板执行麦轮逆解、四路 M3508 速度闭环与小陀螺；
   - 左开关中档为跟随（底盘按云台下发的归一化 Yaw 旋转，未接云台时只平移）、下档为小陀螺（固定 `wz`）、上档为全停；DR16 离线回 ESTOP。

## 临时调试功能

- **台架旁路开关**（`component/comp_test.h`，默认全部为 `0`，两块板该头文件内容相同）：仅在台架单模块测试时打开；正式上场前必须全部改回 `0` 并重新编译烧录两块板。所有旁路都不绕过 armed 与 CAN3 链路。

| 宏 | 所在板 | 绕过的条件 |
| --- | --- | --- |
| `COMP_TEST_BYPASS_MAIN_FRICTION_READY` | 主板 | 发射模式生成不再要求摩擦轮 ready |
| `COMP_TEST_BYPASS_SLAVE_DIAL_FRICTION` | 从板 | 拨盘不再要求 `FRICTION_READY` 标志 |

台架组合：拨盘（接摩擦轮）无需旁路；拨盘（不接摩擦轮）用 `MAIN_FRICTION_READY` + `SLAVE_DIAL_FRICTION`。

**台架测试最小硬件前提**：

- DR16：主板 + 接收机；
- IMU：主板 + DM-IMU-L1（RS485）；
- 视觉 USB：主板 + PC（接 IMU 才能上报真实姿态；仅用于状态上报与调试）；
- 裁判系统：从板 + 裁判系统串口（看弹速还需主板/CAN3 和视觉 PC 或调试器）；
- 主从 CAN3：主板 + 从板 + CAN3；
- 底盘平移 / 小陀螺：主板 + 从板 + 遥控 + CAN3 + 四个底盘电机；
- 摩擦轮：主板 + 遥控 + 两个摩擦轮；
- 拨盘（接摩擦轮）：主板 + 从板 + 遥控 + CAN3 + 两个摩擦轮 + 拨盘；
- 拨盘（不接摩擦轮）：同上但去掉摩擦轮，并使用 `MAIN_FRICTION_READY` + `SLAVE_DIAL_FRICTION`。

## 装车前必检标定项

- **极性/转向（装车前暂保留原值）**：
  - `app/can_device/can_device.c`：`friction_left` / `friction_right` 的 `reversed`（对置双摩擦轮通常需一路取反）；
  - `calculate/dr16_calculate/chassis_control_dr16/chassis_control.c`：`vx` / `vy` 摇杆符号、`CHASSIS_FOLLOW_GAIN` / `CHASSIS_FOLLOW_DEADBAND`；
  - `task/vision_task/vision_task.c`：`VISION_IMU_YAW_SIGN`、`VISION_IMU_PITCH_SIGN`（仅用于视觉上报姿态）。
- **正式上场**：在 `Core/Src/main.c` 开启独立看门狗（`IWDG`）并由核心控制任务喂狗；并确认 `component/comp_test.h` 中两个台架旁路宏全部为 `0`。

## 构建

```powershell
cmake --preset Debug
cmake --build --preset Debug
```

`Release` 构建将 `Debug` 替换为 `Release`。

## 代码导航（函数名跳转到定义）

已在 `.vscode/settings.json` 配置 STM32Cube clangd 直接启动本机 clangd，索引来自 `build/Debug/compile_commands.json`（由 `.clangd` 指定，CMake 配置时自动生成）。

- `F12` / `Ctrl+点击`：跳到函数、变量、类型、宏的定义；`Alt+F12` 预览；`Shift+F12` 查引用；`Ctrl+T` 搜工程符号；`Alt+O` 头源切换。
- 新增/删除源文件或修改 CMake 后，重新执行 `cmake --preset Debug` 刷新编译数据库，再执行 `STM32Cube clangd: Restart`。
- 切到 `Release` 预设时，把 `.clangd` 的 `build/Debug` 改为 `build/Release`。
- 完整说明（含换电脑、切换 C/C++ 扩展）见 [上级目录 README](../README.md)。
