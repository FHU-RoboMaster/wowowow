# can_device

板级 FDCAN 与电机注册入口。编译时由 `BOARD_IS_MAIN` / `BOARD_IS_SLAVE` 选择角色。

## 电机分配

| 板子 | 外设 | 设备 |
| --- | --- | --- |
| 主板 | FDCAN1 | M3508 摩擦轮 ID1、ID2 |
| 从板 | FDCAN2 | M3508 底盘 ID1~4；DM4310 拨盘 ID5 / 反馈 `0x15`（POS_VEL） |
| 两板 | FDCAN3 | CAN FD 双板通信（`board_comm`，1 ms） |

拨盘按位置-速度（POS_VEL）模式注册。底盘电机按逻辑顺序
`[FL, FR, RL, RR]` 注册为 `ID 1/2/4/3`，方向沿用旧车标定。

## 初始化

```text
can_device_Init()
  ├─ STM32FDCAN_Init(本板电机总线)、STM32FDCAN_Init(FDCAN3)
  ├─ ConfigAcceptAllFilter -> FIFO0
  ├─ dj_motor_bus_init（两块板）/ dm_motor_bus_init（从板拨盘）
  ├─ dj_motor_init / dm_motor_init 注册本板电机
  ├─ board_comm_init(FDCAN3, 本板角色)
  ├─ STM32FDCAN_Start(电机总线、FDCAN3)
  └─ 安全状态：DJI 全零帧，DM 失能帧（从板拨盘）
```

上层通过 `can_device_get_friction_left/right`（主板）或
`can_device_get_chassis(index)/trigger`（从板）取得电机对象。
