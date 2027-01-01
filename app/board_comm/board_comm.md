# board_comm

CAN3 双板通信，使用 CAN FD、11 bit 标准帧、64 字节、1 ms 周期，协议版本 4。

| 方向 | 标准帧 ID |
| --- | --- |
| 主板 -> 从板 | `0x300` |
| 从板 -> 主板 | `0x301` |

帧头 12 字节：`magic(1)`、`version(1)`、`src_role(1)`、`flags(1)`、`seq(2)`、`payload_len(2)`、`uptime_ms(4)`；其后为 52 字节负载。

载荷类型和标志定义在 `board_comm.h`：

- `board_comm_command_t`：`vx/vy/wz`、`armed/friction-ready/spin` 标志、`shoot_mode`（主板 -> 从板）；
- `board_comm_status_t`：拨盘在线标志 `DIAL_ONLINE`，以及从板裁判系统实时弹速 `bullet_speed`（m/s；供主板视觉姿态帧转发）（从板 -> 主板）。

`board_comm_task` 每 1 ms 汇总各控制计算模块的结果并发送；控制计算模块通过 `board_comm_get_command()` / `board_comm_get_status()` 读取对板数据。链路超时 20 ms。
