# board_comm_task

CAN3 双板通信任务，每 1 ms 汇总本板控制计算模块的结果并发送一帧。

- **主板**：读取 `chassis/shoot` 控制计算模块的状态，构造 `board_comm_command_t` 并通过 `0x300` 发送；
- **从板**：读取 `shoot` 控制计算模块的在线状态，构造 `board_comm_status_t` 并通过 `0x301` 发送；其中包含拨盘在线标志和裁判系统实时弹速 `bullet_speed`。

链路超时由 `board_comm_get_command()` / `board_comm_get_status()` 在读取时检查，超时 20 ms。载荷定义和通信协议见 `app/board_comm/board_comm.md`。
