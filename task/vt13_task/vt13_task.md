# vt13_task

VT13 图传遥控器任务.初始化 UART7 上的 VT13 接收逻辑,周期性刷新解析结果.

## 任务流程

```c
void vt13_task(void* argument) {
  static vt13_t instance;
  err_t status = vt13_init(&instance, &huart7);
  vt13 = &instance;                          /* 全局指针,供控制模块读取 */
  if (status == OK) status = vt13_start(vt13);
  ASSERT(status == OK);
  if (status != OK) { vTaskDelete(NULL); return; }

  for (;;) vt13_update(vt13, 20u);           /* 20ms 超时刷新 */
}
```

## 对外接口

| 接口 | 说明 |
| --- | --- |
| `void vt13_task(void* argument)` | 任务入口 |
| `vt13_t* vt13` | 全局对象指针,`calculate/vt13_calculate` 的控制模块经 `vt13->cmd` 读取遥控数据 |

## 依赖模块

- `modules/vt13`:VT13 协议解析(`vt13_init` / `vt13_start` / `vt13_update`)
- `Core/Src/usart.c`:`huart7`

## 注意事项

- **当前只有源码参与编译，不会自动启动**：`task/CMakeLists.txt` 已包含 `vt13_task.c`，但 `Core/Src/freertos.c` 未创建 `vt13` 线程，`Core/Src/main.c` 也未调用 `MX_UART7_Init()`；要启用需同时补任务创建和 UART7 初始化确认。
- 串口独立使用 `huart7`，与 `game_task` 使用的串口不冲突；当前 `usart.c` 中 `UART7` 波特率为 115200，实机接入 VT13 图传时请在 CubeMX 按协议确认（常见为 921600）。
- `vt13.h` 由 `modules/vt13` 的 include 路径提供。
