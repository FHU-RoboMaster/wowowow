#pragma once

#include "vision_link.h"

#ifdef __cplusplus
extern "C" {
#endif

//! 全局视觉通信对象指针，供调试/状态观测只读获取最新视觉快照。
extern Vision_t *vision;

//! FreeRTOS 中视觉通信任务入口（USB CDC）。
void vision_task(void *argument);

#ifdef __cplusplus
}
#endif
