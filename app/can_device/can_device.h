/**
 * @file can_device.h
 * @brief 主板 FDCAN 总线与电机注册入口（FDCAN1: 摩擦轮，FDCAN3: 双板通信）。
 */
#pragma once

#include "board_config.h"
#include "dj_motor_ctrl.h"

#ifndef BOARD_IS_MAIN
#error "This can_device.h belongs to the main board (BOARD_IS_MAIN)"
#endif

#ifdef __cplusplus
extern "C" {
#endif

/** 初始化主板 FDCAN1/FDCAN3、注册摩擦轮、启动 CAN3 通信并进入安全状态。 */
void can_device_Init(void);

dj_motor_t *can_device_get_friction_left(void);
dj_motor_t *can_device_get_friction_right(void);

/* 兼容旧版 VT13 底盘控制源码；主板没有 FDCAN2 电机总线，返回 NULL。 */
dj_motor_bus_t *can_device_get_fdcan2_dj_bus(void);

#ifdef __cplusplus
}
#endif
