/**
 * @file chassis_control.h
 * @brief 主板底盘指令生成接口（DR16 遥控器 -> CAN3 速度与模式指令）。
 */
#pragma once

#include "board_config.h"
#include "comp_cmd.h"
#include <stdbool.h>

#ifndef BOARD_IS_MAIN
#error "This chassis_control.h belongs to the main board (BOARD_IS_MAIN)"
#endif

/** 底盘机体坐标系速度指令（M3508 转子 RPM 量纲）。 */
typedef struct {
  float vx; /**< +X 前进 */
  float vy; /**< +Y 左移 */
  float wz; /**< +wz 逆时针 */
} chassis_control_command_t;

/** 主板发往 CAN3 的底盘一致快照。 */
typedef struct {
  chassis_control_command_t command;
  bool armed;
  bool spin;
} chassis_control_state_t;

void chassis_control_init(void);
void Chassis_Mode(void);

/** 云台跟随接口：云台把归一化 Yaw (-1..1) 下发给底盘。 */
void chassis_set_gimbal_yaw_norm(float yaw_norm);

void chassis_control_get_state(chassis_control_state_t *state);
bool chassis_control_is_armed(void);
