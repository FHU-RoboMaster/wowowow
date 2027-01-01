/**
 * @file robot_mode.h
 * @brief 遥控器模式仲裁（底盘模式权限）。
 */
#pragma once

#include <stdbool.h>
#include <stdint.h>

#include "comp_cmd.h"

typedef enum {
  ROBOT_MODE_ESTOP = 0, /* 左开关上档或遥控离线 */
  ROBOT_MODE_FOLLOW,    /* 左开关中档：底盘跟随云台 */
  ROBOT_MODE_SPIN,      /* 左开关下档：小陀螺 */
  ROBOT_MODE_COUNT
} robot_mode_e;

typedef enum {
  ROBOT_CHASSIS_WZ_ZERO = 0,  /* wz = 0 */
  ROBOT_CHASSIS_WZ_DIRECT_RX, /* wz = 右摇杆 X */
  ROBOT_CHASSIS_WZ_FOLLOW,    /* wz 由云台下发的 yaw 归一化值计算 */
  ROBOT_CHASSIS_WZ_SPIN       /* wz = 固定值 */
} robot_chassis_wz_e;

typedef struct {
  bool chassis_en;
  robot_chassis_wz_e chassis_wz;
} robot_perm_t;

void robot_mode_update(const cmd_rc_t *rc);
robot_mode_e robot_mode_get(void);
const robot_perm_t *robot_mode_get_perm(void);
