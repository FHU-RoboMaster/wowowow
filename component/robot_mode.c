/**
 * @file robot_mode.c
 * @brief 遥控器模式仲裁实现。
 */
#include "robot_mode.h"

#include <stddef.h>

static volatile robot_mode_e s_robot_mode = ROBOT_MODE_ESTOP;

static const robot_perm_t s_mode_table[ROBOT_MODE_COUNT] = {
    [ROBOT_MODE_ESTOP] = {
        .chassis_en = false,
        .chassis_wz = ROBOT_CHASSIS_WZ_ZERO,
    },
    [ROBOT_MODE_FOLLOW] = {
        .chassis_en = true,
        .chassis_wz = ROBOT_CHASSIS_WZ_FOLLOW,
    },
    [ROBOT_MODE_SPIN] = {
        .chassis_en = true,
        .chassis_wz = ROBOT_CHASSIS_WZ_SPIN,
    },
};

static robot_mode_e robot_mode_decode(const cmd_rc_t *rc) {
  if (rc->sw_l == CMD_SW_MID) {
    return ROBOT_MODE_FOLLOW;
  }
  if (rc->sw_l == CMD_SW_DOWN) {
    return ROBOT_MODE_SPIN;
  }
  return ROBOT_MODE_ESTOP;
}

void robot_mode_update(const cmd_rc_t *rc) {
  if (rc == NULL) {
    s_robot_mode = ROBOT_MODE_ESTOP;
    return;
  }
  s_robot_mode = robot_mode_decode(rc);
}

robot_mode_e robot_mode_get(void) {
  return s_robot_mode;
}

const robot_perm_t *robot_mode_get_perm(void) {
  robot_mode_e mode = s_robot_mode;
  if ((unsigned)mode >= (unsigned)ROBOT_MODE_COUNT) {
    return &s_mode_table[ROBOT_MODE_ESTOP];
  }
  return &s_mode_table[mode];
}
