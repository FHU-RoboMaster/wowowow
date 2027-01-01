/**
 * @file chassis_control.c
 * @brief 主板底盘速度与模式指令生成实现（DR16 遥控器）。
 */
#include "chassis_control.h"

#include <math.h>
#include <stdbool.h>
#include <string.h>

#include "FreeRTOS.h"
#include "dr16.h"
#include "robot_mode.h"
#include "task.h"

extern DR16_t *dr16;

/* 底盘速度映射参数（M3508 转子 RPM 量纲）。 */
#define CHASSIS_MAX_LINEAR_SPEED (3000.0f)
#define CHASSIS_MAX_ANGULAR_RATE (3000.0f)

/* 云台跟随：云台把 Yaw 归一化到 -1..1 后下发，这里只做死区与比例换算。 */
#define CHASSIS_FOLLOW_GAIN (1.0f)
#define CHASSIS_FOLLOW_DEADBAND (0.17f)

static chassis_control_state_t chassis_state;
static volatile float s_gimbal_yaw_norm;

static float clamp_f(float val, float limit) {
  if (val > limit) {
    return limit;
  }
  if (val < -limit) {
    return -limit;
  }
  return val;
}

static void chassis_clamp_stick_vector(float *x, float *y) {
  const float mag_sq = (*x * *x) + (*y * *y);
  if (mag_sq > 1.0f) {
    const float scale = 1.0f / sqrtf(mag_sq);
    *x *= scale;
    *y *= scale;
  }
}

static void chassis_stop(void) {
  taskENTER_CRITICAL();
  memset(&chassis_state, 0, sizeof(chassis_state));
  taskEXIT_CRITICAL();
}

static float chassis_calc_wz_norm(const cmd_rc_t *rc,
                                  robot_chassis_wz_e wz_mode) 
                                  {
  if (wz_mode == ROBOT_CHASSIS_WZ_ZERO) 
  {
    return 0.0f;
  }
  if (wz_mode == ROBOT_CHASSIS_WZ_DIRECT_RX) 
  {
    return rc->ch.r.x;
  }
  if (wz_mode == ROBOT_CHASSIS_WZ_SPIN) 
  {
    return 1.0f;
  }

  const float err = s_gimbal_yaw_norm;
  const float abs_err = fabsf(err);
  if (abs_err <= CHASSIS_FOLLOW_DEADBAND) 
  {
    return 0.0f;
  }

  float mag =
      (abs_err - CHASSIS_FOLLOW_DEADBAND) / (1.0f - CHASSIS_FOLLOW_DEADBAND);
  if (err < 0.0f) {
    mag = -mag;
  }
  return clamp_f(mag * CHASSIS_FOLLOW_GAIN, 1.0f);
}

void chassis_control_init(void) 
{
  chassis_stop();
  s_gimbal_yaw_norm = 0.0f;
}

void chassis_set_gimbal_yaw_norm(float yaw_norm) 
{
  s_gimbal_yaw_norm = clamp_f(yaw_norm, 1.0f);
}

static void chassis_control(const cmd_rc_t *rc, robot_chassis_wz_e wz_mode) {
  float stick_x = -rc->ch.l.y;
  float stick_y = -rc->ch.l.x;
  chassis_clamp_stick_vector(&stick_x, &stick_y);

  const float vx = stick_x * CHASSIS_MAX_LINEAR_SPEED;
  const float vy = stick_y * CHASSIS_MAX_LINEAR_SPEED;
  const float wz = chassis_calc_wz_norm(rc, wz_mode) * CHASSIS_MAX_ANGULAR_RATE;

  taskENTER_CRITICAL();
  chassis_state.command.vx = vx;
  chassis_state.command.vy = vy;
  chassis_state.command.wz = wz;
  chassis_state.armed = true;
  chassis_state.spin = (wz_mode == ROBOT_CHASSIS_WZ_SPIN);
  taskEXIT_CRITICAL();
}

void Chassis_Mode(void) {
  cmd_rc_t rc;
  if (!DR16_GetSnapshot(dr16, &rc)) {
    chassis_stop();
    return;
  }

  const robot_perm_t *perm = robot_mode_get_perm();
  if (!perm->chassis_en) {
    chassis_stop();
    return;
  }

  chassis_control(&rc, perm->chassis_wz);
}

void chassis_control_get_state(chassis_control_state_t *state) 
{
  if (state == NULL) {
    return;
  }
  taskENTER_CRITICAL();
  *state = chassis_state;
  taskEXIT_CRITICAL();
}

bool chassis_control_is_armed(void) 
{
  taskENTER_CRITICAL();
  const bool armed = chassis_state.armed;
  taskEXIT_CRITICAL();
  return armed;
}
