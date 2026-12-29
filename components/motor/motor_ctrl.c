#include "motor_ctrl.h"

#include <stdlib.h>

#include "motor.h"

static int clamp_int(int val, int lo, int hi) {
  if (val < lo)
    return lo;
  if (val > hi)
    return hi;
  return val;
}

static float clamp_float(float val, float lo, float hi) {
  if (val < lo)
    return lo;
  if (val > hi)
    return hi;
  return val;
}

static int map_cmd_to_pwm(int cmd, int min_pwm, int max_pwm, float trim) {
  if (cmd == 0) {
    return 0;
  }

  int sign = (cmd > 0) ? 1 : -1;
  int mag = clamp_int(abs(cmd), 0, 100);

  float span = (float)(max_pwm - min_pwm) * trim;
  if (span < 0.0f) {
    span = 0.0f;
  }

  float pwm = (float)min_pwm + ((float)mag / 100.0f) * span;
  int out = clamp_int((int)(pwm + 0.5f), 0, max_pwm);
  return sign * out;
}

static int slew_axis(int cur, int target, int accel_step, int decel_step,
                     int zero_hold_ticks, int *hold_ticks, int *last_dir) {
  if (cur != 0) {
    *last_dir = (cur > 0) ? 1 : -1;
  }

  // Đang ở 0% mà lệnh mới ngược chiều -> giữ 0 đủ zero_hold_ticks rồi mới đảo
  if (cur == 0 && target != 0 && *last_dir != 0) {
    int tgt_dir = (target > 0) ? 1 : -1;
    if (tgt_dir != *last_dir) {
      if (*hold_ticks > 0) {
        (*hold_ticks)--;
        return 0;
      }
      *last_dir = tgt_dir;
    }
  }

  // Đang chạy mà lệnh mới ngược chiều -> giảm mềm về 0% trước
  if (cur != 0 && target != 0) {
    int cur_dir = (cur > 0) ? 1 : -1;
    int tgt_dir = (target > 0) ? 1 : -1;
    if (cur_dir != tgt_dir) {
      int next = (cur > 0) ? (cur - decel_step) : (cur + decel_step);
      if ((cur > 0 && next <= 0) || (cur < 0 && next >= 0)) {
        *hold_ticks = zero_hold_ticks;
        return 0;
      }
      return next;
    }
  }

  if (cur == 0 && target == 0) {
    if (*hold_ticks > 0) {
      (*hold_ticks)--;
    }
    return 0;
  }

  int step = (abs(target) > abs(cur)) ? accel_step : decel_step;
  if (cur < target) {
    cur += step;
    if (cur > target)
      cur = target;
  } else if (cur > target) {
    cur -= step;
    if (cur < target)
      cur = target;
  }

  if (cur == 0) {
    *hold_ticks = zero_hold_ticks;
  }
  return cur;
}

esp_err_t motor_ctrl_init(motor_ctrl_t *c, const motor_ctrl_config_t *cfg) {
  if (c == NULL || cfg == NULL) {
    return ESP_ERR_INVALID_ARG;
  }

  c->cfg.max_pwm = clamp_int(cfg->max_pwm, 1, 100);
  c->cfg.min_pwm_left = clamp_int(cfg->min_pwm_left, 0, c->cfg.max_pwm);
  c->cfg.min_pwm_right = clamp_int(cfg->min_pwm_right, 0, c->cfg.max_pwm);
  c->cfg.trim_left = clamp_float(cfg->trim_left, 0.50f, 1.00f);
  c->cfg.trim_right = clamp_float(cfg->trim_right, 0.50f, 1.00f);
  c->cfg.accel_step = clamp_int(cfg->accel_step, 1, 100);
  c->cfg.decel_step = clamp_int(cfg->decel_step, 1, 100);
  c->cfg.zero_hold_ticks = clamp_int(cfg->zero_hold_ticks, 0, 100);

  c->target_pwm_left = 0;
  c->target_pwm_right = 0;
  c->cur_pwm_left = 0;
  c->cur_pwm_right = 0;
  c->hold_left = 0;
  c->hold_right = 0;
  c->last_dir_left = 0;
  c->last_dir_right = 0;

  return ESP_OK;
}

void motor_ctrl_set_cmd(motor_ctrl_t *c, int left_cmd, int right_cmd) {
  if (c == NULL)
    return;

  left_cmd = clamp_int(left_cmd, -100, 100);
  right_cmd = clamp_int(right_cmd, -100, 100);

  c->target_pwm_left = map_cmd_to_pwm(left_cmd, c->cfg.min_pwm_left,
                                      c->cfg.max_pwm, c->cfg.trim_left);
  c->target_pwm_right = map_cmd_to_pwm(right_cmd, c->cfg.min_pwm_right,
                                       c->cfg.max_pwm, c->cfg.trim_right);
}

void motor_ctrl_drive_arcade(motor_ctrl_t *c, int base, int turn) {
  if (c == NULL)
    return;

  base = clamp_int(base, -100, 100);
  turn = clamp_int(turn, -100, 100);

  int left = base + turn;
  int right = base - turn;

  // Giữ nguyên chênh lệch lái khi một bên chạm biên ±100
  int max_mag = (abs(left) > abs(right)) ? abs(left) : abs(right);
  if (max_mag > 100) {
    int excess = max_mag - 100;
    if (base >= 0) {
      left -= excess;
      right -= excess;
    } else {
      left += excess;
      right += excess;
    }
    left = clamp_int(left, -100, 100);
    right = clamp_int(right, -100, 100);
  }

  motor_ctrl_set_cmd(c, left, right);
}

void motor_ctrl_stop_smooth(motor_ctrl_t *c) {
  if (c == NULL)
    return;
  c->target_pwm_left = 0;
  c->target_pwm_right = 0;
}

esp_err_t motor_ctrl_stop_immediate(motor_ctrl_t *c) {
  if (c == NULL) {
    return ESP_ERR_INVALID_ARG;
  }

  c->target_pwm_left = 0;
  c->target_pwm_right = 0;
  c->cur_pwm_left = 0;
  c->cur_pwm_right = 0;
  c->hold_left = c->cfg.zero_hold_ticks;
  c->hold_right = c->cfg.zero_hold_ticks;

  return motor_stop();
}

esp_err_t motor_ctrl_update(motor_ctrl_t *c) {
  if (c == NULL) {
    return ESP_ERR_INVALID_ARG;
  }

  c->cur_pwm_left = slew_axis(
      c->cur_pwm_left, c->target_pwm_left, c->cfg.accel_step, c->cfg.decel_step,
      c->cfg.zero_hold_ticks, &c->hold_left, &c->last_dir_left);

  c->cur_pwm_right =
      slew_axis(c->cur_pwm_right, c->target_pwm_right, c->cfg.accel_step,
                c->cfg.decel_step, c->cfg.zero_hold_ticks, &c->hold_right,
                &c->last_dir_right);

  return motor_set_speed(c->cur_pwm_left, c->cur_pwm_right);
}

void motor_ctrl_get_state(const motor_ctrl_t *c, int *out_cur_left,
                          int *out_cur_right) {
  if (c == NULL)
    return;
  if (out_cur_left != NULL)
    *out_cur_left = c->cur_pwm_left;
  if (out_cur_right != NULL)
    *out_cur_right = c->cur_pwm_right;
}