#pragma once

#include "esp_err.h"

#ifdef __cplusplus
extern "C" {
#endif

#define MOTOR_CTRL_PERIOD_MS                                                   \
  10 // Chu kỳ gọi motor_ctrl_update(): 10 ms (100 Hz)

typedef struct {
  int min_pwm_left;    // Ngưỡng PWM tối thiểu để bánh trái lăn (%)
  int min_pwm_right;   // Ngưỡng PWM tối thiểu để bánh phải lăn (%)
  int max_pwm;         // Trần PWM an toàn (%)
  float trim_left;     // 0.50 .. 1.00 (bên nhanh hơn thì hạ xuống)
  float trim_right;    // 0.50 .. 1.00
  int accel_step;      // % tăng tối đa mỗi 10 ms
  int decel_step;      // % giảm tối đa mỗi 10 ms
  int zero_hold_ticks; // Số chu kỳ giữ 0% trước khi đảo chiều (15 = 150 ms)
} motor_ctrl_config_t;

typedef struct {
  motor_ctrl_config_t cfg;

  int target_pwm_left;
  int target_pwm_right;
  int cur_pwm_left;
  int cur_pwm_right;
  int hold_left;
  int hold_right;
  int last_dir_left;
  int last_dir_right;
} motor_ctrl_t;

esp_err_t motor_ctrl_init(motor_ctrl_t *c, const motor_ctrl_config_t *cfg);

// Đặt lệnh logic trực tiếp trái/phải trong [-100 .. 100]
void motor_ctrl_set_cmd(motor_ctrl_t *c, int left_cmd, int right_cmd);

// Trộn vi sai giữ góc lái: base [-100..100], turn > 0 rẽ phải, turn < 0 rẽ trái
void motor_ctrl_drive_arcade(motor_ctrl_t *c, int base, int turn);

// Giảm tốc êm về 0% (không chặn)
void motor_ctrl_stop_smooth(motor_ctrl_t *c);

// Cắt ngay về 0% và đồng bộ trạng thái (dùng khi lỗi / trước khi tắt EN)
esp_err_t motor_ctrl_stop_immediate(motor_ctrl_t *c);

// Gọi đều mỗi MOTOR_CTRL_PERIOD_MS (10 ms)
esp_err_t motor_ctrl_update(motor_ctrl_t *c);

// Đọc PWM thực tế hiện tại để log/debug
void motor_ctrl_get_state(const motor_ctrl_t *c, int *out_cur_left,
                          int *out_cur_right);

#ifdef __cplusplus
}
#endif
