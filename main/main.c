#include <stdbool.h>

#include "board_pins.h"
#include "motor.h"
#include "motor_ctrl.h"

#include "esp_err.h"
#include "esp_log.h"
#include "freertos/FreeRTOS.h" // IWYU pragma: keep
#include "freertos/task.h"

static const char *TAG = "MOTOR_CTRL_TEST";
static motor_ctrl_t s_ctrl;

static void motor_test_abort(esp_err_t error) {
  ESP_LOGE(TAG, "Motor test aborted: %s", esp_err_to_name(error));
  (void)motor_ctrl_stop_immediate(&s_ctrl);
  (void)motor_enable(false);

  while (1) {
    vTaskDelay(pdMS_TO_TICKS(1000));
  }
}

static esp_err_t run_arcade_phase(const char *label, int base, int turn,
                                  int duration_ms, TickType_t *last_wake) {
  ESP_LOGI(TAG, "=== %s (base=%d, turn=%d, %d ms) ===", label, base, turn,
           duration_ms);

  motor_ctrl_drive_arcade(&s_ctrl, base, turn);

  const int total_ticks = duration_ms / MOTOR_CTRL_PERIOD_MS;
  for (int i = 0; i < total_ticks; i++) {
    esp_err_t err = motor_ctrl_update(&s_ctrl);
    if (err != ESP_OK) {
      return err;
    }

    if ((i % 50) == 0) { // Log mỗi 500 ms
      int cur_l = 0, cur_r = 0;
      motor_ctrl_get_state(&s_ctrl, &cur_l, &cur_r);
      ESP_LOGI(TAG, "  PWM thuc: L=%d%%, R=%d%%", cur_l, cur_r);
    }

    vTaskDelayUntil(last_wake, pdMS_TO_TICKS(MOTOR_CTRL_PERIOD_MS));
  }
  return ESP_OK;
}

static esp_err_t run_pause_phase(int duration_ms, TickType_t *last_wake) {
  ESP_LOGI(TAG, "=== PAUSE %d ms (smooth stop) ===", duration_ms);
  motor_ctrl_stop_smooth(&s_ctrl);

  const int total_ticks = duration_ms / MOTOR_CTRL_PERIOD_MS;
  for (int i = 0; i < total_ticks; i++) {
    esp_err_t err = motor_ctrl_update(&s_ctrl);
    if (err != ESP_OK) {
      return err;
    }
    vTaskDelayUntil(last_wake, pdMS_TO_TICKS(MOTOR_CTRL_PERIOD_MS));
  }
  return ESP_OK;
}

void app_main(void) {
  const motor_config_t hw_cfg = {
      .left_rpwm_gpio = PIN_BTS_LEFT_RPWM,
      .left_lpwm_gpio = PIN_BTS_LEFT_LPWM,
      .left_en_gpio = PIN_BTS_LEFT_EN,
      .right_rpwm_gpio = PIN_BTS_RIGHT_RPWM,
      .right_lpwm_gpio = PIN_BTS_RIGHT_LPWM,
      .right_en_gpio = PIN_BTS_RIGHT_EN,
  };

  const motor_ctrl_config_t ctrl_cfg = {
      .min_pwm_left = 18, // Hiệu chỉnh trên sàn có tải 2-3 kg
      .min_pwm_right = 18,
      .max_pwm = 60,         // Giữ <= 60 khi test nguồn tổ ong 12V-5A
      .trim_left = 1.00f,    // Lệch phải thì hạ trim_left (vd: 0.92f)
      .trim_right = 1.00f,   // Lệch trái thì hạ trim_right (vd: 0.92f)
      .accel_step = 2,       // Tăng tối đa 2% mỗi 10 ms
      .decel_step = 4,       // Giảm tối đa 4% mỗi 10 ms
      .zero_hold_ticks = 15, // Giữ 0% 150 ms trước khi đảo chiều
  };

  esp_err_t err = motor_init(&hw_cfg);
  if (err != ESP_OK) {
    ESP_LOGE(TAG, "motor_init failed: %s", esp_err_to_name(err));
    while (1) {
      vTaskDelay(pdMS_TO_TICKS(1000));
    }
  }

  err = motor_ctrl_init(&s_ctrl, &ctrl_cfg);
  if (err != ESP_OK) {
    motor_test_abort(err);
  }

  ESP_LOGW(TAG, "Test starts in 3 seconds...");
  vTaskDelay(pdMS_TO_TICKS(3000));

  err = motor_enable(true);
  if (err != ESP_OK) {
    motor_test_abort(err);
  }

  TickType_t last_wake = xTaskGetTickCount();

  // 1. Tiến 10s -> nghỉ 2s
  if ((err = run_arcade_phase("1. FORWARD", 35, 0, 10000, &last_wake)) !=
      ESP_OK) {
    motor_test_abort(err);
  }
  if ((err = run_pause_phase(2000, &last_wake)) != ESP_OK) {
    motor_test_abort(err);
  }

  // 2. Quay phải 5s -> nghỉ 2s
  if ((err = run_arcade_phase("2. TURN RIGHT", 0, 45, 5000, &last_wake)) !=
      ESP_OK) {
    motor_test_abort(err);
  }
  if ((err = run_pause_phase(2000, &last_wake)) != ESP_OK) {
    motor_test_abort(err);
  }

  // 3. Quay trái 5s -> nghỉ 2s
  if ((err = run_arcade_phase("3. TURN LEFT", 0, -45, 5000, &last_wake)) !=
      ESP_OK) {
    motor_test_abort(err);
  }
  if ((err = run_pause_phase(2000, &last_wake)) != ESP_OK) {
    motor_test_abort(err);
  }

  (void)motor_ctrl_stop_immediate(&s_ctrl);
  err = motor_enable(false);
  if (err != ESP_OK) {
    ESP_LOGE(TAG, "motor_enable(false) failed: %s", esp_err_to_name(err));
  }

  ESP_LOGI(TAG, "Cycle completed safely.");
  while (1) {
    vTaskDelay(pdMS_TO_TICKS(1000));
  }
}