#include "motor.h"

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "driver/gpio.h"
#include "driver/ledc.h"
#include "esp_log.h"

// ======================================================
// 1. CẤU HÌNH PWM (giữ riêng Timer 0 cho động cơ)
// ======================================================

#define MOTOR_PWM_MODE LEDC_LOW_SPEED_MODE
#define MOTOR_PWM_TIMER LEDC_TIMER_0

#define MOTOR_PWM_FREQUENCY 20000
#define MOTOR_PWM_RESOLUTION LEDC_TIMER_10_BIT
#define MOTOR_PWM_MAX_DUTY 1023

// ======================================================
// 2. KÊNH PWM
// ======================================================

// Nhóm động cơ bên trái
#define LEFT_RPWM_CHANNEL LEDC_CHANNEL_0
#define LEFT_LPWM_CHANNEL LEDC_CHANNEL_1

// Nhóm động cơ bên phải
#define RIGHT_RPWM_CHANNEL LEDC_CHANNEL_2
#define RIGHT_LPWM_CHANNEL LEDC_CHANNEL_3

// ======================================================
// 3. BIẾN NỘI BỘ
// ======================================================

static const char *TAG = "MOTOR";

static motor_config_t s_cfg;
static bool s_initialized = false;

static bool s_left_enabled = false;
static bool s_right_enabled = false;

//  1: chiều thuận | -1: chiều ngược | 0: đã dừng / chưa xác định
static int s_left_direction = 0;
static int s_right_direction = 0;

// ======================================================
// 4. HÀM GHI NHẬN LỖI ĐẦU TIÊN
// ======================================================

static void remember_error(esp_err_t err, esp_err_t *first_error) {
  if (err != ESP_OK && *first_error == ESP_OK) {
    *first_error = err;
  }
}

// ======================================================
// 5. KIỂM TRA CẤU HÌNH GPIO
// ======================================================

static bool motor_gpio_valid(gpio_num_t gpio) {
  return GPIO_IS_VALID_OUTPUT_GPIO(gpio);
}

static bool motor_gpio_config_valid(const motor_config_t *cfg) {
  if (cfg == NULL) {
    ESP_LOGE(TAG, "Motor configuration is NULL");
    return false;
  }

  const gpio_num_t pins[] = {
      cfg->left_rpwm_gpio,  cfg->left_lpwm_gpio,  cfg->left_en_gpio,
      cfg->right_rpwm_gpio, cfg->right_lpwm_gpio, cfg->right_en_gpio,
  };

  const int pin_count = (int)(sizeof(pins) / sizeof(pins[0]));

  for (int i = 0; i < pin_count; i++) {
    if (!motor_gpio_valid(pins[i])) {
      ESP_LOGE(TAG, "Invalid output GPIO: %d", pins[i]);
      return false;
    }

    for (int j = i + 1; j < pin_count; j++) {
      if (pins[i] == pins[j]) {
        ESP_LOGE(TAG, "Duplicate GPIO: %d", pins[i]);
        return false;
      }
    }
  }

  return true;
}

// ======================================================
// 6. KHỞI TẠO GPIO ENABLE (tránh xung nháy lúc khởi động)
// ======================================================

static esp_err_t motor_enable_gpio_init(void) {
  // Đặt mức chốt LOW trước khi chuyển sang OUTPUT
  gpio_reset_pin(s_cfg.left_en_gpio);
  gpio_reset_pin(s_cfg.right_en_gpio);
  (void)gpio_set_level(s_cfg.left_en_gpio, 0);
  (void)gpio_set_level(s_cfg.right_en_gpio, 0);

  const gpio_config_t io_conf = {
      .pin_bit_mask =
          (1ULL << s_cfg.left_en_gpio) | (1ULL << s_cfg.right_en_gpio),
      .mode = GPIO_MODE_OUTPUT,
      .pull_up_en = GPIO_PULLUP_DISABLE,
      .pull_down_en = GPIO_PULLDOWN_ENABLE,
      .intr_type = GPIO_INTR_DISABLE,
  };

  esp_err_t err = gpio_config(&io_conf);
  if (err != ESP_OK) {
    ESP_LOGE(TAG, "Failed to configure Enable GPIO: %s", esp_err_to_name(err));
    return err;
  }

  err = gpio_set_level(s_cfg.left_en_gpio, 0);
  if (err != ESP_OK) {
    ESP_LOGE(TAG, "Failed to set LEFT EN LOW: %s", esp_err_to_name(err));
    return err;
  }

  err = gpio_set_level(s_cfg.right_en_gpio, 0);
  if (err != ESP_OK) {
    ESP_LOGE(TAG, "Failed to set RIGHT EN LOW: %s", esp_err_to_name(err));
    return err;
  }

  s_left_enabled = false;
  s_right_enabled = false;
  return ESP_OK;
}

// ======================================================
// 7. KHỞI TẠO PWM TIMER & CHANNEL
// ======================================================

static esp_err_t motor_pwm_timer_init(void) {
  const ledc_timer_config_t timer_conf = {
      .speed_mode = MOTOR_PWM_MODE,
      .duty_resolution = MOTOR_PWM_RESOLUTION,
      .timer_num = MOTOR_PWM_TIMER,
      .freq_hz = MOTOR_PWM_FREQUENCY,
      .clk_cfg = LEDC_AUTO_CLK,
  };

  esp_err_t err = ledc_timer_config(&timer_conf);
  if (err != ESP_OK) {
    ESP_LOGE(TAG, "Failed to initialize PWM timer: %s", esp_err_to_name(err));
  }
  return err;
}

static esp_err_t motor_pwm_channel_init(ledc_channel_t channel,
                                        gpio_num_t gpio) {
  const ledc_channel_config_t channel_conf = {
      .gpio_num = gpio,
      .speed_mode = MOTOR_PWM_MODE,
      .channel = channel,
      .intr_type = LEDC_INTR_DISABLE,
      .timer_sel = MOTOR_PWM_TIMER,
      .duty = 0,
      .hpoint = 0,
  };

  esp_err_t err = ledc_channel_config(&channel_conf);
  if (err != ESP_OK) {
    ESP_LOGE(TAG, "Failed to initialize PWM channel %d: %s", channel,
             esp_err_to_name(err));
  }
  return err;
}

// ======================================================
// 8. GHI DUTY PWM & ĐƯA CẢ 4 KÊNH VỀ 0
// ======================================================

static esp_err_t set_pwm(ledc_channel_t channel, int duty) {
  if (duty < 0) {
    duty = 0;
  } else if (duty > MOTOR_PWM_MAX_DUTY) {
    duty = MOTOR_PWM_MAX_DUTY;
  }

  esp_err_t err = ledc_set_duty(MOTOR_PWM_MODE, channel, (uint32_t)duty);
  if (err != ESP_OK) {
    ESP_LOGE(TAG, "ledc_set_duty failed, channel %d: %s", channel,
             esp_err_to_name(err));
    return err;
  }

  err = ledc_update_duty(MOTOR_PWM_MODE, channel);
  if (err != ESP_OK) {
    ESP_LOGE(TAG, "ledc_update_duty failed, channel %d: %s", channel,
             esp_err_to_name(err));
    return err;
  }

  return ESP_OK;
}

static esp_err_t motor_all_pwm_zero(void) {
  esp_err_t first_error = ESP_OK;
  esp_err_t err;

  err = set_pwm(LEFT_RPWM_CHANNEL, 0);
  remember_error(err, &first_error);

  err = set_pwm(LEFT_LPWM_CHANNEL, 0);
  remember_error(err, &first_error);

  err = set_pwm(RIGHT_RPWM_CHANNEL, 0);
  remember_error(err, &first_error);

  err = set_pwm(RIGHT_LPWM_CHANNEL, 0);
  remember_error(err, &first_error);

  return first_error;
}

// ======================================================
// 9. TẮT DRIVER NỘI BỘ (ưu tiên hạ EN trước rồi về PWM=0)
// ======================================================

static esp_err_t motor_disable_internal(void) {
  esp_err_t first_error = ESP_OK;
  esp_err_t err;

  err = gpio_set_level(s_cfg.left_en_gpio, 0);
  remember_error(err, &first_error);
  if (err == ESP_OK) {
    s_left_enabled = false;
  } else {
    ESP_LOGE(TAG, "Failed to set LEFT EN LOW: %s", esp_err_to_name(err));
  }

  err = gpio_set_level(s_cfg.right_en_gpio, 0);
  remember_error(err, &first_error);
  if (err == ESP_OK) {
    s_right_enabled = false;
  } else {
    ESP_LOGE(TAG, "Failed to set RIGHT EN LOW: %s", esp_err_to_name(err));
  }

  err = motor_all_pwm_zero();
  remember_error(err, &first_error);

  s_left_direction = 0;
  s_right_direction = 0;

  return first_error;
}

// ======================================================
// 10. KHỞI TẠO HỆ THỐNG ĐỘNG CƠ
// ======================================================

esp_err_t motor_init(const motor_config_t *cfg) {
  if (s_initialized) {
    ESP_LOGW(TAG, "Motor driver already initialized");
    return ESP_OK;
  }

  if (!motor_gpio_config_valid(cfg)) {
    return ESP_ERR_INVALID_ARG;
  }

  s_cfg = *cfg;
  bool channels_ready = false;

  esp_err_t err = motor_enable_gpio_init();
  if (err != ESP_OK) {
    return err;
  }

  err = motor_pwm_timer_init();
  if (err != ESP_OK) {
    goto init_failed;
  }

  err = motor_pwm_channel_init(LEFT_RPWM_CHANNEL, s_cfg.left_rpwm_gpio);
  if (err != ESP_OK) {
    goto init_failed;
  }

  err = motor_pwm_channel_init(LEFT_LPWM_CHANNEL, s_cfg.left_lpwm_gpio);
  if (err != ESP_OK) {
    goto init_failed;
  }

  err = motor_pwm_channel_init(RIGHT_RPWM_CHANNEL, s_cfg.right_rpwm_gpio);
  if (err != ESP_OK) {
    goto init_failed;
  }

  err = motor_pwm_channel_init(RIGHT_LPWM_CHANNEL, s_cfg.right_lpwm_gpio);
  if (err != ESP_OK) {
    goto init_failed;
  }

  channels_ready = true;

  err = motor_all_pwm_zero();
  if (err != ESP_OK) {
    goto init_failed;
  }

  s_left_enabled = false;
  s_right_enabled = false;
  s_left_direction = 0;
  s_right_direction = 0;
  s_initialized = true;

  ESP_LOGI(TAG, "Motor init OK (PWM: %d Hz, 10-bit, Timer 0, DISABLED)",
           MOTOR_PWM_FREQUENCY);
  return ESP_OK;

init_failed:
  (void)gpio_set_level(s_cfg.left_en_gpio, 0);
  (void)gpio_set_level(s_cfg.right_en_gpio, 0);
  if (channels_ready) {
    (void)motor_all_pwm_zero();
  }

  s_left_enabled = false;
  s_right_enabled = false;
  s_left_direction = 0;
  s_right_direction = 0;

  ESP_LOGE(TAG, "Motor initialization failed: %s", esp_err_to_name(err));
  return err;
}

// ======================================================
// 11. BẬT / TẮT HAI DRIVER BTS
// ======================================================

esp_err_t motor_enable(bool enable) {
  if (!s_initialized) {
    ESP_LOGE(TAG, "Motor driver has not been initialized");
    return ESP_ERR_INVALID_STATE;
  }

  esp_err_t first_error = ESP_OK;
  esp_err_t err;

  if (!enable) {
    ESP_LOGI(TAG, "Disabling both motor drivers");
    err = motor_disable_internal();
    remember_error(err, &first_error);

    if (first_error == ESP_OK) {
      ESP_LOGI(TAG, "Both motor drivers disabled");
    } else {
      ESP_LOGE(TAG, "Driver disable completed with error: %s",
               esp_err_to_name(first_error));
    }
    return first_error;
  }

  ESP_LOGI(TAG, "Enabling both motor drivers");

  err = motor_all_pwm_zero();
  if (err != ESP_OK) {
    ESP_LOGE(TAG, "PWM reset failed before enabling drivers");
    (void)motor_disable_internal();
    return err;
  }

  s_left_direction = 0;
  s_right_direction = 0;

  err = gpio_set_level(s_cfg.left_en_gpio, 1);
  remember_error(err, &first_error);
  if (err == ESP_OK) {
    s_left_enabled = true;
  } else {
    ESP_LOGE(TAG, "Failed to enable LEFT driver: %s", esp_err_to_name(err));
  }

  err = gpio_set_level(s_cfg.right_en_gpio, 1);
  remember_error(err, &first_error);
  if (err == ESP_OK) {
    s_right_enabled = true;
  } else {
    ESP_LOGE(TAG, "Failed to enable RIGHT driver: %s", esp_err_to_name(err));
  }

  if (first_error != ESP_OK) {
    ESP_LOGE(TAG, "Enable failed. Emergency disable");
    err = motor_disable_internal();
    if (err != ESP_OK) {
      ESP_LOGE(TAG, "Emergency disable error: %s", esp_err_to_name(err));
    }
    return first_error;
  }

  ESP_LOGI(TAG, "Both motor drivers enabled successfully");
  return ESP_OK;
}

// ======================================================
// 12. ĐIỀU KHIỂN MỘT NHÓM ĐỘNG CƠ (NON-BLOCKING)
// ======================================================

static esp_err_t motor_set_group(int speed_pct, ledc_channel_t rpwm_channel,
                                 ledc_channel_t lpwm_channel, bool *enabled,
                                 int *current_direction,
                                 const char *group_name) {
  if (!s_initialized) {
    return ESP_ERR_INVALID_STATE;
  }

  if (speed_pct > 100) {
    speed_pct = 100;
  } else if (speed_pct < -100) {
    speed_pct = -100;
  }

  int new_direction = 0;
  if (speed_pct > 0) {
    new_direction = 1;
  } else if (speed_pct < 0) {
    new_direction = -1;
  }

  // Trường hợp 1: Tốc độ bằng 0 (luôn cho phép đưa về 0 kể cả khi đang
  // disabled)
  if (new_direction == 0) {
    esp_err_t first_error = ESP_OK;
    esp_err_t err;

    err = set_pwm(rpwm_channel, 0);
    remember_error(err, &first_error);

    err = set_pwm(lpwm_channel, 0);
    remember_error(err, &first_error);

    if (first_error != ESP_OK) {
      (void)motor_disable_internal();
      return first_error;
    }

    *current_direction = 0;
    return ESP_OK;
  }

  // Trường hợp 2: Driver chưa bật
  if (!(*enabled)) {
    ESP_LOGE(TAG, "%s driver is disabled", group_name);
    return ESP_ERR_INVALID_STATE;
  }

  // Trường hợp 3: Đảo chiều đột ngột chưa qua 0 -> ngắt về 0 an toàn (không
  // chặn) (Khi dùng qua motor_ctrl, tín hiệu luôn đi qua 0 + hold_ticks nên sẽ
  // không chạm nhánh này)
  if (*current_direction != 0 && *current_direction != new_direction) {
    ESP_LOGW(TAG,
             "%s direct reversal blocked -> forcing 0%% first (use motor_ctrl)",
             group_name);

    esp_err_t first_error = ESP_OK;
    esp_err_t err;

    err = set_pwm(rpwm_channel, 0);
    remember_error(err, &first_error);

    err = set_pwm(lpwm_channel, 0);
    remember_error(err, &first_error);

    if (first_error != ESP_OK) {
      (void)motor_disable_internal();
      return first_error;
    }

    *current_direction = 0;
    return ESP_OK;
  }

  // Trường hợp 4: Tính duty có làm tròn
  int abs_pct = (speed_pct >= 0) ? speed_pct : -speed_pct;
  int duty = (abs_pct * MOTOR_PWM_MAX_DUTY + 50) / 100;

  // Trường hợp 5: Xuất PWM có khóa chéo (tắt kênh đối diện trước khi bật)
  esp_err_t err;
  if (new_direction > 0) {
    err = set_pwm(lpwm_channel, 0);
    if (err != ESP_OK) {
      (void)motor_disable_internal();
      return err;
    }
    err = set_pwm(rpwm_channel, duty);
    if (err != ESP_OK) {
      (void)motor_disable_internal();
      return err;
    }
  } else {
    err = set_pwm(rpwm_channel, 0);
    if (err != ESP_OK) {
      (void)motor_disable_internal();
      return err;
    }
    err = set_pwm(lpwm_channel, duty);
    if (err != ESP_OK) {
      (void)motor_disable_internal();
      return err;
    }
  }

  *current_direction = new_direction;
  return ESP_OK;
}

// ======================================================
// 13. API ĐIỀU KHIỂN CÔNG KHAI
// ======================================================

esp_err_t motor_set_left(int speed_pct) {
  return motor_set_group(speed_pct, LEFT_RPWM_CHANNEL, LEFT_LPWM_CHANNEL,
                         &s_left_enabled, &s_left_direction, "LEFT");
}

esp_err_t motor_set_right(int speed_pct) {
  return motor_set_group(speed_pct, RIGHT_RPWM_CHANNEL, RIGHT_LPWM_CHANNEL,
                         &s_right_enabled, &s_right_direction, "RIGHT");
}

esp_err_t motor_set_speed(int left_pct, int right_pct) {
  if (!s_initialized) {
    return ESP_ERR_INVALID_STATE;
  }

  esp_err_t err = motor_set_left(left_pct);
  if (err != ESP_OK) {
    ESP_LOGE(TAG, "LEFT motor control failed: %s", esp_err_to_name(err));
    (void)motor_enable(false);
    return err;
  }

  err = motor_set_right(right_pct);
  if (err != ESP_OK) {
    ESP_LOGE(TAG, "RIGHT motor control failed: %s", esp_err_to_name(err));
    (void)motor_enable(false);
    return err;
  }

  return ESP_OK;
}

esp_err_t motor_stop(void) {
  if (!s_initialized) {
    return ESP_ERR_INVALID_STATE;
  }

  ESP_LOGD(TAG, "Stopping all motors");

  esp_err_t err = motor_all_pwm_zero();
  if (err != ESP_OK) {
    ESP_LOGE(TAG, "Failed to stop motors via PWM. Disabling drivers.");
    (void)motor_enable(false);
    return err;
  }

  s_left_direction = 0;
  s_right_direction = 0;
  return ESP_OK;
}