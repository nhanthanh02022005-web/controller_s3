#pragma once

#include <stdbool.h>

#include "esp_err.h"
#include "soc/gpio_num.h"

#ifdef __cplusplus
extern "C" {
#endif

/**
 * @brief Cấu hình chân điều khiển hai nhóm động cơ.
 *
 * Mỗi nhóm sử dụng:
 * - RPWM: điều khiển một chiều quay.
 * - LPWM: điều khiển chiều quay ngược lại.
 * - EN: nối chung R_EN và L_EN của một module BTS.
 */
typedef struct {
  gpio_num_t left_rpwm_gpio;
  gpio_num_t left_lpwm_gpio;
  gpio_num_t left_en_gpio;

  gpio_num_t right_rpwm_gpio;
  gpio_num_t right_lpwm_gpio;
  gpio_num_t right_en_gpio;
} motor_config_t;

/**
 * @brief Khởi tạo hai driver BTS7960 và LEDC PWM.
 * Driver mặc định ở trạng thái DISABLE.
 */
esp_err_t motor_init(const motor_config_t *cfg);

/**
 * @brief Bật/tắt cả hai driver.
 * Khi tắt, toàn bộ PWM được đưa về 0.
 */
esp_err_t motor_enable(bool enable);

/**
 * @brief Điều khiển cụm động cơ trái.
 * speed_pct: -100 đến +100.
 */
esp_err_t motor_set_left(int speed_pct);

/**
 * @brief Điều khiển cụm động cơ phải.
 * speed_pct: -100 đến +100.
 */
esp_err_t motor_set_right(int speed_pct);

/**
 * @brief Điều khiển cả hai cụm động cơ.
 */
esp_err_t motor_set_speed(int left_pct, int right_pct);

/**
 * @brief Đưa PWM của cả hai cụm về 0.
 * Driver vẫn giữ trạng thái Enable.
 */
esp_err_t motor_stop(void);

#ifdef __cplusplus
}
#endif
