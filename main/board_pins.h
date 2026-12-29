#pragma once

#include "soc/gpio_num.h" // IWYU pragma: keep

/* =====================================
   BTS7960 DRIVER 1 - LEFT
   2 DC MOTORS CONNECTED IN PARALLEL
   ===================================== */

#define PIN_BTS1_RPWM GPIO_NUM_7
#define PIN_BTS1_LPWM GPIO_NUM_8
#define PIN_BTS1_EN GPIO_NUM_9

/* =====================================
   BTS7960 DRIVER 2 - RIGHT
   2 DC MOTORS CONNECTED IN PARALLEL
   ===================================== */

#define PIN_BTS2_RPWM GPIO_NUM_10
#define PIN_BTS2_LPWM GPIO_NUM_11
#define PIN_BTS2_EN GPIO_NUM_12

// Alias tương thích cho cụm trái/phải
#define PIN_BTS_LEFT_RPWM PIN_BTS1_RPWM
#define PIN_BTS_LEFT_LPWM PIN_BTS1_LPWM
#define PIN_BTS_LEFT_EN PIN_BTS1_EN

#define PIN_BTS_RIGHT_RPWM PIN_BTS2_RPWM
#define PIN_BTS_RIGHT_LPWM PIN_BTS2_LPWM
#define PIN_BTS_RIGHT_EN PIN_BTS2_EN