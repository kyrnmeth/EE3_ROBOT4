#pragma once
#include <stdbool.h>
#include "esp_err.h"
#include "driver/gpio.h"

typedef struct {
    int x_raw;
    int y_raw;
    int x_filtered;
    int y_filtered;
    int x_center;
    int y_center;
    int x_display;
    int y_display;
    bool pressed;
} joystick_state_t;

esp_err_t joystick_init(gpio_num_t x_gpio, gpio_num_t y_gpio, gpio_num_t sw_gpio,
                        int deadzone, int filter_weight);

esp_err_t joystick_read(joystick_state_t *out);