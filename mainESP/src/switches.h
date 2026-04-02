#pragma once

#include <stdbool.h>
#include "driver/gpio.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef struct {
    gpio_num_t sw1;
    gpio_num_t sw2;
} switches_config_t;

typedef struct {
    bool sw1_ok;
    bool sw2_ok;
    int  sw1_level; // 0 active, 1 inactive (active-low with pull-up)
    int  sw2_level;
} switches_state_t;

bool switches_init(const switches_config_t *cfg);
void switches_read(switches_state_t *out);

#ifdef __cplusplus
}
#endif