#pragma once

#include <stdbool.h>
#include "driver/gpio.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef struct {
    const gpio_num_t *pins;
    const char * const *names;
    int count;
} buttons_config_t;

typedef struct {
    bool ok;     // pin initialized OK
    int level;   // 0 pressed, 1 released (active-low)
} button_state_t;

// Initialize all buttons. Returns true if at least one button initialized.
bool buttons_init(const buttons_config_t *cfg);

// Read a specific button by index. Returns false if index invalid or pin not OK.
bool buttons_read(int index, button_state_t *out);

// Read all button levels into out_levels (size must be cfg->count). For skipped pins, sets -1.
void buttons_read_all(int *out_levels, int out_len);

// Helpers to access config info
int  buttons_count(void);
const char *buttons_name(int index);
gpio_num_t  buttons_pin(int index);
bool buttons_ok(int index);

#ifdef __cplusplus
}
#endif