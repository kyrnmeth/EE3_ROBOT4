#ifndef SHIFTREG_H
#define SHIFTREG_H

#include <stdbool.h>
#include <stdint.h>
#include "driver/gpio.h"

typedef struct
{
    gpio_num_t latch;       // ST_CP (pin 12)
    gpio_num_t clock;       // SH_CP (pin 11)
    gpio_num_t data;        // DS (pin 14)

    int chain_len;          // number of 74HC595 chips

    int delay_us;           // small delay for stable timing

    bool msb_first;         // true = shift MSB first
    bool invert_outputs;    // invert output bits

} shiftreg_t;


bool shiftreg_init(shiftreg_t *sr);

bool shiftreg_write(const shiftreg_t *sr,
                    const uint8_t *bytes,
                    int len);

bool shiftreg_clear(const shiftreg_t *sr);

#endif