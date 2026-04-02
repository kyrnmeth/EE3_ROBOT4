#include "shiftreg.h"
#include "esp_rom_sys.h"

static inline void dly_us(int us)
{
    if (us > 0) esp_rom_delay_us(us);
}

static inline void pin_write(gpio_num_t pin, int level)
{
    gpio_set_level(pin, level);
}

static inline void clk_pulse(const shiftreg_t *sr)
{
    pin_write(sr->clock, 0);
    dly_us(sr->delay_us);

    pin_write(sr->clock, 1);
    dly_us(sr->delay_us);

    pin_write(sr->clock, 0);
    dly_us(sr->delay_us);
}

static inline void latch_pulse(const shiftreg_t *sr)
{
    pin_write(sr->latch, 0);
    dly_us(sr->delay_us);

    pin_write(sr->latch, 1);
    dly_us(sr->delay_us * 2);

    pin_write(sr->latch, 0);
    dly_us(sr->delay_us);
}

static void shift_byte(const shiftreg_t *sr, uint8_t b)
{
    if (sr->invert_outputs)
        b = (uint8_t)~b;

    if (sr->msb_first)
    {
        for (int bit = 7; bit >= 0; --bit)
        {
            pin_write(sr->data, (b >> bit) & 1);
            dly_us(sr->delay_us);
            clk_pulse(sr);
        }
    }
    else
    {
        for (int bit = 0; bit < 8; ++bit)
        {
            pin_write(sr->data, (b >> bit) & 1);
            dly_us(sr->delay_us);
            clk_pulse(sr);
        }
    }
}

bool shiftreg_init(shiftreg_t *sr)
{
    if (!sr) return false;
    if (sr->chain_len <= 0) return false;

    gpio_config_t io = {
        .mode = GPIO_MODE_OUTPUT,
        .pin_bit_mask =
            (1ULL << sr->latch) |
            (1ULL << sr->clock) |
            (1ULL << sr->data),
        .pull_up_en = GPIO_PULLUP_DISABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type = GPIO_INTR_DISABLE,
    };

    if (gpio_config(&io) != ESP_OK)
        return false;

    pin_write(sr->latch, 0);
    pin_write(sr->clock, 0);
    pin_write(sr->data, 0);

    return shiftreg_clear(sr);
}

bool shiftreg_write(const shiftreg_t *sr,
                    const uint8_t *bytes,
                    int len)
{
    if (!sr || !bytes) return false;
    if (len != sr->chain_len) return false;

    pin_write(sr->latch, 0);
    dly_us(sr->delay_us);

    // bytes[0] -> farthest chip
    // bytes[last] -> nearest chip

    for (int i = len - 1; i >= 0; i--) {
    shift_byte(sr, bytes[i]);
}

    dly_us(sr->delay_us * 2);

    latch_pulse(sr);

    return true;
}

bool shiftreg_clear(const shiftreg_t *sr)
{
    if (!sr) return false;

    uint8_t zeros[16];

    if (sr->chain_len > 16)
        return false;

    for (int i = 0; i < sr->chain_len; i++)
        zeros[i] = 0x00;

    return shiftreg_write(sr, zeros, sr->chain_len);
    }