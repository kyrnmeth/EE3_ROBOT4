#include "buttons.h"
#include "esp_log.h"
#include "esp_err.h"
#include <string.h>

static const char *TAG = "BUTTONS";

static buttons_config_t s_cfg;
static bool s_inited = false;
static bool s_ok[64]; // enough for your use (index-based, not gpio-based)

bool buttons_init(const buttons_config_t *cfg)
{
    if (!cfg || !cfg->pins || cfg->count <= 0) return false;

    s_cfg = *cfg;
    memset(s_ok, 0, sizeof(s_ok));
    s_inited = true;

    bool any_ok = false;

    for (int i = 0; i < s_cfg.count; i++) {
        gpio_num_t gpio = s_cfg.pins[i];

        if (!GPIO_IS_VALID_GPIO(gpio)) {
            ESP_LOGW(TAG, "GPIO%d not valid -> skipped (%s)", (int)gpio,
                     s_cfg.names ? s_cfg.names[i] : "button");
            s_ok[i] = false;
            continue;
        }

        gpio_config_t io = {
            .pin_bit_mask = 1ULL << gpio,
            .mode = GPIO_MODE_INPUT,
            .pull_up_en = GPIO_PULLUP_ENABLE,      // active-low button to GND
            .pull_down_en = GPIO_PULLDOWN_DISABLE,
            .intr_type = GPIO_INTR_DISABLE,
        };

        esp_err_t err = gpio_config(&io);
        if (err != ESP_OK) {
            ESP_LOGW(TAG, "GPIO%d config failed: %s -> skipped",
                     (int)gpio, esp_err_to_name(err));
            s_ok[i] = false;
            continue;
        }

        s_ok[i] = true;
        any_ok = true;
    }

    return any_ok;
}

bool buttons_read(int index, button_state_t *out)
{
    if (!s_inited || !out) return false;
    if (index < 0 || index >= s_cfg.count) return false;

    out->ok = s_ok[index];
    if (!out->ok) {
        out->level = -1;
        return false;
    }

    out->level = gpio_get_level(s_cfg.pins[index]);
    return true;
}

void buttons_read_all(int *out_levels, int out_len)
{
    if (!s_inited || !out_levels) return;
    if (out_len < s_cfg.count) return;

    for (int i = 0; i < s_cfg.count; i++) {
        if (!s_ok[i]) out_levels[i] = -1;
        else out_levels[i] = gpio_get_level(s_cfg.pins[i]);
    }
}

int buttons_count(void) { return s_inited ? s_cfg.count : 0; }

const char *buttons_name(int index)
{
    if (!s_inited || index < 0 || index >= s_cfg.count) return "?";
    return s_cfg.names ? s_cfg.names[index] : "?";
}

gpio_num_t buttons_pin(int index)
{
    if (!s_inited || index < 0 || index >= s_cfg.count) return (gpio_num_t)-1;
    return s_cfg.pins[index];
}

bool buttons_ok(int index)
{
    if (!s_inited || index < 0 || index >= s_cfg.count) return false;
    return s_ok[index];
}