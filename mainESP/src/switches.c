#include "switches.h"
#include "esp_log.h"
#include "esp_err.h"

static const char *TAG = "SWITCHES";

static switches_config_t s_cfg;
static bool s_inited = false;
static bool s_sw1_ok = false;
static bool s_sw2_ok = false;

static bool init_one(gpio_num_t gpio)
{
    if (!GPIO_IS_VALID_GPIO(gpio)) {
        ESP_LOGW(TAG, "GPIO%d not valid -> skipped", (int)gpio);
        return false;
    }

    gpio_config_t io = {
        .pin_bit_mask = 1ULL << gpio,
        .mode = GPIO_MODE_INPUT,
        .pull_up_en = GPIO_PULLUP_ENABLE,      // active-low switch to GND
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type = GPIO_INTR_DISABLE,
    };

    esp_err_t err = gpio_config(&io);
    if (err != ESP_OK) {
        ESP_LOGW(TAG, "GPIO%d config failed: %s", (int)gpio, esp_err_to_name(err));
        return false;
    }
    return true;
}

bool switches_init(const switches_config_t *cfg)
{
    if (!cfg) return false;

    s_cfg = *cfg;
    s_sw1_ok = init_one(s_cfg.sw1);
    s_sw2_ok = init_one(s_cfg.sw2);
    s_inited = true;

    return s_sw1_ok || s_sw2_ok;
}

void switches_read(switches_state_t *out)
{
    if (!out) return;

    out->sw1_ok = s_inited && s_sw1_ok;
    out->sw2_ok = s_inited && s_sw2_ok;

    out->sw1_level = out->sw1_ok ? gpio_get_level(s_cfg.sw1) : -1;
    out->sw2_level = out->sw2_ok ? gpio_get_level(s_cfg.sw2) : -1;
}