#include "joystick.h"

#include <stdlib.h>   // abs()

#include "esp_log.h"
#include "esp_err.h"
#include "esp_adc/adc_oneshot.h"
#include "driver/gpio.h"

static const char *TAG = "joystick";

static adc_oneshot_unit_handle_t s_adc = NULL;
static adc_channel_t s_ch_x;
static adc_channel_t s_ch_y;
static adc_unit_t s_unit_x;
static adc_unit_t s_unit_y;

static gpio_num_t s_sw_gpio = GPIO_NUM_NC;

static int s_deadzone = 80;
static int s_weight = 3; // filtered = (prev*w + raw) / (w+1)

static joystick_state_t s_state;

static int lowpass(int prev, int raw)
{
    int w = s_weight;
    int denom = w + 1;
    return (prev * w + raw) / denom;
}

esp_err_t joystick_init(gpio_num_t x_gpio, gpio_num_t y_gpio, gpio_num_t sw_gpio,
                        int deadzone, int filter_weight)
{
    s_deadzone = deadzone;
    s_weight = (filter_weight < 0) ? 0 : filter_weight;
    s_sw_gpio = sw_gpio;

    ESP_LOGI(TAG, "Initializing joystick: X GPIO=%d, Y GPIO=%d, SW GPIO=%d",
             (int)x_gpio, (int)y_gpio, (int)sw_gpio);

    // Map GPIO -> ADC unit/channel
    esp_err_t err;

    err = adc_oneshot_io_to_channel(x_gpio, &s_unit_x, &s_ch_x);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "adc_oneshot_io_to_channel failed for X GPIO%d (err=%s)",
                 (int)x_gpio, esp_err_to_name(err));
        return err;
    }

    err = adc_oneshot_io_to_channel(y_gpio, &s_unit_y, &s_ch_y);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "adc_oneshot_io_to_channel failed for Y GPIO%d (err=%s)",
                 (int)y_gpio, esp_err_to_name(err));
        return err;
    }

    ESP_LOGI(TAG, "X: GPIO%d -> ADC unit %d channel %d",
             (int)x_gpio, (int)s_unit_x, (int)s_ch_x);
    ESP_LOGI(TAG, "Y: GPIO%d -> ADC unit %d channel %d",
             (int)y_gpio, (int)s_unit_y, (int)s_ch_y);

    if (s_unit_x != s_unit_y) {
        ESP_LOGE(TAG, "X and Y are on different ADC units (X=%d Y=%d). Use pins on same ADC unit.",
                 (int)s_unit_x, (int)s_unit_y);
        return ESP_ERR_INVALID_ARG;
    }

    // Create ADC oneshot unit
    adc_oneshot_unit_init_cfg_t unit_cfg = {
        .unit_id = s_unit_x,
        .ulp_mode = ADC_ULP_MODE_DISABLE,
    };
    ESP_ERROR_CHECK(adc_oneshot_new_unit(&unit_cfg, &s_adc));

    // Configure both channels
    adc_oneshot_chan_cfg_t chan_cfg = {
        .atten = ADC_ATTEN_DB_12,
        .bitwidth = ADC_BITWIDTH_DEFAULT,
    };
    ESP_ERROR_CHECK(adc_oneshot_config_channel(s_adc, s_ch_x, &chan_cfg));
    ESP_ERROR_CHECK(adc_oneshot_config_channel(s_adc, s_ch_y, &chan_cfg));

    // SW button input pullup (pressed = LOW)
    gpio_config_t io = {
        .pin_bit_mask = 1ULL << sw_gpio,
        .mode = GPIO_MODE_INPUT,
        .pull_up_en = GPIO_PULLUP_ENABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type = GPIO_INTR_DISABLE,
    };
    ESP_ERROR_CHECK(gpio_config(&io));

    // Read once for center calibration
    int xr = 0, yr = 0;
    ESP_ERROR_CHECK(adc_oneshot_read(s_adc, s_ch_x, &xr));
    ESP_ERROR_CHECK(adc_oneshot_read(s_adc, s_ch_y, &yr));

    s_state.x_center = xr;
    s_state.y_center = yr;
    s_state.x_filtered = xr;
    s_state.y_filtered = yr;
    s_state.x_raw = xr;
    s_state.y_raw = yr;
    s_state.x_display = 0;
    s_state.y_display = 0;
    s_state.pressed = (gpio_get_level(s_sw_gpio) == 0);

    ESP_LOGI(TAG, "Center calibrated: x_center=%d y_center=%d", xr, yr);
    return ESP_OK;
}

esp_err_t joystick_read(joystick_state_t *out)
{
    if (!out) {
        return ESP_ERR_INVALID_ARG;
    }

    if (s_adc == NULL) {
        ESP_LOGE(TAG, "Joystick not initialized");
        return ESP_ERR_INVALID_STATE;
    }

    int xr = 0, yr = 0;
    esp_err_t err;

    err = adc_oneshot_read(s_adc, s_ch_x, &xr);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "Failed to read X: %s", esp_err_to_name(err));
        return err;
    }

    err = adc_oneshot_read(s_adc, s_ch_y, &yr);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "Failed to read Y: %s", esp_err_to_name(err));
        return err;
    }

    s_state.x_raw = xr;
    s_state.y_raw = yr;

    s_state.x_filtered = lowpass(s_state.x_filtered, xr);
    s_state.y_filtered = lowpass(s_state.y_filtered, yr);

    int xd = s_state.x_filtered;
    int yd = s_state.y_filtered;

    if (abs(xd - s_state.x_center) < s_deadzone) {
        xd = s_state.x_center;
    }
    if (abs(yd - s_state.y_center) < s_deadzone) {
        yd = s_state.y_center;
    }

    // Display values relative to center so movement is easy to see
    s_state.x_display = xd - s_state.x_center;
    s_state.y_display = yd - s_state.y_center;

    s_state.pressed = (gpio_get_level(s_sw_gpio) == 0);

    ESP_LOGI(TAG, "xr=%d yr=%d xf=%d yf=%d xdisp=%d ydisp=%d sw=%d",
             s_state.x_raw, s_state.y_raw,
             s_state.x_filtered, s_state.y_filtered,
             s_state.x_display, s_state.y_display,
             s_state.pressed);

    *out = s_state;
    return ESP_OK;
}