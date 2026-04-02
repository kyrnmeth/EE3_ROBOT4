#include "LCD.h"
#include "esp_check.h"
#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_err.h"
#include "esp_rom_sys.h"
#include "driver/i2c_master.h"

static const char *TAG = "LCD";

/* ---------------- I2C / LCD config ---------------- */
#define I2C_PORT    I2C_NUM_0
#define I2C_SDA     8
#define I2C_SCL     9
#define I2C_HZ      10000

/* Try 0x27 first. If no proper text, test 0x3F */
#define LCD_ADDR    0x27

/* 16x4 geometry */
#define LCD_COLS    16
#define LCD_ROWS    4
static const uint8_t s_row_offs[] = {0x00, 0x40, 0x10, 0x50};

/* Common PCF8574 backpack mapping */
#define RS  0x01
#define RW  0x02
#define EN  0x04
#define BL  0x08
#define D4  0x10
#define D5  0x20
#define D6  0x40
#define D7  0x80

static i2c_master_bus_handle_t s_bus = NULL;
static i2c_master_dev_handle_t s_dev = NULL;
static bool s_inited = false;
static bool s_backlight = true;

static esp_err_t pcf_write(uint8_t data)
{
    if (s_backlight) {
        data |= BL;
    } else {
        data &= (uint8_t)~BL;
    }

    esp_err_t err = i2c_master_transmit(s_dev, &data, 1, 100);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "pcf_write(0x%02X) failed: %s", data, esp_err_to_name(err));
    }
    return err;
}

static void lcd_nibble(uint8_t n, bool rs)
{
    uint8_t b = 0;

    if (n & 0x01) b |= D4;
    if (n & 0x02) b |= D5;
    if (n & 0x04) b |= D6;
    if (n & 0x08) b |= D7;

    if (rs) b |= RS;
    b &= (uint8_t)~RW;

    /* Put data on bus with EN low */
    ESP_ERROR_CHECK(pcf_write(b));
    esp_rom_delay_us(10);

    /* Pulse EN high */
    ESP_ERROR_CHECK(pcf_write(b | EN));
    esp_rom_delay_us(10);

    /* Latch on EN low */
    ESP_ERROR_CHECK(pcf_write(b));
    esp_rom_delay_us(100);
}

static inline void lcd_byte(uint8_t v, bool rs)
{
    lcd_nibble((uint8_t)(v >> 4), rs);
    lcd_nibble((uint8_t)(v & 0x0F), rs);
    esp_rom_delay_us(100);
}

static inline void lcd_cmd(uint8_t c)
{
    lcd_byte(c, false);
}

static inline void lcd_data(uint8_t d)
{
    lcd_byte(d, true);
}

esp_err_t lcd_init(void)
{
    if (s_inited) {
        return ESP_OK;
    }

    i2c_master_bus_config_t bus_cfg = {
        .i2c_port = I2C_PORT,
        .sda_io_num = I2C_SDA,
        .scl_io_num = I2C_SCL,
        .clk_source = I2C_CLK_SRC_DEFAULT,
        .glitch_ignore_cnt = 7,
        .flags.enable_internal_pullup = true,
    };

    ESP_RETURN_ON_ERROR(i2c_new_master_bus(&bus_cfg, &s_bus), TAG, "i2c_new_master_bus failed");

    i2c_device_config_t dev_cfg = {
        .dev_addr_length = I2C_ADDR_BIT_LEN_7,
        .device_address = LCD_ADDR,
        .scl_speed_hz = I2C_HZ,
    };

    ESP_RETURN_ON_ERROR(i2c_master_bus_add_device(s_bus, &dev_cfg, &s_dev), TAG, "i2c_master_bus_add_device failed");

    /* Power-up settle */
    vTaskDelay(pdMS_TO_TICKS(50));

    /* Idle state on expander */
    ESP_RETURN_ON_ERROR(pcf_write(0x00), TAG, "initial pcf_write failed");
    vTaskDelay(pdMS_TO_TICKS(20));

    /* HD44780 4-bit init sequence */
    lcd_nibble(0x03, false);
    vTaskDelay(pdMS_TO_TICKS(10));

    lcd_nibble(0x03, false);
    vTaskDelay(pdMS_TO_TICKS(10));

    lcd_nibble(0x03, false);
    vTaskDelay(pdMS_TO_TICKS(10));

    lcd_nibble(0x02, false);
    vTaskDelay(pdMS_TO_TICKS(10));

    /* Function set: 4-bit, 2-line, 5x8. 16x4 still uses 2-line mode internally */
    lcd_cmd(0x28);
    lcd_cmd(0x08);   /* display off */
    lcd_cmd(0x01);   /* clear */
    vTaskDelay(pdMS_TO_TICKS(5));
    lcd_cmd(0x06);   /* entry mode */
    lcd_cmd(0x0C);   /* display on, cursor off, blink off */

    s_inited = true;
    ESP_LOGI(TAG, "LCD initialized");
    return ESP_OK;
}

void lcd_set_backlight(bool on)
{
    s_backlight = on;
    if (s_dev) {
        (void)pcf_write(0x00);
    }
}

void lcd_clear(void)
{
    lcd_cmd(0x01);
    vTaskDelay(pdMS_TO_TICKS(5));
}

void lcd_set_cursor(uint8_t col, uint8_t row)
{
    if (row >= LCD_ROWS) row = 0;
    if (col >= LCD_COLS) col = 0;
    lcd_cmd((uint8_t)(0x80 | (col + s_row_offs[row])));
}

void lcd_print(const char *s)
{
    if (!s) return;
    while (*s) {
        lcd_data((uint8_t)*s++);
    }
}