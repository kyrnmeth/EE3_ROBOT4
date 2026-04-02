#include "dfplayer.h"

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "driver/uart.h"
#include "driver/gpio.h"
#include "esp_log.h"

static const char *TAG = "DFPLAYER";

// ── UART wiring ───────────────────────────────────────────────────────────────
#define DFPLAYER_UART_NUM   UART_NUM_2
#define DFPLAYER_TX_PIN     GPIO_NUM_19
#define DFPLAYER_RX_PIN     GPIO_NUM_20
#define DFPLAYER_BAUD_RATE  9600
#define DFPLAYER_BUF_SIZE   256

// ── Protocol constants ────────────────────────────────────────────────────────
#define DF_START    0x7E
#define DF_VERSION  0xFF
#define DF_LEN      0x06
#define DF_END      0xEF

#define DF_CMD_PLAY_TRACK   0x03   // play specific track number
#define DF_CMD_SET_VOLUME   0x06   // set volume (0-30)
#define DF_CMD_SET_SOURCE   0x09   // set playback source (2 = TF card)

// ── Internal helpers ──────────────────────────────────────────────────────────
static void dfplayer_send(uint8_t cmd, uint8_t param_high, uint8_t param_low)
{
    uint8_t buf[10];
    buf[0] = DF_START;
    buf[1] = DF_VERSION;
    buf[2] = DF_LEN;
    buf[3] = cmd;
    buf[4] = 0x00;          // no feedback
    buf[5] = param_high;
    buf[6] = param_low;

    // Checksum: two's complement of the sum of bytes 1..6
    uint16_t sum = 0;
    for (int i = 1; i <= 6; i++) sum += buf[i];
    uint16_t checksum = (uint16_t)(-(int16_t)sum);
    buf[7] = (uint8_t)(checksum >> 8);
    buf[8] = (uint8_t)(checksum & 0xFF);
    buf[9] = DF_END;

    uart_write_bytes(DFPLAYER_UART_NUM, (const char *)buf, sizeof(buf));
    ESP_LOGI(TAG, "CMD: 0x%02X  params: 0x%02X 0x%02X", cmd, param_high, param_low);
}

// ── Public API ────────────────────────────────────────────────────────────────
void dfplayer_init(void)
{
    uart_config_t uart_config = {
        .baud_rate  = DFPLAYER_BAUD_RATE,
        .data_bits  = UART_DATA_8_BITS,
        .parity     = UART_PARITY_DISABLE,
        .stop_bits  = UART_STOP_BITS_1,
        .flow_ctrl  = UART_HW_FLOWCTRL_DISABLE,
    };

    uart_driver_install(DFPLAYER_UART_NUM, DFPLAYER_BUF_SIZE, 0, 0, NULL, 0);
    uart_param_config(DFPLAYER_UART_NUM, &uart_config);
    uart_set_pin(DFPLAYER_UART_NUM,
                 DFPLAYER_TX_PIN, DFPLAYER_RX_PIN,
                 UART_PIN_NO_CHANGE, UART_PIN_NO_CHANGE);

    ESP_LOGI(TAG, "UART2 initialized (TX=%d, RX=%d)", DFPLAYER_TX_PIN, DFPLAYER_RX_PIN);

    // DFPlayer needs ~2 s to boot and mount the TF card after power-on
    vTaskDelay(pdMS_TO_TICKS(2000));

    dfplayer_send(DF_CMD_SET_SOURCE, 0x00, 0x02);   // select TF card
    vTaskDelay(pdMS_TO_TICKS(500));

    dfplayer_set_volume(20);
    vTaskDelay(pdMS_TO_TICKS(100));

    ESP_LOGI(TAG, "DFPlayer ready");
}

void dfplayer_play_track(uint16_t track)
{
    dfplayer_send(DF_CMD_PLAY_TRACK,
                  (uint8_t)(track >> 8),
                  (uint8_t)(track & 0xFF));
}

void dfplayer_set_volume(uint8_t volume)
{
    if (volume > 30) volume = 30;
    dfplayer_send(DF_CMD_SET_VOLUME, 0x00, volume);
}
