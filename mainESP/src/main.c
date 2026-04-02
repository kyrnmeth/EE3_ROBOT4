#include <stdio.h>
#include <string.h>
#include <stdbool.h>
#include <stdint.h>

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/semphr.h"

#include "esp_log.h"
#include "esp_err.h"
#include "driver/gpio.h"

#include "joystick.h"
#include "buttons.h"
#include "switches.h"
#include "mirf.h"
#include "shiftreg.h"
#include "LCD.h"
#include "robot_protocol.h"
#include "gun_protocol.h"
#include "dfplayer.h"

static const char *TAG = "MAIN";
static const char *NRF_TAG = "NRF24";

static const gpio_num_t BTN_PINS[] = {
    GPIO_NUM_4, GPIO_NUM_5, GPIO_NUM_6,
    GPIO_NUM_43, GPIO_NUM_44,
    GPIO_NUM_41, GPIO_NUM_40, GPIO_NUM_39, GPIO_NUM_37, GPIO_NUM_36, GPIO_NUM_35,
};

static const char *BTN_NAMES[] = {
    "Button1", "Button2", "Button3",
    "Button4", "Button5",
    "Button6", "Button7", "Button8", "Button9", "Button10", "Button11",
};

typedef struct {
    uint16_t value;
    char payload[30];
} DataPacket;

/* ---------------- Shift Register Config ---------------- */
#define SHIFTREG_NUM_CHIPS   7
#define SHIFTREG_LATCH_GPIO  GPIO_NUM_16
#define SHIFTREG_CLOCK_GPIO  GPIO_NUM_18
#define SHIFTREG_DATA_GPIO   GPIO_NUM_17

static shiftreg_t sr = {
    .latch = SHIFTREG_LATCH_GPIO,
    .clock = SHIFTREG_CLOCK_GPIO,
    .data  = SHIFTREG_DATA_GPIO,
    .chain_len = SHIFTREG_NUM_CHIPS,
    .delay_us = 1,
    .msb_first = false,
    .invert_outputs = false,
};

/* ---------------- Shared UI state ---------------- */
typedef struct {
    int joy_x_display;
    int joy_y_display;
    int joy_x_raw;
    int joy_y_raw;
    bool joy_pressed;

    bool sw1_ok;
    bool sw2_ok;
    int sw1_level;
    int sw2_level;

    int last_button_idx;
    int last_button_level;

    bool nrf_rx_valid;
    bool nrf_target_hit;
    uint16_t nrf_value;
    char nrf_text[17];

    char robot_status[17];   // shown on LCD line 3: movement cmd or target event
} ui_state_t;

static ui_state_t g_ui = {
    .last_button_idx = -1,
    .last_button_level = -1,
};

static SemaphoreHandle_t g_ui_mutex = NULL;

/* ---------------- NRF24 globals ---------------- */
static NRF24_t g_nrf;
static SemaphoreHandle_t g_nrf_mutex = NULL;

/* ---------------- UI helpers ---------------- */
static void ui_update_joystick(const joystick_state_t *js)
{
    if (!js || !g_ui_mutex) return;

    if (xSemaphoreTake(g_ui_mutex, pdMS_TO_TICKS(20)) == pdTRUE) {
        g_ui.joy_x_display = js->x_display;
        g_ui.joy_y_display = js->y_display;
        g_ui.joy_x_raw = js->x_raw;
        g_ui.joy_y_raw = js->y_raw;
        g_ui.joy_pressed = js->pressed;
        xSemaphoreGive(g_ui_mutex);
    }
}

static void ui_update_switches(const switches_state_t *st)
{
    if (!st || !g_ui_mutex) return;

    if (xSemaphoreTake(g_ui_mutex, pdMS_TO_TICKS(20)) == pdTRUE) {
        g_ui.sw1_ok = st->sw1_ok;
        g_ui.sw2_ok = st->sw2_ok;
        g_ui.sw1_level = st->sw1_level;
        g_ui.sw2_level = st->sw2_level;
        xSemaphoreGive(g_ui_mutex);
    }
}

static void ui_update_button(int idx, int level)
{
    if (!g_ui_mutex) return;

    if (xSemaphoreTake(g_ui_mutex, pdMS_TO_TICKS(20)) == pdTRUE) {
        g_ui.last_button_idx = idx;
        g_ui.last_button_level = level;
        xSemaphoreGive(g_ui_mutex);
    }
}

static void ui_update_nrf(uint16_t value, const char *text, bool target_hit)
{
    if (!g_ui_mutex) return;

    if (xSemaphoreTake(g_ui_mutex, pdMS_TO_TICKS(20)) == pdTRUE) {
        g_ui.nrf_rx_valid = true;
        g_ui.nrf_target_hit = target_hit;
        g_ui.nrf_value = value;

        if (text) {
            snprintf(g_ui.nrf_text, sizeof(g_ui.nrf_text), "%.16s", text);
        } else {
            g_ui.nrf_text[0] = '\0';
        }

        xSemaphoreGive(g_ui_mutex);
    }
}

static void ui_update_robot_status(const char *status)
{
    if (!g_ui_mutex || !status) return;
    if (xSemaphoreTake(g_ui_mutex, pdMS_TO_TICKS(20)) == pdTRUE) {
        snprintf(g_ui.robot_status, sizeof(g_ui.robot_status), "%.16s", status);
        xSemaphoreGive(g_ui_mutex);
    }
}

/* ---------------- NRF helpers ---------------- */

// Called ONCE from app_main — initializes SPI bus + NRF registers.
static void nrf_reinit(void)
{
    Nrf24_init(&g_nrf);
    Nrf24_config(&g_nrf, ROBOT_CHANNEL, ROBOT_PAYLOAD_SIZE);
    Nrf24_SetSpeedDataRates(&g_nrf, 0);                        // 1 Mbps
    Nrf24_setRetransmitDelay(&g_nrf, ROBOT_RETRANSMIT_DELAY);
}

// Called on TX failure inside tasks — reconfigures NRF registers ONLY.
// SPI bus is already up; calling Nrf24_init() again would crash (bus conflict).
// After MAX_RT, isSend() has already called powerUpRx() so the NRF is in
// a recoverable state. Nrf24_send() flushes the TX FIFO before the next send.
static void nrf_recover(void)
{
    Nrf24_config(&g_nrf, ROBOT_CHANNEL, ROBOT_PAYLOAD_SIZE);
    Nrf24_SetSpeedDataRates(&g_nrf, 0);
    Nrf24_setRetransmitDelay(&g_nrf, ROBOT_RETRANSMIT_DELAY);
}

/* ---------------- Shift register helpers ---------------- */
static void shiftreg_clear_all(void)
{
    if (!shiftreg_clear(&sr)) {
        ESP_LOGE(TAG, "shiftreg_clear failed");
    }
}

/* ---------------- Master switch helper ---------------- */
/*
 * GPIO 7 is the master switch.
 * Your switch logic is active-low:
 *   level 0 = ACTIVE / ON
 *   level 1 = inactive / OFF
 */
static bool master_switch_on(void)
{
    return gpio_get_level(GPIO_NUM_7) == 0;
}

/*
 * This task keeps the known-good light bar pattern active.
 *
 * Based on your working test:
 *   data[chip] = 0xFF
 *
 * We refresh the selected chips continuously so the light bars stay visible,
 * without changing any of the other component tasks.
 */
static void task_shiftreg_bars(void *arg)
{
    (void)arg;

    uint8_t data[SHIFTREG_NUM_CHIPS];

    while (1) {
        if (!master_switch_on()) {
            shiftreg_clear_all();
            vTaskDelay(pdMS_TO_TICKS(100));
            continue;
        }

        for (int chip = 0; chip < SHIFTREG_NUM_CHIPS; chip++) {
            if (!master_switch_on()) {
                shiftreg_clear_all();
                break;
            }

            for (int bit = 0; bit < 8; bit++) {
                if (!master_switch_on()) {
                    shiftreg_clear_all();
                    break;
                }

                memset(data, 0x00, sizeof(data));
                data[chip] = (uint8_t)(1U << bit);

                if (!shiftreg_write(&sr, data, SHIFTREG_NUM_CHIPS)) {
                    ESP_LOGE(TAG, "shiftreg_write failed");
                }

                vTaskDelay(pdMS_TO_TICKS(100));
            }
        }
    }
}

/* ---------------- Tasks ---------------- */
static void task_joystick(void *arg)
{
    (void)arg;
    joystick_state_t js = {0};

    while (1) {
        if (!master_switch_on()) {
            vTaskDelay(pdMS_TO_TICKS(100));
            continue;
        }

        if (joystick_read(&js) == ESP_OK) {
            //ESP_LOGI("JOY", "X=%4d raw=%4d | Y=%4d raw=%4d | SW=%s",
              //       js.x_display, js.x_raw,
                //     js.y_display, js.y_raw,
                  //   js.pressed ? "PRESSED" : "released");

            ui_update_joystick(&js);
        }

        vTaskDelay(pdMS_TO_TICKS(200));
    }
}

static void task_buttons(void *arg)
{
    (void)arg;

    int n = buttons_count();
    int last[32];

    for (int i = 0; i < 32; i++) {
        last[i] = -2;
    }

    while (1) {
        if (!master_switch_on()) {
            vTaskDelay(pdMS_TO_TICKS(100));
            continue;
        }

        for (int i = 0; i < n && i < 32; i++) {
            if (!buttons_ok(i)) {
                continue;
            }

            int lvl = gpio_get_level(buttons_pin(i));
            if (lvl != last[i]) {
                ESP_LOGI("BTN", "%s GPIO%d -> %d (%s)",
                         buttons_name(i),
                         (int)buttons_pin(i),
                         lvl,
                         (lvl == 0) ? "PRESSED" : "released");

                last[i] = lvl;
                ui_update_button(i, lvl);
            }
        }

        vTaskDelay(pdMS_TO_TICKS(200));
    }
}

static void task_switches(void *arg)
{
    (void)arg;

    switches_state_t st = {0};
    int last1 = -2;
    int last2 = -2;

    while (1) {
        switches_read(&st);
        ui_update_switches(&st);

        if (!master_switch_on()) {
            vTaskDelay(pdMS_TO_TICKS(100));
            continue;
        }

        if (st.sw1_ok && st.sw1_level != last1) {
            ESP_LOGI("SW", "SW1 GPIO%d -> %d (%s)",
                     (int)GPIO_NUM_7,
                     st.sw1_level,
                     (st.sw1_level == 0) ? "ACTIVE" : "inactive");
            last1 = st.sw1_level;
        }

        if (st.sw2_ok && st.sw2_level != last2) {
            ESP_LOGI("SW", "SW2 GPIO%d -> %d (%s)",
                     (int)GPIO_NUM_3,
                     st.sw2_level,
                     (st.sw2_level == 0) ? "ACTIVE" : "inactive");
            last2 = st.sw2_level;
        }

        vTaskDelay(pdMS_TO_TICKS(200));
    }
}



/* ---------------- Robot button index map ---------------- */
// Indices into BTN_PINS[]:  B1=0 B2=1 B3=2 B4=3 B5=4 B6=5 B7=6 B8=7 ...
#define BTN_IDX_T2_LED    2   // Button3  GPIO6  — T2 LED on/off
#define BTN_IDX_T2_SERVO  3   // Button4  GPIO43 — T2 servo erect
#define BTN_IDX_T1_LED    4   // Button5  GPIO44 — T1 LED on/off
#define BTN_IDX_T1_SERVO  5   // Button6  GPIO41 — T1 servo erect
#define BTN_IDX_SEND      7   // Button8  GPIO39 — send target config

/* ---------------- task_movement ---------------- */
/*
 * Reads joystick state every 500 ms and sends a movement command to the robot.
 * Reduced from 100 ms — the robot holds the last motor command between updates,
 * so infrequent refreshes are fine and give task_hit_listener more RX windows.
 * Uses NRF24 hardware ACK only — no application-level response needed.
 * Blocked while task_target_ctrl holds the NRF mutex.
 */
static void task_movement(void *arg)
{
    (void)arg;
    uint8_t buf[ROBOT_PAYLOAD_SIZE];
    uint8_t last_cmd = CMD_STOP;

    while (1) {
        if (!master_switch_on()) {
            vTaskDelay(pdMS_TO_TICKS(100));
            continue;
        }

        // Snapshot joystick from shared state
        ui_state_t s = {0};
        if (xSemaphoreTake(g_ui_mutex, pdMS_TO_TICKS(20)) == pdTRUE) {
            s = g_ui;
            xSemaphoreGive(g_ui_mutex);
        }

        // Map joystick display values (deadzone already applied) to a command.
        // Y-axis has priority; if Y is centered, use X-axis.
        uint8_t cmd;
        if (s.joy_y_display != 0) {
            cmd = (s.joy_y_display > 0) ? CMD_GO_FRONT : CMD_GO_BACK;
        } else if (s.joy_x_display != 0) {
            cmd = (s.joy_x_display > 0) ? CMD_GO_RIGHT : CMD_GO_LEFT;
        } else {
            cmd = CMD_STOP;
        }

        // Send via NRF (take mutex so target_ctrl can't interrupt mid-transfer)
        if (xSemaphoreTake(g_nrf_mutex, pdMS_TO_TICKS(300)) == pdTRUE) {
            memset(buf, 0, ROBOT_PAYLOAD_SIZE);
            buf[0] = cmd;
            Nrf24_setTADDR(&g_nrf, (uint8_t *)ADDR_ROBOT);
            Nrf24_send(&g_nrf, buf);
            bool ok = Nrf24_isSend(&g_nrf, 500);
            if (!ok) {
                ESP_LOGW("MOV", "TX failed — robot not reachable, will retry");
                nrf_recover();
            }
            xSemaphoreGive(g_nrf_mutex);
        }

        // Update LCD status only when direction changes
        if (cmd != last_cmd) {
            static const char *names[] = {"STOP","FRONT","BACK","RIGHT","LEFT"};
            char status[17];
            snprintf(status, sizeof(status), "MOV:%-11s", cmd <= 4 ? names[cmd] : "?");
            ui_update_robot_status(status);
            last_cmd = cmd;
        }

        vTaskDelay(pdMS_TO_TICKS(500));
    }
}

/* ---------------- task_hit_listener ---------------- */
/*
 * Continuously holds the NRF in RX mode (on ADDR_ESP) to catch autonomous
 * hit notifications sent by the PIC without waiting for CMD_TARGET_CONFIG.
 *
 * Cycle: take mutex → RX for 25 ms → release mutex → yield 10 ms → repeat.
 * The 10 ms yield guarantees task_movement and task_gun can grab the mutex
 * between listen windows.
 */
static void task_hit_listener(void *arg)
{
    (void)arg;
    uint8_t buf[ROBOT_PAYLOAD_SIZE];

    while (1) {
        if (!master_switch_on()) {
            vTaskDelay(pdMS_TO_TICKS(50));
            continue;
        }

        if (xSemaphoreTake(g_nrf_mutex, pdMS_TO_TICKS(50)) == pdTRUE) {
            Nrf24_setRADDR(&g_nrf, (uint8_t *)ADDR_ESP);
            Nrf24_powerUpRx(&g_nrf);

            TickType_t deadline = xTaskGetTickCount() + pdMS_TO_TICKS(25);
            while (xTaskGetTickCount() < deadline) {
                if (Nrf24_dataReady(&g_nrf)) {
                    Nrf24_getData(&g_nrf, buf);
                    response_packet_t *rsp = (response_packet_t *)buf;

                    if (rsp->type == RESP_ACK && (rsp->t1_hit || rsp->t2_hit)) {
                        char status[17];
                        if (rsp->t1_hit && rsp->t2_hit) {
                            snprintf(status, sizeof(status), "HIT T1 & T2!    ");
                        } else if (rsp->t1_hit) {
                            snprintf(status, sizeof(status), "HIT T1!         ");
                        } else {
                            snprintf(status, sizeof(status), "HIT T2!         ");
                        }
                        dfplayer_play_track(1);
                        ui_update_robot_status(status);
                        ESP_LOGI("HIT", "Autonomous: %s", status);
                    }
                    break;   // one packet per window — don't linger
                }
                vTaskDelay(pdMS_TO_TICKS(5));
            }

            Nrf24_flushRx(&g_nrf);
            xSemaphoreGive(g_nrf_mutex);
        }

        vTaskDelay(pdMS_TO_TICKS(10));   // yield — let TX tasks take the mutex
    }
}

/* ---------------- task_target_ctrl ---------------- */
/*
 * Waits for the SEND button (GPIO39, Button8) falling edge.
 * On press: reads B3/B4/B5/B6 states, builds a CMD_TARGET_CONFIG packet,
 * sends it, then opens a 200 ms RX window to receive hit flags from PIC.
 * Higher priority than task_movement so it can take the NRF mutex promptly.
 */
static void task_target_ctrl(void *arg)
{
    (void)arg;
    uint8_t buf[ROBOT_PAYLOAD_SIZE];
    int last_send_level = 1;   // 1 = released (active-low)

    while (1) {
        if (!master_switch_on()) {
            last_send_level = 1;
            vTaskDelay(pdMS_TO_TICKS(50));
            continue;
        }

        int send_level = gpio_get_level(BTN_PINS[BTN_IDX_SEND]);

        // Detect falling edge: 1 → 0 (button press)
        if (send_level == 0 && last_send_level == 1) {
            vTaskDelay(pdMS_TO_TICKS(20));   // debounce
            if (gpio_get_level(BTN_PINS[BTN_IDX_SEND]) != 0) {
                last_send_level = 1;
                continue;   // bounce, ignore
            }

            // Read target button states (pressed = LOW = 1 in packet)
            uint8_t t1_servo = (gpio_get_level(BTN_PINS[BTN_IDX_T1_SERVO]) == 0) ? 1 : 0;
            uint8_t t2_servo = (gpio_get_level(BTN_PINS[BTN_IDX_T2_SERVO]) == 0) ? 1 : 0;
            uint8_t t1_led   = (gpio_get_level(BTN_PINS[BTN_IDX_T1_LED])   == 0) ? 1 : 0;
            uint8_t t2_led   = (gpio_get_level(BTN_PINS[BTN_IDX_T2_LED])   == 0) ? 1 : 0;

            ESP_LOGI("TGT", "SEND pressed — T1srv=%d T2srv=%d T1led=%d T2led=%d",
                     t1_servo, t2_servo, t1_led, t2_led);

            // Build packet
            memset(buf, 0, ROBOT_PAYLOAD_SIZE);
            target_config_packet_t *pkt = (target_config_packet_t *)buf;
            pkt->type     = CMD_TARGET_CONFIG;
            pkt->t1_servo = t1_servo;
            pkt->t2_servo = t2_servo;
            pkt->t1_led   = t1_led;
            pkt->t2_led   = t2_led;

            if (xSemaphoreTake(g_nrf_mutex, pdMS_TO_TICKS(500)) == pdTRUE) {
                Nrf24_setTADDR(&g_nrf, (uint8_t *)ADDR_ROBOT);
                Nrf24_send(&g_nrf, buf);
                bool sent = Nrf24_isSend(&g_nrf, 1000);

                if (!sent) {
                    ESP_LOGW("TGT", "TX failed — robot not reachable");
                    nrf_recover();
                    ui_update_robot_status("TGT TX FAIL ");
                } else {
                    // Open RX window to receive hit report from PIC
                    Nrf24_setRADDR(&g_nrf, (uint8_t *)ADDR_ESP);
                    Nrf24_powerUpRx(&g_nrf);

                    bool got_response = false;
                    TickType_t deadline = xTaskGetTickCount() +
                                         pdMS_TO_TICKS(ROBOT_RX_WINDOW_MS);

                    while (xTaskGetTickCount() < deadline) {
                        if (Nrf24_dataReady(&g_nrf)) {
                            Nrf24_getData(&g_nrf, buf);
                            response_packet_t *rsp = (response_packet_t *)buf;
                            char status[17];
                            if (rsp->t1_hit && rsp->t2_hit) {
                                snprintf(status, sizeof(status), "HIT T1 & T2!    ");
                                dfplayer_play_track(1);
                            } else if (rsp->t1_hit) {
                                snprintf(status, sizeof(status), "HIT T1!         ");
                                dfplayer_play_track(1);
                            } else if (rsp->t2_hit) {
                                snprintf(status, sizeof(status), "HIT T2!         ");
                                dfplayer_play_track(1);
                            } else {
                                snprintf(status, sizeof(status), "TGT SENT OK     ");
                            }
                            ui_update_robot_status(status);
                            got_response = true;
                            break;
                        }
                        vTaskDelay(pdMS_TO_TICKS(5));
                    }

                    if (!got_response) {
                        ESP_LOGW("TGT", "No response from PIC within %d ms",
                                 ROBOT_RX_WINDOW_MS);
                        ui_update_robot_status("TGT NO RESP ");
                    }

                    // Restore NRF to clean RX state
                    Nrf24_flushRx(&g_nrf);
                }

                xSemaphoreGive(g_nrf_mutex);
            }
        }

        last_send_level = send_level;
        vTaskDelay(pdMS_TO_TICKS(20));
    }
}

static void task_lcd(void *arg)
{
    (void)arg;

    char line[17];
    ui_state_t s;

    lcd_clear();
    lcd_set_backlight(true);

    while (1) {
        if (!master_switch_on()) {
            lcd_set_cursor(0, 0);
            lcd_print("MASTER SWITCH   ");
            lcd_set_cursor(0, 1);
            lcd_print("OFF             ");
            lcd_set_cursor(0, 2);
            lcd_print("Everything Off  ");
            lcd_set_cursor(0, 3);
            lcd_print("                ");
            vTaskDelay(pdMS_TO_TICKS(200));
            continue;
        }

        memset(&s, 0, sizeof(s));
        s.last_button_idx = -1;
        s.last_button_level = -1;

        if (g_ui_mutex && xSemaphoreTake(g_ui_mutex, pdMS_TO_TICKS(50)) == pdTRUE) {
            s = g_ui;
            xSemaphoreGive(g_ui_mutex);
        }

        snprintf(line, sizeof(line), "X:%4d Y:%4d", s.joy_x_display, s.joy_y_display);
        lcd_set_cursor(0, 0);
        lcd_print("                ");
        lcd_set_cursor(0, 0);
        lcd_print(line);

        snprintf(line, sizeof(line), "XR:%4d YR:%4d", s.joy_x_raw, s.joy_y_raw);
        lcd_set_cursor(0, 1);
        lcd_print("                ");
        lcd_set_cursor(0, 1);
        lcd_print(line);

        snprintf(line, sizeof(line), "J:%c S1:%d S2:%d",
                 s.joy_pressed ? 'P' : 'R',
                 s.sw1_ok ? s.sw1_level : -1,
                 s.sw2_ok ? s.sw2_level : -1);
        lcd_set_cursor(0, 2);
        lcd_print("                ");
        lcd_set_cursor(0, 2);
        lcd_print(line);

        // Line 3: robot status (movement direction or target event)
        if (s.robot_status[0]) {
            snprintf(line, sizeof(line), "%-16s", s.robot_status);
        } else {
            snprintf(line, sizeof(line), "System Ready    ");
        }

        lcd_set_cursor(0, 3);
        lcd_print("                ");
        lcd_set_cursor(0, 3);
        lcd_print(line);

        vTaskDelay(pdMS_TO_TICKS(250));
    }
}

/* ──────────────────────────────────────────────────────────────────────
 * task_gun
 *
 * Handles all NRF communication with the Gun PIC.
 * Shares g_nrf (single radio) with task_movement / task_target_ctrl via
 * g_nrf_mutex.  Address is switched per-transaction; the radio channel
 * stays the same (117) so no channel-switch overhead is needed.
 *
 * For this initial integration phase the task sends a GUN_CMD_ACK ping
 * every ~1 s and logs any response to the serial terminal.
 * Full command sending will be added once basic comms are confirmed.
 * ──────────────────────────────────────────────────────────────────────*/
static const char *GUN_TAG = "GUN";

/* Decode and log a packet received from the Gun PIC */
static void gun_log_response(const uint8_t *buf)
{
    switch (buf[0]) {
        case GUN_RESP_ACK:
            ESP_LOGI(GUN_TAG, "← ACK");
            break;

        case GUN_RESP_AMMO_UPDATE: {
            const gun_ammo_update_t *pkt = (const gun_ammo_update_t *)buf;
            ESP_LOGI(GUN_TAG, "← AmmoUpdate  charger=%d  bullets=%d",
                     pkt->charger, pkt->bullet_amount);
            break;
        }

        case GUN_RESP_ERROR:
            ESP_LOGE(GUN_TAG, "← Error from gun PIC");
            break;

        case GUN_RESP_MANIP_PROGRESS: {
            const gun_manip_progress_t *pkt = (const gun_manip_progress_t *)buf;
            ESP_LOGI(GUN_TAG, "← ManipProgress  %d / %d",
                     pkt->progress, pkt->total);
            break;
        }

        case GUN_RESP_SHOT_FIRED:
            ESP_LOGI(GUN_TAG, "← ShotFiredSuccessfully");
            break;

        case GUN_RESP_MALFUNCTION_SOLVED:
            ESP_LOGI(GUN_TAG, "← MalfunctionSolved");
            break;

        default:
            ESP_LOGW(GUN_TAG, "← Unknown response opcode 0x%02x", buf[0]);
            break;
    }
}

static void task_gun(void *arg)
{
    (void)arg;
    uint8_t buf[GUN_PAYLOAD_SIZE];

    while (1) {
        if (!master_switch_on()) {
            vTaskDelay(pdMS_TO_TICKS(500));
            continue;
        }

        if (xSemaphoreTake(g_nrf_mutex, pdMS_TO_TICKS(500)) == pdTRUE) {

            /* ── Send ping to gun PIC ──────────────────────────────── */
            memset(buf, 0, GUN_PAYLOAD_SIZE);
            buf[0] = GUN_CMD_ACK;   /* lightweight keepalive / handshake */

            Nrf24_setTADDR(&g_nrf, (uint8_t *)ADDR_GUN);
            Nrf24_send(&g_nrf, buf);
            bool sent = Nrf24_isSend(&g_nrf, 500);

            if (!sent) {
                ESP_LOGW(GUN_TAG, "→ TX failed — gun not reachable");
                nrf_recover();
            } else {
                ESP_LOGI(GUN_TAG, "→ Ping sent OK");

                /* ── Open RX window to catch any queued response ──── */
                Nrf24_setRADDR(&g_nrf, (uint8_t *)ADDR_ESP_GUN);
                Nrf24_powerUpRx(&g_nrf);

                TickType_t deadline = xTaskGetTickCount() +
                                      pdMS_TO_TICKS(GUN_RX_WINDOW_MS);

                while (xTaskGetTickCount() < deadline) {
                    if (Nrf24_dataReady(&g_nrf)) {
                        Nrf24_getData(&g_nrf, buf);
                        gun_log_response(buf);
                        break;
                    }
                    vTaskDelay(pdMS_TO_TICKS(5));
                }

                Nrf24_flushRx(&g_nrf);
            }

            xSemaphoreGive(g_nrf_mutex);
        }

        vTaskDelay(pdMS_TO_TICKS(1000));   /* ping gun every 1 s */
    }
}

/* ---------------- app_main ---------------- */
void app_main(void)
{
    ESP_LOGI(TAG, "Starting IO modules...");

    g_ui_mutex = xSemaphoreCreateMutex();
    if (g_ui_mutex == NULL) {
        ESP_LOGE(TAG, "Failed to create UI mutex");
        return;
    }

    /* 0) LCD */
    ESP_ERROR_CHECK(lcd_init());
    lcd_set_backlight(true);
    lcd_clear();
    lcd_set_cursor(0, 0);
    lcd_print("System Start");
    lcd_set_cursor(0, 1);
    lcd_print("Init modules...");
    lcd_set_cursor(0, 2);
    lcd_print("Joystick/NRF");
    lcd_set_cursor(0, 3);
    lcd_print("LCD Ready");

    /* 1) Shift register */
    if (!shiftreg_init(&sr)) {
        ESP_LOGE(TAG, "Shift register init failed");
    } else {
        shiftreg_clear_all();
        xTaskCreate(task_shiftreg_bars, "task_shiftreg_bars", 2048, NULL, 3, NULL);
    }

    /* 2) Joystick */
    ESP_ERROR_CHECK(joystick_init(GPIO_NUM_1, GPIO_NUM_2, GPIO_NUM_42, 80, 3));

    /* 3) Buttons */
    buttons_config_t bcfg = {
        .pins  = BTN_PINS,
        .names = BTN_NAMES,
        .count = (int)(sizeof(BTN_PINS) / sizeof(BTN_PINS[0])),
    };
    buttons_init(&bcfg);

    /* 4) Switches */
    switches_config_t scfg = {
        .sw1 = GPIO_NUM_7,
        .sw2 = GPIO_NUM_3,
    };
    switches_init(&scfg);

    /* 5) Tasks */
    xTaskCreate(task_joystick, "task_joystick", 4096, NULL, 4, NULL);
    xTaskCreate(task_buttons,  "task_buttons",  4096, NULL, 4, NULL);
    xTaskCreate(task_switches, "task_switches", 3072, NULL, 4, NULL);

    xTaskCreate(task_lcd,      "task_lcd",      4096, NULL, 3, NULL);

    /* 6) DFPlayer */
    dfplayer_init();

    /* 7) NRF24 radio */
    g_nrf_mutex = xSemaphoreCreateMutex();
    if (g_nrf_mutex == NULL) {
        ESP_LOGE(TAG, "Failed to create NRF mutex");
        return;
    }
    nrf_reinit();
    Nrf24_printDetails(&g_nrf);
    ESP_LOGI(TAG, "NRF24 ready on CE=GPIO14 CSN=GPIO10");

    /* 8) Robot control tasks
     *
     * Priority ladder (higher number = higher priority):
     *   6 — task_target_ctrl : user-initiated, must take mutex promptly
     *   5 — task_hit_listener: preempts movement to keep NRF in RX between bursts
     *   4 — task_movement    : 500 ms interval; robot holds last cmd between updates
     *   3 — task_gun         : 1 s ping, non-critical; was worst mutex hog at prio 5
     */
    xTaskCreate(task_movement,     "task_movement",     4096, NULL, 4, NULL);
    xTaskCreate(task_target_ctrl,  "task_target_ctrl",  4096, NULL, 6, NULL);
    xTaskCreate(task_hit_listener, "task_hit_listener", 4096, NULL, 5, NULL);

    /* 9) Gun module task */
    // task_gun (prio 3): pings gun PIC every 1 s, logs all responses to serial
    // Shares g_nrf / g_nrf_mutex with robot tasks — address-switches per transaction.
    xTaskCreate(task_gun, "task_gun", 4096, NULL, 3, NULL);
}