// ROBOT CONTROLLER — PIC18F57Q43
// Receives commands from ESP32 via NRF24L01.
// Sends hit events (phototransistor detections) back to ESP.
//
// Pin assignments:
//   NRF24L01: CE=RC1  CSN=RC2  SCK=RC3  MISO=RC4  MOSI=RC5
//   Motors (H-bridge): RD4..RD7
//   Servo T1: RF6  (PWM1S1P1)
//   Servo T2: RF7  (PWM1S1P2)
//   LED heartbeat: RF3
//   Target 1 LED: RB2  (T1_LED)
//   Target 2 LED: RB5  (T2_LED)
//
// TODO: Connect phototransistors to interrupt-capable pins and
//       configure INT0 / INT1 (or IOC) as shown in main() below.

#include <stdio.h>
#include <string.h>
#include <stdint.h>
#include <stdbool.h>
#include "mcc_generated_files/system/system.h"
#include "mcc_generated_files/timer/delay.h"
#include <xc.h>
#include "PWM.h"
#include "HBridge.h"
#include "mirf.h"

// ── Forward declarations ───────────────────────────────────────────────────────
static void AdvancedSettings(NRF24_t *dev);

// ── NRF Configuration
#define RADIO_CHANNEL           117
#define PAYLOAD_SIZE            32
#define CONFIG_RETRANSMIT_DELAY 100

// Addresses — must match ESP side exactly (5 chars)
#define ADDR_ROBOT  "ROBT1"     // this PIC's RX address  (ESP sends commands here)
#define ADDR_ESP    "ESPRC"     // ESP's   RX address      (PIC sends responses here)

// ── Protocol — Commands: ESP → PIC  (must match robot_protocol.h on ESP side)
#define CMD_STOP            0x00
#define CMD_GO_FRONT        0x01
#define CMD_GO_BACK         0x02
#define CMD_GO_RIGHT        0x03
#define CMD_GO_LEFT         0x04
#define CMD_TARGET_CONFIG   0x05   // carries servo + LED states

// Protocol — Responses: PIC → ESP
#define RESP_ACK            0x00

// ── Target LED pins ───────────────────────────────────────────────────────────
//   T1 LED → RB2,  T2 LED → RB5
#define T1_LED_TRIS TRISBbits.TRISB2
#define T1_LED_LAT  LATBbits.LATB2
#define T2_LED_TRIS TRISBbits.TRISB5
#define T2_LED_LAT  LATBbits.LATB5

// ── Packet structure — 32 bytes, identical on ESP side ───────────────────────
typedef struct {
    uint8_t type;           // CMD_* or RESP_*
    uint8_t t1_hit;         // [response] 1 = Target 1 hit since last report
    uint8_t t2_hit;         // [response] 1 = Target 2 hit since last report
    uint8_t reserved[29];
} robot_packet_t;

// ── Hit detection flags ───────────────────────────────────────────────────────
// Set by phototransistor ISR; cleared only after confirmed delivery to ESP.
volatile bool g_t1_hit = false;
volatile bool g_t2_hit = false;

// ISR callbacks — register these with your chosen interrupt pin in main().
void T1_Hit_ISR(void) { g_t1_hit = true; }
void T2_Hit_ISR(void) { g_t2_hit = true; }

// ── Individual servo control 
// PWM1S1P1 drives RF6 → Target 1 servo
// PWM1S1P2 drives RF7 → Target 2 servo
// Duty-cycle values (in timer counts) set the 0° / 180° positions.
// Adjust the numbers if your servos stop at a different angle.
void Target1Activate(void)   { PWM1S1P1 = 500;  PWM1CONbits.LD = 1; }   // raise Target 1
void Target1Deactivate(void) { PWM1S1P1 = 1500; PWM1CONbits.LD = 1; }   // lower Target 1
void Target2Activate(void)   { PWM1S1P2 = 1500; PWM1CONbits.LD = 1; }   // raise Target 2
void Target2Deactivate(void) { PWM1S1P2 = 900;  PWM1CONbits.LD = 1; }   // lower Target 2

// ── Movement command dispatcher ───────────────────────────────────────────────
static void execute_command(uint8_t cmd)
{
    switch (cmd) {
        case CMD_GO_FRONT: FrontHB();  break;
        case CMD_GO_BACK:  BackHB();   break;
        case CMD_GO_RIGHT: RightHB();  break;
        case CMD_GO_LEFT:  LeftHB();   break;
        case CMD_STOP:     idleHB();   break;
        default:                       break;
    }
}

// ── Target configuration handler ─────────────────────────────────────────────
//   buf[1] = t1_servo  (1=erect, 0=down)
//   buf[2] = t2_servo  (1=erect, 0=down)
//   buf[3] = t1_led    (1=on,    0=off)
//   buf[4] = t2_led    (1=on,    0=off)
//   All zeros = full reset (both servos down, both LEDs off)
static void execute_target_config(const uint8_t *buf)
{
    if (buf[1]) Target1Activate();   else Target1Deactivate();
    if (buf[2]) Target2Activate();   else Target2Deactivate();
    T1_LED_LAT = buf[3] ? 1 : 0;
    T2_LED_LAT = buf[4] ? 1 : 0;
}

// ── Send response back to ESP ─────────────────────────────────────────────────
//
//  Flow:
//    1. PIC switches to TX, sends response packet (with current hit flags)
//    2. ESP (in its RX window) receives and auto-ACKs
//    3. On confirmed delivery: clear hit flags, switch back to RX
//
static void send_response(NRF24_t *dev)
{
    uint8_t buf[PAYLOAD_SIZE];
    memset(buf, 0, PAYLOAD_SIZE);

    robot_packet_t *pkt = (robot_packet_t *)buf;
    pkt->type   = RESP_ACK;
    pkt->t1_hit = g_t1_hit ? 1 : 0;
    pkt->t2_hit = g_t2_hit ? 1 : 0;

    Nrf24_setTADDR(dev, (uint8_t *)ADDR_ESP);
    Nrf24_send(dev, buf);
    bool sent = Nrf24_isSend(dev, 100);

    if (sent) {
        // Only clear once we know ESP received them
        g_t1_hit = false;
        g_t2_hit = false;
        // Clean switch back to RX
        Nrf24_setRADDR(dev, (uint8_t *)ADDR_ROBOT);
        Nrf24_powerUpRx(dev);
    } else {
        // MAX_RT: TX FIFO is dirty — full reinit to flush it and recover.
        // Hit flags are NOT cleared; they will be reported on the next response.
        Nrf24_init(dev);
        Nrf24_config(dev, RADIO_CHANNEL, PAYLOAD_SIZE);
        Nrf24_setRADDR(dev, (uint8_t *)ADDR_ROBOT);
        AdvancedSettings(dev);
    }
}

// ── Timer0 / LED heartbeat callback ──────────────────────────────────────────
void led_toggle(void) { LED_Toggle(); }

// ── NRF advanced settings ─────────────────────────────────────────────────────
static void AdvancedSettings(NRF24_t *dev)
{
    Nrf24_SetSpeedDataRates(dev, 0);                    // 1 Mbps
    Nrf24_setRetransmitDelay(dev, CONFIG_RETRANSMIT_DELAY);
}

// ── Main ──────────────────────────────────────────────────────────────────────
void main(void)
{
    SYSTEM_Initialize();
    INTERRUPT_GlobalInterruptEnable();

    // LED heartbeat via Timer0
    TMR0_OverflowCallbackRegister(led_toggle);
    TMR0_Start();

    // Motor and servo init
    InitHB();
    PWM16_Init();

    // Target LED init (RB2 = T1 LED, RB5 = T2 LED)
     T1_LED_LAT = 1;
     T2_LED_LAT = 1;

    // ── Phototransistor interrupt setup ──────────────────────────────────────
    // TODO: Uncomment and adjust to the pins your phototransistors are wired to.
    //
    // Option A — External interrupts (INT0 / INT1):
       INT0_SetInterruptHandler(T1_Hit_ISR);   // T1 phototransistor → INT0 pin
       INT1_SetInterruptHandler(T2_Hit_ISR);   // T2 phototransistor → INT1 pin
    //   INT0_InterruptEnable();
    //   INT1_InterruptEnable();
    //
    // Option B — Interrupt-on-Change (IOC), if using a non-INT pin:
    //   Configure the IOCxF flag and callback in the MCC interrupt manager,
    //   then call T1_Hit_ISR() / T2_Hit_ISR() from there.
    // ─────────────────────────────────────────────────────────────────────────

    NRF24_t dev;
    Nrf24_init(&dev);
    Nrf24_config(&dev, RADIO_CHANNEL, PAYLOAD_SIZE);

    int ret = Nrf24_setRADDR(&dev, (uint8_t *)ADDR_ROBOT);
    if (ret != NRF_OK) {
        while (1) { DELAY_milliseconds(1); }    // halt: NRF init failed
    }

    AdvancedSettings(&dev);
    Nrf24_printDetails(&dev);

    uint8_t buf[PAYLOAD_SIZE];

    // Flush any stale packets in RX FIFO
    while (Nrf24_dataReady(&dev)) {
        Nrf24_getData(&dev, buf);
    }

    // ── Main loop ────────────────────────────────────────────────────────────
    // Counts down ms between autonomous hit-TX retries (200 ms back-off).
    uint16_t hit_tx_retry_ms = 0;

    while (1) {
        // Auto-deactivate target immediately on hit (ISR sets the flag).
        // Servo goes down + LED turns off. Hit flag is kept set until
        // the ESP acknowledges the hit report.
        if (g_t1_hit) { Target1Deactivate(); T1_LED_LAT = 0; }
        if (g_t2_hit) { Target2Deactivate(); T2_LED_LAT = 0; }

        // ── Autonomous hit notification ───────────────────────────────────
        // As soon as a hit is detected, proactively TX the hit report to
        // the ESP without waiting for CMD_TARGET_CONFIG.
        // On TX failure: back off 200 ms before retrying so we don't flood
        // the radio. Flags are cleared inside send_response() only after
        // TX_DS confirms delivery.
        if ((g_t1_hit || g_t2_hit) && hit_tx_retry_ms == 0) {
            send_response(&dev);
            if (g_t1_hit || g_t2_hit) {    // still set → TX failed, schedule retry
                hit_tx_retry_ms = 200;
            }
        }
        if (hit_tx_retry_ms > 0) hit_tx_retry_ms--;

        if (Nrf24_dataReady(&dev)) {
            Nrf24_getData(&dev, buf);
            uint8_t cmd = buf[0];

            if (cmd == CMD_TARGET_CONFIG) {
                // Only override servo/LED if NOT currently registering a hit
                // (hit takes priority — don't re-erect a just-hit target).
                if (!g_t1_hit && !g_t2_hit) {
                    execute_target_config(buf);
                } else {
                    // Partial apply: only touch the targets that aren't hit
                    if (!g_t1_hit) {
                        if (buf[1]) Target1Activate(); else Target1Deactivate();
                        T1_LED_LAT = buf[3] ? 1 : 0;
                    }
                    if (!g_t2_hit) {
                        if (buf[2]) Target2Activate(); else Target2Deactivate();
                        T2_LED_LAT = buf[4] ? 1 : 0;
                    }
                }
                send_response(&dev);   // sends hit flags back to ESP
            } else {
                execute_command(cmd);
                // No application response for movement commands.
                // NRF24 hardware auto-ACK is sufficient.
            }
        }

        DELAY_milliseconds(1);  // avoids WatchDog reset
    }
}
