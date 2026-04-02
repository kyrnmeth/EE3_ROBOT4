#pragma once
#include <stdint.h>

// ── NRF24 config (must match PIC side exactly) ────────────────────────────────
#define ROBOT_CHANNEL           117
#define ROBOT_PAYLOAD_SIZE      32
#define ROBOT_RETRANSMIT_DELAY  100   // same value as working test
#define ROBOT_RX_WINDOW_MS      200

// Pipe addresses — 5 chars, match PIC main.c
#define ADDR_ROBOT  "ROBT1"   // PIC RX  / ESP TX
#define ADDR_ESP    "ESPRC"   // ESP RX  / PIC TX

// ── Commands: ESP → PIC ───────────────────────────────────────────────────────
#define CMD_STOP            0x00   // motors idle
#define CMD_GO_FRONT        0x01
#define CMD_GO_BACK         0x02
#define CMD_GO_RIGHT        0x03
#define CMD_GO_LEFT         0x04
#define CMD_TARGET_CONFIG   0x05   // servo + LED state (sent on SEND button)

// ── Response: PIC → ESP ───────────────────────────────────────────────────────
#define RESP_ACK            0x00

// ── Packet structures (32 bytes total, matching ROBOT_PAYLOAD_SIZE) ──────────

// Movement — sent continuously ~100 ms
typedef struct {
    uint8_t type;           // CMD_STOP / GO_FRONT / GO_BACK / GO_RIGHT / GO_LEFT
    uint8_t reserved[31];
} move_packet_t;

// Target configuration — sent on SEND button press
typedef struct {
    uint8_t type;           // CMD_TARGET_CONFIG
    uint8_t t1_servo;       // 1 = erect, 0 = down   (Button 6, GPIO41)
    uint8_t t2_servo;       // 1 = erect, 0 = down   (Button 4, GPIO43)
    uint8_t t1_led;         // 1 = on,    0 = off     (Button 5, GPIO44)
    uint8_t t2_led;         // 1 = on,    0 = off     (Button 3, GPIO6)
    uint8_t reserved[27];
} target_config_packet_t;

// Response from PIC after CMD_TARGET_CONFIG
typedef struct {
    uint8_t type;           // RESP_ACK
    uint8_t t1_hit;         // 1 = Target 1 was hit since last report
    uint8_t t2_hit;         // 1 = Target 2 was hit since last report
    uint8_t reserved[29];
} response_packet_t;
