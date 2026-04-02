/*
 * gun_protocol.h
 * Shared NRF24 protocol definitions for the Gun PIC ↔ ESP link.
 * Include this file on BOTH the PIC side and the ESP side.
 *
 * Addressing scheme (one ESP NRF module, shared via mutex):
 *   ESP  →  Gun PIC : TX addr  = ADDR_GUN     ("GUNN1")
 *   Gun PIC  →  ESP : TX addr  = ADDR_ESP_GUN ("ESPGN")
 *
 * Channel 117 — same as the robot link; different addresses prevent
 * cross-talk, and the NRF mutex on the ESP serialises all air time.
 */

#ifndef GUN_PROTOCOL_H
#define GUN_PROTOCOL_H

#include <stdint.h>

/* ── NRF24 link parameters (must match on both sides) ──────────────────── */
#define GUN_CHANNEL            117
#define GUN_PAYLOAD_SIZE       32
#define GUN_RETRANSMIT_DELAY   100   /* same unit as robot side */
#define GUN_RX_WINDOW_MS       200

/* ── Pipe addresses (5 printable chars each) ───────────────────────────── */
#define ADDR_GUN      "GUNN1"   /* Gun PIC RX  /  ESP TX        */
#define ADDR_ESP_GUN  "ESPGN"   /* ESP RX      /  Gun PIC TX    */

/* ── Commands: ESP → Gun PIC ────────────────────────────────────────────── */
/* General */
#define GUN_CMD_RESET              0x01   /* full reset                         */
#define GUN_CMD_RESET_AMMO         0x02   /* reset ammo counter                 */
#define GUN_CMD_ACK                0x03   /* ESP acknowledges a gun response    */

/* Teaching mode commands */
#define GUN_CMD_SWITCH_TO_GAME     0x04   /* teaching → game mode               */
#define GUN_CMD_START_MANIP        0x05   /* StartManipulation(opcode, help)    */
#define GUN_CMD_CANCEL_MANIP       0x06   /* cancel active manipulation         */

/* Game mode commands */
#define GUN_CMD_START_GAME         0x07   /* start a game session               */
#define GUN_CMD_SWITCH_TO_TEACH    0x08   /* game → teaching mode               */
#define GUN_CMD_HEAVY_MALFUNCTION  0x09   /* inject a heavy malfunction         */
#define GUN_CMD_SIMPLE_MALFUNCTION 0x0A   /* inject a simple malfunction        */
#define GUN_CMD_FIX_MALFUNCTION    0x0B   /* clear/fix active malfunction       */

/* ── Responses: Gun PIC → ESP ───────────────────────────────────────────── */
#define GUN_RESP_ACK               0x00   /* generic acknowledgement            */
#define GUN_RESP_AMMO_UPDATE       0x01   /* AmmoUpdate(charger, bullet_amount) */
#define GUN_RESP_ERROR             0x02   /* gun-side error                     */

/* Teaching mode responses */
#define GUN_RESP_MANIP_PROGRESS    0x03   /* ManipProgressUpdate(progress,total)*/

/* Game mode responses */
#define GUN_RESP_SHOT_FIRED        0x04   /* ShotFiredSuccessfully()            */
#define GUN_RESP_MALFUNCTION_SOLVED 0x05  /* MalfunctionSolved()                */

/* ── Packet structures (all padded to GUN_PAYLOAD_SIZE = 32 bytes) ─────── */

/* Generic command/response with no payload fields */
typedef struct {
    uint8_t type;           /* GUN_CMD_* or GUN_RESP_* */
    uint8_t reserved[31];
} gun_simple_pkt_t;

/* GUN_CMD_START_MANIP */
typedef struct {
    uint8_t type;           /* GUN_CMD_START_MANIP                        */
    uint8_t manip_opcode;   /* which manipulation sequence to run         */
    uint8_t help;           /* 1 = with instructor help, 0 = unassisted   */
    uint8_t reserved[29];
} gun_start_manip_t;

/* GUN_RESP_AMMO_UPDATE */
typedef struct {
    uint8_t type;           /* GUN_RESP_AMMO_UPDATE */
    uint8_t charger;        /* charger / magazine identifier */
    uint8_t bullet_amount;  /* remaining rounds              */
    uint8_t reserved[29];
} gun_ammo_update_t;

/* GUN_RESP_MANIP_PROGRESS */
typedef struct {
    uint8_t type;           /* GUN_RESP_MANIP_PROGRESS */
    uint8_t progress;       /* steps completed so far */
    uint8_t total;          /* total steps in sequence */
    uint8_t reserved[29];
} gun_manip_progress_t;

#endif /* GUN_PROTOCOL_H */
