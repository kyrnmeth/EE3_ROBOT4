#pragma once

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

// Initialize the DFPlayer mini over UART.
// Blocks ~2.5 s on first call while the module boots and mounts the TF card.
void dfplayer_init(void);

// Play a track by number (1-based, matches filename on TF card).
void dfplayer_play_track(uint16_t track);

// Set playback volume (0 – 30).
void dfplayer_set_volume(uint8_t volume);

#ifdef __cplusplus
}
#endif
