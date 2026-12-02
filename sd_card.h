// CHUNK - 4-voice WAV player for Eurorack
// https://polykit.rocks/chunk
// License: CC BY-NC-SA 4.0, see LICENSE.txt

#ifndef SD_CARD_H
#define SD_CARD_H

#include <stdbool.h>
#include <stdio.h>

// Debug output, enabled with the CMake option CHUNK_DEBUG (off by default)
#ifndef CHUNK_DEBUG
#define CHUNK_DEBUG 0
#endif
#define DBG(...) do { if (CHUNK_DEBUG) printf(__VA_ARGS__); } while (0)

// Initialize SD card via SPI
// Returns true on success, false on failure
bool sd_card_init(void);

// Forget the card state so the next sd_card_init() talks to the card again (card swap / MOUNT)
void sd_card_deinit(void);

#endif // SD_CARD_H

