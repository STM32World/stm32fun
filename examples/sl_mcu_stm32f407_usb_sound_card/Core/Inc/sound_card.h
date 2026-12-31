/**
 ******************************************************************************
 * @file           : sound_card.h
 * @brief          : USB sound card: takes audio from USB, hands it to the DAC
 ******************************************************************************
 * @attention
 *
 * Copyright (c) 2026 STM32World <lth@stm32world.com>
 * All rights reserved.
 *
 * This software is licensed under terms that can be found in the LICENSE file
 * in the root directory of this software component.
 * If no LICENSE file comes with this software, it is provided AS-IS.
 *
 ******************************************************************************
 */

#ifndef SOUND_CARD_H_
#define SOUND_CARD_H_

#include <stdbool.h>
#include <stdint.h>

// Snapshot of what the sound card is doing, for debug output
typedef struct {
    bool stream_open;           // The host has opened the audio stream
    bool playing;               // Audio is going to the DAC
    bool mute;
    int16_t volume;             // 1/256 dB, 0 is full scale
    uint16_t level_min;         // Buffer level in frames since the last call
    uint16_t level_max;
    uint32_t underruns;         // Gaps in the audio, a normal stop does not count
} sound_card_stats_t;

// Fill a buffer with interleaved left/right samples for the DAC. Gives silence
// when nothing is playing. Call from the same context as tud_task().
void sound_card_render(int16_t *out, uint16_t frames);

// Read the statistics and restart the buffer level measurement
sound_card_stats_t sound_card_get_stats(void);

#endif /* SOUND_CARD_H_ */
