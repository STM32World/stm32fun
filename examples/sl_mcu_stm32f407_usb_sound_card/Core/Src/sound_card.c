/**
 ******************************************************************************
 * @file           : sound_card.c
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

/*
 * How the clocks are kept together
 *
 * The DAC plays at the speed of our crystal, the host sends at the speed of
 * its own. They are never exactly equal, so without correction the buffer
 * between them would slowly run empty or overflow. TinyUSB watches the buffer
 * level and tells the host through the feedback endpoint to send slightly more
 * or fewer frames, which holds the buffer half full. The DAC clock is never
 * touched, so the pitch is steady.
 */

#include <math.h>
#include <string.h>
#include "tusb.h"
#include "usb_descriptors.h"
#include "sound_card.h"

// Buffer level to aim for, and to reach before playback starts
#define TARGET_LEVEL_BYTES  (CFG_TUD_AUDIO_FUNC_1_EP_OUT_SW_BUF_SZ / 2)

// Volume range in 1/256 dB, as the USB audio class counts it
#define VOLUME_MIN          (-60 * 256)
#define VOLUME_MAX          0
#define VOLUME_STEP         128         // 0.5 dB

// Gain is 16.16 fixed point. It moves at most this much per frame, so changing
// volume or mute fades (10 ms for the full range) instead of clicking.
#define GAIN_UNITY          65536
#define GAIN_RAMP_STEP      (GAIN_UNITY / (AUDIO_SAMPLE_RATE / 100))

static bool stream_open = false;
static bool playing = false;
static bool ran_dry = false;            // Buffer emptied since the stream was opened

static bool mute = false;
static int16_t volume = VOLUME_MAX;
static int32_t gain_target = GAIN_UNITY;
static int32_t gain = GAIN_UNITY;

static uint16_t level_min = UINT16_MAX;
static uint16_t level_max = 0;
static uint32_t underruns = 0;

//--------------------------------------------------------------------+
// Audio path
//--------------------------------------------------------------------+

static void update_gain_target(void) {
    gain_target = mute ? 0 : (int32_t) (GAIN_UNITY * powf(10.0f, volume / (256.0f * 20.0f)));
}

static void apply_gain(int16_t *samples, uint16_t frames) {
    for (uint16_t i = 0; i < frames; ++i) {
        if (gain < gain_target)
            gain = TU_MIN(gain + GAIN_RAMP_STEP, gain_target);
        else if (gain > gain_target)
            gain = TU_MAX(gain - GAIN_RAMP_STEP, gain_target);

        for (uint8_t ch = 0; ch < AUDIO_CHANNELS; ++ch) {
            *samples = (int16_t) ((*samples * gain + GAIN_UNITY / 2) >> 16);
            ++samples;
        }
    }
}

void sound_card_render(int16_t *out, uint16_t frames) {
    uint16_t const wanted = frames * AUDIO_BYTES_PER_FRAME;
    uint16_t const level = tud_audio_available();

    // Let the buffer fill to its target before starting
    if (!playing && stream_open && level >= TARGET_LEVEL_BYTES) {
        playing = true;
        // More audio after running dry means there was a gap in the middle
        if (ran_dry)
            ++underruns;
        ran_dry = false;
    }

    // Ran empty: go back to filling. This also happens at every normal stop,
    // as the host stops sending shortly before it closes the stream, so it
    // is not counted as an underrun yet.
    if (playing && level < wanted) {
        playing = false;
        ran_dry = true;
    }

    if (!playing) {
        memset(out, 0, wanted);
        return;
    }

    level_min = TU_MIN(level_min, level);
    level_max = TU_MAX(level_max, level);

    tud_audio_read(out, wanted);
    apply_gain(out, frames);
}

sound_card_stats_t sound_card_get_stats(void) {
    sound_card_stats_t const stats = {
            .stream_open = stream_open,
            .playing = playing,
            .mute = mute,
            .volume = volume,
            .level_min = (level_max == 0) ? 0 : level_min / AUDIO_BYTES_PER_FRAME,
            .level_max = level_max / AUDIO_BYTES_PER_FRAME,
            .underruns = underruns,
    };
    level_min = UINT16_MAX;
    level_max = 0;
    return stats;
}

//--------------------------------------------------------------------+
// TinyUSB callbacks: stream open/close and feedback
//--------------------------------------------------------------------+

// The host selects alternate setting 1 to play and 0 to stop
bool tud_audio_set_itf_cb(uint8_t rhport, tusb_control_request_t const *p_request) {
    (void) rhport;
    if (tu_u16_low(p_request->wIndex) == ITF_NUM_AUDIO_STREAMING) {
        stream_open = (tu_u16_low(p_request->wValue) != 0);
        ran_dry = false;
    }
    return true;
}

bool tud_audio_set_itf_close_ep_cb(uint8_t rhport, tusb_control_request_t const *p_request) {
    (void) rhport;
    (void) p_request;
    stream_open = false;
    return true;
}

// Cable pulled
void tud_umount_cb(void) {
    stream_open = false;
}

void tud_audio_feedback_params_cb(uint8_t func_id, uint8_t alt_itf, audio_feedback_params_t *feedback_param) {
    (void) func_id;
    (void) alt_itf;
    feedback_param->method = AUDIO_FEEDBACK_METHOD_FIFO_COUNT;
    feedback_param->sample_freq = AUDIO_SAMPLE_RATE;
    feedback_param->fifo_count.fifo_threshold = TARGET_LEVEL_BYTES;
}

//--------------------------------------------------------------------+
// TinyUSB callbacks: controls
//--------------------------------------------------------------------+

static bool clock_get_request(uint8_t rhport, audio20_control_request_t const *request) {
    tusb_control_request_t const *raw = (tusb_control_request_t const*) request;

    if (request->bControlSelector == AUDIO20_CS_CTRL_SAM_FREQ && request->bRequest == AUDIO20_CS_REQ_CUR) {
        audio20_control_cur_4_t cur = { .bCur = AUDIO_SAMPLE_RATE };
        return tud_audio_buffer_and_schedule_control_xfer(rhport, raw, &cur, sizeof(cur));
    }
    if (request->bControlSelector == AUDIO20_CS_CTRL_SAM_FREQ && request->bRequest == AUDIO20_CS_REQ_RANGE) {
        audio20_control_range_4_n_t(1)
        range = {
                .wNumSubRanges = 1,
                .subrange[0] = { .bMin = AUDIO_SAMPLE_RATE, .bMax = AUDIO_SAMPLE_RATE, .bRes = 0 }
        };
        return tud_audio_buffer_and_schedule_control_xfer(rhport, raw, &range, sizeof(range));
    }
    if (request->bControlSelector == AUDIO20_CS_CTRL_CLK_VALID && request->bRequest == AUDIO20_CS_REQ_CUR) {
        audio20_control_cur_1_t valid = { .bCur = 1 };
        return tud_audio_buffer_and_schedule_control_xfer(rhport, raw, &valid, sizeof(valid));
    }
    return false;
}

static bool feature_unit_get_request(uint8_t rhport, audio20_control_request_t const *request) {
    tusb_control_request_t const *raw = (tusb_control_request_t const*) request;

    if (request->bControlSelector == AUDIO20_FU_CTRL_MUTE && request->bRequest == AUDIO20_CS_REQ_CUR) {
        audio20_control_cur_1_t cur = { .bCur = mute };
        return tud_audio_buffer_and_schedule_control_xfer(rhport, raw, &cur, sizeof(cur));
    }
    if (request->bControlSelector == AUDIO20_FU_CTRL_VOLUME && request->bRequest == AUDIO20_CS_REQ_CUR) {
        audio20_control_cur_2_t cur = { .bCur = volume };
        return tud_audio_buffer_and_schedule_control_xfer(rhport, raw, &cur, sizeof(cur));
    }
    if (request->bControlSelector == AUDIO20_FU_CTRL_VOLUME && request->bRequest == AUDIO20_CS_REQ_RANGE) {
        audio20_control_range_2_n_t(1)
        range = {
                .wNumSubRanges = 1,
                .subrange[0] = { .bMin = VOLUME_MIN, .bMax = VOLUME_MAX, .bRes = VOLUME_STEP }
        };
        return tud_audio_buffer_and_schedule_control_xfer(rhport, raw, &range, sizeof(range));
    }
    return false;
}

bool tud_audio_get_req_entity_cb(uint8_t rhport, tusb_control_request_t const *p_request) {
    audio20_control_request_t const *request = (audio20_control_request_t const*) p_request;

    if (request->bEntityID == ENTITY_CLOCK)
        return clock_get_request(rhport, request);
    if (request->bEntityID == ENTITY_FEATURE_UNIT && request->bChannelNumber == 0)
        return feature_unit_get_request(rhport, request);
    return false; // Not supported: stall
}

bool tud_audio_set_req_entity_cb(uint8_t rhport, tusb_control_request_t const *p_request, uint8_t *buf) {
    audio20_control_request_t const *request = (audio20_control_request_t const*) p_request;
    (void) rhport;

    // Volume and mute on the master channel are the only things to set
    if (request->bEntityID != ENTITY_FEATURE_UNIT || request->bChannelNumber != 0 || request->bRequest != AUDIO20_CS_REQ_CUR)
        return false;

    if (request->bControlSelector == AUDIO20_FU_CTRL_MUTE && request->wLength == sizeof(audio20_control_cur_1_t)) {
        mute = ((audio20_control_cur_1_t const*) buf)->bCur != 0;
    } else if (request->bControlSelector == AUDIO20_FU_CTRL_VOLUME && request->wLength == sizeof(audio20_control_cur_2_t)) {
        int16_t const wanted = ((audio20_control_cur_2_t const*) buf)->bCur;
        volume = TU_MAX(VOLUME_MIN, TU_MIN(wanted, VOLUME_MAX));
    } else {
        return false;
    }

    update_gain_target();
    return true;
}
