/**
 ******************************************************************************
 * @file           : tusb_config.h
 * @brief          : TinyUSB configuration for the USB sound card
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

#ifndef _TUSB_CONFIG_H_
#define _TUSB_CONFIG_H_

#ifdef __cplusplus
extern "C" {
#endif

// Target: USB OTG FS (full speed, 12 Mbit/s) on the STM32F4, no RTOS
#define CFG_TUSB_MCU                OPT_MCU_STM32F4
#define CFG_TUSB_OS                 OPT_OS_NONE
#define CFG_TUSB_DEBUG              0
#define CFG_TUD_ENABLED             1
#define CFG_TUSB_RHPORT0_MODE       (OPT_MODE_DEVICE | OPT_MODE_FULL_SPEED)
#define CFG_TUD_ENDPOINT0_SIZE      64

// The only class in use is audio
#define CFG_TUD_AUDIO               1
#define CFG_TUD_CDC                 0
#define CFG_TUD_MSC                 0
#define CFG_TUD_HID                 0
#define CFG_TUD_MIDI                0
#define CFG_TUD_VENDOR              0

// Audio format: 48 kHz, stereo, 16 bit
#define AUDIO_SAMPLE_RATE           48000
#define AUDIO_CHANNELS              2
#define AUDIO_BYTES_PER_SAMPLE      2
#define AUDIO_BYTES_PER_FRAME       (AUDIO_CHANNELS * AUDIO_BYTES_PER_SAMPLE)
#define AUDIO_BYTES_PER_MS          (AUDIO_SAMPLE_RATE / 1000 * AUDIO_BYTES_PER_FRAME)

// Audio data endpoint (host to device). The packet size has room for one
// frame more than nominal, which the host uses to follow our clock.
#define CFG_TUD_AUDIO_ENABLE_EP_OUT              1
#define CFG_TUD_AUDIO_FUNC_1_EP_OUT_SZ_MAX       TUD_AUDIO_EP_SIZE(false, AUDIO_SAMPLE_RATE, AUDIO_BYTES_PER_SAMPLE, AUDIO_CHANNELS)

// Buffer between USB and I2S: 8 ms. The feedback keeps it half full, so it
// adds about 4 ms of latency.
#define CFG_TUD_AUDIO_FUNC_1_EP_OUT_SW_BUF_SZ    (8 * AUDIO_BYTES_PER_MS)

// Feedback endpoint (device to host), tells the host how fast to send
#define CFG_TUD_AUDIO_ENABLE_FEEDBACK_EP         1

#ifdef __cplusplus
}
#endif

#endif /* _TUSB_CONFIG_H_ */
