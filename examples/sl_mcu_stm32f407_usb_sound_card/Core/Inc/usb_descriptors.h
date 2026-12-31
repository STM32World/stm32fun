/**
 ******************************************************************************
 * @file           : usb_descriptors.h
 * @brief          : Interface, endpoint and entity numbers of the sound card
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

#ifndef USB_DESCRIPTORS_H_
#define USB_DESCRIPTORS_H_

// USB interfaces
enum {
    ITF_NUM_AUDIO_CONTROL = 0,
    ITF_NUM_AUDIO_STREAMING,
    ITF_NUM_TOTAL
};

// Audio entities. The signal path is:
//   USB stream (input terminal) -> volume/mute (feature unit) -> speaker (output terminal)
#define ENTITY_INPUT_TERMINAL       0x01
#define ENTITY_FEATURE_UNIT         0x02
#define ENTITY_OUTPUT_TERMINAL      0x03
#define ENTITY_CLOCK                0x04

#endif /* USB_DESCRIPTORS_H_ */
