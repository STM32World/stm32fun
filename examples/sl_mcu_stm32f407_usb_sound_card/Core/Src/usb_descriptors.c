/**
 ******************************************************************************
 * @file           : usb_descriptors.c
 * @brief          : USB descriptors: a USB Audio Class 2 stereo speaker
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

#include <string.h>
#include "main.h"
#include "tusb.h"
#include "usb_descriptors.h"

// 0xCafe is TinyUSB's example vendor id. Get your own ids for a real product.
#define USB_VID             0xCafe
#define USB_PID             0x4F07
#define USB_BCD             0x0200

// The data and the feedback endpoint share a number, in opposite directions
#define EPNUM_AUDIO_OUT     0x01
#define EPNUM_AUDIO_FB      0x81

// String descriptor indices
enum {
    STRID_LANGID = 0,
    STRID_MANUFACTURER,
    STRID_PRODUCT,
    STRID_SERIAL,
    STRID_AUDIO,
};

static char const *const string_table[] = {
        [STRID_LANGID] = NULL,          // Handled in the callback
        [STRID_MANUFACTURER] = "STM32World",
        [STRID_PRODUCT] = "USB Sound Card",
        [STRID_SERIAL] = NULL,          // Made from the MCU's unique id
        [STRID_AUDIO] = "STM32World Sound Card",
};

//--------------------------------------------------------------------+
// Device descriptor
//--------------------------------------------------------------------+

static tusb_desc_device_t const desc_device = {
        .bLength = sizeof(tusb_desc_device_t),
        .bDescriptorType = TUSB_DESC_DEVICE,
        .bcdUSB = USB_BCD,

        // Audio uses an interface association, which needs these three values
        .bDeviceClass = TUSB_CLASS_MISC,
        .bDeviceSubClass = MISC_SUBCLASS_COMMON,
        .bDeviceProtocol = MISC_PROTOCOL_IAD,
        .bMaxPacketSize0 = CFG_TUD_ENDPOINT0_SIZE,

        .idVendor = USB_VID,
        .idProduct = USB_PID,
        .bcdDevice = 0x0100,

        .iManufacturer = STRID_MANUFACTURER,
        .iProduct = STRID_PRODUCT,
        .iSerialNumber = STRID_SERIAL,

        .bNumConfigurations = 1
};

uint8_t const* tud_descriptor_device_cb(void) {
    return (uint8_t const*) &desc_device;
}

//--------------------------------------------------------------------+
// Configuration descriptor
//--------------------------------------------------------------------+

// Audio control entities, needed as a sum in the class specific header
#define AC_ENTITIES_LEN (TUD_AUDIO20_DESC_CLK_SRC_LEN \
    + TUD_AUDIO20_DESC_INPUT_TERM_LEN \
    + TUD_AUDIO20_DESC_FEATURE_UNIT_LEN(AUDIO_CHANNELS) \
    + TUD_AUDIO20_DESC_OUTPUT_TERM_LEN)

#define SPEAKER_DESC_LEN (TUD_AUDIO20_DESC_IAD_LEN \
    + TUD_AUDIO20_DESC_STD_AC_LEN \
    + TUD_AUDIO20_DESC_CS_AC_LEN \
    + AC_ENTITIES_LEN \
    + 2 * TUD_AUDIO20_DESC_STD_AS_LEN \
    + TUD_AUDIO20_DESC_CS_AS_INT_LEN \
    + TUD_AUDIO20_DESC_TYPE_I_FORMAT_LEN \
    + TUD_AUDIO20_DESC_STD_AS_ISO_EP_LEN \
    + TUD_AUDIO20_DESC_CS_AS_ISO_EP_LEN \
    + TUD_AUDIO20_DESC_STD_AS_ISO_FB_EP_LEN)

#define CONFIG_TOTAL_LEN (TUD_CONFIG_DESC_LEN + SPEAKER_DESC_LEN)

static uint8_t const desc_configuration[] = {
        // Config number, interface count, string index, total length, attribute, power in mA
        TUD_CONFIG_DESCRIPTOR(1, ITF_NUM_TOTAL, 0, CONFIG_TOTAL_LEN, 0x00, 100),

        TUD_AUDIO20_DESC_IAD(ITF_NUM_AUDIO_CONTROL, ITF_NUM_TOTAL, 0),

        // Audio control interface: no endpoints, describes the signal path
        TUD_AUDIO20_DESC_STD_AC(ITF_NUM_AUDIO_CONTROL, 0, STRID_AUDIO),
        TUD_AUDIO20_DESC_CS_AC(0x0200, AUDIO20_FUNC_DESKTOP_SPEAKER, AC_ENTITIES_LEN, AUDIO20_CTRL_NONE),

        // Fixed internal clock, the host can only read the sample rate
        TUD_AUDIO20_DESC_CLK_SRC(ENTITY_CLOCK, AUDIO20_CLOCK_SOURCE_ATT_INT_FIX_CLK,
                (AUDIO20_CTRL_R << AUDIO20_CLOCK_SOURCE_CTRL_CLK_FRQ_POS), 0, 0),
        TUD_AUDIO20_DESC_INPUT_TERM(ENTITY_INPUT_TERMINAL, AUDIO_TERM_TYPE_USB_STREAMING, 0, ENTITY_CLOCK, AUDIO_CHANNELS,
                (AUDIO20_CHANNEL_CONFIG_FRONT_LEFT | AUDIO20_CHANNEL_CONFIG_FRONT_RIGHT), 0, 0, 0),

        // Volume and mute act on both channels together (the master channel)
        TUD_AUDIO20_DESC_FEATURE_UNIT(ENTITY_FEATURE_UNIT, ENTITY_INPUT_TERMINAL, 0,
                ((AUDIO20_CTRL_RW << AUDIO20_FEATURE_UNIT_CTRL_MUTE_POS) | (AUDIO20_CTRL_RW << AUDIO20_FEATURE_UNIT_CTRL_VOLUME_POS)),
                AUDIO20_CTRL_NONE, AUDIO20_CTRL_NONE),
        TUD_AUDIO20_DESC_OUTPUT_TERM(ENTITY_OUTPUT_TERMINAL, AUDIO_TERM_TYPE_OUT_DESKTOP_SPEAKER, 0, ENTITY_FEATURE_UNIT, ENTITY_CLOCK, 0, 0),

        // Audio streaming interface. Alternate setting 0 has no endpoints and is
        // selected while nothing plays, 1 carries the audio.
        TUD_AUDIO20_DESC_STD_AS_INT(ITF_NUM_AUDIO_STREAMING, 0, 0, 0),
        TUD_AUDIO20_DESC_STD_AS_INT(ITF_NUM_AUDIO_STREAMING, 1, 2, 0),
        TUD_AUDIO20_DESC_CS_AS_INT(ENTITY_INPUT_TERMINAL, AUDIO20_CTRL_NONE, AUDIO20_FORMAT_TYPE_I, AUDIO20_DATA_FORMAT_TYPE_I_PCM,
                AUDIO_CHANNELS, (AUDIO20_CHANNEL_CONFIG_FRONT_LEFT | AUDIO20_CHANNEL_CONFIG_FRONT_RIGHT), 0),
        TUD_AUDIO20_DESC_TYPE_I_FORMAT(AUDIO_BYTES_PER_SAMPLE, AUDIO_BYTES_PER_SAMPLE * 8),

        // Asynchronous: the DAC runs from our own clock and the host follows it,
        // steered by the feedback endpoint. Both are polled every 1 ms.
        TUD_AUDIO20_DESC_STD_AS_ISO_EP(EPNUM_AUDIO_OUT,
                (uint8_t ) (TUSB_XFER_ISOCHRONOUS | TUSB_ISO_EP_ATT_ASYNCHRONOUS | TUSB_ISO_EP_ATT_DATA),
                CFG_TUD_AUDIO_FUNC_1_EP_OUT_SZ_MAX, 1),
        TUD_AUDIO20_DESC_CS_AS_ISO_EP(AUDIO20_CS_AS_ISO_DATA_EP_ATT_NON_MAX_PACKETS_OK, AUDIO20_CTRL_NONE,
                AUDIO20_CS_AS_ISO_DATA_EP_LOCK_DELAY_UNIT_UNDEFINED, 0),
        TUD_AUDIO20_DESC_STD_AS_ISO_FB_EP(EPNUM_AUDIO_FB, 4, 1),
};

TU_VERIFY_STATIC(sizeof(desc_configuration) == CONFIG_TOTAL_LEN, "Incorrect configuration descriptor size");

uint8_t const* tud_descriptor_configuration_cb(uint8_t index) {
    (void) index; // Only one configuration
    return desc_configuration;
}

//--------------------------------------------------------------------+
// String descriptors
//--------------------------------------------------------------------+

// The MCU's 96 bit unique id as 24 hex digits, so two cards on one computer
// can be told apart
static size_t serial_to_utf16(uint16_t *out) {
    static char const hex[] = "0123456789ABCDEF";
    uint32_t const id[3] = { HAL_GetUIDw0(), HAL_GetUIDw1(), HAL_GetUIDw2() };

    for (size_t i = 0; i < 24; ++i)
        out[i] = hex[(id[i / 8] >> (28 - 4 * (i % 8))) & 0x0F];
    return 24;
}

uint16_t const* tud_descriptor_string_cb(uint8_t index, uint16_t langid) {
    static uint16_t desc[1 + 32]; // Header and up to 32 characters
    size_t count = 0;
    (void) langid;

    if (index == STRID_LANGID) {
        desc[1] = 0x0409; // English
        count = 1;
    } else if (index == STRID_SERIAL) {
        count = serial_to_utf16(&desc[1]);
    } else if (index < TU_ARRAY_SIZE(string_table)) {
        char const *str = string_table[index];
        while (count < 32 && str[count] != '\0') {
            desc[1 + count] = (uint8_t) str[count];
            ++count;
        }
    } else {
        return NULL; // Unknown string: stall
    }

    // Length in bytes including the header, then the descriptor type
    desc[0] = (uint16_t) ((TUSB_DESC_STRING << 8) | (2 * count + 2));
    return desc;
}
