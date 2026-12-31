# USB sound card on the STM32F407

STM32CubeIDE project that turns the Streamline STM32F407 MCU board and the
PCM5102 audio DAC board into a USB sound card, using
[TinyUSB](https://github.com/hathach/tinyusb). The computer sees a standard USB
Audio Class 2 speaker, so it needs no special driver.

- Playback only (the PCM5102 has no input), 48 kHz, 16 bit stereo
- Volume (-60 to 0 dB in 0.5 dB steps) and mute, controlled from the computer
- About 4 ms of buffering between USB and the DAC

Tested on Linux only.

| Pin | Function |
|-----|----------|
| PB10 | I2S2_CK (bit clock) |
| PB12 | I2S2_WS (left/right clock) |
| PC3 | I2S2_SD (data) |
| PA11, PA12 | USB OTG FS D-, D+ |
| PA9, PA10 | USART1 TX, RX (debug output, 921600 baud) |

## How it works

    USB packets, 1 per ms -> TinyUSB buffer, 8 ms -> volume -> DMA, 2 x 1 ms -> I2S -> PCM5102

The computer and the board each have their own crystal, and the two never run
at exactly the same speed. Left alone, the buffer would slowly run empty or
overflow, which is heard as clicks. This is solved the way the USB audio
class intends: the board plays at its own steady rate and uses a feedback
endpoint to tell the computer to send slightly more or less. TinyUSB works the
feedback value out from the buffer level, aiming for half full (192 frames).

| File | Contents |
|------|----------|
| `Core/Src/sound_card.c` | Buffering, volume and mute, feedback setup, USB audio requests |
| `Core/Src/usb_descriptors.c` | What the board tells the computer about itself |
| `Core/Inc/tusb_config.h` | TinyUSB configuration and the audio format |
| `Core/Src/main.c` | CubeMX setup, I2S DMA, main loop and debug output |

## Building

`tinyusb` is a link to the submodule in the root of the repository, so get the
submodules first:

    git submodule update --init

Then import the project in STM32CubeIDE, build and run.

## Trying it on Linux

    aplay -l
    speaker-test -D plughw:CARD=Card -c 2 -t sine

It can also be picked as the output device in the desktop's sound settings.

Once a second the board prints its state on USART1:

    Tick 26 usb=1 open=1 playing=1 volume=0.0 dB mute=0 buffer=192-192 frames underruns=0 late=0

`buffer` is the lowest and highest buffer level during that second,
`underruns` counts gaps in the audio, and `late` counts DMA halves the main
loop did not fill in time. Both should stay at 0.

## Note

The USB vendor id is TinyUSB's example id (0xCafe). Get your own for a real
product.
