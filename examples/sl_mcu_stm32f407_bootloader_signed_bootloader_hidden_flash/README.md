# Secure Bootloader - Bootloader with Hidden Flash Staging

Part of the STM32World **Secure Firmware Update** series on the STM32F407 (Streamline MCU blade).

This is the bootloader from [sl_mcu_stm32f407_bootloader_signed_bootloader](../sl_mcu_stm32f407_bootloader_signed_bootloader), but it copies the verified firmware image from the hidden upper 512 kB of the STM32F407VE's internal flash (sectors 8-11, from 0x0808 0000) rather than from an external SPI flash.  It occupies the first 32 kB of flash (sectors 0-1).  It does not check the signature itself; [the application](../sl_mcu_stm32f407_bootloader_signed_app_hidden_flash) does that before it sets the boot flag.

* Wiki: [Secure Firmware Upgrade Bootloader and Application - Staging in hidden flash](https://stm32world.com/wiki/Secure_Firmware_Upgrade_Bootloader_and_Application#Staging_in_hidden_flash)
* Wiki: [STM32 Hidden Flash](https://stm32world.com/wiki/STM32_Hidden_Flash)
* Video: [STM32 Secure Bootloader: Hidden Flash | Bootloader #4](https://www.youtube.com/watch?v=MrxgIfyJ66g)

Other projects in the series:

* [sl_mcu_stm32f407_bootloader_signature](../sl_mcu_stm32f407_bootloader_signature) - DFU, flash and signature check
* [sl_mcu_stm32f407_bootloader_signed_bootloader](../sl_mcu_stm32f407_bootloader_signed_bootloader) - the bootloader (SPI flash version)
* [sl_mcu_stm32f407_bootloader_signed_app](../sl_mcu_stm32f407_bootloader_signed_app) - the relocated application (SPI flash version)
* [sl_mcu_stm32f407_bootloader_signed_app_hidden_flash](../sl_mcu_stm32f407_bootloader_signed_app_hidden_flash) - the application (hidden flash version)

**Warning:** this code is **not** meant to be used verbatim in final products.  It illustrates the principles of a secure firmware update and is meant as inspiration for your own implementation.  The hidden flash is not documented or guaranteed by ST.

## How it works

At reset, before `HAL_Init()`, the bootloader checks the boot flag in the top 8 bytes of RAM (`_bflag` in the linker script):

* Flag is not `0xDEADBEEF`: jump straight to the application at 0x0800 8000.
* Flag is `0xDEADBEEF`: clear it, read the 128 byte header at 0x0808 0000, erase the application sectors (2-7), copy the firmware, erase the staging sector and reset.

If there is no valid application, the bootloader blinks the LED fast and reports "No valid firmware found in hidden flash".

## How to use

Flash this project with STM32CubeIDE first, then flash [the application](../sl_mcu_stm32f407_bootloader_signed_app_hidden_flash).  After that, updates go over USB DFU.
