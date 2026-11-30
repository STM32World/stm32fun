# Secure Bootloader - Application with Hidden Flash Staging

Part of the STM32World **Secure Firmware Update** series on the STM32F407 (Streamline MCU blade).

This is the relocated application (at 0x0800 8000) from [sl_mcu_stm32f407_bootloader_signed_app](../sl_mcu_stm32f407_bootloader_signed_app), but it doesn't stage uploaded firmware on an external W25Q128 SPI flash.  It uses the hidden upper 512 kB of the STM32F407VE's internal flash instead (sectors 8-11, from 0x0808 0000).  The STM32F407VE is sold as a 512 kB part, but every one we have tested has 1 MB.  An uploaded image is verified with MbedTLS.  If it is valid, the application sets the boot flag and resets into [the bootloader](../sl_mcu_stm32f407_bootloader_signed_bootloader_hidden_flash), which installs it.

* Wiki: [Secure Firmware Upgrade Bootloader and Application - Staging in hidden flash](https://stm32world.com/wiki/Secure_Firmware_Upgrade_Bootloader_and_Application#Staging_in_hidden_flash)
* Wiki: [STM32 Hidden Flash](https://stm32world.com/wiki/STM32_Hidden_Flash)
* Video: [STM32 Secure Bootloader: Hidden Flash | Bootloader #4](https://www.youtube.com/watch?v=MrxgIfyJ66g)

Other projects in the series:

* [sl_mcu_stm32f407_bootloader_signature](../sl_mcu_stm32f407_bootloader_signature) - DFU, flash and signature check
* [sl_mcu_stm32f407_bootloader_signed_bootloader](../sl_mcu_stm32f407_bootloader_signed_bootloader) - the bootloader (SPI flash version)
* [sl_mcu_stm32f407_bootloader_signed_app](../sl_mcu_stm32f407_bootloader_signed_app) - the relocated application (SPI flash version)
* [sl_mcu_stm32f407_bootloader_signed_bootloader_hidden_flash](../sl_mcu_stm32f407_bootloader_signed_bootloader_hidden_flash) - the bootloader (hidden flash version)

**Warning:** this code is **not** meant to be used verbatim in final products.  It illustrates the principles of a secure firmware update and is meant as inspiration for your own implementation.  The hidden flash is not documented or guaranteed by ST.  The private key in this folder is public and only meant for the example.

## How to use

### Generate key

`openssl ecparam -name prime256v1 -genkey -noout -out private_key.pem`

### Generate public key

`openssl ec -in private_key.pem -pubout -out public_key.pem`

### Sign firmware

`./package_firmware.sh Debug/sl_mcu_stm32f407_bootloader_signed_app_hidden_flash.bin private_key.pem`

### Upload

`dfu-util -D app_signed.bin`
