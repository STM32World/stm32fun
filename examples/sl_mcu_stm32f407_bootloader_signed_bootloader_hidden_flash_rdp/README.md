# Secure Bootloader - Hidden Flash, Locked Down (RDP and Write Protection)

Part of the STM32World **Secure Firmware Update** series on the STM32F407 (Streamline MCU blade).

This is the hidden flash bootloader from [sl_mcu_stm32f407_bootloader_signed_bootloader_hidden_flash](../sl_mcu_stm32f407_bootloader_signed_bootloader_hidden_flash) (staging in sectors 8-11, not the external W25Q), with one addition: on first boot it locks the MCU down.  Use it with [the hidden flash application](../sl_mcu_stm32f407_bootloader_signed_app_hidden_flash) - the external flash application will not work with it.

* **Read Out Protection (RDP) level 1** - the flash can no longer be read over SWD/JTAG, or by code booted from RAM or system memory.  Code running from flash (the bootloader and the application) still reads and writes it, so DFU updates and hidden flash staging keep working.
* **Write protection (WRP) on sectors 0-1** - the bootloader itself (0x0800 0000 - 0x0800 7FFF) can no longer be erased or overwritten, not even by a compromised application.

Level 2 is deliberately not used.  It is permanent and disables the debug port for good.

Other projects in the series:

* [sl_mcu_stm32f407_bootloader_signature](../sl_mcu_stm32f407_bootloader_signature) - DFU, flash and signature check
* [sl_mcu_stm32f407_bootloader_signed_bootloader](../sl_mcu_stm32f407_bootloader_signed_bootloader) - the bootloader (SPI flash version)
* [sl_mcu_stm32f407_bootloader_signed_app](../sl_mcu_stm32f407_bootloader_signed_app) - the relocated application (SPI flash version)
* [sl_mcu_stm32f407_bootloader_signed_bootloader_hidden_flash](../sl_mcu_stm32f407_bootloader_signed_bootloader_hidden_flash) - the bootloader (hidden flash version)
* [sl_mcu_stm32f407_bootloader_signed_app_hidden_flash](../sl_mcu_stm32f407_bootloader_signed_app_hidden_flash) - the application (hidden flash version), used unchanged with this bootloader

**Warning:** this code is **not** meant to be used verbatim in final products.  It illustrates the principles of a secure firmware update and is meant as inspiration for your own implementation.

## How it works

Set `LOCK_DOWN` to 0 in `main.c` to switch the lock-down off.

At reset, before `HAL_Init()`, the bootloader reads `FLASH->OPTCR` directly.  It only jumps straight to the application if RDP is not level 0 and sectors 0-1 are write protected.  Otherwise it carries on, prints the protection state on UART1 and programs the option bytes with `HAL_FLASHEx_OBProgram()`, then resets.

## Undoing it

Going back from RDP level 1 to level 0 (for example with STM32CubeProgrammer: Option bytes → Read Out Protection → AA) mass-erases the whole flash.  Remove the write protection in the same step (set nWRP0/nWRP1 back to unprotected).  If the bootloader is flashed again with `LOCK_DOWN` set to 1, it will lock the MCU down again on its first boot.

After the bootloader sets RDP level 1 with a debugger attached, the flash stays inaccessible until the board is power cycled.
