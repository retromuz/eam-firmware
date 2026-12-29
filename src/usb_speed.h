// USB connection speed of the programming port (ESP32-P4 USB-OTG high-speed controller).
//
// The Arduino core always starts the P4's USB-OTG port at high speed (480 Mbit/s) and
// gives its CDC (serial) and MSC (USB drive) endpoints 512-byte packets. With
// USB_FORCE_FULL_SPEED (board_config.h) the port is dropped to full speed (12 Mbit/s)
// right after start-up instead - much more forgiving of the board's USB routing:
//  - usbForceFullSpeed() briefly disconnects from the host, switches the controller to
//    "full speed on the high-speed PHY" and connects again, so the host enumerates it
//    afresh at 12 Mbit/s;
//  - the configuration descriptor is patched on the fly (bulk/interrupt packets 512 ->
//    64 bytes, the full-speed maximum) through the linker wrap of
//    tud_descriptor_configuration_cb set in platformio.ini.
// The ROM's download mode (flashing) is not affected.
#pragma once

// Call at the very start of setup(). Does nothing unless USB_FORCE_FULL_SPEED.
void usbForceFullSpeed();
