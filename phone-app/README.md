# F. Phone app

The companion web app has its own repository: <https://github.com/arepo90/arm-interface> (private).

It talks to the hand over Bluetooth LE through the display board's ESP32, which relays the packets to the
Teensy over I2C (`../firmware/src/hand_link.h`). The hand works fully without it.
