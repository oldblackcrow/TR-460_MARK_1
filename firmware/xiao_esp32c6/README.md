# XIAO ESP32-C6 subsystems

## GPS/OLED/UV — Rev003

Use [TR460_GPS_ESPNOW_Live_003.ino](TR460_GPS_ESPNOW_Live_003/TR460_GPS_ESPNOW_Live_003.ino). Select the XIAO ESP32-C6 board. Connect SDA GPIO22 (D4), SCL GPIO23 (D5), 3.3 V and common ground. I2C addresses: PA1010D GPS 0x10, SSD1306 OLED 0x3D, LTR390 UV 0x53. Install Adafruit GPS Library, Adafruit SSD1306, Adafruit GFX and Adafruit LTR390 Library with dependencies. GPS and UV packets are sent separately over ESP-NOW channel 1 to MaTouch Rev137. The OLED's existing Eastern US time display logic is preserved.

## Handheld gas — Rev001

Use [TR460_Handheld_Gas_C6_001.ino](../handheld/TR460_Handheld_Gas_C6_001/TR460_Handheld_Gas_C6_001.ino). Select the XIAO ESP32-C6 board. SGP30 I2C address 0x58; SDA GPIO22/D4, SCL GPIO23/D5, 3.3 V and common ground. Uses Arduino ESP32 BLE and Wire interfaces and a direct SGP30 command/CRC implementation. The handheld sends eCO2 and TVOC through BLE Nordic UART to the CLUE. The source is the supplied sketch with corrected C6 pin mapping and board identification; independent compilation is not established.

See [SECURITY.md](../../SECURITY.md) for wireless limitations.
