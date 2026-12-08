# XIAO ESP32-C6 subsystems

## GPS/OLED/UV — Rev005

Use [TR460_GPS_ESPNOW_Live_005.ino](TR460_GPS_ESPNOW_Live_005/TR460_GPS_ESPNOW_Live_005.ino). Select the XIAO ESP32-C6 board. Connect SDA GPIO22 (D4), SCL GPIO23 (D5), 3.3 V and common ground. I2C addresses: PA1010D GPS 0x10, SSD1306 OLED 0x3D, LTR390 UV 0x53. Install Adafruit GPS Library, Adafruit SSD1306, Adafruit GFX and Adafruit LTR390 Library with dependencies. GPS and UV packets are sent separately over ESP-NOW channel 1 to MaTouch Rev150. The OLED's existing Eastern US time display logic is preserved.

## Handheld gas — Rev001

Use [TR460_Handheld_Gas_C6_001.ino](../handheld/TR460_Handheld_Gas_C6_001/TR460_Handheld_Gas_C6_001.ino). Select the XIAO ESP32-C6 board. SGP30 I2C address 0x58; SDA GPIO22/D4, SCL GPIO23/D5, 3.3 V and common ground. Uses Arduino ESP32 BLE and Wire interfaces and a direct SGP30 command/CRC implementation. The handheld sends eCO2 and TVOC through BLE Nordic UART to the CLUE. The source is the supplied sketch with corrected C6 pin mapping and board identification; independent compilation is not established.

See [SECURITY.md](../../SECURITY.md) for wireless limitations.

## GPS OTA and RTC recovery

Keep [partitions.csv](TR460_GPS_ESPNOW_Live_005/partitions.csv) alongside the GPS Rev005 sketch. Use XIAO ESP32-C6, 4 MB flash, USB flash the custom partition layout and verify both 0x1e0000-byte application slots. Compile before flashing; do not use a no-OTA partition scheme. Keep USB accessible for recovery.

For existing device-to-device OTA pairing, send GPAIR with newline to the MaTouch USB serial interface, then enter the resulting complete PAIR line in the GPS USB Serial Monitor at 115200 baud. Never share the generated secret. Verify pairing persists. Use the MaTouch File Transfer GPS/UV OTA and physical ARM GPS OTA controls, then select the GPS target on the firmware page. Stay on the instructed local network; the MaTouch may temporarily disconnect for channel-1 transfer. Upload an application binary built for the XIAO only. Do not change the partition table over OTA. This is not signed firmware; recovery from failed boot is not verified.

Rev005 sends a BLE UTC beacon for the CLUE Rev085 invalid-RTC recovery path. Test invalid-RTC recovery and verify RTC STATUS before relying on it. Ordinary GPS/UV channel-1 telemetry may be unavailable when MaTouch Wi-Fi is on a different channel; disconnect Wi-Fi to restore live telemetry. The handheld gas firmware is unchanged.
