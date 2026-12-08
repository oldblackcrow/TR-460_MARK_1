# Hardware overview

This is a wiring reference for the current firmware, not a complete electrical schematic or certified assembly drawing. Confirm your particular boards' pinouts, voltage levels, power capacity and sensor addresses before connecting hardware.

| Processor | Function |
|---|---|
| MaTouch Lite ESP32-S3 | Main touchscreen, storage, radiation pulse input, audio output, Wi-Fi and user interface |
| Adafruit CLUE nRF52840 | Auxiliary sensor package: environmental, orientation, magnetic, optical, thermal, distance, acoustic, RTC and battery telemetry |
| XIAO ESP32-C6 GPS/UV | GPS, OLED and LTR390 UV; ESP-NOW telemetry and existing maintenance OTA |
| XIAO ESP32-C6 handheld gas | SGP30 gas sensor; BLE telemetry to ASP |

## Signal wiring

- CLUE UART TX to MaTouch GPIO4 RX, common ground, 230400 baud. One-way sensor telemetry; verify the CLUE board's TX label and compatible 3.3 V logic.
- MaTouch Geiger pulse input GPIO6; audio output GPIO5. Use appropriate pulse conditioning and speaker driver/amplifier; do not connect high voltage or an unconditioned detector output to GPIO.
- MaTouch display: CS15, DC21, RST1, SCK14, MOSI13, backlight48; touch SDA10, SCL9.
- GPS XIAO: SDA GPIO22/D4, SCL GPIO23/D5; GPS 0x10, OLED 0x3D, UV 0x53.
- Handheld XIAO: SDA GPIO22/D4, SCL GPIO23/D5, SGP30 0x58.
- XIAO I2C peripherals: appropriate 3.3 V logic and common ground. Check module supply specifications.
- CLUE external sensor modules and power wiring are build-specific; inspect the Rev085 sketch and individual breakout datasheets. Do not infer a connector pinout from an I2C address.

## Assembly and calibration

Ensure the thermal camera opening does not obstruct its field of view; keep magnets and magnetic materials away from the compass. Calibrate the assembled instrument in a suitable environment. The owner's assembled unit uses a genuine Adafruit PowerBoost for the CLUE battery supply; verify exact power module, battery protection and charging requirements independently.

See the [MaTouch](firmware/matouch/BUILD.md), [CLUE](firmware/clue/README.md) and [XIAO](firmware/xiao_esp32c6/README.md) guides. Detailed CAD, enclosure drawings and full electrical schematics are not included in this source snapshot.
