# MaTouch PSP — Rev150 public build

Use [TR460_MaTouch_Settings_150.txt](TR460_MaTouch_Settings_150.txt) and [delta_bitmap.h](delta_bitmap.h). The numbered .txt file is Arduino C++ source: copy it into a matching Arduino sketch folder as an .ino file and place the header beside it.

## Hardware / board settings

MaTouch Lite ESP32-S3, 320 × 240 touchscreen, 8 MB OPI PSRAM, 16 MB flash (verify hardware and installed partition configuration). Owner-reported working Arduino IDE settings: ESP32S3 Dev Module; Flash Size 16MB (128Mb); Partition Scheme 16M Flash (3MB APP/9.9MB FATFS); PSRAM OPI PSRAM. Preserve the known-working board/core/PSRAM and FFat partition setup. Rev150 source identifies Arduino-ESP32 core 3.3.11 and EspUsbHost 2.9.0 for the USB implementation. Exact installed board menu settings and library versions are not independently verified. Do not erase existing flash/FFat unless intentionally wiping data.

Source pin mapping: CLUE UART TX to MaTouch GPIO4 RX, common ground, 230400 baud; Geiger pulse input GPIO6; audio output GPIO5. Display CS15/DC21/RST1/SCK14/MOSI13/backlight48; touch SDA10/SCL9. Use the matching MaTouch hardware, not generic simulator wiring.

## Libraries

Install Adafruit GFX Library (including FreeSansBold9pt7b), Adafruit ST7735 and ST7789 Library, U8g2_for_Adafruit_GFX, EspUsbHost and AnimatedGIF, plus dependencies prompted by the IDE. The remaining interfaces are from the ESP32 board package.

Select the correct board and compile before flashing a new build. This release is a source snapshot; no independently verified binary is distributed. The working owner's instrument need not be reflashed.

## Optional features

The neutral header is an original placeholder for the HOME bitmap. Install optional user-owned media as described in [MEDIA.md](../../MEDIA.md). Configure the Home Assistant server and webhook through File Transfer; defaults are blank. See [SECURITY.md](../../SECURITY.md) for trusted-LAN restrictions. OTA and USB storage require suitable hardware and partition configuration.

## Latest interface

Settings page 3/3 stores operator name/rank. The home screen shows abbreviated rank and surname. Thermal image taps cycle 1x/2x/4x. CAL > FLAT FIELD is optional; eliminate physical obstruction first. Existing temperature and emissivity calibrations are independent. Keep the file server stopped when not in use. Use physical ARM OTA or GPS/UV OTA controls and the firmware web page; use the correct board's application binary, not a merged image. Preserve a physical USB recovery path. For GPS setup see the [XIAO guide](../xiao_esp32c6/README.md).
