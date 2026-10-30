# MaTouch PSP build guide

**Current development source:** [TR460_MaTouch_Settings_087.txt](TR460_MaTouch_Settings_087.txt). It preserves the Rev084 PWM playback path; the audio still distorts, and the experiment in Rev085 caused a software panic. This is a **development snapshot, not a verified release build**.

## Hardware and connections

- **MaTouch Lite ESP32-S3** with 320 × 240 SPI touchscreen (display driver in source: `Adafruit_ST7789`).
- **CLUE ASP**, UART at **230400 baud**, MaTouch RX **GPIO4**.
- **Geiger counter:** MaTouch GPIO6 pulse input.
- **Audio output:** existing soldered **GPIO5** to amplifier; no GPIO changes are expected.
- Other measurements arrive from the CLUE through I²C/BLE-connected sensors.

The Arduino source defines TFT CS=15, DC=21, RST=1, SCK=14, MOSI=13 and backlight=48, with touch on SDA10/SCL9. These pins are **specific to the installed MaTouch**, not generic ESP32-S3 simulator wiring.

## Requirements

1. Arduino IDE and an ESP32-S3 board core with the specific **8 MB OPI PSRAM configuration** already confirmed working on the device. The precise IDE core version and menu settings were not recorded in GitHub. **Do not upgrade a known-working core until validated.**
2. **Adafruit GFX Library** with `Adafruit_GFX.h` and `Fonts/FreeSansBold9pt7b.h`.
3. **Adafruit ST7735 and ST7789 Library**, providing `Adafruit_ST7789.h`.
4. **U8g2_for_Adafruit_GFX** and required U8g2 components.
5. Other includes (`SPI`, `Wire`, `WiFi`, `HTTPClient`, `Preferences`, `FFat`, `WebServer`, `ESPmDNS`, FreeRTOS, etc.) normally come with the installed Arduino ESP32 board package.

**CLUE companion:** The included [CLUE Rev067](../clue/TR460_CLUE_ASP_067.ino) is built separately for the Adafruit CLUE with the relevant Adafruit nRF52 core and libraries described in its [guide](../clue/README.md). It is not part of the MaTouch ESP32 sketch.

## Flashing and compiling

1. Copy the selected numbered `TR460_MaTouch_Settings_0NN.txt` snapshot into an Arduino sketch folder as `MaTouch_ASP.ino` (the `.txt` files contain Arduino C++ source).
2. Copy the supplied **[`delta_bitmap.h`](delta_bitmap.h)** into the same Arduino sketch folder. This contains an original, openly licensed **neutral reticle placeholder**, not a Starfleet delta. It defines `deltaBitmap` and `DELTA_W` / `DELTA_H` for `drawRGBBitmap()`. Replace the placeholder in your personal build with your own appropriately licensed artwork, if desired.
3. Select the working MaTouch ESP32-S3 board and OPI PSRAM settings; compile and verify before flashing.
4. Keep the existing flash filesystem/FFat partition and **do not choose an erase-all-flash setting** unless you intend to remove recorded scans, missions and media.
5. Load user media over ARCHIVE → FILE TRANSFER on a manually connected trusted Wi-Fi network; the receiver/uplink requires separately configured Home Assistant support.

## File Transfer access in the security-patched public candidate

**This is a proposed Rev087 pairing variant, not a hardware-validated release.** It keeps the existing UART, scanner and FFat logic; only the LAN File Transfer access workflow was changed.

1. On the MaTouch open FILE TRANSFER, then tap START SERVER. A 16-character hexadecimal access code appears on the tricorder screen.
2. From a browser on the **trusted home LAN**, open the displayed IP address or `http://tricorder.local/`. Enter the code when prompted. Only then can the browser access the file manager, uploads/deletion and Home Assistant receiver settings.
3. The pairing session ends when the operator stops the server, navigates away, loses Wi-Fi, or the server reaches its five-minute idle timeout. Starting again generates a new code.
4. This service still uses **plain HTTP**, not HTTPS. Do not expose it on guest or untrusted networks, and never port-forward it.

Before using this change on a real unit, compile and run the [pairing and regression tests](../../PAIRING_TEST_PLAN.md) and preserve a rollback firmware/FFat backup.

## Firmware compatibility and caveats

- **CLUE Rev067:** the most recently reported rollback baseline after freezes. It sends the core science/RTC packets at 230400 baud.
- **CLUE Rev071:** adds optional `ASD1` diagnostics but watchdog behavior is not verified stable with the MAX17048/PowerBoost setup.
- MaTouch Rev082 and above can display the extra `ASD1` fields; with CLUE Rev067 these may show missing/stale, and this pairing has not been fully regression-tested.
- **MaTouch Rev085** experimental PDM audio was observed crashing on touch. Do not recommend Rev085 for use. Rev087 uses the earlier PWM engine.
- The live MAX17048 battery reading and Home Assistant uploads need actual attached hardware and private setup; these features cannot be fully assessed in a TFT simulator.

## Publishing and security notes

Read [RELEASE_STATUS.md](../../RELEASE_STATUS.md), [AUDIT_REPORT.md](../../AUDIT_REPORT.md) and [SECURITY.md](../../SECURITY.md) before publishing or connecting the device to a network. The LAN File Transfer page is currently accessible to other devices on the same LAN while enabled, despite its embedded session token; use only trusted, isolated networks. This instrument is not approved for radiation safety or other safety-critical work.
