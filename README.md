# TR-460 Science Tricorder — Type 1

**Version 1.0 — experimental source release (staged December 8, 2026).**

An independent, fan-inspired handheld scientific instrument. This curated source repository contains the instrument firmware, without the private development history, device data or proprietary media.

## Firmware

| Subsystem | Current release source |
|---|---|
| Primary science processor (MaTouch Lite ESP32-S3) | [Rev150](firmware/matouch/TR460_MaTouch_Settings_150.txt) |
| Auxiliary sensor package (Adafruit CLUE) | [Rev085](firmware/clue/TR460_CLUE_ASP_085.ino) |
| GPS/OLED/UV (XIAO ESP32-C6) | [Rev005](firmware/xiao_esp32c6/TR460_GPS_ESPNOW_Live_005/TR460_GPS_ESPNOW_Live_005.ino) and [partition table](firmware/xiao_esp32c6/TR460_GPS_ESPNOW_Live_005/partitions.csv) |
| Handheld SGP30 gas scanner (XIAO ESP32-C6) | [Rev001](firmware/handheld/TR460_Handheld_Gas_C6_001/TR460_Handheld_Gas_C6_001.ino) |

Functions: radiation counting, environmental measurements, orientation, magnetic and optical sensing, UV, thermal imaging and distance, acoustic scans, GPS mission logging, Captain's Logs, internal FFat and USB archives, file transfer, firmware OTA, and optional Home Assistant uplink. The latest MaTouch includes persistent operator identity, thermal flat-field correction, 1x/2x/4x mirrored thermal view, and revised compass graphics.

The MaTouch public source differs from development Rev150 only by blanking two personal Home Assistant URL defaults. The public neutral bitmap is retained; original proprietary media is not distributed. CLUE and GPS sources and the GPS partition table match the development blobs; handheld Rev001 is the existing curated copy. Older source files and the historical experimental pairing branch are not supported release builds.

## Build and setup

- [MaTouch build guide](firmware/matouch/BUILD.md)
- [CLUE build guide](firmware/clue/README.md)
- [XIAO GPS/UV and handheld gas setup](firmware/xiao_esp32c6/README.md)
- [Hardware and wiring overview](HARDWARE.md)
- [Dependencies](DEPENDENCIES.md), [optional media](MEDIA.md), [network safety](SECURITY.md)
- [Release notes and test status](RELEASE_NOTES.md), [audit scope](AUDIT_REPORT.md)

Home Assistant is optional; use your own receiver and private LAN configuration. The separate companion project is not bundled or independently cleared for public release. Do not publish device credentials, private logs or settings.

The owner reports successful operation of the development instrument, including the latest UI features and mission upload. The curated package has not been independently compiled or flashed. GPS-assisted CLUE RTC recovery, remaining sensor calibrations, battery accuracy and extended field testing are pending. Do not use this experimental device for medical, radiation-protection or other safety-critical decisions.

## License

Original project software and the neutral graphic are GPL-3.0-only; see [LICENSE](LICENSE). Third-party libraries remain under their respective licenses. No proprietary Star Trek images, sounds, animations or fonts are supplied. This independent project is not affiliated with or endorsed by Star Trek rights holders.

The private development repository remains private. Publish only this curated repository after reviewing the audit and security notes.
