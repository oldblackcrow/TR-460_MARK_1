# TR-460 Science Tricorder — Type 1

**Version 1.0 — initial experimental source release (staged December 2, 2026).**

Experimental open-source handheld scientific instrument inspired by Star Trek. This curated source release preserves the working TR-460 firmware and its instrument, archive, mission and media functions without distributing proprietary media, private settings or the development repository's history.

## Firmware

| Subsystem | Release source |
|---|---|
| Primary science processor (MaTouch Lite ESP32-S3) | [Rev140](firmware/matouch/TR460_MaTouch_Settings_140.txt) |
| Auxiliary sensor package (Adafruit CLUE) | [Rev081](firmware/clue/TR460_CLUE_ASP_081.ino) |
| GPS/OLED/UV (XIAO ESP32-C6) | [Rev003](firmware/xiao_esp32c6/TR460_GPS_ESPNOW_Live_003/TR460_GPS_ESPNOW_Live_003.ino) |
| Handheld SGP30 gas scanner (XIAO ESP32-C6) | [Rev001](firmware/handheld/TR460_Handheld_Gas_C6_001/TR460_Handheld_Gas_C6_001.ino) |

Features include radiation counting, environmental measurements, orientation, magnetic and optical sensing, UV, thermal imaging and distance measurement, acoustic scans, GPS mission logging, Captain's Logs, internal FFat and USB archives, File Transfer, OTA and optional Home Assistant Subspace Uplink.

The MaTouch public copy differs from Rev140 only in its two blanked personal Home Assistant address defaults. CLUE, GPS and handheld source snapshots are copied unchanged. Rev138 is not included. Rev139 enables GET GPS outside an active mission; Rev140 caps displayed battery charge at 100%. No new authentication, sensor or interface redesign is introduced.

## Installation

See the [MaTouch build guide](firmware/matouch/BUILD.md), [CLUE guide](firmware/clue/README.md), and [XIAO subsystem notes](firmware/xiao_esp32c6/README.md). See [media setup](MEDIA.md) for optional user-supplied files. The separate [Home Assistant companion](https://github.com/oldblackcrow/tricorder_data_analysis-Home-Assistant) requires its own configuration and release review.

The owner reports successful full-system operation on the installed instrument. The curated source package has not been independently compiled or flashed; the exact installed handheld sketch equivalence has not been independently verified.

## Known limitations and roadmap

Battery state-of-charge estimates may fluctuate; intermittent ASP link loss has been observed and its cause is not established. GPS and Wi-Fi coexistence is limited by the existing radio design. Future work includes GPS-derived RTC recovery, headless GPS/UV, double-sided NFC data discs and an optional replacement sensor processor. These are not part of version 1.0. See [release notes](RELEASE_NOTES.md) and [audit](AUDIT_REPORT.md).

## Security and licensing

Read [SECURITY.md](SECURITY.md) before enabling network features. The software is experimental, not a hardened network service or certified scientific/safety product. Do not use it for medical, radiation-protection or other safety-critical decisions.

Original project software and the neutral display graphic are distributed under GNU GPL v3 only; see [LICENSE](LICENSE). External libraries retain their own licenses. No proprietary Star Trek images, animations, sound files, fonts, recordings, logs or device credentials are bundled. The independent fan project is not affiliated with or endorsed by the owners of Star Trek.
