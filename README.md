# TR-460 Science Tricorder — Type 1

Experimental open-source science tricorder, built with an ESP32-S3 MaTouch Lite primary science processor (PSP) and an Adafruit CLUE auxiliary sensor package (ASP).

## Firmware

- **MaTouch**: [`firmware/matouch/TR460_MaTouch_Settings_087.txt`](firmware/matouch/TR460_MaTouch_Settings_087.txt) — development snapshot, PWM audio still imperfect. Copy to an Arduino `.ino` sketch and include `delta_bitmap.h`.
- **CLUE**: [`firmware/clue/TR460_CLUE_ASP_067.ino`](firmware/clue/TR460_CLUE_ASP_067.ino) — last reported rollback baseline, not fully regression-tested with MaTouch Rev087.
- [MaTouch build instructions](firmware/matouch/BUILD.md) · [CLUE notes](firmware/clue/README.md)

The original private development repository contains previous revisions and legacy Pynt files. Those are **not** included here: this is a curated release candidate, not the complete development history.

## Hardware & capabilities

ESP32-S3 MaTouch touchscreen, Adafruit CLUE, Geiger input, thermal/distance readings, atmospheric, orientation, magnetic, UV, color and audio scanning, internal FFat archives, and optional Home Assistant uplink.

## Status

**Private release candidate — not cleared for public release or described as stable.** Current Arduino ESP32 core settings, exact dependency versions, and full on-device validation have not been established. The MaTouch File Transfer server has a documented trusted-LAN-only authorization limitation: its landing page exposes the session token to other LAN clients while the service is enabled. See the [audit report](AUDIT_REPORT.md), [security guidance](SECURITY.md) and [release checklist](RELEASE_STATUS.md). Do not use the instrument for medical, radiation protection or other safety-critical decisions.

## License

Original firmware and included original placeholder graphics: GNU GPL v3 only; see `LICENSE`. Third-party dependencies are installed separately and retain their own licenses. No proprietary fonts, Star Trek graphics, sound samples, historical scans, GPS logs, or device credentials are distributed in this release.

Star Trek and related imagery/trademarks are the property of their respective rights holders. This independent fan project is not affiliated with or endorsed by their owners.
