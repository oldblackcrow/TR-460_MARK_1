# TR-460 Version 1.0 — initial experimental source release

Staged December 2, 2026. Repository visibility is controlled by the owner.

## Firmware
- MaTouch Rev140 (includes Rev139 GPS retrieval outside active missions and the 100% display cap).
- CLUE Rev081; GPS/UV Rev003; handheld gas Rev001, unchanged from the previous curated snapshot.
- Public MaTouch source has only the two personal Home Assistant URL defaults blanked relative to development Rev140. Neutral HOME bitmap retained.

## Known issues
- Battery state-of-charge fluctuations and intermittent ASP link loss remain under investigation. The display cap is not a fuel gauge calibration.
- ESP-NOW GPS and Wi-Fi coexistence is limited by existing radio behavior.
- Network functions are intended for trusted isolated LANs. See SECURITY.md for token exposure, unsigned OTA, unencrypted traffic and telemetry limitations.
- Optional copyrighted media is not distributed; see MEDIA.md.
- No independently compiled binary, certified measurement performance or comprehensive security assurance is provided.

## Future work (not included)
GPS-based CLUE RTC recovery; headless GPS/UV; double-sided NFC isolinear data discs (eight discs, sixteen potential independent surfaces, subject to prototype verification); NFC observation stations and Home Assistant integration; custom sensor processor.
