# Version 1.0 — initial experimental source release

Staged December 8, 2026. Current firmware: MaTouch Rev150, CLUE Rev085, GPS/UV Rev005, handheld gas Rev001. The public MaTouch has two personal HA address defaults blanked and uses the neutral artwork. No new security redesign or functional feature changes were introduced during curation.

## Current features and owner-reported tests

- Operator name/rank entry, corrected keyboard, persistence, mission and Captain's Log metadata, abbreviated home identity.
- Thermal zoom (1x/2x/4x), horizontal mirror, flat-field calibration, thicker orientation graphics. The owner's enclosure vignette was corrected mechanically; flat-field is optional and does not modify archived raw thermal pixels.
- Owner reports successful thermal temperature and orientation calibration, latest UI tests, CLUE battery endurance, Captain's Log without USB, unified OTA and complete mission upload to Home Assistant.
- Rev085 supplies watchdog diagnostics, UTC RTC status and invalid-RTC GPS recovery support. Rev005 supports GPS/UV telemetry, OTA and a BLE UTC beacon.

## Remaining validation

Battery state-of-charge accuracy, invalid-RTC recovery, extended field mission, remaining sensor-specific calibrations. The curated source has not been independently compiled/flashed, and no independently verified binary is supplied. GPS/UV live telemetry can be interrupted when MaTouch joins Wi-Fi on another channel. Read SECURITY.md before network use. Do not rely on this instrument for safety-critical decisions.

## Future work

Double-sided NFC data discs, optional replacement sensor processor, further documentation and calibration. No proprietary media is supplied. See MEDIA.md.
