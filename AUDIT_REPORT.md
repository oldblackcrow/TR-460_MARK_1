# TR-460 public-release audit — 2026-10-30

**Status: PRIVATE RELEASE CANDIDATE — NOT YET CLEARED FOR PUBLIC VISIBILITY OR LABELED STABLE.**

This is a source-level release-preparation review, not a penetration test, copyright opinion, compiled-build verification or real-device regression test. No operational firmware source was changed during this review.

## Scope / provenance

- Audited the **10 files** in the initial curated root commit (`c1cc562`) of `oldblackcrow/TR-460-PUBLIC` and the selected firmware contained there.
- The new repository has fresh Git history, starting with that curated root commit; it does **not** inherit the private development repository's older branches and commits.
- MaTouch: `firmware/matouch/TR460_MaTouch_Settings_087.txt` (ESP32-S3).
- CLUE: `firmware/clue/TR460_CLUE_ASP_067.ino` (nRF52840).
- The neutral `delta_bitmap.h`, LICENSE, README, security/build notes and release status were also checked.
- The old Pynt source tree, fonts, media, historical mission logs and other snapshots are excluded. This report makes **no claim** that the original private repository's history is safe to expose.

## Privacy and credential findings

- **No obvious committed secret identified by source/pattern review.** Checked for common GitHub and cloud tokens, private-key markers, long random-looking literals, LAN IP addresses, embedded URLs and coordinates, and inspected relevant Wi-Fi/webhook code. Results do not prove the absence of every possible secret.
- Both original Home Assistant LAN address defaults in MaTouch Rev087 were replaced with empty strings by the exporter. No actual webhook ID was included. Users configure these on the device.
- Firmware supports recording and storage on the actual device, which are **not** part of this repository. Do not upload device backups, captured media, logs or real geolocation data.

## Security finding S-01 — File Transfer session authorization

**Severity: High if the device shares a network with untrusted clients.**

- `mediaPageRequest()` serves `GET /` without validating the client; the returned page contains `mediaTransferToken`.
- `mediaAuthorized()` compares this token for `POST /upload`, `/delete`, `/ha-settings` and `/ha-test`. Because an unauthenticated LAN client can retrieve the token via the landing page, it is **not an effective access control against other LAN clients**.
- The interface runs over unencrypted HTTP port 80, so submitted Home Assistant webhook settings are not protected in transit.
- Mitigations include manual File Transfer activation, a short-lived session, file-path/extension restrictions and upload-size controls, but they do not address the authorization flaw.

**Recommendation:** Treat the File Transfer server as a trusted-LAN-only maintenance interface. Do not port-forward. Before claiming secure access, redesign authentication and verify it on-device; this changes operational behavior and therefore requires separate approval/testing. See [SECURITY.md](SECURITY.md).

## Build and dependency findings

- **Compilation unverified.** Arduino ESP32 core and ESP32-S3 OPI PSRAM settings used for the working MaTouch unit were not recorded, and CLUE nRF52 core/library versions have not been pinned.
- The MaTouch includes Adafruit GFX/ST7789, U8g2, and ESP32 core interfaces; CLUE includes Adafruit sensor libraries, Bluefruit/Arcada, CircularBuffer, PDM, and a VL53L4CX driver. The third-party dependencies are **not bundled** and must be obtained separately with their licenses.
- The CLUE sketch embeds a VL53L4CX calibration blob guarded by a compile-time structure-size assertion. Version changes could invalidate it. Do not bypass the assertion.
- The selected MaTouch Rev087 / CLUE Rev067 pairing is not fully regression-tested; optional `ASD1` diagnostics from experimental CLUE revisions are unavailable on Rev067.
- Rev087 uses the retained PWM audio path; sound quality remains imperfect. Electrical/power issues involving the CLUE/MAX17048/PowerBoost remain unresolved.

## Licensing findings

- The included LICENSE is GNU GPL version 3.0. The neutral bitmap placeholder is explicitly labeled `SPDX-License-Identifier: GPL-3.0-only`.
- No proprietary Swiss/other Pynt bitmap fonts, historical images, Starfleet delta art, WAV samples or compiled `.mpy` dependencies are included.
- **Sample upstream license checks:** [rlogiacco/CircularBuffer](https://github.com/rlogiacco/CircularBuffer/blob/master/LICENSE) publishes LGPL v3; [STM32duino/VL53L4CX](https://github.com/stm32duino/VL53L4CX/blob/main/LICENSE.md) publishes BSD 3-Clause. These licenses are generally compatible with GPL v3 distribution when their conditions are respected. The versions actually installed on the device have not been identified.
- **Still unverified:** provenance/licensing of every portion of the historical firmware source and compatibility/attribution of **all** externally installed dependencies. Absence of an explicit copyright notice is not proof of sole authorship or redistribution rights.
- Star Trek names and marks must not be presented as an officially affiliated product.

## Documentation corrections made in this review

- Updated `SECURITY.md` to describe only the clean repository and disclose S-01.
- Corrected the CLUE guide to cover the **actual bundled Rev067**, including the VL53L4CX sensor, three local screens and sampled PCM preview (rather than experimental Rev071 features).
- Fixed MaTouch build-guide links to documents actually present in this release; added a separate CLUE build pointer and trust-boundary warning.

## Remaining release gates

1. Decide whether to patch and bench-test S-01 or explicitly accept/document trusted-LAN-only experimental limitations. Do **not** call the server securely authenticated as it stands.
2. Compile both sketches using proven board-core/PSRAM configurations, record all exact versions, and verify hardware behavior without erasing FFat or modifying a functioning unit unintentionally.
3. Confirm code provenance, dependency licensing and any required notices/attribution.
4. Run an independent secrets/dependency scan and final review of the new repository **after all changes**.
5. Only the owner should change GitHub visibility after explicitly accepting any remaining risks. Never publish the original `oldblackcrow/TR-460` development history.
