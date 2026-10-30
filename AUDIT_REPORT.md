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

## Security finding S-01 — File Transfer authorization

**Status: candidate fix written on `security/file-transfer-pairing`; NOT COMPILED OR TESTED.**

Original Rev087 served an unauthenticated landing page exposing `mediaTransferToken` and accepting the same credential through URL parameters for uploads, deletion and Home Assistant settings.

This proposed patched variant:
- Generates a randomized 64-bit access code when the operator starts File Transfer and shows it **only on the physical MaTouch screen**.
- Serves a code-entry form to unauthenticated browsers. The media page and every change operation require a successful pairing session.
- Uses a `HttpOnly; SameSite=Strict` session cookie instead of embedding the token in HTML, JS or URLs. Limits repeated bad login attempts. Shutting down the server revokes the old code.
- Keeps the existing operator-activated server, five-minute idle shutdown, validated filenames and upload limits.

**Residual risk remains:** The server runs **plaintext HTTP on port 80**, so a LAN adversary able to intercept traffic may observe the cookie or supplied webhook ID. This is not a substitute for TLS or safe operation on untrusted LANs. See [SECURITY.md](SECURITY.md).

The exact ESP32 WebServer `collectHeaders`, `header` and `sendHeader` method names are present in the upstream ESP32 Arduino WebServer header, but **the firmware has not been built with this project's pinned core and has not been hardware-tested**. Pairing, denial cases and the rest of the instrument need on-device validation using [PAIRING_TEST_PLAN.md](PAIRING_TEST_PLAN.md) before merge.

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

1. **Compile and bench-test the proposed S-01 pairing change**, following [PAIRING_TEST_PLAN.md](PAIRING_TEST_PLAN.md); maintain trusted-LAN-only operation because HTTP remains unencrypted.
2. Compile both sketches using proven board-core/PSRAM configurations, record all exact versions, and verify hardware behavior without erasing FFat or modifying a functioning unit unintentionally.
3. Confirm code provenance, dependency licensing and any required notices/attribution.
4. Run an independent secrets/dependency scan and final review of the new repository **after all changes**.
5. Only the owner should change GitHub visibility after explicitly accepting any remaining risks. Never publish the original `oldblackcrow/TR-460` development history.
