# MaTouch File Transfer pairing — hardware validation checklist

**Status: NOT COMPILED OR HARDWARE-TESTED.** This is a proposed public Rev087 variant and must not replace a known-working private device build without testing and backup.

## Preparation

1. Record the installed ESP32 board-core version, board selection, 8 MB OPI PSRAM mode, partition/FFat settings and library versions. Preserve existing flash filesystem and back up scans/media.
2. Compile the [patched MaTouch Rev087 candidate](firmware/matouch/TR460_MaTouch_Settings_087.txt) with [delta_bitmap.h](firmware/matouch/delta_bitmap.h) using the [build guide](firmware/matouch/BUILD.md). Compile CLUE Rev067 separately. **Do not erase all flash.**
3. Use a test unit or preserve a rollback sketch. Ensure the network is trusted and isolated from guests.

## Required File Transfer tests

- [ ] With File Transfer **OFF**, device port 80 is not serving the manager.
- [ ] Press **START SERVER**: MaTouch screen shows the usual LAN address and a **16-character access code**. Code is not printed in the browser HTML or device serial logs.
- [ ] In a fresh private/incognito browser open `http://tricorder.local/` or the displayed device IP. **Only the access-code form** is visible; no filenames, receiver address, token or delete controls.
- [ ] Wrong code returns an error; five failures trigger a **30-second** block without extending the server's idle lifetime.
- [ ] Enter the code shown on the MaTouch; redirected file manager loads in the browser. Verify refresh, WAV and BMP uploads, file lists and deliberate deletion (test files only).
- [ ] Try `POST /upload`, `/delete`, `/ha-settings` and `/ha-test` from another unpaired browser/device: each should return **403**, with no file changes, flash writes or receiver modifications.
- [ ] From the paired browser, verify saving a private HA address/webhook ID and testing an otherwise known-good uplink.
- [ ] Stop the server, then start it again. The new code should differ; the old browser cookie must **not** authorize any operation. Verify code is invalidated on BACK/HOME, Wi-Fi loss and five-minute idle shutdown.
- [ ] Repeated start/stop, medium-sized uploads, denied upload requests and disconnects do not leak resources or hang; the UI and CLUE telemetry stay responsive.
- [ ] Inspect a browser network trace: tokens should **never** appear in HTML source, JavaScript or URL query strings. The cookie is sent by the browser and remains HTTP **plaintext on the wire**.

## Science regression

- [ ] CLUE Rev067 UART telemetry and 230400-baud connection unaffected.
- [ ] Geiger, thermal/distance, atmosphere, magnetic/orientation, UV/color, audio and archive scan/save work as before.
- [ ] Home Assistant uplink from a configured trusted LAN still works.
- [ ] No FFat data loss, boot regression, PSRAM issue or unexpected Wi-Fi auto-connection.

Record exact tested firmware/core/library versions and hardware observations in [RELEASE_STATUS.md](RELEASE_STATUS.md) after testing. Only then consider merging this branch into `main`.

**Residual risk:** HTTP is unencrypted and the session cookie can be intercepted by an adversary monitoring the LAN. Pairing is an access-control improvement, not TLS or a guarantee of strong network security.
