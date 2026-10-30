# Public release candidate status

**STATUS (2026-10-30): PRIVATE. Pairing security patch proposed but NOT TESTED. Do not change visibility yet.**

The clean source package was exported from the private `oldblackcrow/TR-460` development branch `matouch-geiger-014` without its old Git history. It contains **MaTouch Rev087** and **CLUE Rev067** (not fully regression-tested together), the GPL-3.0-only license, neutral bitmap and documentation. Legacy Pynt files, media, fonts, logs and other snapshots were excluded.

## Completed

- [x] Fresh unrelated Git history; the private source repository remains unchanged.
- [x] Both hard-coded Home Assistant LAN defaults in the exported MaTouch source are empty; no actual webhook ID is bundled.
- [x] Static source and common-secrets-pattern review of the curated files performed; no obvious embedded credential was found.
- [x] Corrected CLUE firmware/hardware notes and broken build-document references.
- [x] Documented known LAN File Transfer access-control limitation and release risks in [AUDIT_REPORT.md](AUDIT_REPORT.md) and [SECURITY.md](SECURITY.md).

## Outstanding

- [ ] **Compile and hardware-test the on-device access-code pairing patch** on this branch using [PAIRING_TEST_PLAN.md](PAIRING_TEST_PLAN.md). The original authentication issue is mitigated in source but **not yet validated**. Keep the network trusted: HTTP still lacks encryption.
- [ ] Capture and publish tested Arduino ESP32-S3 core, 8 MB OPI PSRAM, nRF52/CLUE core, library versions and board-menu settings.
- [ ] Compile both sketches and test MaTouch Rev087 + CLUE Rev067 on actual hardware. Preserve FFat archives and avoid untested firmware upgrades on the working instrument.
- [ ] Verify third-party code provenance, licenses, notices and attributions.
- [ ] Repeat final independent security/secret checks after changes.
- [ ] Owner explicitly approves public visibility for **this new repo only**.

**Do not make the original private `oldblackcrow/TR-460` public.**
