# Security and privacy

This is a curated **experimental firmware source** repository, not a hardened network service. Do not use its features on untrusted networks or expose the device to the public Internet.

## Verified repository scope (October 30, 2026)

The initial curated commit contains only the two selected firmware sources, neutral bitmap placeholder, GPL license and documentation. The legacy Pynt files, bundled media/fonts, mission or scan archives and earlier development history were not imported. The public candidate's MaTouch firmware has empty Home Assistant server and webhook defaults; no actual LAN address, token or password was found by the documented static pattern checks. **This is not a guarantee that all secrets or vulnerabilities have been detected.**

Actual Wi-Fi passwords, receiver addresses and webhook IDs are configured on the device and may be saved in NVS/Preferences. Do not upload device flash backups or settings exports.

## Known security limitation: File Transfer

**Action required before treating network access as secure.** The MaTouch Rev087 FILE TRANSFER server is an operator-activated HTTP service on port 80. Its `GET /` route serves the file-transfer page without authenticating the requesting client. That page embeds the temporary session token subsequently checked by the upload, delete and Home Assistant settings routes. Therefore **the token does not prevent another device on the same network from accessing these operations while the service is active**. The traffic, including submitted webhook IDs, is also unencrypted HTTP.

Other mitigating safeguards in the current source include local operator activation, a temporary session, file-type/name restrictions and file-size limits. None makes the service safe on a shared or untrusted Wi-Fi network. Use only a trusted, isolated LAN, stop FILE TRANSFER when finished and never port-forward or publicly expose it. A genuine authentication/access-control design is needed before calling this service secure.

Home Assistant uplink also uses HTTP to a private LAN server. Its secret webhook ID must not be committed or pasted into public issue reports. Do not assume that private address space provides encryption.

## Reporting / distribution

- Never commit passwords, private webhook URLs, `secrets.py`, `settings.toml`, `.env`, firmware flash dumps, private GPS locations or recorded missions.
- Keep real device recordings, captures and media outside the release repository.
- Review any newly added code, files and commits before publishing.
- The release is not validated for radiation protection, medical decisions or other safety-critical uses.
- For known restrictions and remaining release gates, see [AUDIT_REPORT.md](AUDIT_REPORT.md) and [RELEASE_STATUS.md](RELEASE_STATUS.md).
