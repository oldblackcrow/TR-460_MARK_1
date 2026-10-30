# Security and privacy

**Experimental source only. Pairing patch is proposed and not compiled or hardware-tested.**

This is a curated repository with fresh history. The legacy Pynt files, proprietary media/fonts, recordings, logs and old development history are not imported. The public MaTouch source has no hard-coded private Home Assistant address or webhook ID. A pattern scan did not identify an obvious credential; it was not a full security audit.

## LAN File Transfer pairing — proposed mitigation

The earlier Rev087 FILE TRANSFER page revealed the authorization token to any LAN browser that loaded it. **This branch changes that behavior:**

1. Only the tricorder's physical **FILE TRANSFER** screen displays a freshly randomized 16-hex-character access code after **START SERVER**.
2. Browsers opening `http://tricorder.local/` (or the displayed device IP) receive only a login form. They must enter the code displayed on the tricorder to open the file manager.
3. After a successful POST to `/login`, the browser receives a short-lived `HttpOnly; SameSite=Strict` session cookie. The media page and all upload, delete, Home Assistant settings and receiver-test operations require this cookie.
4. The code is no longer embedded in page HTML, JavaScript or URL query strings. Five failed attempts temporarily block login for 30 seconds.
5. Stopping the server or leaving the screen revokes the current code; a new START SERVER generates a new one. The existing five-minute idle shutdown remains.

**This still uses unencrypted HTTP.** A network observer able to capture HTTP requests or cookies may impersonate a paired browser or read submitted Home Assistant webhook settings. The interface is **not secure against active attackers on an untrusted LAN**; keep it on an isolated/trusted home network. Never forward port 80 to the Internet. Physical code entry prevents trivial unauthenticated LAN access; it does **not** provide TLS.

## Private configuration and safe distribution

- Save Wi-Fi passwords and Home Assistant receiver/webhook settings on the device, not in the repository. Do not commit real passwords, API tokens, `secrets.py`, `settings.toml`, `.env`, flash backups, GPS tracks, private mission records or media.
- Uplink to a private Home Assistant server is also HTTP; private IP addressing does not encrypt the transmitted data.
- Never treat radiation or other science readings as certified safety measurements.
- See [AUDIT_REPORT.md](AUDIT_REPORT.md), [RELEASE_STATUS.md](RELEASE_STATUS.md) and [PAIRING_TEST_PLAN.md](PAIRING_TEST_PLAN.md) before merging or publishing.

**Do not make this repository public or merge the security branch until the firmware is compiled and tested on the intended boards.**
