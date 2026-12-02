# Security and privacy

The current source release deliberately preserves existing firmware behavior. It is intended for experimentation on trusted, isolated local networks, not public Internet exposure.

- **File Transfer and OTA:** The MaTouch HTTP server is manually started on the device. The landing page provides its temporary request token without client authentication, so another reachable LAN client can obtain that token and use file and settings operations. OTA additionally requires physical arming and the existing one-shot and idle-state checks. This is not secure client authentication or signed-firmware verification. Stop the server after use; never port-forward it.
- **Home Assistant:** Both personal compiled-in server defaults are blank in the public source. Configure a private LAN server and webhook ID through File Transfer. HTTP traffic is unencrypted. Never publish real receiver URLs, IDs, saved credentials, backups or settings exports.
- **Wireless telemetry:** GPS/UV uses unencrypted ESP-NOW broadcasts. BLE gas telemetry does not implement application-level sender authentication. Nearby devices may observe or inject readings.
- **Stored data:** Do not assume device flash/NVS encryption. Keep GPS locations, missions, scans, audio and images private.
- **Dependencies:** Existing core/library versions are not independently security-certified. Do not assume an upstream component is free of vulnerabilities. Review updates separately; changing the working core is outside this release.

This is a source-level review, not a penetration test. No new security mechanism or operational firmware redesign is included.
