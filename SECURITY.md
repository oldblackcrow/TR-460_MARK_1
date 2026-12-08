# Security and privacy

Experimental firmware for trusted, isolated local networks. Never expose its services to the public Internet.

- **File transfer and MaTouch OTA:** Manually start the local HTTP server and physically arm OTA as required. The web interface supplies temporary request tokens; these are not secure client authentication. Local clients may obtain tokens and access operations. Firmware is not cryptographically signed by this workflow. Stop the server after use, and do not port-forward.
- **GPS/UV OTA:** Existing Rev150/005 device-to-device maintenance uses a per-device key provisioned via physical USB (GPAIR/PAIR) and authenticated maintenance traffic. Never publish a PAIR line or stored key. Physical arming and browser tokens are not client authentication or secure boot. Use trusted networks and keep USB recovery access. Do not assume rollback works.
- **Home Assistant:** The two personal compiled-in server defaults are blank. Set your own server and webhook via File Transfer. HTTP is unencrypted. Never publish real webhook IDs, backups or device settings.
- **Wireless telemetry:** Ordinary GPS/UV ESP-NOW broadcasts and BLE gas data are not application-authenticated. GPS UTC recovery beacon is not cryptographically authenticated; it is used only when ASP RTC is invalid. Nearby devices could observe/inject readings.
- **Stored data:** Treat mission coordinates, operator names, audio, images, scans and flash/NVS contents as private. Do not assume encryption at rest.
- **Dependencies:** Exact installed versions and security properties have not been independently certified.

Source-level review only, not a penetration test, secure-boot deployment or exhaustive secret audit. No new authentication mechanisms were added for this release.
