# Security and privacy

TR-460 is experimental local-network electronics, not Internet-facing infrastructure.

- The current MaTouch intentionally leaves Wi-Fi disconnected on normal cold boot; connecting to Wi-Fi is a manual operator action.
- The `tricorder.local` transfer server must be started on purpose and is limited in duration. **Do not port-forward it or expose it to the public Internet.**
- Configure Wi-Fi credentials and the Home Assistant webhook/receiver on your device. Treat webhook IDs and network passwords as secrets.
- Never commit live `secrets.py`, `settings.toml`, passwords, API tokens, Home Assistant URLs containing webhook keys, device captures, or scan/mission logs that identify a private location.
- The repository currently carries *placeholder* Pynt Wi-Fi settings and historical sample logs. Existing tracked copies are not removed by adding a `.gitignore`.
- The MaTouch code contains an environment-specific default **private LAN Home Assistant address**. Review local defaults before distributing builds or screenshots.
- Check **all branches and Git history** before changing visibility. If any actual credential was committed, revoke/rotate it before history cleanup.

For reproducible reports, do not paste credentials, precise home GPS coordinates, or private upload URLs into public issues. This project makes no security guarantees.
