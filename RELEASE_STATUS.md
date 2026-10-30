# Public release candidate status

- Curated from private `oldblackcrow/TR-460`, branch `matouch-geiger-014`.
- Selected MaTouch Rev087 and CLUE Rev067. This pair is **not fully regression-tested**.
- Excludes the entire legacy Pynt tree, bundled fonts/media, scan/mission logs, old Git history, and other development snapshots by explicit allowlist.
- Sanitizes the default private Home Assistant LAN server address in MaTouch source, without altering upload logic. Set the address using the normal device configuration.
- Excludes third-party dependencies; install their officially distributed versions following the build instructions.
- **Before marking stable:** compile with known-good ESP32 OPI PSRAM configuration; verify on actual hardware; check dependencies and licensing; scan the package for secrets; update docs with tested versions.
- The export tool creates a *new* local Git repository with a fresh initial commit. Publishing to a new, empty GitHub repository is a separate action. **Never change the original development repository to public.**
