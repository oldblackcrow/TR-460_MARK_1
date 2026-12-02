# Public source preparation — current firmware snapshot

This scoped review supersedes the October Rev087/Rev067 staging report; that report remains in the repository's earlier history.

The selected source revisions are MaTouch Rev137, CLUE Rev081, GPS/UV Rev003 and handheld Rev001. MaTouch has exactly two personal Home Assistant URL defaults replaced with empty strings; its other code is unchanged. The remaining three firmware files are copied verbatim from their selected development commits. The existing neutral GPL bitmap is retained. No Rev138 changes are included.

Static review of the four sketches found no obvious embedded Wi-Fi passwords or live webhook IDs. Common secret/private-address patterns were checked again after sanitization. No raw media, personal logs, legacy Pynt files or compiled binaries are included in the current release tree. A scoped review does not guarantee the absence of all secrets or establish licensing provenance of every line of code.

Known limits: HTTP File Transfer landing-page token exposure, unencrypted HTTP uplink, physically armed but unsigned OTA, unauthenticated wireless sensor telemetry. These are documented in SECURITY.md rather than redesigned.

External libraries must be installed separately. Earlier review identified CircularBuffer as LGPL v3 and STM32duino VL53L4CX as BSD 3-Clause; verify installed versions and applicable license obligations. Original software is GPL-3.0-only. Proprietary Star Trek media and fonts are excluded.

The public staging repository has independent Git history, not the private development history. The old staged snapshots remain in its earlier commits. Review that history and all repository refs before changing visibility. No independent build, flash, penetration test or exhaustive licensing audit was performed.
