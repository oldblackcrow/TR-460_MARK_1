# Optional media and artwork

The firmware retains its original media playback, archive, system sounds, startup splash, Sickbay and Edith Keeler features. This repository does not distribute the copyrighted assets themselves. Users may supply their own original or appropriately licensed assets; without the files, those media-dependent functions cannot display or play the original content.

- HOME graphic: the supplied neutral GPL delta_bitmap.h is a placeholder; keep its expected dimensions and symbol names if substituting your own compatible artwork.
- Startup: optional 320 × 240 BMP at /images/startup.bmp on internal FFat storage.
- System sounds: optional compatible WAV files under /sounds on internal FFat; see the source's SOUND constants and System Sounds settings for names and selection.
- USB archive: user-provided WAV and BMP files can be stored in the supported media folders. Follow the source's storage and file naming rules.
- Sickbay: optional USB root folder SICKBAY (case-insensitive search) with sickbay.gif and sickbay.wav.
- Edith Keeler: optional USB root folder Edith_Keeler with edith-keeler-hero.gif and edith-keeler-killed.gif.

Do not upload copyrighted clips, logos, proprietary fonts, recordings, scan results or device data to this repository. The independent fan project is not affiliated with Star Trek rights holders.
