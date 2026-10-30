# TR-460 CLUE Auxiliary Sensor Package (ASP)

**Included firmware:** [TR460_CLUE_ASP_067.ino](TR460_CLUE_ASP_067.ino) — development rollback baseline, **not fully regression-tested** with the included MaTouch Rev087.

The Adafruit CLUE (nRF52840) is the TR-460 sensor processor. It collects sensor data and sends telemetry to the MaTouch science processor via **230400-baud UART**. The two boards should be built and validated as a pair.

## What Rev067 actually includes

- **Local displays:** MOIRÉ magnetic-field visualization, LAMBDA optical/color view and THERMAL QUIET (black screen while data collection and telemetry continue). The LEFT/RIGHT buttons cycle through these **three** modes.
- **Sensors / telemetry:** motion and magnetic sensing, MLX90640 32×24 thermal data, **VL53L4CX** ranging, APDS9960 color/proximity, LTR390 UV, atmosphere/temperature/humidity, PCF8523 RTC, optional MAX17048 battery gauge, and BLE-received eCO₂/TVOC from an external sensor unit, as supported by connected hardware.
- **Audio:** PDM microphone amplitude telemetry and a *sampled PCM waveform preview* (24 signed samples at about 25 updates/second). This is **not** a continuous full-rate audio recording stream.
- **Science behavior:** the moiré display responds to magnetic-field magnitude changes; sensor reads and visual updates use caching/rate limits, and the thermal/range acquisition runs while the display is quiet.

## Build requirements

Arduino IDE with the Adafruit nRF52/CLUE board support appropriate for the hardware. The sketch includes `bluefruit.h`, `Adafruit_Arcada.h`, `CircularBuffer.hpp`, `Adafruit_GFX.h`, `PDM.h`, Adafruit BMP280/SHT31/APDS9960/LIS3MDL/LSM6DS33/MLX90640/AHTX0/LTR390/MAX1704X, `RTClib.h`, and `vl53l4cx_class.h` from the VL53L4CX driver. Install required libraries from their official distributions with their respective licenses.

**Exact board-core and library versions are not yet captured or verified.** The firmware contains VL53L4CX calibration data tied to a specific driver structure; its `static_assert` intentionally stops compilation if that structure differs. Do not bypass the assertion or change driver versions casually. Compile first, then test sensors and telemetry on the actual hardware before flashing a working device.

## Revision limitations

- Rev067 does **not** include the newer Rev068–071 watchdog, fourth diagnostics screen or optional `ASD1` diagnostic packet. Those experimental revisions are deliberately absent from this clean candidate.
- MaTouch Rev082+ can show optional ASP diagnostics, but with this Rev067 firmware some diagnostic fields will remain unavailable.
- CLUE freezes were reported during MAX17048/PowerBoost troubleshooting. Their cause has not been established; Rev067 is a rollback baseline, not a proven cure.
- The original development repository holds earlier and experimental revisions. This public candidate deliberately does not reproduce that history.

For the companion board, see the [MaTouch build guide](../matouch/BUILD.md). For testing and release restrictions, see [RELEASE_STATUS.md](../../RELEASE_STATUS.md) and [AUDIT_REPORT.md](../../AUDIT_REPORT.md).
