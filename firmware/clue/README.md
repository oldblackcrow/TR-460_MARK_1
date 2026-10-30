# TR-460 CLUE Auxiliary Sensor Package (ASP)

The **Auxiliary Sensor Package (ASP)** is the sensor-processing half of the TR-460 Science Tricorder. It is built around the **Adafruit CLUE** and acts as the primary acquisition system for most of the tricorder’s environmental, magnetic, optical, thermal, range, and acoustic sensors.

The ASP continuously gathers sensor data, maintains local measurement caches, drives its own scientific displays, and sends telemetry to the **MaTouch Primary Science Processor (PSP)** at **230400 baud** over its UART connection. The earlier PyPortal Pynt hardware is a legacy platform.

## Firmware selection (October 2026)

**Last reported rollback baseline:** [TR460_CLUE_ASP_067.ino](TR460_CLUE_ASP_067.ino). The user returned to this revision during freeze troubleshooting. It supplies the ordinary science, RTC and MAX17048 telemetry.

**Latest experimental diagnostics:** [TR460_CLUE_ASP_071.ino](TR460_CLUE_ASP_071.ino). Rev068–071 add watchdog and optional diagnostics. CLUE freezing with a MAX17048/PowerBoost connection and ineffective watchdog recovery was reported; the exact software-versus-electrical cause has **not** been established.

This file preserves historical notes below, but do **not** interpret Rev071 as a validated release or expect MaTouch's optional ASD1 diagnostics to work with Rev067. See [release checklist](../../PUBLIC_RELEASE_CHECKLIST.md).

**Rev071:** Adds the small, read-only `ASD1` UART telemetry record once
per second for the MaTouch Rev082 ASP diagnostics view. Watchdog handling,
startup recovery screen, UART baud rate, and existing science packets are
unchanged. CLUE 070 remains available for rollback.

**Rev070:** After a watchdog reset, the CLUE automatically opens its ASP DIAGNOSTICS screen and shows the recovery counter and last suspected stalled operation. Normal power-on continues to MOIRÉ. LEFT/RIGHT navigation remains available. No MaTouch firmware change; the CLUE fault counters are local and are not yet sent as UART telemetry.

**Rev069:**

Rev069 is a compile-only correction for Arduino's generated prototypes: `aspStage()` now accepts `uint8_t` instead of the locally declared `AspWorkStage` enum type. The enum values, diagnostic logic, and watchdog behavior are unchanged; Rev068 is retained in GitHub.
The previous [Revision 067](TR460_CLUE_ASP_067.ino) remains available for rollback.

Rev068 adds a fourth `ASP DIAGNOSTICS` screen plus an nRF52840
**15-second hardware watchdog**. It detects main-loop stalls, reboots the CLUE,
and (when the reset cause and retained RAM are available) shows the number
of watchdog recoveries and the last active sensor stage. Diagnostic counters
include I²C errors, thermal read failures, and slow sensor transactions.
The screenshot/display layout and timing of MOIRÉ, LAMBDA, and THERMAL QUIET
remain otherwise unchanged. All established UART packet formats, baud rate,
BLE, recursive thermal filtering and calibration are preserved.

**Important timeout limitation:** Adafruit's nRF52 `TwoWire` implementation
does not provide `setTimeout()` and has some unbounded wait loops. The
watchdog can **recover** from a stuck call; it does not force an I²C call
itself to terminate gracefully. Freeze cause attribution is **best effort**
because bootloaders can clear reset reasons and RAM retention is not
guaranteed through every kind of reset. The device may lose about
20 seconds of data including UART startup on automatic recovery.

**Navigation:** LEFT/RIGHT cycles
`MOIRÉ → LAMBDA → THERMAL QUIET → ASP DIAGNOSTICS → MOIRÉ`.
DIAGNOSTICS is read-only and updates roughly once per second.
Quiet mode keeps the display black but leaves science telemetry active.
Watchdog starts only after CLUE startup completes to avoid startup reset loops.

**Testing:** Check that WATCHDOG reads ARMED and I²C counters update;
leave the CLUE running long enough to determine whether a hang recurs.
A recovery is evidence of a stalled loop, not proof that the MLX90640
caused it. If the CLUE unexpectedly resets repeatedly, flash Rev067 again
and collect diagnostic notes. This sketch has been checked structurally
but **not compiled or hardware-tested**.

## Primary Functions

The ASP currently supports:

* **Magnetic field sensing**

  * X, Y, and Z magnetic components
  * Total magnetic flux density
  * Calibrated compass heading
  * Runtime hard-iron / soft-iron correction

* **Moiré magnetic-field visualization**

  * Uses total magnetic-field magnitude rather than orientation
  * Establishes a fixed startup magnetic baseline
  * Pattern distortion responds to changes in local field strength
  * Rendering geometry is precomputed to reduce processor load

* **Orientation and acceleration**

  * Three-axis acceleration telemetry from the onboard IMU
  * Shared sensor caching prevents unnecessary duplicate reads

* **Thermal imaging**

  * MLX90640 32 × 24 infrared thermal array
  * Live false-color thermal display
  * Center, minimum, and maximum temperature measurements
  * Thermal data transmitted to the PSP for display and scan recording

* **Distance measurement**

  * Garmin LIDAR-Lite v4
  * Non-blocking range acquisition
  * Range display integrated with the thermal camera screen
  * Measurements beyond the configured valid range are reported as out of range

* **Color and optical sensing**

  * APDS9960 RGB, clear-channel, and proximity measurements
  * Live LAMBDA color-response display
  * Derived illuminance telemetry for the PSP

* **Ultraviolet sensing**

  * LTR390 UV sensor
  * Raw UV measurement and calculated UV Index
  * Validation rejects impossible 20-bit sensor values before they can be transmitted or recorded

* **Environmental sensing**

  * Ambient temperature
  * Relative humidity
  * Atmospheric pressure
  * Calculated altitude
  * Internal environmental sensor telemetry

* **Acoustic sensing**

  * PDM microphone input
  * Short-window acoustic amplitude analysis
  * High-rate acoustic-level telemetry to the PSP
  * No raw audio is transmitted

* **External gas telemetry**

  * Receives eCO₂ and TVOC data over BLE from the external gas-sensor system
  * Relays those measurements to the PSP as part of the tricorder telemetry stream

* **Real-time clock support**

  * PCF8523 RTC provides time synchronization for the tricorder system
  * RTC information is transmitted to the PSP through system telemetry

* **Power-cell monitoring**

  * MAX17048 fuel gauge
  * Battery state-of-charge percentage
  * Battery voltage telemetry
  * Power-cell status transmitted to the PSP

## Local ASP Displays

The CLUE currently provides four operator-selectable display modes:

### MOIRÉ

A magnetic-field visualization driven by changes in total magnetic flux density. The display is intended as a qualitative field-anomaly indicator rather than a numerical measurement screen.

### LAMBDA

A live optical/color display driven by the APDS9960 RGB sensor. Measurements are updated through a shared sensor cache so the display and telemetry system do not repeatedly query the sensor independently.

### THERMAL QUIET

Blanks the CLUE screen while thermal acquisition, range sensing and UART
telemetry continue in the background. The live thermal image is displayed
on the MaTouch PSP rather than the CLUE.

### ASP DIAGNOSTICS

Read-only operational indicators for the thermal camera and range sensor,
I²C/thermal failures, watchdog restarts, last observed fault stage and uptime.

## Telemetry Architecture

The ASP sends several telemetry streams to the PSP.

A legacy one-second system packet is retained for compatibility, while higher-rate sensor-specific packets provide faster updates for magnetic, orientation, color, acoustic, distance, thermal, and UV measurements.

The firmware prioritizes operator responsiveness by servicing:

1. Buttons and navigation
2. Active display sensor data
3. Display rendering
4. Background sensor services and high-rate telemetry
5. Legacy compatibility telemetry

Where possible, measurements are cached and shared between the local display and the PSP telemetry system to reduce I²C traffic and unnecessary sensor reads.

## Design Philosophy

The ASP is designed to function as a responsive embedded sensor head rather than simply polling every sensor as quickly as possible.

Sensor reads, display rendering, UART telemetry, BLE communication, and range acquisition are rate-limited or handled non-blockingly where practical. This keeps the user interface responsive while still providing useful live scientific telemetry.

The ASP and PSP firmware are intended to be released and tested together as complementary components of the TR-460 Science Tricorder Type 1.

