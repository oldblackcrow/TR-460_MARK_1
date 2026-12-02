# Adafruit CLUE Auxiliary Sensor Package — Rev081

Use [TR460_CLUE_ASP_081.ino](TR460_CLUE_ASP_081.ino). Select the Adafruit CLUE nRF52840 board in Arduino IDE, and place the .ino in a matching sketch folder. The sketch uses Bluefruit, Arcada, CircularBuffer, Adafruit GFX, PDM, BMP280, SHT31, APDS9960, LIS3MDL, LSM6DS33, MLX90640, VL53L4CX, AHTX0, RTClib and MAX1704X libraries and their dependencies. Exact installed library/core versions are not independently recorded. Use the appropriate VL53L4CX library compatible with the calibration structure in the sketch.

Connect CLUE TX to MaTouch RX GPIO4 with common ground, at 230400 baud. The CLUE supplies environmental, magnetic, optical, orientation, thermal, distance, acoustic, RTC, battery and BLE gas telemetry. The UV sensor now belongs on the GPS XIAO I2C bus, not the CLUE.

Rev081 retains circular local diagnostics and includes the read-only RTC STATUS serial command. Set the PCF8523 RTC in UTC using the firmware's serial setup workflow; backup battery retention is not yet verified. The current one-way UART does not automatically set the physical RTC from MaTouch Internet time. The owner reports stable operation with a genuine Adafruit PowerBoost and successful full-system operation. See [security limitations](../../SECURITY.md).
