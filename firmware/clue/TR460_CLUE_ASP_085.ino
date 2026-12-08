// Tricorder ASP Sensor Head - Revision 085
// Rev085: RTC status, last verified GPS recovery timestamp, bounded checks.
// Keep all original diagnostic rows; retain recovery history across normal power cycles.
// Rev084: bounded passive BLE GPS UTC recovery, only when PCF8523 is invalid.
// Retain Rev082 watchdog and Rev083 static instruction screens.
// Rev083: circular-bezel-safe LAMBDA and THERMAL QUIET instructions; main unit is PSP.
// Static mode-2 instructions blit once on entry; no continuous thermal display rendering.
// Rev082 preserved; watchdog, sensor acquisition, audio, UART, BLE and RTC unchanged.
// Rev082: WDT runs during System ON CPU sleep; retains 15s timeout and main-loop feed.
// Local diagnostics show captured RESETREAS and watchdog sleep policy.
// Existing ASD1 schema, UART speed, audio, thermal, BLE, RTC and all science unchanged.
// Rev081 preserved.
// Read-only RTC STATUS USB command; Rev080 circular diagnostics preserved.
// Display-only: center and compact ASP diagnostics for the circular bezel.
// All Rev079 science, telemetry, RTC, mode controls and watchdog preserved.
// Remove LTR390 driver, I2C activity and UV1 packet only.
// BASE: original Rev078 (bc04a436). Keep static LAMBDA instruction display,
// mode-2-only thermal acquisition and Rev078 audio, BLE and UART behavior.
// Preserve four trailing EXT1 UV fields as offline placeholders.
// Thermal-frame acquisition/thermal telemetry only in THERMAL QUIET (mode 2).
// Replace local LAMBDA RGB graph with static instructions; leave its sensors,
// proximity-driven illumination, and MaTouch telemetry unchanged.
// Rev077 preserved unchanged.
// Fix Rev075's exact 48-block recording bursts and periodic missing audio.
// Drain the ADP1 ring to empty (up to ring capacity) after science packets.
// Extend buffering for slow MLX90640/I2C passes. Rev075 gain retained.
// Existing AUD1/PCM1 science, watchdog, thermal and UTC unchanged.
// EXPERIMENTAL: 8 kHz mono IMA ADPCM recording stream ADP1 to MaTouch.
// Rev073 RTC UTC, watchdog, thermal and existing UART science retained.
// Uses UTC in the PCF8523 and announces UTC format to compatible MaTouch firmware.
// One-time UTC setting uses USB Serial Monitor; Rev072 science/watchdog retained.
// Read RTC_UTC_SETUP_073.md BEFORE flashing. Existing RTC may store local time.
// Sensor measurements remain raw. 230400-baud UART pairs with MaTouch 064.
// THERMAL QUIET mode remains selectable; all data formats unchanged.
// Third mode: THERMAL QUIET. Static instruction screen (no repeated paint/blit).
// Thermal acquisition, sensor sampling, BLE, audio, and UART telemetry remain active.
// Moire/Lambda behavior retained from revision 064.
// Local pages: MOIRE, LAMBDA, THERMAL QUIET, ASP DIAGNOSTICS.
// 25 Hz burst PCM waveform preview (24 signed 16-bit samples); AUD1 unchanged.

// Adds MAX17048 power-cell telemetry on the ASP I2C chain. Retains the 50 Hz
// acoustic telemetry target, 10 m LiDAR validity limit, and OUT OF RANGE display.

#define ARDUINO_BLE_SKIP_BOARD_CHECK
#include <bluefruit.h>
#include <Adafruit_LittleFS.h>
#include <InternalFileSystem.h>

#include <Arduino.h>
#include <nrf.h>
#include <Adafruit_Arcada.h>
#include <CircularBuffer.hpp>
#include <Adafruit_GFX.h>
#include <math.h>

// PDM microphone analysis remains active for PSP AUDIO telemetry (no ASP dB page)
#include <PDM.h>

// Sensor libraries:
#include <Adafruit_BMP280.h>
#include <Adafruit_SHT31.h>
#include <Adafruit_APDS9960.h>
#include <Adafruit_LIS3MDL.h>
#include <Adafruit_LSM6DS33.h>
#include <Wire.h>
#include <Adafruit_MLX90640.h>
#include <vl53l4cx_class.h>
#include <Adafruit_AHTX0.h>
#include <RTClib.h>
#include <Adafruit_MAX1704X.h>
// ---------------- PSP UART Telemetry ----------------
#define PYPORTAL_BAUD 230400
#define TELEMETRY_INTERVAL_MS 1000UL
unsigned long lastTelemetryTime = 0;
uint32_t telemetrySequence = 0;
bool pyportalUartStarted = false;
#define PYPORTAL_UART_START_DELAY_MS 5000UL

// Sensor-specific PSP telemetry intervals.
#define MAG_PACKET_INTERVAL_MS     100UL
#define ORI_PACKET_INTERVAL_MS     100UL
#define COLOR_PACKET_INTERVAL_MS   200UL
#define AUDIO_PACKET_INTERVAL_MS    20UL
// 24 sample short time-window from the 16 kHz PDM microphone every 40 ms.
// ~110 ASCII bytes/packet = ~2.8 kB/s, leaving room for other telemetry.
#define PCM_PREVIEW_SAMPLES 24
#define PCM_PREVIEW_INTERVAL_MS 40UL
unsigned long lastPcmPacketTime = 0;
uint32_t lastPcmPacketSequence = 0;

unsigned long lastMagPacketTime = 0;
unsigned long lastOriPacketTime = 0;
unsigned long lastColorPacketTime = 0;
unsigned long lastAudioPacketTime = 0;
unsigned long lastThermalServiceTime = 0;
uint32_t lastDistancePacketSequence = 0;
uint32_t lastAudioPacketSequence = 0;
uint32_t lastThermalPacketSequence = 0;

// ---------------- External Ambient + RTC ----------------
#define AHT_RECHECK_MS 3000UL
#define AHT_SAMPLE_INTERVAL_MS 1000UL
bool aht_connected = false;
unsigned long lastAhtCheck = 0;
unsigned long lastAhtSample = 0;
float ambientTempC = NAN;
float ambientHumidityPercent = NAN;
bool ambientReadingValid = false;
bool rtc_connected = false;

// ---------------- Power Cell / MAX17048 ----------------
Adafruit_MAX17048 maxlipo;
bool powerCellConnected = false;
bool powerCellReadingValid = false;
float powerCellVoltage = NAN;
float powerCellPercent = NAN;
unsigned long lastPowerCellSampleTime = 0;
#define POWER_CELL_SAMPLE_INTERVAL_MS 1000UL

// ---------------- External Thermal + Distance Sensors ----------------
#define MLX90640_I2C_ADDR 0x33
#define VL53L4CX_I2C_ADDR 0x29
#define EXTERNAL_SENSOR_RECHECK_MS 3000UL

Adafruit_MLX90640 mlx;
// STEMMA QT supplies power + I2C. XSHUT is not required for this single-sensor setup.
VL53L4CX rangeSensor(&Wire, -1);

// Final installed-unit calibration captured after:
//   1) RefSPAD management
//   2) 600 mm low-reflectance XTalk calibration with the final back plate
//   3) 140 mm white-target per-VCSEL offset calibration
//
// This is the raw byte representation of VL53L4CX_CalibrationData_t produced by
// the same STM32duino VL53L4CX library on this ASP. The compile-time size check
// deliberately fails if a future library version changes the structure layout.
static const uint8_t kVl53l4cxCalibrationBlob[388] = {
  0x22, 0x01, 0xAB, 0xEC, 0xEF, 0x7F, 0xD9, 0xFF, 0xFF, 0x0F, 0x00, 0x0C, 0x02, 0x0A, 0x00, 0x00,
  0x32, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x0A, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
  0xE0, 0x1F, 0x98, 0xAE, 0x80, 0x00, 0x80, 0x01, 0x9B, 0x66, 0x0C, 0x00, 0x00, 0x00, 0x00, 0x00,
  0x00, 0x00, 0x00, 0x00, 0x00, 0x0C, 0x0C, 0x00, 0x11, 0x01, 0x00, 0x00, 0xCF, 0x00, 0x00, 0x00,
  0x71, 0x01, 0x00, 0x00, 0xAF, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
  0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
  0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x6B, 0x29, 0x06, 0x09, 0x28, 0x00, 0x1E, 0xBD,
  0x6B, 0x11, 0x00, 0x00, 0x03, 0x03, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x0C, 0x0C, 0x00,
  0x00, 0x01, 0x02, 0x03, 0x04, 0x05, 0x01, 0x01, 0x01, 0x01, 0x01, 0x01, 0x11, 0x00, 0x00, 0x00,
  0x0D, 0x00, 0x00, 0x00, 0x17, 0x00, 0x00, 0x00, 0x0B, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
  0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
  0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
  0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
  0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
  0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
  0x00, 0x00, 0x6B, 0x29, 0x06, 0x09, 0x28, 0x00, 0x00, 0x00, 0x1E, 0xBD, 0x00, 0x00, 0x00, 0x00,
  0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
  0x6B, 0x11, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
  0xDB, 0x07, 0xE4, 0x07, 0x00, 0x00, 0x00, 0x00, 0x19, 0x00, 0x05, 0x00, 0x05, 0x00, 0x00, 0x00,
  0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
  0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
  0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
  0x00, 0x00, 0x00, 0x00, 0xFA, 0xFF, 0xF9, 0xFF, 0xFC, 0xFF, 0xFC, 0xFF, 0x32, 0x00, 0x00, 0x00,
  0xDB, 0x00, 0x00, 0x00, 0x84, 0x01, 0x00, 0x00, 0x2D, 0x02, 0x00, 0x00, 0xD6, 0x02, 0x00, 0x00,
  0x7F, 0x03, 0x00, 0x00
};

static_assert(sizeof(VL53L4CX_CalibrationData_t) ==
              sizeof(kVl53l4cxCalibrationBlob),
              "VL53L4CX calibration structure size changed; recalibrate before building.");

float mlxFrame[32 * 24];

// Adaptive temporal recursive filter for the local ASP thermal display.
// Small frame-to-frame changes are smoothed; larger changes favor the newest
// frame so moving objects do not leave long thermal trails.
// Telemetry measurements remain based on the current raw frame.
float mlxDisplayFrame[32 * 24];
bool mlxDisplayFrameInitialized = false;
// Blend a stable pixel 50/50 with its prior value; retain fast alpha 0.95
// for changes >= 1.5 C, so moving targets do not smear.
#define THERMAL_RECURSIVE_ALPHA_STATIC 0.50f
#define THERMAL_RECURSIVE_ALPHA_MOTION 0.95f
#define THERMAL_RECURSIVE_MOTION_DELTA_C 1.5f

#define INTERPOLATED_WIDTH 64
#define INTERPOLATED_HEIGHT 48
float mlxInterpolatedFrame[INTERPOLATED_WIDTH * INTERPOLATED_HEIGHT];

bool mlx_connected = false;
bool range_connected = false;
unsigned long lastExternalSensorCheck = 0;

// Cached thermal summary for Tricorder telemetry.
bool thermalReadingValid = false;
float thermalCenterC = NAN;
float thermalMinC = NAN;
float thermalMaxC = NAN;
unsigned long lastThermalSampleTime = 0;
uint32_t thermalSampleSequence = 0;
// 059: thermal pipeline timing counters, do not alter sensor data.
unsigned long thermalDiagReadMs=0,thermalDiagProcessMs=0,thermalDiagGapMs=0;
unsigned long thermalDiagLastDoneMs=0,thermalDiagTxMs=0;
unsigned long thermalDiagReadErrors=0,lastThermalDiagPacketTime=0;
#define THERMAL_ACTIVE_SAMPLE_INTERVAL_MS 500UL
// 058: Target a fresh thermal sample every 500 ms (~2 FPS), while
// retaining the stable 057 complete-frame UART transfer mechanism.
#define THERMAL_BACKGROUND_SAMPLE_INTERVAL_MS 500UL

// Non-blocking VL53L4CX range cache. The sensor continuously ranges in the
// background; loop() only polls for completed measurements.
bool distanceReadingValid = false;
bool distanceOutOfRange = false;
bool distanceQuestionable = false;
float cachedDistanceM = NAN;
float questionableDistanceM = NAN;
uint8_t lastRangeStatus = VL53L4CX_RANGESTATUS_NONE;
unsigned long lastRangePollTime = 0;
unsigned long lastDistanceSampleTime = 0;
uint32_t distanceSampleSequence = 0;
unsigned long lastRangeDiagnosticPrintTime = 0;
#define RANGE_POLL_INTERVAL_MS 20UL
#define RANGE_DIAG_PRINT_INTERVAL_MS 1000UL
#define RANGE_MIN_VALID_MM 50
#define RANGE_MAX_M 6.0f

static inline uint16_t myColor565(uint8_t r, uint8_t g, uint8_t b) {
  return ((r & 0xF8) << 8) | ((g & 0xFC) << 3) | (b >> 3);
}

// ---------- Global Macro Definitions Needed by Prototypes ----------
#define PLOT_TOPBUFFER    20
#define PLOT_LEFTBUFFER   40
#define PLOT_BOTTOMBUFFER 20
#define PLOT_W (ARCADA_TFT_WIDTH - PLOT_LEFTBUFFER)
#define PLOT_H (ARCADA_TFT_HEIGHT - PLOT_BOTTOMBUFFER - PLOT_TOPBUFFER)

// ---------- Forward Declaration for mapf ----------
float mapf(float x, float in_min, float in_max, float out_min, float out_max);

// ---------- TOS Star Trek Palette ----------
#define TOS_BLUE         __builtin_bswap16(0x12F8)  // from #165fc5 (RGB: 22,95,197)

// ---------------- Buzzer (Button Beep) Definitions ----------------
// The tiny buzzer is on D46.
#define BUZZER_PIN 46

// Short, non-blocking navigation chirp. Keep it deliberately brief so button
// feedback never holds up screen changes or sensor/display servicing.
void buttonChirp() {
  tone(BUZZER_PIN, 1200, 25);
}

// ---------------- Function Prototypes ----------------
bool displayRadialMoire();
void plotColorBuffer(GFXcanvas16 *canvas, CircularBuffer<float, PLOT_W> &redBuf,
                     CircularBuffer<float, PLOT_W> &greenBuf, CircularBuffer<float, PLOT_W> &blueBuf,
                     const char *title);
void displayThermalDistance();
void sendPyPortalTelemetry();
void sendSystemTelemetry();
void sendHardwareInventory();
void sendExternalTelemetry();
void sendFastSensorTelemetry();
void sendMagTelemetry();
void sendOrientationTelemetry();
void sendColorTelemetry();
void sendAudioTelemetry();
void sendDistanceTelemetry();
void sendThermalTelemetry();
void sendThermalFrameChunk();
void updateAudioTelemetry();
void updatePowerCellTelemetry(bool forceRead = false);
void checkAHT(bool forceCheck = false);
void updateAmbientReading(bool forceRead = false);
bool readAmbient(float &temperatureC, float &humidityPercent);
float calibratedMagHeading(float magneticX, float magneticY);
void checkExternalSensors(bool forceCheck = false);
void serviceRangeSensor();
bool updateThermalTelemetry();
void updateColorCache(bool forceRead = false);
void updateMotionCache(bool forceRead = false);
void showModeTransition();
void displayAspDiagnostics();
void drawCenteredStatusLine(GFXcanvas16 *canvas, const char *text, int y, uint16_t color);

// ---------------- Global Definitions ----------------
#define COLOR_WHITE 0xFFFF
#define COLOR_BLACK 0x0000

#define BACKGROUND_COLOR __builtin_bswap16(ARCADA_BLACK)
#define BORDER_COLOR     __builtin_bswap16(TOS_BLUE)
#define TITLE_COLOR      __builtin_bswap16(ARCADA_WHITE)
#define TICKTEXT_COLOR   __builtin_bswap16(ARCADA_WHITE)
#define TICKLINE_COLOR   __builtin_bswap16(ARCADA_DARKGREY)

#define PLOT_RED   __builtin_bswap16(ARCADA_RED)
#define PLOT_GREEN __builtin_bswap16(ARCADA_GREEN)
#define PLOT_BLUE  __builtin_bswap16(ARCADA_BLUE)


#define DELAY_PER_SAMPLE 50
#define WHITE_LED 43

// ---------------- Global Objects ----------------
Adafruit_Arcada arcada;
Adafruit_BMP280 bmp;
Adafruit_SHT31 sht = Adafruit_SHT31();
Adafruit_AHTX0 aht;
RTC_PCF8523 rtc;

// ---------------- 073: RTC UTC maintenance via USB ----------------
// MaTouch-to-CLUE UART is not wired. This USB interface sets the
// battery-backed RTC to UTC without changing the science UART protocol.
static char rtcUsbLine[56]={};
static uint8_t rtcUsbLength=0;
static bool rtcUsbOverflow=false;
bool rtcClockValid(){
  if(!rtc_connected || !rtc.initialized() || rtc.lostPower())return false;
  DateTime d=rtc.now();
  return d.isValid() && d.year()>=2024 && d.year()<=2099;
}
void printRtcUtc(){
  if(!rtcClockValid()){
    Serial.println("RTC OFFLINE / UNSET / LOST POWER");return;
  }
  DateTime d=rtc.now();
  char stamp[36];
  snprintf(stamp,sizeof(stamp),"%04u-%02u-%02u %02u:%02u:%02u",
    (unsigned)d.year(),(unsigned)d.month(),(unsigned)d.day(),
    (unsigned)d.hour(),(unsigned)d.minute(),(unsigned)d.second());
  Serial.print("RTC CONTENTS (expected UTC): ");Serial.println(stamp);
}
// 081: Read-only RTC diagnostics on demand. Unlike RTC SHOW, report
// live bus detection separately from the startup-cached rtc.begin() result.
// This command does not adjust the clock or change any telemetry.
void printRtcStatus() {
  Serial.println("----- PCF8523 RTC STATUS -----");
  Wire.beginTransmission(0x68);
  const uint8_t error = Wire.endTransmission();
  const bool ack = (error == 0);
  Serial.print("I2C 0x68 live probe: ");
  Serial.println(ack ? "ACK" : "NO ACK");
  if (!ack) {
    Serial.print("I2C error code: ");
    Serial.println(error);
  }
  Serial.print("Startup rtc.begin(): ");
  Serial.println(rtc_connected ? "SUCCESS" : "FAILED");
  if (!ack || !rtc_connected) {
    Serial.println("RTC flags / time: NOT READ (no safe initialized session)");
    Serial.println("TIP: ACK + FAILED means startup detection may have failed.");
    Serial.println("------------------------------");
    return;
  }
  const bool init = rtc.initialized();
  const bool lost = rtc.lostPower();
  const DateTime d = rtc.now();
  const bool calendar = d.isValid() && d.year() >= 2024 && d.year() <= 2099;
  Serial.print("RTC initialized: ");
  Serial.println(init ? "YES" : "NO");
  Serial.print("RTC lost power: ");
  Serial.println(lost ? "YES" : "NO");
  Serial.print("RTC date in accepted range: ");
  Serial.println(calendar ? "YES" : "NO");
  Serial.print("RTC clock valid: ");
  Serial.println((init && !lost && calendar) ? "YES" : "NO");
  Serial.print("Raw RTC date: ");
  Serial.print(d.year()); Serial.print('-');
  Serial.print(d.month()); Serial.print('-');
  Serial.print(d.day()); Serial.print(' ');
  Serial.print(d.hour()); Serial.print(':');
  Serial.print(d.minute()); Serial.print(':');
  Serial.println(d.second());
  Serial.println("------------------------------");
}
void handleRtcUsbLine(const char *line){
  if(!strcmp(line,"RTC STATUS")){printRtcStatus();return;}
  if(!strcmp(line,"RTC SHOW")){printRtcUtc();return;}
  if(!strcmp(line,"RTC HELP")){
    Serial.println("UTC SET: RTC UTC YYYY-MM-DD HH:MM:SS");
    Serial.println("RTC READ: RTC SHOW");
    Serial.println("RTC DIAG: RTC STATUS");return;
  }
  if(strncmp(line,"RTC UTC ",8)!=0){
    Serial.println("Unknown command. Enter RTC HELP.");return;
  }
  if(!rtc_connected){
    Serial.println("RTC not detected; unchanged.");return;
  }
  unsigned y=0,mo=0,day=0,hr=0,mi=0,se=0;char extra=0;
  int parsed=sscanf(line+8,"%u-%u-%u %u:%u:%u%c",
    &y,&mo,&day,&hr,&mi,&se,&extra);
  if(parsed!=6 || y<2024 || y>2099 || mo<1 || mo>12 ||
      day<1 || day>31 || hr>23 || mi>59 || se>59){
    Serial.println("Invalid UTC date/time; use RTC HELP.");return;
  }
  DateTime candidate((uint16_t)y,(uint8_t)mo,(uint8_t)day,
    (uint8_t)hr,(uint8_t)mi,(uint8_t)se);
  if(!candidate.isValid()){
    Serial.println("Invalid calendar date; RTC unchanged.");return;
  }
  rtc.adjust(candidate);rtc.start();
  if(!rtcClockValid()){
    Serial.println("RTC update failed verification.");return;
  }
  DateTime actual=rtc.now();
  int32_t errorSeconds=(int32_t)actual.unixtime()-(int32_t)candidate.unixtime();
  if(errorSeconds < -2 || errorSeconds > 2){
    Serial.println("RTC readback differs; check connection.");return;
  }
  Serial.println("RTC now uses UTC; confirm it against a UTC clock.");
  printRtcUtc();
}
void serviceRtcUsb(){
  while(Serial.available()>0){
    int raw=Serial.read();if(raw<0)break;
    char c=(char)raw;
    if(c=='\r'||c=='\n'){
      if(rtcUsbOverflow)Serial.println("RTC command too long.");
      else if(rtcUsbLength)handleRtcUsbLine(rtcUsbLine);
      rtcUsbLength=0;rtcUsbOverflow=false;rtcUsbLine[0]=0;
    }else if(c>=32 && c<=126 && !rtcUsbOverflow){
      if((size_t)rtcUsbLength+1<sizeof(rtcUsbLine)){
        rtcUsbLine[rtcUsbLength++]=c;rtcUsbLine[rtcUsbLength]=0;
      }else rtcUsbOverflow=true;
    }
  }
}
// ---------------- End Rev073 USB RTC ----------------

Adafruit_APDS9960 apds = Adafruit_APDS9960();
Adafruit_LIS3MDL mag;
Adafruit_LSM6DS33 lsm6ds33;

bool apds_connected = false;
bool mag_connected = false;
bool imu_connected = false;
// Rev 051: report physical built-in hardware initialization to the handheld.
bool bmp_connected = false;
bool sht_connected = false;
bool pdm_connected = false;
unsigned long gasPacketReceivedAt = 0;

CircularBuffer<float, PLOT_W> redBuffer;     // Mode 1: Colorimeter (Red)
CircularBuffer<float, PLOT_W> greenBuffer;   // Mode 1: Colorimeter (Green)
CircularBuffer<float, PLOT_W> blueBuffer;    // Mode 1: Colorimeter (Blue)

// ---------------- Shared Color / Proximity Cache ----------------
// APDS9960 is sampled in the background. The LAMBDA display and legacy CLUE1
// telemetry both consume this same cached measurement instead of performing
// separate I2C reads.
bool colorReadingValid = false;
uint16_t cachedColorRed = 0;
uint16_t cachedColorGreen = 0;
uint16_t cachedColorBlue = 0;
uint16_t cachedColorClear = 0;
uint8_t cachedProximity = 0;
uint32_t colorSampleSequence = 0;
uint32_t lastLambdaColorSequence = 0;
unsigned long lastColorSampleTime = 0;
#define COLOR_SAMPLE_INTERVAL_MS 50UL

// ---------------- Shared Magnetic / Orientation Cache ----------------
// The magnetometer and IMU are likewise sampled once and shared by the Moire
// display plus legacy/future telemetry. This is the foundation for MAG1/ORI1
// packets without making the display and UART independently hit the sensors.
bool magneticReadingValid = false;
float cachedMagX = NAN;
float cachedMagY = NAN;
float cachedMagZ = NAN;
float cachedMagneticFieldUT = NAN;
float cachedMagHeadingDeg = NAN;
bool orientationReadingValid = false;
float cachedAccelX = NAN;
float cachedAccelY = NAN;
float cachedAccelZ = NAN;
unsigned long lastMotionSampleTime = 0;
#define MOTION_SAMPLE_INTERVAL_MS 30UL

// ---------------- Background Microphone Telemetry ----------------
short sampleBuffer[256];
volatile int16_t audioWindowMin = 32767;
volatile int16_t audioWindowMax = -32768;
volatile bool audioWindowHasData = false;
// Preview PCM samples are picked from a real 8ms PDM sample buffer.
// This is an oscilloscope preview, not continuous/reconstructable audio.
volatile int16_t pcmPreview[PCM_PREVIEW_SAMPLES]={};
volatile uint32_t pcmPreviewSequence=0;
// A- and Z-weighted microphone RMS, with arbitrary +100 dBFS display offset.
 // Only the MaTouch's external reference CAL converts these to dB SPL.
float currentDB = 0.0f;
float currentDBA = 0.0f;
// Accumulators are modified only in the PDM callback and read atomically.
volatile uint64_t audioEnergyZ=0;
volatile float audioEnergyA=0;
volatile uint32_t audioRmsSamples=0;
// 16 kHz bilinear-transform digital approximation of IEC A-weighting,
// normalized to 0 dB at 1 kHz. Three stable biquad sections (M4F).
const float audioASos[3][5]={
 {0.5290927743f,1.0581855485f,0.5290927743f,0.8215638180f,0.1687417768f},
 {1.0f,-2.0002054318f,1.0002054529f,-1.7055096337f,0.7159875753f},
 {1.0f,-1.9997945682f,0.9997945893f,-1.9838867573f,0.9839516664f}
};
float audioAState[3][2]={};
static inline float audioAFilter(float sample){
 float x=sample;
 for(int i=0;i<3;++i){
  float y=audioASos[i][0]*x+audioAState[i][0];
  audioAState[i][0]=audioASos[i][1]*x-audioASos[i][3]*y+audioAState[i][1];
  audioAState[i][1]=audioASos[i][2]*x-audioASos[i][4]*y;
  x=y;
 }
 return x;
}
unsigned long lastAudioUpdate = 0;
unsigned long lastAudioSampleTime = 0;
uint32_t audioSampleSequence = 0;
#define AUDIO_UPDATE_INTERVAL_MS 20UL


// ---------------- Rev074 continuous ADPCM microphone stream ----------------
// CLUE -> MaTouch UART is one-way; MaTouch records selected 10/15/30 s
// intervals from a continuously transmitted 8 kHz compressed stream.
// PDM = 16 kHz; average pairs to obtain 8 kHz. Four-bit IMA ADPCM.
// Each independent ADP1 block contains 160 samples (20 ms) and has
// its own predictor/index header for recovery after UART packet loss.
// No filesystem, UART writes or dynamic allocations in the PDM callback.
#define ADP_SAMPLES 160
#define ADP_BYTES 80
// 192 independent 20-ms packets = 3.84 s of buffering during heavy I2C.
// The CLUE nRF52840 has RAM for the additional ~8.5 KB (to verify in IDE).
#define ADP_QUEUE_BLOCKS 192
static const int16_t adpStepTable[89]={
 7,8,9,10,11,12,13,14,16,17,19,21,23,25,28,31,34,37,41,45,
 50,55,60,66,73,80,88,97,107,118,130,143,157,173,190,209,
 230,253,279,307,337,371,408,449,494,544,598,658,724,796,
 876,963,1060,1166,1282,1411,1552,1707,1878,2066,2272,
 2499,2749,3024,3327,3660,4026,4428,4871,5358,5894,6484,
 7132,7845,8630,9493,10442,11487,12635,13899,15289,16818,18500,20350,22385,24623,27086,29794,32767
};
static const int8_t adpIndexAdjust[8]={-1,-1,-1,-1,2,4,6,8};
struct AdpPacket{
 uint32_t sequence;
 int16_t predictor;
 uint8_t stepIndex;
 uint8_t codes[ADP_BYTES];
};
static AdpPacket adpRing[ADP_QUEUE_BLOCKS];
static volatile uint32_t adpWritten=0,adpRead=0,adpSequence=0,adpDropped=0;
static uint16_t adpFrameSamples=0;
static bool adpFrameOverflow=false,adpHavePair=false;
static int16_t adpPairFirst=0,adpPredictor=0;
static uint8_t adpIndex=0;
static void adpSample(int16_t sample){
 if(adpFrameSamples==0){
  adpFrameOverflow=(adpWritten-adpRead>=ADP_QUEUE_BLOCKS);
  if(adpFrameOverflow)++adpDropped;
  if(!adpFrameOverflow){
   AdpPacket &p=adpRing[adpWritten%ADP_QUEUE_BLOCKS];
   p.sequence=adpSequence;
   p.predictor=sample;
   p.stepIndex=adpIndex;
   memset(p.codes,0,sizeof(p.codes));
  }
  adpPredictor=sample;adpFrameSamples=1;return;
 }
 if(!adpFrameOverflow){
  AdpPacket &p=adpRing[adpWritten%ADP_QUEUE_BLOCKS];
  int step=adpStepTable[adpIndex];
  int delta=(int)sample-(int)adpPredictor;
  uint8_t code=0;
  if(delta<0){code=8;delta=-delta;}
  int difference=step>>3;
  if(delta>=step){code|=4;delta-=step;difference+=step;}
  if(delta>=step/2){code|=2;delta-=step/2;difference+=step/2;}
  if(delta>=step/4){code|=1;difference+=step/4;}
  int predicted=(int)adpPredictor+((code&8)?-difference:difference);
  adpPredictor=(int16_t)constrain(predicted,-32768,32767);
  adpIndex=(uint8_t)constrain((int)adpIndex+adpIndexAdjust[code&7],0,88);
  uint16_t nibble=adpFrameSamples-1;
  if(nibble&1)p.codes[nibble/2]|=(code<<4);
  else p.codes[nibble/2]=code&15;
 }
 ++adpFrameSamples;
 if(adpFrameSamples==ADP_SAMPLES){
  ++adpSequence;
  if(!adpFrameOverflow)++adpWritten;
  adpFrameSamples=0;
 }
}
static void adpFeedPcm(const int16_t *pcm,int count){
 for(int i=0;i<count;++i){
  if(!adpHavePair){adpPairFirst=pcm[i];adpHavePair=true;}
  else{
   int32_t mean=((int32_t)adpPairFirst+(int32_t)pcm[i])/2;
   adpHavePair=false;
   // Rev074 active WAV sections were ~-70 dBFS; boost recording PCM only.
   // Do not alter the AUD1 or PCM1 stream used for science and display.
   int32_t boosted=mean*96;
   if(boosted>32767)boosted=32767;
   if(boosted< -32768)boosted=-32768;
   adpSample((int16_t)boosted);
  }
 }
}
static void sendAdpcmBlocks(){
 if(!pyportalUartStarted || !pdm_connected)return;
 static const char b64[]=
   "ABCDEFGHIJKLMNOPQRSTUVWXYZabcdefghijklmnopqrstuvwxyz0123456789+/";
 // Rev075's fixed 48-packet limit produced repeatable 48-packet WAV
 // segments separated by gaps. Audio is 50 packets/s; sending only 48
 // per costly thermal/sensor pass can never catch up when a pass >960 ms.
 // Drain all available queued packets; the loop cap bounds time if the
 // producer keeps running. UART is 230400 baud, substantially faster than
 // the ongoing ~6.5 kB/s ADP1 stream. Sensor packet formats unchanged.
 for(int sent=0;sent<ADP_QUEUE_BLOCKS;++sent){
  AdpPacket packet;
  noInterrupts();
  bool have=adpRead!=adpWritten;
  if(have){
   packet=adpRing[adpRead%ADP_QUEUE_BLOCKS];
   ++adpRead;
  }
  interrupts();
  if(!have)break;
  char line[170];
  int n=snprintf(line,sizeof(line),"ADP1,%lu,%d,%u,",
    (unsigned long)packet.sequence,(int)packet.predictor,
    (unsigned)packet.stepIndex);
  if(n<=0 || n+110>(int)sizeof(line))continue;
  for(unsigned i=0;i<ADP_BYTES;i+=3){
   uint8_t x=packet.codes[i];
   uint8_t y=i+1<ADP_BYTES?packet.codes[i+1]:0;
   uint8_t z=i+2<ADP_BYTES?packet.codes[i+2]:0;
   line[n++]=b64[x>>2];
   line[n++]=b64[((x&3)<<4)|(y>>4)];
   line[n++]=(i+1<ADP_BYTES)?b64[((y&15)<<2)|(z>>6)]:'=';
   line[n++]=(i+2<ADP_BYTES)?b64[z&63]:'=';
  }
  line[n++]='\n';
  Serial1.write((const uint8_t*)line,n);
 }
}
 // ---------------- End Rev074 ADPCM ----------------

void onPDMdata() {
  int bytesAvailable = PDM.available();
  if (bytesAvailable <= 0) return;
  if (bytesAvailable > (int)sizeof(sampleBuffer)) bytesAvailable = sizeof(sampleBuffer);
  PDM.read(sampleBuffer, bytesAvailable);
  int count = bytesAvailable / 2;
  for (int i = 0; i < count; i++) {
    int16_t v = sampleBuffer[i];
    if (v < audioWindowMin) audioWindowMin = v;
    if (v > audioWindowMax) audioWindowMax = v;
    audioEnergyZ+=(uint64_t)((int32_t)v*(int32_t)v);
    float weighted=audioAFilter((float)v);
    audioEnergyA+=weighted*weighted;
    ++audioRmsSamples;
  }
  audioWindowHasData = true;
  // Rev074 compression stays in memory; UART transmits from the main loop.
  adpFeedPcm(sampleBuffer,count);
  // Keep the real signed PCM signal intact; pick 24 evenly spaced samples.
  // The main loop sends at most one snapshot per 40 ms to protect UART.
  if(count>=PCM_PREVIEW_SAMPLES){
    for(int j=0;j<PCM_PREVIEW_SAMPLES;j++){
      int idx=(j*(count-1))/(PCM_PREVIEW_SAMPLES-1);
      pcmPreview[j]=sampleBuffer[idx];
    }
    pcmPreviewSequence++;
  }
}


// ---------------- 068: ASP fault journal + hardware watchdog ----------------
// Nordic nRF52840 hardware WDT resets after 15 seconds without a completed
// main-loop pass. No watchdog feeding in sensor subroutines or interrupts:
// a genuinely wedged I2C transaction must trigger a reset.
// Adafruit nRF52 Wire's requestFrom()/endTransmission() have unbounded
// internal waits and *no* setTimeout() API; do NOT assume calling that works.
enum AspWorkStage : uint8_t {
  ASP_IDLE=0, ASP_I2C_PROBE=1, ASP_MLX_READ=2,
  ASP_RANGE_READ=3, ASP_RANGE_INIT=4, ASP_AHT_READ=5,
  ASP_UART_WRITE=7, ASP_OTHER_I2C=8
};
struct AspFaultJournal {
  uint32_t magic;
  uint32_t count;
  uint8_t stage;
  uint8_t stageInverse;
  uint16_t reserved;
};
// The .noinit section is not zeroed by C startup. WDT resets generally
// preserve RAM; watchdog reset *reason* is checked before trusting it.
__attribute__((section(".noinit"))) volatile AspFaultJournal aspFaultJournal;
#define ASP_FAULT_MAGIC 0x41535068UL
#define ASP_WDT_FEED 0x6E524635UL
#define ASP_WDT_TIMEOUT_S 15UL
static bool aspWatchdogEnabled=false;
static bool aspLastRestartWdt=false;
static uint32_t aspResetReason=0;
// nRF52840 RESETREAS can accumulate flags. Zero alone cannot distinguish POR/BOR.
static const char *aspResetName(uint32_t reason){
  if(!reason)return "NO FLAGS";
  if(reason&(reason-1U))return "MULTI";
  if(reason==0x01UL)return "PIN";
  if(reason==0x02UL)return "WDT";
  if(reason==0x04UL)return "SOFT";
  if(reason==0x08UL)return "LOCKUP";
  if(reason&0x001F0000UL)return "OFF WAKE";
  return "OTHER";
}
static uint32_t aspRecoveries=0,aspI2cErrors=0,aspSlowReads=0;
static uint32_t aspLastI2cDurationMs=0;
static uint8_t aspLastFaultStage=ASP_IDLE;
static uint8_t aspCurrentStage=ASP_IDLE;

const char* aspStageName(uint8_t stage){
  switch(stage){
    case ASP_I2C_PROBE:return "I2C PROBE";
    case ASP_MLX_READ:return "MLX90640";
    case ASP_RANGE_READ:return "VL53L4CX";
    case ASP_RANGE_INIT:return "RANGE INIT";
    case ASP_AHT_READ:return "AHT20";
    case ASP_UART_WRITE:return "UART TX";
    case ASP_OTHER_I2C:return "OTHER I2C";
    default:return "UNKNOWN/IDLE";
  }
}
// Arduino IDE synthesizes function prototypes ahead of user-defined enums.
// A uint8_t parameter is compatible with AspWorkStage values and prevents
// auto-prototypes from referring to an enum that is not yet declared.
void aspStage(uint8_t stage){
  aspCurrentStage=stage;
  aspFaultJournal.stage=stage;
  aspFaultJournal.stageInverse=(uint8_t)(~stage);
}
void aspCountI2cError(){if(aspI2cErrors<0xFFFFFFFFUL)aspI2cErrors++;}
void aspCountSlowRead(uint32_t elapsedMs){
  aspLastI2cDurationMs=elapsedMs;
  if(elapsedMs>=2000UL && aspSlowReads<0xFFFFFFFFUL)aspSlowReads++;
}
void aspLoadResetRecord(){
  // nRF52840 RESETREAS DOG is bit 1. Write-1-to-clear after taking copy.
  const uint32_t reason=NRF_POWER->RESETREAS;
  aspResetReason=reason;
  NRF_POWER->RESETREAS=reason;
  aspLastRestartWdt=(reason & (1UL<<1))!=0;
  bool valid=(aspFaultJournal.magic==ASP_FAULT_MAGIC) &&
             ((uint8_t)(aspFaultJournal.stage ^ aspFaultJournal.stageInverse)==0xFFU) &&
             aspFaultJournal.stage<=ASP_OTHER_I2C &&
             aspFaultJournal.count<100000UL;
  aspRecoveries=aspLastRestartWdt?(valid?aspFaultJournal.count+1UL:1UL):0UL;
  aspLastFaultStage=aspLastRestartWdt&&valid?aspFaultJournal.stage:ASP_IDLE;
  aspFaultJournal.magic=ASP_FAULT_MAGIC;
  aspFaultJournal.count=aspRecoveries;
  aspStage(ASP_IDLE);
  Serial.print("ASP reset reason bits: 0x");
  Serial.println(reason,HEX);
  Serial.print("ASP reset cause: ");Serial.println(aspResetName(reason));
  if(aspLastRestartWdt){
    Serial.print("WATCHDOG RECOVERY #");Serial.print(aspRecoveries);
    Serial.print("  suspected stalled stage: ");
    Serial.println(aspStageName(aspLastFaultStage));
  }
}
void aspStartWatchdog(){
  // Bootloader/other runtime may have started WDT. Never alter an existing
  // watchdog's locked CONFIG/CRV/RREN; only manage one we start ourselves.
  if(NRF_WDT->RUNSTATUS!=0){
    Serial.println("ASP: WDT already running; not reconfigured");
    Serial.print("ASP external WDT CONFIG: 0x");Serial.println(NRF_WDT->CONFIG,HEX);
    aspWatchdogEnabled=false;
    return;
  }
  // CONFIG.SLEEP bit 0: 1 = run in System ON CPU sleep. HALT bit stays 0.
  // Nordic nRF52840 WDT specification; set before TASKS_START locks CONFIG.
  NRF_WDT->CONFIG=1UL;
  NRF_WDT->CRV=ASP_WDT_TIMEOUT_S*32768UL-1UL;
  NRF_WDT->RREN=1UL;
  NRF_WDT->TASKS_START=1UL;
  aspWatchdogEnabled=true;
  NRF_WDT->RR[0]=ASP_WDT_FEED;
  Serial.println("ASP watchdog armed: 15s; runs during CPU sleep; main-loop feed only");
  Serial.print("ASP WDT CONFIG: 0x");Serial.println(NRF_WDT->CONFIG,HEX);
}
void aspFeedWatchdog(){
  if(aspWatchdogEnabled)NRF_WDT->RR[0]=ASP_WDT_FEED;
}

// ---------------- Other Globals ----------------
uint32_t lastSampleTime = 0;
int currentMode = 0;
int prevMode = -1;

// Display work is deliberately rate-limited so loop() returns to the buttons
// frequently instead of continuously rebuilding the active screen.
unsigned long lastDisplayRenderTime = 0;
bool displayDirty = true;
#define MOIRE_RENDER_INTERVAL_MS 100UL
#define COLOR_RENDER_INTERVAL_MS 100UL
#define THERMAL_RENDER_INTERVAL_MS 500UL

// ---------------- BLE Global Variables ----------------
// ROLE FLIP: CLUE is now the BLE UART peripheral/receiver.
// XIAO handheld connects as BLE central and writes 10 ASCII digits.
BLEUart bleuart;
int16_t voc_val = 0;
int16_t eco2_val = 0;
// MODE 0: Radial Moiré Pattern

const int NUM_RADIAL_LINES = 60;
const int RADIAL_LINE_CENTER_THICKNESS = 1;
const int RADIAL_LINE_EDGE_THICKNESS = 10;
const int RADIAL_LINE_STEP = 24;

float topGridScale = 1.0;

// Moire uses a fixed startup baseline of total magnetic-field magnitude.
// Because |B| is largely independent of sensor orientation, simply rotating the
// ASP should have little effect while real changes in local field strength remain visible.
float moireBaselineFieldUT = NAN;
bool moireBaselineSet = false;

// Runtime hard-iron/soft-iron calibration. Keep the CLUE flat and rotate it
// through a complete circle after power-up. The collected X/Y extrema are
// used to remove the large magnetic offset that otherwise compresses the
// heading into only a small part of the compass.
float magMinX = 1000000.0f;
float magMaxX = -1000000.0f;
float magMinY = 1000000.0f;
float magMaxY = -1000000.0f;
bool magCalibrationReady = false;
const float MAG_CAL_MIN_AXIS_SPAN_UT = 20.0f;
// Align the CLUE sensor axes with the physical forward direction of the tricorder.
// Final alignment: after correcting the mirrored E/W rotation, North read about 330 degrees.
// Adding 30 degrees to the corrected heading places physical North at 0 degrees.
const float HEADING_ALIGNMENT_OFFSET_DEG = 45.6f;

// Moire response tuning. The pattern always begins visibly offset, then moves
// and scales only with changes in total magnetic-field strength.
const int MOIRE_DEFAULT_OFFSET_X = 20;
const float MOIRE_OFFSET_PIXELS_PER_UT = 3.0f;
const float MOIRE_SCALE_UT = 100.0f;
const int MOIRE_OFFSET_LIMIT = 40;

static int globalWidth, globalHeight;
static int globalCx, globalCy;
static int globalMaxR;
static float globalAngleStep;
const float DEG2RAD = PI / 180.0;

// Precomputed Moire geometry. The previous renderer recalculated trigonometry,
// square roots, divisions, and thickness gradients thousands of times per
// frame. The pattern itself is unchanged; only the geometry math is cached.
static float bottomDirX[NUM_RADIAL_LINES];
static float bottomDirY[NUM_RADIAL_LINES];
static float topDirX[NUM_RADIAL_LINES];
static float topDirY[NUM_RADIAL_LINES];

#define MAX_RADIAL_SEGMENTS 24
static int radialSegmentR[MAX_RADIAL_SEGMENTS];
static uint8_t radialSegmentThickness[MAX_RADIAL_SEGMENTS];
static int radialSegmentCount = 0;

static inline void drawFastThickRadialSegment(GFXcanvas16 *canvas,
                                               int x0, int y0, int x1, int y1,
                                               float dirX, float dirY,
                                               uint16_t color, int thickness) {
  int half = thickness / 2;
  for (int i = -half; i <= half; i++) {
    int offsetX = (int)roundf(i * -dirY);
    int offsetY = (int)roundf(i *  dirX);
    canvas->drawLine(x0 + offsetX, y0 + offsetY,
                     x1 + offsetX, y1 + offsetY, color);
  }
}

static inline void drawFastRadialLine(GFXcanvas16 *canvas,
                                      int cx, int cy,
                                      float dirX, float dirY,
                                      float scale, uint16_t color) {
  for (int seg = 0; seg < radialSegmentCount; seg++) {
    int r = radialSegmentR[seg];
    int rNext = r + RADIAL_LINE_STEP;
    int x0 = cx + (int)(r * scale * dirX);
    int y0 = cy + (int)(r * scale * dirY);
    int x1 = cx + (int)(rNext * scale * dirX);
    int y1 = cy + (int)(rNext * scale * dirY);
    drawFastThickRadialSegment(canvas, x0, y0, x1, y1,
                               dirX, dirY, color, radialSegmentThickness[seg]);
  }
}

static inline void drawBottomRadialLinesPattern(GFXcanvas16 *canvas) {
  for (int i = 0; i < NUM_RADIAL_LINES; i++) {
    drawFastRadialLine(canvas, globalCx, globalCy,
                       bottomDirX[i], bottomDirY[i], 1.0f, COLOR_BLACK);
  }
  canvas->fillCircle(globalCx, globalCy, 3, COLOR_BLACK);
}

static inline void drawTopRadialLinesPattern(GFXcanvas16 *canvas, float scale, int offsetX, int offsetY) {
  int topCx = globalCx + offsetX;
  int topCy = globalCy + offsetY;
  for (int i = 0; i < NUM_RADIAL_LINES; i++) {
    drawFastRadialLine(canvas, topCx, topCy,
                       topDirX[i], topDirY[i], scale, COLOR_BLACK);
  }
  canvas->fillCircle(globalCx, globalCy, 3, COLOR_BLACK);
}


float calibratedMagHeading(float magneticX, float magneticY) {
  if (magneticX < magMinX) magMinX = magneticX;
  if (magneticX > magMaxX) magMaxX = magneticX;
  if (magneticY < magMinY) magMinY = magneticY;
  if (magneticY > magMaxY) magMaxY = magneticY;

  float spanX = magMaxX - magMinX;
  float spanY = magMaxY - magMinY;
  if (!magCalibrationReady &&
      spanX >= MAG_CAL_MIN_AXIS_SPAN_UT &&
      spanY >= MAG_CAL_MIN_AXIS_SPAN_UT) {
    magCalibrationReady = true;
    Serial.println("Magnetometer calibration acquired");
  }

  float correctedX = magneticX;
  float correctedY = magneticY;

  if (magCalibrationReady) {
    float offsetX = (magMaxX + magMinX) * 0.5f;
    float offsetY = (magMaxY + magMinY) * 0.5f;
    correctedX -= offsetX;
    correctedY -= offsetY;

    // Equalize the X/Y radius to reduce simple soft-iron distortion.
    float averageSpan = (spanX + spanY) * 0.5f;
    if (spanX > 0.001f) correctedX *= averageSpan / spanX;
    if (spanY > 0.001f) correctedY *= averageSpan / spanY;
  }

  float heading = atan2(correctedY, correctedX) * 180.0f / PI;
  heading -= HEADING_ALIGNMENT_OFFSET_DEG;
  // Reverse the rotation sense so clockwise turns increase from N toward E.
  // Without this, east and west are mirrored on the CLUE.
  heading = -heading;
  while (heading < 0.0f) heading += 360.0f;
  while (heading >= 360.0f) heading -= 360.0f;
  return heading;
}

// ---------------- Shared Sensor Cache Services ----------------
void updateColorCache(bool forceRead) {
  if (!apds_connected) {
    colorReadingValid = false;
    return;
  }

  unsigned long now = millis();
  if (!forceRead && now - lastColorSampleTime < COLOR_SAMPLE_INTERVAL_MS) return;
  lastColorSampleTime = now;

  cachedProximity = apds.readProximity();

  // Do not wait for a conversion. Consume a new color sample only when the
  // APDS9960 reports that one is ready.
  if (!apds.colorDataReady()) return;

  apds.getColorData(&cachedColorRed, &cachedColorGreen,
                    &cachedColorBlue, &cachedColorClear);
  colorReadingValid = true;
  colorSampleSequence++;
}

void updateMotionCache(bool forceRead) {
  unsigned long now = millis();
  if (!forceRead && now - lastMotionSampleTime < MOTION_SAMPLE_INTERVAL_MS) return;
  lastMotionSampleTime = now;

  if (mag_connected) {
    sensors_event_t magEvent;
    mag.getEvent(&magEvent);
    cachedMagX = magEvent.magnetic.x;
    cachedMagY = magEvent.magnetic.y;
    cachedMagZ = magEvent.magnetic.z;
    cachedMagneticFieldUT = sqrt(cachedMagX * cachedMagX +
                                 cachedMagY * cachedMagY +
                                 cachedMagZ * cachedMagZ);
    cachedMagHeadingDeg = calibratedMagHeading(cachedMagX, cachedMagY);
    magneticReadingValid = true;
  } else {
    magneticReadingValid = false;
  }

  if (imu_connected) {
    sensors_event_t accelEvent;
    lsm6ds33.getEvent(&accelEvent, NULL, NULL);
    cachedAccelX = accelEvent.acceleration.x;
    cachedAccelY = accelEvent.acceleration.y;
    cachedAccelZ = accelEvent.acceleration.z;
    orientationReadingValid = true;
  } else {
    orientationReadingValid = false;
  }
}

// ----- Mode 0 Display Function -----
bool displayRadialMoire() {
  // The cache must also survive sensor disconnect/recovery correctly.
  static bool haveRenderedMoire = false;
  static int previousMoireOffsetX = 0;
  static int previousMoireScaleBin = 0;

  // Consume the shared magnetometer cache instead of initiating another I2C
  // transaction from the renderer. updateMotionCache() runs in the main loop.
  updateMotionCache(false);

  GFXcanvas16 *canvas = arcada.getCanvas();
  if (!magneticReadingValid) {
    // Force a new frame when magnetic telemetry recovers.
    haveRenderedMoire = false;
    canvas->fillScreen(COLOR_WHITE);
    drawCenteredStatusLine(canvas, "MAG OFFLINE", ARCADA_TFT_HEIGHT / 2 - 8, PLOT_RED);
    return true;
  }

  // Use total magnetic flux density rather than X/Y/Z direction or heading.
  // Rotating the ASP changes the vector components, but in a uniform field the
  // total magnitude should remain approximately constant. Moving into a real
  // magnetic anomaly changes the magnitude and therefore distorts the Moire.
  float fieldStrength = cachedMagneticFieldUT;

  // Capture the baseline once and keep it fixed. Do NOT continuously re-zero;
  // otherwise walking into a stronger/weaker magnetic region would be erased.
  if (!moireBaselineSet && !isnan(fieldStrength)) {
    moireBaselineFieldUT = fieldStrength;
    moireBaselineSet = true;
    Serial.print("Moire magnetic baseline: ");
    Serial.print(moireBaselineFieldUT, 2);
    Serial.println(" uT");
  }

  float deltaFieldUT = moireBaselineSet ? (fieldStrength - moireBaselineFieldUT) : 0.0f;

  // Heading/orientation no longer drives the Moire. A field-strength change
  // shifts and slightly scales the upper grid while preserving the default
  // visible offset at the baseline.
  topGridScale = 1.0f + (deltaFieldUT / MOIRE_SCALE_UT);
  if (topGridScale < 0.8f) topGridScale = 0.8f;
  if (topGridScale > 1.2f) topGridScale = 1.2f;

  int dynamicOffsetX = MOIRE_DEFAULT_OFFSET_X +
                       (int)(deltaFieldUT * MOIRE_OFFSET_PIXELS_PER_UT);
  int dynamicOffsetY = 0;
  if (dynamicOffsetX > MOIRE_OFFSET_LIMIT) dynamicOffsetX = MOIRE_OFFSET_LIMIT;
  if (dynamicOffsetX < -MOIRE_OFFSET_LIMIT) dynamicOffsetX = -MOIRE_OFFSET_LIMIT;

  // 062: The lower radial grid is static; the upper grid only changes
  // noticeably when its center shifts a pixel or its scale changes ~0.5%.
  // Keep sampling and publishing magnetic science data at the original rate.
  // Do not redraw/blit the screen if it would appear visually unchanged.
  // displayDirty forces a fresh paint after mode changes/transitions.
  const int scaleBin = (int)lroundf(topGridScale * 200.0f);
  if (haveRenderedMoire && !displayDirty &&
      dynamicOffsetX == previousMoireOffsetX &&
      scaleBin == previousMoireScaleBin) {
    return false;
  }
  haveRenderedMoire = true;
  previousMoireOffsetX = dynamicOffsetX;
  previousMoireScaleBin = scaleBin;

  canvas->fillScreen(COLOR_WHITE);

  drawBottomRadialLinesPattern(canvas);
  drawTopRadialLinesPattern(canvas, topGridScale, dynamicOffsetX, dynamicOffsetY);

  // The actual redraw interval remains 33 ms when visible geometry changes.
  // This function signals whether the framebuffer needs a SPI display blit.
  return true;
}

// ----- Helper Functions -----
float mapf(float x, float in_min, float in_max, float out_min, float out_max) {
  return (x - in_min) * (out_max - out_min) / (in_max - in_min) + out_min;
}

void printLabel(GFXcanvas16 *canvas, uint16_t x, uint16_t y, float val) {
  char label[20];
  if (abs(val) < 1)
    snprintf(label, 19, "%0.2f", val);
  else if (abs(val) < 10)
    snprintf(label, 19, "%0.1f", val);
  else
    snprintf(label, 19, "%d", (int)val);
  canvas->setCursor(PLOT_LEFTBUFFER - strlen(label) * 6 - 5, y);
  canvas->print(label);
}

void printTicks(GFXcanvas16 *canvas, uint8_t ticks, float minY, float maxY) {
  canvas->setTextSize(1);
  canvas->setTextColor(TICKTEXT_COLOR);
  for (int t = 0; t < ticks; t++) {
    float v = map(t, 0, ticks - 1, minY, maxY);
    uint16_t y = map(t, 0, ticks - 1, ARCADA_TFT_HEIGHT - PLOT_BOTTOMBUFFER - 4, PLOT_TOPBUFFER);
    printLabel(canvas, 0, y, v);
    uint16_t line_y = map(t, 0, ticks - 1, ARCADA_TFT_HEIGHT - PLOT_BOTTOMBUFFER, PLOT_TOPBUFFER);
    canvas->drawLine(PLOT_LEFTBUFFER, line_y, ARCADA_TFT_WIDTH, line_y, TICKLINE_COLOR);
  }
}

void applyCircularMask(GFXcanvas16 *canvas) {
  // Mask the corners a row at a time instead of testing/drawing ~57,600
  // individual pixels. Visually identical, dramatically less CPU work.
  int16_t cx = canvas->width() / 2;
  int16_t cy = canvas->height() / 2;
  int16_t radius = min(cx, cy) - 10;
  int32_t radiusSq = (int32_t)radius * radius;

  for (int16_t y = 0; y < canvas->height(); y++) {
    int16_t dy = y - cy;
    int32_t insideSq = radiusSq - (int32_t)dy * dy;

    if (insideSq <= 0) {
      canvas->drawFastHLine(0, y, canvas->width(), BACKGROUND_COLOR);
      continue;
    }

    int16_t halfWidth = (int16_t)sqrt((float)insideSq);
    int16_t leftEdge = cx - halfWidth;
    int16_t rightEdge = cx + halfWidth;

    if (leftEdge > 0) {
      canvas->drawFastHLine(0, y, leftEdge, BACKGROUND_COLOR);
    }
    if (rightEdge < canvas->width() - 1) {
      canvas->drawFastHLine(rightEdge + 1, y, canvas->width() - rightEdge - 1, BACKGROUND_COLOR);
    }
  }
}

void plotColorBuffer(GFXcanvas16 *canvas,
                     CircularBuffer<float, PLOT_W> &redBuf,
                     CircularBuffer<float, PLOT_W> &greenBuf,
                     CircularBuffer<float, PLOT_W> &blueBuf,
                     const char *title) {
  canvas->fillScreen(BACKGROUND_COLOR);
  canvas->drawLine(PLOT_LEFTBUFFER - 1, PLOT_TOPBUFFER,
                   PLOT_LEFTBUFFER - 1, PLOT_TOPBUFFER + PLOT_H, BORDER_COLOR);
  canvas->drawLine(PLOT_LEFTBUFFER - 1, PLOT_TOPBUFFER + PLOT_H + 1,
                   ARCADA_TFT_WIDTH, PLOT_TOPBUFFER + PLOT_H + 1, BORDER_COLOR);
  canvas->setTextSize(3);
  canvas->setTextColor(TITLE_COLOR);
  uint16_t title_len = strlen(title) * 12;
  canvas->setCursor((canvas->width() - title_len) / 2, 20);
  canvas->print(title);
  
  float minVal = 1e6, maxVal = -1e6;
  for (int i = 0; i < redBuf.size(); i++) {
    minVal = min(minVal, redBuf[i]);
    maxVal = max(maxVal, redBuf[i]);
  }
  for (int i = 0; i < greenBuf.size(); i++) {
    minVal = min(minVal, greenBuf[i]);
    maxVal = max(maxVal, greenBuf[i]);
  }
  for (int i = 0; i < blueBuf.size(); i++) {
    minVal = min(minVal, blueBuf[i]);
    maxVal = max(maxVal, blueBuf[i]);
  }
  float MIN_DELTA = 10.0;
  if (maxVal - minVal < MIN_DELTA) {
    float mid = (maxVal + minVal) / 2;
    maxVal = mid + MIN_DELTA / 2;
    minVal = mid - MIN_DELTA / 2;
  } else {
    float extra = (maxVal - minVal) / 10;
    maxVal += extra;
    minVal -= extra;
  }
  printTicks(canvas, 5, minVal, maxVal);
  
  int16_t last_red = 0, last_green = 0, last_blue = 0, last_x = 0;
  for (int i = 0; i < redBuf.size(); i++) {
    int16_t x = PLOT_LEFTBUFFER + i;
    int16_t redY = (int16_t)mapf(redBuf[i], minVal, maxVal, PLOT_TOPBUFFER + PLOT_H, PLOT_TOPBUFFER);
    int16_t greenY = (int16_t)mapf(greenBuf[i], minVal, maxVal, PLOT_TOPBUFFER + PLOT_H, PLOT_TOPBUFFER);
    int16_t blueY = (int16_t)mapf(blueBuf[i], minVal, maxVal, PLOT_TOPBUFFER + PLOT_H, PLOT_TOPBUFFER);
    if (i == 0) { last_red = redY; last_green = greenY; last_blue = blueY; last_x = x; }
    canvas->drawLine(last_x, last_red, x, redY, PLOT_RED);
    canvas->drawLine(last_x, last_green, x, greenY, PLOT_GREEN);
    canvas->drawLine(last_x, last_blue, x, blueY, PLOT_BLUE);
    last_red = redY; last_green = greenY; last_blue = blueY; last_x = x;
  }
  applyCircularMask(canvas);
}

void checkAHT(bool forceCheck) {
  unsigned long now = millis();
  if (!forceCheck && aht_connected) return;
  if (!forceCheck && (now - lastAhtCheck < AHT_RECHECK_MS)) return;

  lastAhtCheck = now;
  bool wasConnected = aht_connected;
  aspStage(ASP_AHT_READ);
  unsigned long ahtStart=millis();
  aht_connected = aht.begin();
  aspCountSlowRead(millis()-ahtStart);
  aspStage(ASP_IDLE);
  if(!aht_connected)aspCountI2cError();

  if (aht_connected && !wasConnected) {
    Serial.println("External AHTx0 ONLINE");
  } else if (!aht_connected && (wasConnected || forceCheck)) {
    Serial.println("External AHTx0 OFFLINE");
  }
}

void updateAmbientReading(bool forceRead) {
  unsigned long now = millis();

  if (!aht_connected) {
    checkAHT(false);
    if (!aht_connected) {
      ambientReadingValid = false;
      return;
    }
  }

  if (!forceRead && ambientReadingValid &&
      (now - lastAhtSample < AHT_SAMPLE_INTERVAL_MS)) {
    return;
  }

  lastAhtSample = now;
  sensors_event_t humidityEvent, tempEvent;
  aspStage(ASP_AHT_READ);
  unsigned long ahtReadStart=millis();
  aht.getEvent(&humidityEvent, &tempEvent);
  aspCountSlowRead(millis()-ahtReadStart);
  aspStage(ASP_IDLE);

  if (isnan(tempEvent.temperature) || isnan(humidityEvent.relative_humidity)) {
    aht_connected = false;
    ambientReadingValid = false;
    aspCountI2cError();
    Serial.println("External AHTx0 read failed - OFFLINE");
    return;
  }

  ambientTempC = tempEvent.temperature;
  ambientHumidityPercent = humidityEvent.relative_humidity;
  ambientReadingValid = true;
}

bool readAmbient(float &temperatureC, float &humidityPercent) {
  updateAmbientReading(false);
  if (!ambientReadingValid) return false;
  temperatureC = ambientTempC;
  humidityPercent = ambientHumidityPercent;
  return true;
}

// ---------------- Thermal Camera + Distance ----------------
bool i2cDevicePresent(uint8_t address) {
  AspWorkStage previous=(AspWorkStage)aspCurrentStage;
  aspStage(ASP_I2C_PROBE);
  unsigned long since=millis();
  Wire.beginTransmission(address);
  uint8_t err=Wire.endTransmission();
  aspCountSlowRead(millis()-since);
  aspStage(previous);
  if(err!=0)aspCountI2cError();
  return err==0;
}

void interpolateThermalImage(float *input, int width, int height,
                             int newWidth, int newHeight, float *output) {
  float xRatio = (float)(width - 1) / (newWidth - 1);
  float yRatio = (float)(height - 1) / (newHeight - 1);

  for (int y = 0; y < newHeight; y++) {
    float srcY = yRatio * y;
    int y0 = (int)srcY;
    int y1 = min(y0 + 1, height - 1);
    float fy = srcY - y0;

    for (int x = 0; x < newWidth; x++) {
      float srcX = xRatio * x;
      int x0 = (int)srcX;
      int x1 = min(x0 + 1, width - 1);
      float fx = srcX - x0;

      float v00 = input[y0 * width + x0];
      float v10 = input[y0 * width + x1];
      float v01 = input[y1 * width + x0];
      float v11 = input[y1 * width + x1];

      output[y * newWidth + x] =
          v00 * (1.0f - fx) * (1.0f - fy) +
          v10 * fx * (1.0f - fy) +
          v01 * (1.0f - fx) * fy +
          v11 * fx * fy;
    }
  }
}

void drawCenteredStatusLine(GFXcanvas16 *canvas, const char *text, int y, uint16_t color) {
  canvas->setTextSize(2);
  canvas->setTextColor(color);
  int width = strlen(text) * 12;
  canvas->setCursor((canvas->width() - width) / 2, y);
  canvas->print(text);
}

void checkExternalSensors(bool forceCheck) {
  unsigned long now = millis();
  if (!forceCheck && now - lastExternalSensorCheck < EXTERNAL_SENSOR_RECHECK_MS) return;
  lastExternalSensorCheck = now;

  bool mlxPresent = i2cDevicePresent(MLX90640_I2C_ADDR);
  if (!mlxPresent) {
    mlx_connected = false;
  } else if (!mlx_connected) {
    mlx_connected = mlx.begin();
    if (mlx_connected) {
      // 4 sensor pages/sec = about 2 complete 32x24 frames/sec.
      // Match the 500 ms display/cache cadence without over-driving I2C.
      mlx.setRefreshRate(MLX90640_4_HZ);
    }
  }

  bool rangePresent = i2cDevicePresent(VL53L4CX_I2C_ADDR);
  if (!rangePresent) {
    range_connected = false;
    distanceReadingValid = false;
    distanceOutOfRange = false;
  } else if (!range_connected) {
    rangeSensor.begin();

    VL53L4CX_Error status =
        rangeSensor.InitSensor(VL53L4CX_DEFAULT_DEVICE_ADDRESS);

    if (status == VL53L4CX_ERROR_NONE) {
      VL53L4CX_CalibrationData_t calibration;
      memcpy(&calibration,
             kVl53l4cxCalibrationBlob,
             sizeof(calibration));
      status = rangeSensor.VL53L4CX_SetCalibrationData(&calibration);
    }

    if (status == VL53L4CX_ERROR_NONE) {
      status = rangeSensor.VL53L4CX_SetXTalkCompensationEnable(1);
    }

    if (status == VL53L4CX_ERROR_NONE) {
      status = rangeSensor.VL53L4CX_SetOffsetCorrectionMode(
          VL53L4CX_OFFSETCORRECTIONMODE_PERVCSEL);
    }

    if (status == VL53L4CX_ERROR_NONE) {
      // MEDIUM is ST's maximum-distance mode. The 100 ms timing budget gives
      // the installed sensor additional margin while preserving responsiveness.
      status = rangeSensor.VL53L4CX_SetDistanceMode(
          VL53L4CX_DISTANCEMODE_MEDIUM);
    }

    if (status == VL53L4CX_ERROR_NONE) {
      status =
          rangeSensor.VL53L4CX_SetMeasurementTimingBudgetMicroSeconds(100000);
    }

    if (status == VL53L4CX_ERROR_NONE) {
      status = rangeSensor.VL53L4CX_StartMeasurement();
    }

    range_connected = (status == VL53L4CX_ERROR_NONE);

    if (range_connected) {
      Serial.println("VL53L4CX RANGE ONLINE");
    } else {
      Serial.print("VL53L4CX RANGE INIT ERROR: ");
      Serial.println(status);
    }
  }
}

void serviceRangeSensor() {
  checkExternalSensors(false);

  if (!range_connected || !i2cDevicePresent(VL53L4CX_I2C_ADDR)) {
    range_connected = false;
    distanceReadingValid = false;
    distanceOutOfRange = false;
    distanceQuestionable = false;
    questionableDistanceM = NAN;
    lastRangeStatus = VL53L4CX_RANGESTATUS_NONE;
    return;
  }

  unsigned long now = millis();
  if (now - lastRangePollTime < RANGE_POLL_INTERVAL_MS) return;
  lastRangePollTime = now;

  uint8_t newDataReady = 0;
  aspStage(ASP_RANGE_READ);
  uint32_t rangeQueryStart=millis();
  VL53L4CX_Error status =
      rangeSensor.VL53L4CX_GetMeasurementDataReady(&newDataReady);
  aspCountSlowRead(millis()-rangeQueryStart);
  aspStage(ASP_IDLE);

  if (status != VL53L4CX_ERROR_NONE) {
    aspCountI2cError();
    range_connected = false;
    distanceReadingValid = false;
    distanceOutOfRange = false;
    distanceQuestionable = false;
    questionableDistanceM = NAN;
    lastRangeStatus = VL53L4CX_RANGESTATUS_NONE;
    return;
  }

  if (!newDataReady) return;

  VL53L4CX_MultiRangingData_t data;
  aspStage(ASP_RANGE_READ);
  rangeQueryStart=millis();
  status = rangeSensor.VL53L4CX_GetMultiRangingData(&data);
  aspCountSlowRead(millis()-rangeQueryStart);
  aspStage(ASP_IDLE);

  // IMPORTANT: the ST driver only performs its extended-range unwrap when it
  // internally sees exactly one object in consecutive frames. Filtering the
  // near crosstalk ghost here does not change NumberOfObjectsFound inside the
  // driver, so a persistent second object can prevent >~1.8 m unwrapping.
  bool foundValidTarget = false;
  uint16_t selectedMm = 0;
  uint8_t selectedStatus = VL53L4CX_RANGESTATUS_NONE;

  bool foundQuestionableTarget = false;
  uint16_t questionableMm = 0;

  // Slot 0 is also meaningful when NumberOfObjectsFound == 0: UM2923
  // specifies status 255 / 8191 mm for a valid measurement with no target.
  lastRangeStatus = (status == VL53L4CX_ERROR_NONE)
                        ? data.RangeData[0].RangeStatus
                        : VL53L4CX_RANGESTATUS_NONE;

  if (status == VL53L4CX_ERROR_NONE) {
    for (uint8_t i = 0; i < data.NumberOfObjectsFound; i++) {
      uint8_t rangeStatus = data.RangeData[i].RangeStatus;
      int16_t mm = data.RangeData[i].RangeMilliMeter;

      bool valid =
          rangeStatus == VL53L4CX_RANGESTATUS_RANGE_VALID ||
          rangeStatus == VL53L4CX_RANGESTATUS_RANGE_VALID_MERGED_PULSE;

      // This installation consistently reports a very-near optical return.
      // Ignore sub-5 cm values and retain the farthest usable target.
      if (valid && mm >= RANGE_MIN_VALID_MM && (uint16_t)mm > selectedMm) {
        selectedMm = (uint16_t)mm;
        selectedStatus = rangeStatus;
        foundValidTarget = true;
      }

      // ST defines SIGMA_FAIL as a noisy/high-uncertainty measurement. Keep a
      // plausible distance only as a "~" estimate. Do not invent distances
      // from SIGNAL_FAIL / status 12 / wrap failures, which ST says are not
      // reportable as valid ranges.
      if (rangeStatus == VL53L4CX_RANGESTATUS_SIGMA_FAIL &&
          mm >= RANGE_MIN_VALID_MM &&
          mm <= (int16_t)(RANGE_MAX_M * 1000.0f) &&
          (uint16_t)mm > questionableMm) {
        questionableMm = (uint16_t)mm;
        foundQuestionableTarget = true;
      }
    }
  }

  lastDistanceSampleTime = millis();
  distanceSampleSequence++;

  distanceQuestionable = false;
  questionableDistanceM = NAN;

  if (foundValidTarget) {
    cachedDistanceM = selectedMm / 1000.0f;
    lastRangeStatus = selectedStatus;

    // Only a genuinely valid range beyond the configured sensor limit is
    // called OUT OF RANGE. "No target" and weak/ambiguous returns are not.
    distanceOutOfRange =
        selectedStatus == VL53L4CX_RANGESTATUS_RANGE_VALID &&
        cachedDistanceM > RANGE_MAX_M;
    distanceReadingValid = !distanceOutOfRange;

    // ST says status 11 is a usable range formed from merged targets. Show it
    // locally as approximate while preserving the existing telemetry schema.
    if (selectedStatus ==
        VL53L4CX_RANGESTATUS_RANGE_VALID_MERGED_PULSE) {
      distanceQuestionable = true;
      questionableDistanceM = cachedDistanceM;
    }
  } else {
    cachedDistanceM = NAN;
    distanceReadingValid = false;
    distanceOutOfRange = false;

    if (foundQuestionableTarget) {
      distanceQuestionable = true;
      questionableDistanceM = questionableMm / 1000.0f;
      lastRangeStatus = VL53L4CX_RANGESTATUS_SIGMA_FAIL;
    }
  }

  VL53L4CX_Error restartStatus =
      rangeSensor.VL53L4CX_ClearInterruptAndStartMeasurement();

  if (restartStatus != VL53L4CX_ERROR_NONE) {
    range_connected = false;
  }

  // Passive diagnostics only. ST requires the result-read/interrupt-clear
  // handshake before the next ranging cycle can continue, so NEVER print or
  // otherwise do slow work before ClearInterruptAndStartMeasurement().
  // Leave all normal range selection, display state, RNG1 and EXT1 behavior
  // exactly as in the physically verified build.
  if (!foundValidTarget &&
      status == VL53L4CX_ERROR_NONE &&
      restartStatus == VL53L4CX_ERROR_NONE &&
      Serial &&
      now - lastRangeDiagnosticPrintTime >= RANGE_DIAG_PRINT_INTERVAL_MS) {
    lastRangeDiagnosticPrintTime = now;

    Serial.print("VL53L4CX DIAG objects=");
    Serial.print(data.NumberOfObjectsFound);

    // UM2923 specifies RangeData[0] = 8191 mm / status 255 when a valid
    // measurement contains no detected target, so report slot 0 even when the
    // object count is zero.
    uint8_t reportCount = data.NumberOfObjectsFound;
    if (reportCount == 0) reportCount = 1;
    if (reportCount > VL53L4CX_MAX_RANGE_RESULTS) {
      reportCount = VL53L4CX_MAX_RANGE_RESULTS;
    }

    for (uint8_t i = 0; i < reportCount; i++) {
      Serial.print(" [");
      Serial.print(i);
      Serial.print(" st=");
      Serial.print(data.RangeData[i].RangeStatus);
      Serial.print(" mm=");
      Serial.print(data.RangeData[i].RangeMilliMeter);
      Serial.print(" sig=");
      Serial.print((float)data.RangeData[i].SignalRateRtnMegaCps / 65536.0f, 4);
      Serial.print(" amb=");
      Serial.print((float)data.RangeData[i].AmbientRateRtnMegaCps / 65536.0f, 4);
      Serial.print(" sigma=");
      Serial.print((float)data.RangeData[i].SigmaMilliMeter / 65536.0f, 2);
      Serial.print(" ext=");
      Serial.print(data.RangeData[i].ExtendedRange);
      Serial.print("]");
    }
    Serial.println();
  }

  // No local thermal/range screen; quiet mode must not trigger redraws.
}


bool updateThermalTelemetry() {
  checkExternalSensors(false);

  if (!mlx_connected) {
    thermalReadingValid = false;
    return false;
  }

  unsigned long now = millis();

  // 061: Limit 400 kHz I2C to the MLX90640 frame read.
  // Other I2C sensors keep the previous 100 kHz operation. In particular,
  // all setup/recheck/other telemetry and measurement paths remain unchanged.
  Wire.setClock(400000UL);
  const unsigned long readStartMs = millis();
  aspStage(ASP_MLX_READ);
  const int thermalReadStatus = mlx.getFrame(mlxFrame);
  const unsigned long readDoneMs = millis();
  Wire.setClock(100000UL);
  aspStage(ASP_IDLE);
  aspCountSlowRead(readDoneMs-readStartMs);
  thermalDiagReadMs = readDoneMs - readStartMs;
  if (thermalReadStatus != 0) {
    aspCountI2cError();
    ++thermalDiagReadErrors;
    thermalReadingValid = false;
    return false;
  }

  // Adaptive recursive smoothing for the ASP display only. Small changes are
  // filtered for a steadier image, while larger temperature jumps are treated
  // as motion and are allowed through almost immediately.
  if (!mlxDisplayFrameInitialized) {
    for (int i = 0; i < 32 * 24; i++) {
      mlxDisplayFrame[i] = mlxFrame[i];
    }
    mlxDisplayFrameInitialized = true;
  } else {
    for (int i = 0; i < 32 * 24; i++) {
      float delta = fabsf(mlxFrame[i] - mlxDisplayFrame[i]);
      float alpha = (delta >= THERMAL_RECURSIVE_MOTION_DELTA_C)
                        ? THERMAL_RECURSIVE_ALPHA_MOTION
                        : THERMAL_RECURSIVE_ALPHA_STATIC;
      mlxDisplayFrame[i] =
          alpha * mlxFrame[i] +
          (1.0f - alpha) * mlxDisplayFrame[i];
    }
  }

  float minTemp = mlxFrame[0];
  float maxTemp = mlxFrame[0];
  for (int i = 1; i < 32 * 24; i++) {
    if (mlxFrame[i] < minTemp) minTemp = mlxFrame[i];
    if (mlxFrame[i] > maxTemp) maxTemp = mlxFrame[i];
  }

  // Average the four pixels around the center of the 32 x 24 image.
  thermalCenterC = (
      mlxFrame[11 * 32 + 15] + mlxFrame[11 * 32 + 16] +
      mlxFrame[12 * 32 + 15] + mlxFrame[12 * 32 + 16]
  ) * 0.25f;
  thermalMinC = minTemp;
  thermalMaxC = maxTemp;
  thermalReadingValid = true;
  lastThermalSampleTime = now;
  const unsigned long frameDoneMs = millis();
  thermalDiagProcessMs = frameDoneMs - readDoneMs;
  if(thermalDiagLastDoneMs)
    thermalDiagGapMs = frameDoneMs - thermalDiagLastDoneMs;
  thermalDiagLastDoneMs = frameDoneMs;
  thermalSampleSequence++;
  return true;
}

void displayExternalSensorStatus() {
  GFXcanvas16 *canvas = arcada.getCanvas();
  canvas->fillScreen(ARCADA_BLACK);
  drawCenteredStatusLine(canvas, "THERMAL + RANGE", 45, TITLE_COLOR);

  drawCenteredStatusLine(canvas,
                         mlx_connected ? "THERMAL: ONLINE" : "THERMAL: OFFLINE",
                         100,
                         mlx_connected ? __builtin_bswap16(ARCADA_GREEN) : TITLE_COLOR);
  drawCenteredStatusLine(canvas,
                         range_connected ? "DISTANCE: ONLINE" : "DISTANCE: OFFLINE",
                         135,
                         range_connected ? __builtin_bswap16(ARCADA_GREEN) : TITLE_COLOR);
}

void displayThermalDistance() {
  checkExternalSensors(false);
  serviceRangeSensor();

  if (!mlx_connected) {
    displayExternalSensorStatus();
    return;
  }

  // Thermal acquisition is owned by the single scheduler in loop(). This
  // display routine only renders the most recently completed camera frame.
  if (!thermalReadingValid) {
    displayExternalSensorStatus();
    return;
  }

  float minTemp = thermalMinC;
  float maxTemp = thermalMaxC;

  interpolateThermalImage(mlxDisplayFrame, 32, 24,
                          INTERPOLATED_WIDTH, INTERPOLATED_HEIGHT,
                          mlxInterpolatedFrame);

  GFXcanvas16 *canvas = arcada.getCanvas();

  // The CLUE display is 240x240. 48 rows divide evenly into 5px cells,
  // but 64 columns do not. Use integer pixel boundaries per column so the
  // mirrored thermal image covers the full width with no black strip.
  const int16_t cellHeight = ARCADA_TFT_HEIGHT / INTERPOLATED_HEIGHT;

  float temperatureSpan = maxTemp - minTemp;
  if (temperatureSpan < 0.01f) temperatureSpan = 0.01f;

  for (int y = 0; y < INTERPOLATED_HEIGHT; y++) {
    for (int x = 0; x < INTERPOLATED_WIDTH; x++) {
      float t = mlxInterpolatedFrame[y * INTERPOLATED_WIDTH + x];
      int pixelValue = (int)(((t - minTemp) / temperatureSpan) * 255.0f);
      pixelValue = constrain(pixelValue, 0, 255);
      uint16_t color = __builtin_bswap16(
          myColor565((uint8_t)pixelValue, 0, (uint8_t)(255 - pixelValue)));

      // Preserve the original horizontally mirrored thermal view.
      // Boundary math distributes 64 source columns across all 240 pixels
      // (3- or 4-pixel-wide cells) without floating-point scaling.
      int16_t mirroredX = INTERPOLATED_WIDTH - x - 1;
      int16_t drawX0 = (mirroredX * ARCADA_TFT_WIDTH) / INTERPOLATED_WIDTH;
      int16_t drawX1 = ((mirroredX + 1) * ARCADA_TFT_WIDTH) / INTERPOLATED_WIDTH;
      int16_t drawY = y * cellHeight;
      canvas->fillRect(drawX0, drawY, drawX1 - drawX0, cellHeight, color);
    }
  }

  // ASP combined Thermal / Distance view. Keep the thermal image live while
  // showing the numerical values required by the operator.
  char minLabel[24];
  char centerLabel[24];
  char maxLabel[24];
  snprintf(minLabel, sizeof(minLabel), "MIN %.1fC", minTemp);
  snprintf(centerLabel, sizeof(centerLabel), "CENTER %.1fC", thermalCenterC);
  snprintf(maxLabel, sizeof(maxLabel), "MAX %.1fC", maxTemp);

  const int yMin = 60;
  const int yCenter = 95;
  const int yMax = 130;
  const int yDistance = 165;

  drawCenteredStatusLine(canvas, minLabel, yMin, TITLE_COLOR);
  drawCenteredStatusLine(canvas, centerLabel, yCenter, TITLE_COLOR);
  drawCenteredStatusLine(canvas, maxLabel, yMax, TITLE_COLOR);

  if (distanceReadingValid && !distanceQuestionable) {
    char distanceLabel[24];
    snprintf(distanceLabel, sizeof(distanceLabel), "RANGE %.1fm", cachedDistanceM);
    drawCenteredStatusLine(canvas, distanceLabel, yDistance, TITLE_COLOR);
  } else if (distanceQuestionable) {
    char distanceLabel[24];
    snprintf(distanceLabel, sizeof(distanceLabel), "~%.1fm", questionableDistanceM);
    drawCenteredStatusLine(canvas, distanceLabel, yDistance, TITLE_COLOR);
  } else if (distanceOutOfRange) {
    drawCenteredStatusLine(canvas, "OUT OF RANGE", yDistance, TITLE_COLOR);
  } else if (lastRangeStatus == VL53L4CX_RANGESTATUS_SIGNAL_FAIL ||
             lastRangeStatus ==
                 VL53L4CX_RANGESTATUS_TARGET_PRESENT_LACK_OF_SIGNAL) {
    drawCenteredStatusLine(canvas, "WEAK TARGET", yDistance, TITLE_COLOR);
  } else if (lastRangeStatus == VL53L4CX_RANGESTATUS_OUTOFBOUNDS_FAIL ||
             lastRangeStatus == VL53L4CX_RANGESTATUS_WRAP_TARGET_FAIL) {
    drawCenteredStatusLine(canvas, "AT LIMIT", yDistance, TITLE_COLOR);
  } else if (lastRangeStatus == VL53L4CX_RANGESTATUS_NONE) {
    drawCenteredStatusLine(canvas, "NO TARGET", yDistance, TITLE_COLOR);
  } else {
    drawCenteredStatusLine(canvas, "RANGE ACQUIRING", yDistance, TITLE_COLOR);
  }
}

// ---------------- PSP UART Telemetry ----------------

void updateAudioTelemetry() {
  unsigned long now = millis();
  if (now - lastAudioUpdate < AUDIO_UPDATE_INTERVAL_MS) return;
  lastAudioUpdate = now;

  noInterrupts();
  uint64_t rawEnergy=audioEnergyZ;
  float weightedEnergy=audioEnergyA;
  uint32_t n=audioRmsSamples;
  audioEnergyZ=0;audioEnergyA=0;audioRmsSamples=0;
  audioWindowMin=32767;audioWindowMax=-32768;audioWindowHasData=false;
  interrupts();
  if(!n)return;
  const float zRms=sqrtf((float)((double)rawEnergy/(double)n));
  const float aRms=sqrtf(max(0.0f,weightedEnergy/(float)n));
  // Display-only reference level 100 + dBFS. A calibration offset is
  // mandatory before either reading can be called absolute dBA/dBZ SPL.
  currentDB=constrain(100.0f+20.0f*log10f(max(zRms,0.001f)/32768.0f),
    0.0f,140.0f);
  currentDBA=constrain(100.0f+20.0f*log10f(max(aRms,0.001f)/32768.0f),
    0.0f,140.0f);
  lastAudioSampleTime=now;
  audioSampleSequence++;
}

void sendPyPortalTelemetry() {
  // Legacy CLUE1 packet schema remains byte-for-byte compatible in field order.
  // Sensor values now come from shared caches wherever practical so UART
  // transmission does not trigger duplicate APDS/magnetometer/IMU I2C reads.
  updateColorCache(false);
  updateMotionCache(false);

  uint16_t red = colorReadingValid ? cachedColorRed : 0;
  uint16_t green = colorReadingValid ? cachedColorGreen : 0;
  uint16_t blue = colorReadingValid ? cachedColorBlue : 0;
  uint16_t clear = colorReadingValid ? cachedColorClear : 0;
  uint8_t proximity = cachedProximity;

  float temperatureC = NAN;
  float humidity = NAN;
  readAmbient(temperatureC, humidity);
  float pressurePa = bmp.readPressure();
  float altitudeM = bmp.readAltitude(1013.25);
  float lux = (float)clear * 0.1f;
  float heading = magneticReadingValid ? cachedMagHeadingDeg : NAN;
  float magneticField = magneticReadingValid ? cachedMagneticFieldUT : NAN;
  float accelX = orientationReadingValid ? cachedAccelX : NAN;
  float accelY = orientationReadingValid ? cachedAccelY : NAN;
  float accelZ = orientationReadingValid ? cachedAccelZ : NAN;

  // One complete newline-terminated record per second. The PSP only
  // needs the ASP TX line and a shared ground; no return wire is required.
  Serial1.print("CLUE1,");
  Serial1.print(telemetrySequence++); Serial1.print(',');
  Serial1.print(temperatureC, 2); Serial1.print(',');
  Serial1.print(humidity, 2); Serial1.print(',');
  Serial1.print(pressurePa, 0); Serial1.print(',');
  Serial1.print(altitudeM, 2); Serial1.print(',');
  Serial1.print(lux, 2); Serial1.print(',');
  Serial1.print(red); Serial1.print(',');
  Serial1.print(green); Serial1.print(',');
  Serial1.print(blue); Serial1.print(',');
  Serial1.print(clear); Serial1.print(',');
  Serial1.print(proximity); Serial1.print(',');
  Serial1.print(currentDB, 2); Serial1.print(',');
  Serial1.print(eco2_val); Serial1.print(',');
  Serial1.print(voc_val); Serial1.print(',');
  Serial1.print(heading, 2); Serial1.print(',');
  Serial1.print(magneticField, 2); Serial1.print(',');
  Serial1.print(accelX, 3); Serial1.print(',');
  Serial1.print(accelY, 3); Serial1.print(',');
  Serial1.print(accelZ, 3); Serial1.print(',');
  Serial1.print(currentMode); Serial1.print(',');
  Serial1.println(Bluefruit.Periph.connected() ? 1 : 0);
}

void updatePowerCellTelemetry(bool forceRead) {
  if (!powerCellConnected) {
    powerCellReadingValid = false;
    powerCellVoltage = NAN;
    powerCellPercent = NAN;
    return;
  }

  unsigned long now = millis();
  if (!forceRead && now - lastPowerCellSampleTime < POWER_CELL_SAMPLE_INTERVAL_MS) return;
  lastPowerCellSampleTime = now;

  float voltage = maxlipo.cellVoltage();
  float percent = maxlipo.cellPercent();
  if (isnan(voltage) || isnan(percent) || voltage <= 0.0f) {
    powerCellReadingValid = false;
    powerCellVoltage = NAN;
    powerCellPercent = NAN;
    return;
  }

  powerCellVoltage = voltage;
  powerCellPercent = percent;
  powerCellReadingValid = true;
}

// HWD1 is additive: legacy CLUE1 / SYS1 / EXT1 remain unchanged.
// Fields: SHT31,BMP280,APDS9960,LIS3MDL,LSM6DS33,PDM_MIC,GAS_BLE_RECENT.
// ASD1 is additive and never changes any existing UART record format.
// recovery_count,last_fault_stage,wdt_running,i2c_errors,slow_reads,
// thermal_read_errors,thermal_online,range_online
void sendAspDiagnosticsTelemetry(){
  if(!pyportalUartStarted)return;
  Serial1.print("ASD1,");
  Serial1.print(aspRecoveries);Serial1.print(',');
  Serial1.print(aspLastRestartWdt?(unsigned)aspLastFaultStage:0U);Serial1.print(',');
  Serial1.print(NRF_WDT->RUNSTATUS?1:0);Serial1.print(',');
  Serial1.print(aspI2cErrors);Serial1.print(',');
  Serial1.print(aspSlowReads);Serial1.print(',');
  Serial1.print(thermalDiagReadErrors);Serial1.print(',');
  Serial1.print(mlx_connected?1:0);Serial1.print(',');
  Serial1.println(range_connected?1:0);
}
void sendHardwareInventory(){
  if(!pyportalUartStarted)return;
  Serial1.print("HWD1,");
  Serial1.print(sht_connected?1:0);Serial1.print(',');
  Serial1.print(bmp_connected?1:0);Serial1.print(',');
  Serial1.print(apds_connected?1:0);Serial1.print(',');
  Serial1.print(mag_connected?1:0);Serial1.print(',');
  Serial1.print(imu_connected?1:0);Serial1.print(',');
  Serial1.print(pdm_connected?1:0);Serial1.print(',');
  Serial1.println(gasPacketReceivedAt &&
      millis()-gasPacketReceivedAt<10000UL?1:0);
}

void sendSystemTelemetry() {
  // Separate line keeps CLUE1 backward-compatible with the existing PSP.
  // Future PSP code can use this for its unchanged Home clock and SYSTEM health page.
  float internalTempC = sht.readTemperature();
  float internalHumidity = sht.readHumidity();
  // Send UTC-format marker immediately before the backward-compatible SYS1.
  bool utcValid=rtcClockValid();
  uint32_t rtcEpoch=utcValid?rtc.now().unixtime():0;
  Serial1.println("RTZ1,UTC");

  Serial1.print("SYS1,");
  Serial1.print(rtcEpoch); Serial1.print(',');
  Serial1.print(internalTempC, 2); Serial1.print(',');
  Serial1.print(internalHumidity, 2); Serial1.print(',');
  Serial1.print(aht_connected ? 1 : 0); Serial1.print(',');
  Serial1.print(utcValid ? 1 : 0); Serial1.print(',');
  Serial1.print(powerCellConnected ? 1 : 0); Serial1.print(',');
  Serial1.print(powerCellReadingValid ? powerCellPercent : -1.0f, 1); Serial1.print(',');
  Serial1.println(powerCellReadingValid ? powerCellVoltage : -1.0f, 3);
}

void sendExternalTelemetry() {
  // Keep extra sensors out of CLUE1 so the established Tricorder packet stays compatible.
  // 006 transmits the latest cached range/thermal values rather than blocking
  // the UI while a fresh sensor acquisition completes.
  checkExternalSensors(false);

  bool distanceValid = distanceReadingValid;
  // Keep EXT1's other sensor fields/schema unchanged; report thermal invalid
  // when the local thermal mode is not selected instead of stale temperatures.
  bool thermalValid = (currentMode == 2) && thermalReadingValid;

  // Keep Rev078 thermal quiet-only validity and range fields unchanged.
  // Four trailing EXT1 UV fields remain to preserve MaTouch parser positions.
  // LTR390 is no longer on this CLUE; UV will come from GPS ESP32-C6.
  Serial1.print("EXT1,");
  Serial1.print(range_connected ? 1 : 0); Serial1.print(',');
  Serial1.print(distanceValid ? cachedDistanceM : -1.0f, 2); Serial1.print(',');
  Serial1.print(mlx_connected ? 1 : 0); Serial1.print(',');
  Serial1.print(thermalValid ? 1 : 0); Serial1.print(',');
  Serial1.print(thermalValid ? thermalCenterC : -999.0f, 2); Serial1.print(',');
  Serial1.print(thermalValid ? thermalMinC : -999.0f, 2); Serial1.print(',');
  Serial1.print(thermalValid ? thermalMaxC : -999.0f, 2); Serial1.print(',');
  Serial1.print(0); Serial1.print(',');
  Serial1.print(0); Serial1.print(',');
  Serial1.print(0); Serial1.print(',');
  Serial1.println(-1.0f, 3);
}


void sendMagTelemetry() {
  if (!magneticReadingValid) return;
  Serial1.print("MAG1,");
  Serial1.print(lastMotionSampleTime); Serial1.print(',');
  Serial1.print(cachedMagX, 3); Serial1.print(',');
  Serial1.print(cachedMagY, 3); Serial1.print(',');
  Serial1.print(cachedMagZ, 3); Serial1.print(',');
  Serial1.print(cachedMagneticFieldUT, 3); Serial1.print(',');
  Serial1.println(cachedMagHeadingDeg, 2);
}

void sendOrientationTelemetry() {
  if (!orientationReadingValid) return;
  Serial1.print("ORI1,");
  Serial1.print(lastMotionSampleTime); Serial1.print(',');
  Serial1.print(cachedAccelX, 4); Serial1.print(',');
  Serial1.print(cachedAccelY, 4); Serial1.print(',');
  Serial1.println(cachedAccelZ, 4);
}

void sendColorTelemetry() {
  if (!colorReadingValid) return;
  Serial1.print("COL1,");
  Serial1.print(lastColorSampleTime); Serial1.print(',');
  Serial1.print(cachedColorRed); Serial1.print(',');
  Serial1.print(cachedColorGreen); Serial1.print(',');
  Serial1.print(cachedColorBlue); Serial1.print(',');
  Serial1.print(cachedColorClear); Serial1.print(',');
  Serial1.print(cachedProximity); Serial1.print(',');
  Serial1.println((float)cachedColorClear * 0.1f, 2);
}

void sendAudioTelemetry() {
  Serial1.print("AUD1,");
  Serial1.print(lastAudioSampleTime); Serial1.print(',');
  Serial1.print(currentDB, 2); Serial1.print(',');
  Serial1.println(currentDBA, 2);
}

// 052: Fixed-length hex encoding of 24 16-bit, signed PCM amplitude samples.
// Safe CSV line for the existing 192-byte ASP UART buffer on MaTouch.
void sendPcmPreview(){
  if(!pyportalUartStarted || !pdm_connected)return;
  unsigned long now=millis();
  if(now-lastPcmPacketTime<PCM_PREVIEW_INTERVAL_MS)return;
  int16_t snapshot[PCM_PREVIEW_SAMPLES];
  uint32_t seq=0;
  noInterrupts();
  seq=pcmPreviewSequence;
  if(seq!=lastPcmPacketSequence)
    for(int i=0;i<PCM_PREVIEW_SAMPLES;i++)snapshot[i]=pcmPreview[i];
  interrupts();
  if(seq==lastPcmPacketSequence)return;
  lastPcmPacketSequence=seq;lastPcmPacketTime=now;
  static const char hex[]="0123456789ABCDEF";
  char line[32+PCM_PREVIEW_SAMPLES*4];
  int n=snprintf(line,sizeof(line),"PCM1,%lu,",(unsigned long)seq);
  if(n<0 || n+(PCM_PREVIEW_SAMPLES*4)+2>(int)sizeof(line))return;
  for(int i=0;i<PCM_PREVIEW_SAMPLES;i++){
    uint16_t v=(uint16_t)snapshot[i];
    line[n++]=hex[(v>>12)&15];line[n++]=hex[(v>>8)&15];
    line[n++]=hex[(v>>4)&15]; line[n++]=hex[v&15];
  }
  line[n++]='\n';line[n]=0;
  Serial1.write((const uint8_t*)line,n);
}

void sendDistanceTelemetry() {
  Serial1.print("RNG1,");
  Serial1.print(lastDistanceSampleTime); Serial1.print(',');
  Serial1.print(distanceReadingValid ? 1 : 0); Serial1.print(',');
  Serial1.println(distanceReadingValid ? cachedDistanceM : -1.0f, 3);
}

// 053: Full 32x24 thermal image in 24 small 32-pixel TFR1 packets.
// Each pixel is a signed, 0.1 C unit encoded as 4 hex digits.
// The existing THM1 center/min/max packet is unchanged.
// 054: Keep each thermal transfer intact, even when the MLX90640
// produces a newer image while UART transmission is still in progress.
// Snapshot the 32x24 smoothed frame in 0.1 C units; background thermal
// acquisition and all numeric telemetry continue normally.
// 055: 8-bit thermal image stream with per-frame temperature calibration.
// Full CLUE measurements (THM1/RNG1) stay uncompressed for scientific scans.
// At 115200 baud this reduces each thermal frame from ~3.4 KB to ~1.9 KB.
// 255 marks an invalid pixel; values 0..254 span [base, base+span] deci C.
void sendThermalFrameChunk(){
  if(!pyportalUartStarted)return;

  static uint8_t transferPixels[32*24];
  static uint32_t transferSequence=0;
  static uint32_t lastQueuedSequence=0;
  static uint8_t transferRow=24;
  static int16_t frameBaseDeciC=0;
  static int16_t frameSpanDeciC=1;

  if(transferRow>=24){
    // Only begin a new image from a valid camera reading. An image
    // already underway must finish even if a later MLX90640 read fails.
    if(!mlx_connected || !thermalReadingValid ||
       !mlxDisplayFrameInitialized)return;
    // Only start a new frame after the previous frame has finished.
    if(thermalSampleSequence==lastQueuedSequence)return;
    transferSequence=thermalSampleSequence;
    lastQueuedSequence=transferSequence;

    long minDeci=32767, maxDeci=-32767;
    for(int i=0;i<32*24;i++){
      float c=mlxDisplayFrame[i];
      if(!isfinite(c))continue;
      long deci=lroundf(c*10.0f);
      if(deci<minDeci)minDeci=deci;
      if(deci>maxDeci)maxDeci=deci;
    }
    if(maxDeci<minDeci)return;
    if(minDeci<-32767)minDeci=-32767;
    if(minDeci>32766)minDeci=32766;
    long span=max(1L,maxDeci-minDeci);
    if(span>32767)span=32767;
    frameBaseDeciC=(int16_t)minDeci;
    frameSpanDeciC=(int16_t)span;
    for(int i=0;i<32*24;i++){
      float c=mlxDisplayFrame[i];
      if(!isfinite(c)){transferPixels[i]=255;continue;}
      long delta=lroundf(c*10.0f)-minDeci;
      long q=(delta*254L+span/2L)/span;
      if(q<0)q=0;
      if(q>254)q=254;
      transferPixels[i]=(uint8_t)q;
    }
    transferRow=0;
  }

  static const char hex[]="0123456789ABCDEF";
  // 057: The MaTouch measured ~10 seconds from the first image row to
  // completion, while drawing took only 35 ms. Limiting output to two rows
  // per CLUE loop required TWELVE busy passes per image. Ship all 24 rows
  // once per sampled frame instead. A compact frame is roughly 2 KB:
  // ~0.2 s of UART time at 115200 baud. Preserve the normal AUD1/PCM1,
  // HWD1, BLE, and science channels between camera frame transfers.
  // The MaTouch's 4096-byte RX buffer absorbs this one-frame burst.
  const unsigned long burstStartMs=millis();
  for(uint8_t burst=0;burst<24 && transferRow<24;burst++){
    char line[136];
    int n=snprintf(line,sizeof(line),"TFR2,%lu,%u,%d,%d,",
                   (unsigned long)transferSequence,
                   (unsigned)transferRow,
                   (int)frameBaseDeciC,(int)frameSpanDeciC);
    if(n<=0 || n+65>(int)sizeof(line))return;
    for(int j=0;j<32;j++){
      const uint8_t v=transferPixels[transferRow*32+j];
      line[n++]=hex[(v>>4)&15];
      line[n++]=hex[v&15];
    }
    line[n++]='\n';
    Serial1.write((const uint8_t*)line,n);
    ++transferRow;
  }
  thermalDiagTxMs=millis()-burstStartMs; // UART write/queue time, not wire time
}

void sendThermalTelemetry() {
  Serial1.print("THM1,");
  Serial1.print(lastThermalSampleTime); Serial1.print(',');
  Serial1.print(thermalReadingValid ? 1 : 0); Serial1.print(',');
  Serial1.print(thermalReadingValid ? thermalCenterC : -999.0f, 3); Serial1.print(',');
  Serial1.print(thermalReadingValid ? thermalMinC : -999.0f, 3); Serial1.print(',');
  Serial1.println(thermalReadingValid ? thermalMaxC : -999.0f, 3);
}

void sendFastSensorTelemetry() {
  if (!pyportalUartStarted) return;

  unsigned long now = millis();

  if (now - lastMagPacketTime >= MAG_PACKET_INTERVAL_MS) {
    lastMagPacketTime = now;
    updateMotionCache(false);
    sendMagTelemetry();
  }

  if (now - lastOriPacketTime >= ORI_PACKET_INTERVAL_MS) {
    lastOriPacketTime = now;
    updateMotionCache(false);
    sendOrientationTelemetry();
  }

  if (now - lastColorPacketTime >= COLOR_PACKET_INTERVAL_MS) {
    lastColorPacketTime = now;
    updateColorCache(false);
    sendColorTelemetry();
  }

  if (audioSampleSequence != lastAudioPacketSequence &&
      now - lastAudioPacketTime >= AUDIO_PACKET_INTERVAL_MS) {
    lastAudioPacketTime = now;
    lastAudioPacketSequence = audioSampleSequence;
    sendAudioTelemetry();
  }

  // Preview is retained for the on-screen oscilloscope.
  sendPcmPreview();
  // Continuous compressed audio for optional real recordings on MaTouch.
  sendAdpcmBlocks();

  if (distanceSampleSequence != lastDistancePacketSequence) {
    lastDistancePacketSequence = distanceSampleSequence;
    sendDistanceTelemetry();
  }

  // Thermal acquisition is scheduled once in loop(). UART simply publishes
  // each newly completed cached frame; it never initiates a camera read.
  if (currentMode == 2) {
    if (thermalSampleSequence != lastThermalPacketSequence) {
      lastThermalPacketSequence = thermalSampleSequence;
      sendThermalTelemetry();
    }
    // Complete-frame previews are also transmitted only in THERMAL QUIET.
    sendThermalFrameChunk();
  }
  // Optional 2-second diagnostic packet; all existing packet schemas retained.
  const unsigned long diagNowMs=millis();
  if(currentMode == 2 && diagNowMs-lastThermalDiagPacketTime>=2000UL){
    lastThermalDiagPacketTime=diagNowMs;
    Serial1.print("THD1,");
    Serial1.print(thermalDiagReadMs); Serial1.print(',');
    Serial1.print(thermalDiagProcessMs); Serial1.print(',');
    Serial1.print(thermalDiagGapMs); Serial1.print(',');
    Serial1.print(thermalDiagTxMs); Serial1.print(',');
    Serial1.println(thermalDiagReadErrors);
  }
}

// ---------------- Callback Functions for BLE ----------------

void parseGasDigit(char c) {
  static char gasBuf[11];
  static uint8_t gasIndex = 0;

  if (c >= '0' && c <= '9') {
    gasBuf[gasIndex++] = c;

    if (gasIndex >= 10) {
      gasBuf[10] = '\0';

      eco2_val = 10000 * (gasBuf[0] - '0') +
                 1000  * (gasBuf[1] - '0') +
                 100   * (gasBuf[2] - '0') +
                 10    * (gasBuf[3] - '0') +
                         (gasBuf[4] - '0');

      voc_val  = 10000 * (gasBuf[5] - '0') +
                 1000  * (gasBuf[6] - '0') +
                 100   * (gasBuf[7] - '0') +
                 10    * (gasBuf[8] - '0') +
                         (gasBuf[9] - '0');

      // The gas probe is a separate BLE sender. Silence means STANDBY,
      // not hardware missing; the link is fresh only after a valid packet.
      gasPacketReceivedAt=millis();
      Serial.print("Gas packet received: ");
      Serial.println(gasBuf);

      gasIndex = 0;
    }
  } else {
    gasIndex = 0;
  }
}

void processBleUartInput() {
  while (bleuart.available()) {
    char c = (char)bleuart.read();
    parseGasDigit(c);
  }
}

void connect_callback(uint16_t conn_handle) {
  BLEConnection* connection = Bluefruit.Connection(conn_handle);
  char peer_name[32] = { 0 };

  if (connection) {
    connection->getPeerName(peer_name, sizeof(peer_name));
  }

  Serial.print("BLE central connected");
  if (peer_name[0]) {
    Serial.print(": ");
    Serial.println(peer_name);
  } else {
    Serial.println();
  }
}

void disconnect_callback(uint16_t conn_handle, uint8_t reason) {
  (void)conn_handle;
  Serial.print("BLE central disconnected, reason = ");
  Serial.println(reason);
}

// GPS Rev005 emits a nonconnectable advertisement named TR460UTC + 10
// decimal UTC epoch digits. Only use it to recover an invalid local RTC.
// Require two forward-progressing timestamps from the same BLE address.
// No I2C work in the BLE callback; all RTC writes happen in the main loop.
static volatile uint32_t gpsRtcMailbox=0;
static volatile uint32_t gpsRtcMailboxAt=0;
static uint32_t gpsRtcPrevious=0,gpsRtcPreviousAt=0;
static uint8_t gpsRtcPreviousPeer[6]={};
static bool gpsRtcScanAttempted=false;
static uint32_t gpsRtcScanAt=0;
static bool gpsRtcStatusChecked=false,gpsRtcValidCached=false;
static uint32_t gpsRtcStatusAt=0,gpsRtcLastRecovery=0;
static bool gpsRtcRecoveredThisBoot=false,gpsRtcHistorySaved=false;
static const char gpsRtcHistoryPath[]="/tr460_rtc.dat";
static bool gpsRtcEpochValid(uint32_t epoch){
  return epoch>=1704067200UL && epoch<4102444800UL;
}
static void gpsRtcLoadHistory(){
  // Bluefruit already initializes InternalFS for BLE bonds. Reuse its
  // mounted filesystem; never format it or retry mounts in the science loop.
  Adafruit_LittleFS_Namespace::File f(InternalFS);
  if(!f.open(gpsRtcHistoryPath,Adafruit_LittleFS_Namespace::FILE_O_READ))return;
  uint32_t record[3]={};
  const bool ok=f.size()==sizeof(record)&&f.read(record,sizeof(record))==sizeof(record);
  f.close();
  if(ok&&record[0]==0x52544335UL&&record[2]==~record[1]&&gpsRtcEpochValid(record[1])){
    gpsRtcLastRecovery=record[1];gpsRtcHistorySaved=true;
  }
}
static void gpsRtcSaveHistory(uint32_t epoch){
  // One flash write only on verified recovery. Failed storage is nonfatal.
  Adafruit_LittleFS_Namespace::File f(InternalFS);
  gpsRtcHistorySaved=false;
  if(!f.open(gpsRtcHistoryPath,Adafruit_LittleFS_Namespace::FILE_O_WRITE))return;
  const uint32_t record[3]={0x52544335UL,epoch,~epoch};
  bool ok=f.seek(0)&&f.write(reinterpret_cast<const uint8_t*>(record),sizeof(record))==sizeof(record);
  if(ok&&f.size()>sizeof(record))ok=f.truncate(sizeof(record));
  f.close();
  if(!ok)return;
  if(f.open(gpsRtcHistoryPath,Adafruit_LittleFS_Namespace::FILE_O_READ)){
    uint32_t check[3]={};
    gpsRtcHistorySaved=f.size()==sizeof(check)&&f.read(check,sizeof(check))==sizeof(check)&&
                        !memcmp(check,record,sizeof(check));
    f.close();
  }
}
static const char *gpsRtcStatusText(){
  if(!rtc_connected)return "OFFLINE";
  if(!gpsRtcStatusChecked)return "CHECKING";
  if(!gpsRtcValidCached)return "GPS SEARCH";
  return gpsRtcRecoveredThisBoot?"GPS RECOVERED":"VALID";
}
static void gpsRtcScanCallback(ble_gap_evt_adv_report_t *report){
  uint8_t raw[32]={};
  uint8_t n=Bluefruit.Scanner.parseReportByType(report,
      BLE_GAP_AD_TYPE_COMPLETE_LOCAL_NAME,raw,sizeof(raw));
  if(n==18 && !memcmp(raw,"TR460UTC",8)){
    uint64_t epoch=0;bool valid=true;
    for(int i=8;i<18;i++){
      if(raw[i]<'0'||raw[i]>'9'){valid=false;break;}
      epoch=epoch*10+(raw[i]-'0');
    }
    if(valid && epoch>=1704067200ULL && epoch<4102444800ULL){
      const uint32_t now=millis(),value=(uint32_t)epoch;
      const bool same=!memcmp(gpsRtcPreviousPeer,report->peer_addr.addr,6);
      if(!same || !gpsRtcPrevious || now-gpsRtcPreviousAt>12000UL ||
         value<gpsRtcPrevious || value-gpsRtcPrevious>12){
        gpsRtcPrevious=value;gpsRtcPreviousAt=now;
        memcpy(gpsRtcPreviousPeer,report->peer_addr.addr,6);
      }else if(value>gpsRtcPrevious){
        uint32_t elapsed=now-gpsRtcPreviousAt,step=(value-gpsRtcPrevious)*1000UL;
        if(elapsed+2000UL>=step && elapsed<=step+2000UL){
          gpsRtcMailboxAt=now;gpsRtcMailbox=value;
        }
        gpsRtcPrevious=value;gpsRtcPreviousAt=now;
      }
    }
  }
  Bluefruit.Scanner.resume();
}
static void gpsRtcService(){
  // Only refresh status once a second; no extra BLE scan with valid RTC.
  if(!rtc_connected)return;
  uint32_t now=millis();
  if(!gpsRtcStatusChecked||now-gpsRtcStatusAt>=1000UL){
    gpsRtcStatusChecked=true;gpsRtcStatusAt=now;
    gpsRtcValidCached=rtcClockValid();
    if(!gpsRtcValidCached)gpsRtcRecoveredThisBoot=false;
    else if(Bluefruit.Scanner.isRunning())Bluefruit.Scanner.stop();
  }
  if(gpsRtcValidCached){gpsRtcMailbox=0;return;}
  if(gpsRtcMailbox){
    uint32_t candidate=gpsRtcMailbox,received=gpsRtcMailboxAt;
    gpsRtcMailbox=0;
    if(!rtcClockValid() && now-received<=3000UL){
      DateTime value(candidate+(now-received)/1000UL);
      if(value.isValid() && value.year()>=2024 && value.year()<=2099){
        rtc.adjust(value);rtc.start();
        if(rtcClockValid()){
          int32_t difference=(int32_t)(rtc.now().unixtime()-value.unixtime());
          if(difference>=-2&&difference<=2){
            gpsRtcValidCached=true;gpsRtcRecoveredThisBoot=true;
            gpsRtcLastRecovery=rtc.now().unixtime();
            Bluefruit.Scanner.stop();
            gpsRtcSaveHistory(gpsRtcLastRecovery);
            Serial.println("RTC recovered from GPS UTC BLE beacon");
            Serial.println(gpsRtcHistorySaved?"RTC recovery timestamp stored":"RTC recovery timestamp RAM ONLY");
            printRtcUtc();return;
          }
        }
      }
    }
  }
  if(gpsRtcScanAttempted && now-gpsRtcScanAt<60000UL)return;
  gpsRtcScanAttempted=true;gpsRtcScanAt=now;
  gpsRtcPrevious=0;gpsRtcMailbox=0;
  // 35-second window spans the GPS's 30-second beacon cycle.
  // Passive 25% scan duty cycle; no connection or gas UART changes.
  if(!Bluefruit.Scanner.isRunning()){
    Serial.println("RTC invalid: listening for GPS UTC");
    Bluefruit.Scanner.start(35);
  }
}
void startBleUartPeripheral() {
  Bluefruit.begin(1, 1);
  Bluefruit.Scanner.setRxCallback(gpsRtcScanCallback);
  Bluefruit.Scanner.useActiveScan(false);
  Bluefruit.Scanner.setIntervalMS(200,50);
  Bluefruit.Scanner.restartOnDisconnect(false);
  Bluefruit.setName("CLUE GAS RX");
  Bluefruit.setConnLedInterval(250);

  Bluefruit.Periph.setConnectCallback(connect_callback);
  Bluefruit.Periph.setDisconnectCallback(disconnect_callback);

  bleuart.begin();

  Bluefruit.Advertising.clearData();
  Bluefruit.ScanResponse.clearData();

  Bluefruit.Advertising.addFlags(BLE_GAP_ADV_FLAGS_LE_ONLY_GENERAL_DISC_MODE);
  Bluefruit.Advertising.addTxPower();
  Bluefruit.Advertising.addService(bleuart);

  Bluefruit.ScanResponse.addName();

  Bluefruit.Advertising.restartOnDisconnect(true);
  Bluefruit.Advertising.setInterval(32, 244);
  Bluefruit.Advertising.setFastTimeout(30);
  Bluefruit.Advertising.start(0);

  Serial.println("ASP BLE UART peripheral advertising");
}

// 080: Round-bezel-safe diagnostics (visual layout only).
// Center each complete label/value line in the visible circular viewport.
// Rev082: retain all nine readings and add captured reset cause (10 compact rows).
static void drawAspDiagRow(GFXcanvas16 *canvas, int y,
                           const char *label, const char *value,
                           uint16_t valueColor) {
  // Standard 5x7 Adafruit_GFX font occupies 6 pixels per character at size 1.
  const int widthPx = (int)(strlen(label) + strlen(value)) * 6;
  const int x = (ARCADA_TFT_WIDTH - widthPx) / 2;
  canvas->setCursor(x, y);
  canvas->setTextColor(COLOR_WHITE);
  canvas->print(label);
  canvas->setTextColor(valueColor);
  canvas->print(value);
}

// The original square layout was clipped by the round ASP bezel.
// Body rows now stay in the central, readable portion of the 240x240 display.
void displayAspDiagnostics() {
  GFXcanvas16 *canvas = arcada.getCanvas();
  canvas->fillScreen(ARCADA_BLACK);
  canvas->setTextWrap(false);

  canvas->setTextSize(2);
  canvas->setTextColor(TITLE_COLOR);
  const char *heading = "DIAGNOSTICS";
  const int headingWidthPx = (int)strlen(heading) * 12;
  canvas->setCursor((ARCADA_TFT_WIDTH - headingWidthPx) / 2, 33);
  canvas->print(heading);
  canvas->drawFastHLine(45, 51, 150, TITLE_COLOR);

  canvas->setTextSize(1);
  drawAspDiagRow(canvas, 57, "THERMAL: ",
                 mlx_connected ? "ONLINE" : "OFFLINE",
                 mlx_connected ? PLOT_GREEN : PLOT_RED);
  drawAspDiagRow(canvas, 68, "RANGE: ",
                 range_connected ? "ONLINE" : "OFFLINE",
                 range_connected ? PLOT_GREEN : PLOT_RED);

  char value[32];
  snprintf(value, sizeof(value), "%lu", (unsigned long)aspI2cErrors);
  drawAspDiagRow(canvas, 81, "I2C ERRORS: ", value, COLOR_WHITE);
  snprintf(value, sizeof(value), "%lu", (unsigned long)thermalDiagReadErrors);
  drawAspDiagRow(canvas, 94, "THERM FAIL: ", value, COLOR_WHITE);
  snprintf(value, sizeof(value), "%lu", (unsigned long)aspSlowReads);
  drawAspDiagRow(canvas, 107, "SLOW I2C: ", value, COLOR_WHITE);
  snprintf(value, sizeof(value), "%lu", (unsigned long)aspRecoveries);
  drawAspDiagRow(canvas, 120, "RECOVERIES: ", value, COLOR_WHITE);
  const bool wdtRunning=NRF_WDT->RUNSTATUS!=0;
  const bool wdtSleepRun=(NRF_WDT->CONFIG&1UL)!=0;
  const char *wdtStatus=!wdtRunning?"OFF":
    aspWatchdogEnabled?(wdtSleepRun?"ARMED / RUN":"ARMED / PAUSE"):
    (wdtSleepRun?"EXT / RUN":"EXT / PAUSE");
  drawAspDiagRow(canvas, 133, "WATCHDOG: ", wdtStatus,
                 wdtRunning&&wdtSleepRun?PLOT_GREEN:PLOT_RED);
  drawAspDiagRow(canvas, 146, "LAST FAULT: ",
                 aspLastRestartWdt ? aspStageName(aspLastFaultStage) : "NONE",
                 aspLastRestartWdt ? PLOT_RED : COLOR_WHITE);
  snprintf(value,sizeof(value),"%s %lX",aspResetName(aspResetReason),(unsigned long)aspResetReason);
  drawAspDiagRow(canvas, 159, "RESET: ", value, COLOR_WHITE);
  snprintf(value, sizeof(value), "%lu min",
           (unsigned long)(millis() / 60000UL));
  drawAspDiagRow(canvas, 172, "UPTIME: ", value, COLOR_WHITE);
  drawAspDiagRow(canvas, 185, "RTC: ", gpsRtcStatusText(),
                 !rtc_connected?PLOT_RED:gpsRtcValidCached?PLOT_GREEN:TITLE_COLOR);
  if(gpsRtcLastRecovery){
    const DateTime d(gpsRtcLastRecovery);
    // Narrow bottom row fits the circular bezel. UTC, minute resolution.
    snprintf(value,sizeof(value),"%02u%02u%02u %02u:%02uZ%s",
      (unsigned)(d.year()%100),(unsigned)d.month(),(unsigned)d.day(),
      (unsigned)d.hour(),(unsigned)d.minute(),gpsRtcHistorySaved?"":"*");
    drawAspDiagRow(canvas, 198, "GPS ", value, COLOR_WHITE);
  }else drawAspDiagRow(canvas, 198, "GPS SET: ", "NEVER", COLOR_WHITE);
}

// ---------------- Static instruction screens (Rev083) ----------------
// Display only: retain all sensor scheduling, illumination and telemetry.
void displayLambdaInstructions() {
  GFXcanvas16 *canvas = arcada.getCanvas();
  canvas->fillScreen(ARCADA_BLACK);
  canvas->setTextWrap(false);
  drawCenteredStatusLine(canvas, "LAMBDA", 34, TITLE_COLOR);
  canvas->drawFastHLine(45, 55, 150, TITLE_COLOR);
  drawCenteredStatusLine(canvas, "Place object", 70, COLOR_WHITE);
  drawCenteredStatusLine(canvas, "near sensor.", 88, COLOR_WHITE);
  drawCenteredStatusLine(canvas, "Light activates", 113, COLOR_WHITE);
  drawCenteredStatusLine(canvas, "automatically.", 131, COLOR_WHITE);
  drawCenteredStatusLine(canvas, "Press SAVE on", 157, COLOR_WHITE);
  drawCenteredStatusLine(canvas, "PSP to record", 175, COLOR_WHITE);
  drawCenteredStatusLine(canvas, "scan.", 193, COLOR_WHITE);
}

// Mode 2 draws once on entry; thermal acquisition remains independent.
void displayThermalInstructions() {
  GFXcanvas16 *canvas = arcada.getCanvas();
  canvas->fillScreen(ARCADA_BLACK);
  canvas->setTextWrap(false);
  drawCenteredStatusLine(canvas, "THERMAL /", 30, TITLE_COLOR);
  drawCenteredStatusLine(canvas, "DISTANCE", 49, TITLE_COLOR);
  canvas->drawFastHLine(45, 70, 150, TITLE_COLOR);
  drawCenteredStatusLine(canvas, "Keep this mode", 82, COLOR_WHITE);
  drawCenteredStatusLine(canvas, "selected for", 100, COLOR_WHITE);
  drawCenteredStatusLine(canvas, "thermal imaging.", 118, COLOR_WHITE);
  drawCenteredStatusLine(canvas, "View readings", 147, COLOR_WHITE);
  drawCenteredStatusLine(canvas, "on the PSP.", 165, COLOR_WHITE);
  drawCenteredStatusLine(canvas, "SAVE on PSP.", 185, COLOR_WHITE);
}

// ---------------- Fast Mode Transition ----------------
void showModeTransition() {
  GFXcanvas16 *canvas = arcada.getCanvas();
  canvas->fillScreen(ARCADA_BLACK);

  // Mode 2: static instructions once on entry; no repeated screen redraws.
  // Buttons continue to work, so RIGHT/LEFT can return to MOIRE/LAMBDA.
  if (currentMode == 2) {
    displayThermalInstructions();
    arcada.blitFrameBuffer(0, 0, false, true);
    return;
  }
  if(currentMode==3){
    displayAspDiagnostics();
    arcada.blitFrameBuffer(0,0,false,true);
    return;
  }
  const char *label = currentMode == 1 ? "LAMBDA" : "MOIRE";
  drawCenteredStatusLine(canvas, label, ARCADA_TFT_HEIGHT / 2 - 8, TITLE_COLOR);
  arcada.blitFrameBuffer(0, 0, false, true);
}

// ---------------- Setup and Main Loop ----------------

void setup() {
  Serial.begin(115200);
  aspLoadResetRecord();
  Serial.println("ASP tricorder sensor head starting");
  Serial.println("PSP telemetry will start after a 5-second boot delay");

  if (!arcada.arcadaBegin()) {
    Serial.println("Arcada OFFLINE");
    while (1) delay(10);
  }
  arcada.displayBegin();
  arcada.setBacklight(255);
  if (!arcada.createFrameBuffer(ARCADA_TFT_WIDTH, ARCADA_TFT_HEIGHT)) {
    Serial.println("Framebuffer OFFLINE");
    while (1) delay(10);
  }

  bmp_connected=bmp.begin();
  if (!bmp_connected) Serial.println("BMP280 OFFLINE");
  sht_connected=sht.begin(0x44);
  if (!sht_connected) Serial.println("SHT31 OFFLINE");
  apds_connected = apds.begin();
  if (!apds_connected) {
    Serial.println("APDS9960 OFFLINE");
  } else {
    apds.enableColor(true);
    apds.enableProximity(true);
  }

  mag_connected = mag.begin_I2C();
  if (!mag_connected) Serial.println("Magnetometer OFFLINE");

  imu_connected = lsm6ds33.begin_I2C();
  if (!imu_connected) Serial.println("LSM6DS33 OFFLINE");

  checkAHT(true);
  if (aht_connected) updateAmbientReading(true);

rtc_connected = rtc.begin();

if (rtc_connected) {
  Serial.println("PCF8523 RTC ONLINE");

  rtc.start();

  // The RTC may still contain old Eastern wall time after this flash.
  Serial.println("UTC RTC setup required once. Type RTC HELP via USB.");
  printRtcUtc();

} else {
  Serial.println("PCF8523 RTC OFFLINE");
}

  powerCellConnected = maxlipo.begin();
  if (powerCellConnected) {
    Serial.println("MAX17048 POWER CELL ONLINE");
    updatePowerCellTelemetry(true);
  } else {
    Serial.println("MAX17048 POWER CELL OFFLINE");
  }

  PDM.onReceive(onPDMdata);
  pdm_connected=PDM.begin(1, 16000);
  if (!pdm_connected) Serial.println("Microphone OFFLINE");

  startBleUartPeripheral();
  gpsRtcLoadHistory();

  pinMode(WHITE_LED, OUTPUT);
  digitalWrite(WHITE_LED, LOW);
  pinMode(BUZZER_PIN, OUTPUT);

  redBuffer.clear();
  greenBuffer.clear();
  blueBuffer.clear();
  lastSampleTime = millis();

  // Rev070: after an actual watchdog reset, show the fault report
  // automatically rather than waiting for unresponsive LEFT/RIGHT buttons.
  // A normal cold boot or manually requested reset still starts at MOIRE.
  currentMode = aspLastRestartWdt ? 3 : 0;
  Serial.print("Startup display: ");
  Serial.println(aspLastRestartWdt ? "ASP DIAGNOSTICS (WATCHDOG RECOVERY)"
                                  : "MOIRE");
  Serial.println("Modes:");
  Serial.println(" 0 = Moire");
  Serial.println(" 1 = Lambda / Color");
  Serial.println(" Thermal + Range: background telemetry only");
  Serial.println(" 2 = Thermal Quiet");
  Serial.println(" 3 = ASP Diagnostics");

  checkExternalSensors(true);
  Serial.println(mlx_connected ? "MLX90640 ONLINE" : "MLX90640 OFFLINE");
  Serial.println(range_connected ? "VL53L4CX RANGE ONLINE" : "VL53L4CX RANGE OFFLINE");

  globalWidth = arcada.getCanvas()->width();
  globalHeight = arcada.getCanvas()->height();
  globalCx = globalWidth / 2;
  globalCy = globalHeight / 2;
  globalMaxR = sqrt(globalWidth * globalWidth + globalHeight * globalHeight);
  globalAngleStep = 360.0f / NUM_RADIAL_LINES;

  // Precompute both radial-grid orientations once at startup. The bottom grid
  // intentionally preserves the original swapped sin/cos orientation, while
  // the top grid preserves its original cos/sin orientation.
  for (int i = 0; i < NUM_RADIAL_LINES; i++) {
    float angleRad = (i * globalAngleStep) * DEG2RAD;
    bottomDirX[i] = sinf(angleRad);
    bottomDirY[i] = cosf(angleRad);
    topDirX[i] = cosf(angleRad);
    topDirY[i] = sinf(angleRad);
  }

  radialSegmentCount = 0;
  for (int r = 0; r < globalMaxR && radialSegmentCount < MAX_RADIAL_SEGMENTS; r += RADIAL_LINE_STEP) {
    float t = (float)r / globalMaxR;
    radialSegmentR[radialSegmentCount] = r;
    radialSegmentThickness[radialSegmentCount] =
        RADIAL_LINE_CENTER_THICKNESS +
        (int)((RADIAL_LINE_EDGE_THICKNESS - RADIAL_LINE_CENTER_THICKNESS) * t);
    radialSegmentCount++;
  }
  // Start only after all sensor/BLE/display initialization has finished.
  // A failed setup remains visibly/serially diagnosable rather than
  // getting trapped in a watchdog reboot cycle.
  aspStartWatchdog();
  if (aspLastRestartWdt) {
    // Draw immediately after initialization so the recovery count and
    // suspected stalled stage are visible even before telemetry resumes.
    // Keep the normal 1 Hz diagnostics refresh from loop().
    showModeTransition();
    prevMode = currentMode;
    displayDirty = false;
    lastDisplayRenderTime = millis();
  }
}

void loop() {
  serviceRtcUsb();
  // Keep D1/TX inactive during power-up, then start telemetry after both boards boot.
  if (!pyportalUartStarted && millis() >= PYPORTAL_UART_START_DELAY_MS) {
    Serial1.begin(PYPORTAL_BAUD);
    pyportalUartStarted = true;
    lastTelemetryTime = millis();
    Serial.println("PSP telemetry active on CLUE D1/TX at 230400 baud");
  }

  // ----------------------------------------------------------------------
  // PRIORITY 1: BUTTONS
  // Poll before any sensor acquisition or rendering. If the operator changes
  // modes, acknowledge it on-screen immediately and skip the rest of this
  // loop pass so no housekeeping job can delay visible navigation feedback.
  // ----------------------------------------------------------------------
  arcada.readButtons();
  uint8_t buttons = arcada.justPressedButtons();
  bool modeChanged = false;

  if (buttons) buttonChirp();

  if (buttons & ARCADA_BUTTONMASK_RIGHT) {
    currentMode++;
    if (currentMode > 3) currentMode = 0;
    digitalWrite(WHITE_LED, LOW);
    modeChanged = true;
  }

  if (buttons & ARCADA_BUTTONMASK_LEFT) {
    currentMode--;
    if (currentMode < 0) currentMode = 3;
    digitalWrite(WHITE_LED, LOW);
    modeChanged = true;
  }

  if (buttons & ARCADA_BUTTONMASK_UP) {
    int16_t brightness = min(255, arcada.getBacklight() + 25);
    arcada.setBacklight(brightness, true);
  }

  if (buttons & ARCADA_BUTTONMASK_DOWN) {
    int16_t brightness = max(25, arcada.getBacklight() - 25);
    arcada.setBacklight(brightness, true);
  }

  if (modeChanged) {
    prevMode = currentMode;
    displayDirty = true;
    lastDisplayRenderTime = 0;
    showModeTransition();
    aspStage(ASP_IDLE);
    aspFeedWatchdog();
    yield();
    return;
  }

  if (currentMode != prevMode) {
    prevMode = currentMode;
    displayDirty = true;
  }

  // ----------------------------------------------------------------------
  // PRIORITY 2: ACTIVE DISPLAY DATA
  // ----------------------------------------------------------------------
  // Read only what the current local display needs before rendering. All
  // unrelated sensor/telemetry work is deferred until after the screen update.
  if(currentMode==0){
    aspStage(ASP_OTHER_I2C);updateMotionCache(false);aspStage(ASP_IDLE);
  }
  if(currentMode==1){
    aspStage(ASP_OTHER_I2C);updateColorCache(false);aspStage(ASP_IDLE);
  }

  uint32_t now = millis();

  // ----------------------------------------------------------------------
  // SINGLE THERMAL ACQUISITION SCHEDULER
  // ----------------------------------------------------------------------
  // Exactly one place is allowed to request a new MLX90640 frame. The local
  // display and PSP UART both consume that same completed cached frame, so
  // their timers cannot drift in and out of phase.
  // MLX90640 getFrame() is blocking. Only acquire in the THERMAL QUIET
  // mode so MOIRE, LAMBDA and ASP DIAGNOSTICS remain responsive.
  // Other sensor reads and their UART telemetry remain active in all modes.
  if (currentMode == 2 &&
      now - lastThermalServiceTime >= THERMAL_ACTIVE_SAMPLE_INTERVAL_MS) {
    lastThermalServiceTime = now;
    updateThermalTelemetry();
  }

  // LAMBDA display consumes the shared APDS cache. It never initiates a
  // blocking sensor transaction; each new color conversion is pushed once.
  if (currentMode == 1 && now - lastSampleTime >= DELAY_PER_SAMPLE) {
    lastSampleTime = now;

    #define PROX_THRESHOLD 50
    digitalWrite(WHITE_LED, cachedProximity > PROX_THRESHOLD ? HIGH : LOW);

    if (colorReadingValid && colorSampleSequence != lastLambdaColorSequence) {
      lastLambdaColorSequence = colorSampleSequence;
      redBuffer.push((float)cachedColorRed);
      greenBuffer.push((float)cachedColorGreen);
      blueBuffer.push((float)cachedColorBlue);
      // Rev078 LAMBDA is a static instruction page; don't repaint for RGB data.
    }
  }

  // ----------------------------------------------------------------------
  // PRIORITY 3: RATE-LIMITED DISPLAY RENDERING
  // ----------------------------------------------------------------------
  // Quiet thermal mode: the mode transition drew static instructions.
  // No framebuffer processing/blits until the operator leaves mode 2.
  if (currentMode == 2) {
    displayDirty = false;
    lastDisplayRenderTime = millis();
  }

  bool rendered = false;
  unsigned long renderInterval = MOIRE_RENDER_INTERVAL_MS;
  if (currentMode == 1) renderInterval = COLOR_RENDER_INTERVAL_MS;
  if (currentMode == 3) renderInterval = 1000UL;


  bool renderDue = (currentMode != 2) && displayDirty;
  // Instruction-only LAMBDA page needs repainting only on mode entry.
  if (currentMode != 2 && currentMode != 1 &&
      now - lastDisplayRenderTime >= renderInterval) {
    renderDue = true;
  }

  if (renderDue) {
    if (currentMode == 0) {
      rendered = displayRadialMoire();
    } else if (currentMode == 1) {
      displayLambdaInstructions();
      rendered = true;
    } else if(currentMode==3){
      displayAspDiagnostics();
      rendered=true;
    }

    displayDirty = false;
    lastDisplayRenderTime = millis();
  }

  if (rendered) {
    arcada.blitFrameBuffer(0, 0, false, true);
  }

  // ----------------------------------------------------------------------
  // PRIORITY 4: BACKGROUND SERVICES + FAST UART
  // ----------------------------------------------------------------------
  // The local display has already had its turn. These jobs may now use the
  // remainder of the loop without making LAMBDA wait behind them.
  updateAudioTelemetry();
  processBleUartInput();
  aspStage(ASP_OTHER_I2C);
  gpsRtcService();
  updateAmbientReading(false);
  updatePowerCellTelemetry(false);
  aspStage(ASP_IDLE);
  aspStage(ASP_RANGE_READ);
  serviceRangeSensor();
  aspStage(ASP_IDLE);
  processBleUartInput();
  aspStage(ASP_UART_WRITE);
  sendFastSensorTelemetry();
  aspStage(ASP_IDLE);

  // ----------------------------------------------------------------------
  // PRIORITY 5: LEGACY 1 Hz UART TELEMETRY
  // CLUE1/SYS1/EXT1 remain for compatibility while 007 also sends the
  // sensor-specific high-rate records above. External telemetry uses
  // the latest caches so transmission does not initiate a blocking LiDAR wait.
  // ----------------------------------------------------------------------
  if (pyportalUartStarted && millis() - lastTelemetryTime >= TELEMETRY_INTERVAL_MS) {
    lastTelemetryTime = millis();

    aspStage(ASP_UART_WRITE);
    sendPyPortalTelemetry();
    sendSystemTelemetry();
    sendExternalTelemetry();
    sendHardwareInventory();
    sendAspDiagnosticsTelemetry();
    aspStage(ASP_IDLE);
  }

  // If any I2C/UART call above wedges, this point is not reached and WDT
  // resets the CLUE after ~15 s, retaining the last active stage.
  aspStage(ASP_IDLE);
  aspFeedWatchdog();
  yield();
}
