// Tricorder ASP Sensor Head - Revision 067
// Final adaptive thermal filter: stronger stationary smoothing, rapid motion response.
// Sensor measurements remain raw. 230400-baud UART pairs with MaTouch 064.
// THERMAL QUIET mode remains selectable; all data formats unchanged.
// New third mode: THERMAL QUIET. CLUE display is black (no repeated paint/blit).
// Thermal acquisition, sensor sampling, BLE, audio, and UART telemetry remain active.
// Moire/Lambda behavior retained from revision 064.
// Local pages: MOIRE and LAMBDA only. Thermal/Range telemetry still active.
// 25 Hz burst PCM waveform preview (24 signed 16-bit samples); AUD1 unchanged.

// Adds MAX17048 power-cell telemetry on the ASP I2C chain. Retains the 50 Hz
// acoustic telemetry target, 10 m LiDAR validity limit, and OUT OF RANGE display.

#define ARDUINO_BLE_SKIP_BOARD_CHECK
#include <bluefruit.h>

#include <Arduino.h>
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
#include <Adafruit_LTR390.h>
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
uint32_t lastUvPacketSequence = 0;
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

// ---------------- External UV Sensor ----------------
Adafruit_LTR390 ltr = Adafruit_LTR390();
bool ltr_connected = false;
bool uvReadingValid = false;
uint32_t uvRaw = 0;
float uvIndex = NAN;
unsigned long lastUvReportTime = 0;
unsigned long lastUvSampleTime = 0;
uint32_t uvSampleSequence = 0;
#define UV_REPORT_INTERVAL_MS 1000UL
#define UV_RAW_MAX 1048575UL  // LTR390 UVS output is 20-bit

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
void sendUVTelemetry();
void updateAudioTelemetry();
void updatePowerCellTelemetry(bool forceRead = false);
void checkAHT(bool forceCheck = false);
void updateAmbientReading(bool forceRead = false);
bool readAmbient(float &temperatureC, float &humidityPercent);
float calibratedMagHeading(float magneticX, float magneticY);
void checkExternalSensors(bool forceCheck = false);
void serviceRangeSensor();
bool updateThermalTelemetry();
void updateUVSensor();
void updateColorCache(bool forceRead = false);
void updateMotionCache(bool forceRead = false);
void showModeTransition();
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
float currentDB = 0.0f;  // Retained in the UART packet schema for the PSP AUDIO page.
unsigned long lastAudioUpdate = 0;
unsigned long lastAudioSampleTime = 0;
uint32_t audioSampleSequence = 0;
#define AUDIO_UPDATE_INTERVAL_MS 20UL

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
  }
  audioWindowHasData = true;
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
  aht_connected = aht.begin();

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
  aht.getEvent(&humidityEvent, &tempEvent);

  if (isnan(tempEvent.temperature) || isnan(humidityEvent.relative_humidity)) {
    aht_connected = false;
    ambientReadingValid = false;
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

// ---------------- LTR390 UV ----------------
void updateUVSensor() {
  if (!ltr_connected) {
    uvReadingValid = false;
    return;
  }

  if (!ltr.newDataAvailable()) return;

  uint32_t candidateRaw = ltr.readUVS();
  unsigned long now = millis();

  // LTR390 UVS data is a 20-bit measurement. Any value above 0xFFFFF
  // is an impossible/corrupt read and must never be transmitted or saved.
  if (candidateRaw > UV_RAW_MAX) {
    uvReadingValid = false;
    lastUvSampleTime = now;
    uvSampleSequence++;
    Serial.print("LTR390 rejected invalid UV raw: ");
    Serial.println(candidateRaw);
    return;
  }

  uvRaw = candidateRaw;

  // With 20-bit resolution and 18x gain, Adafruit's UVI conversion uses
  // approximately 2300 counts per UV Index.
  uvIndex = uvRaw / 2300.0f;
  uvReadingValid = true;

  lastUvSampleTime = now;
  uvSampleSequence++;
  if (now - lastUvReportTime >= UV_REPORT_INTERVAL_MS) {
    lastUvReportTime = now;
    Serial.print("LTR390 UV raw: ");
    Serial.print(uvRaw);
    Serial.print("  UVI: ");
    Serial.println(uvIndex, 2);
  }
}

// ---------------- Thermal Camera + Distance ----------------
bool i2cDevicePresent(uint8_t address) {
  Wire.beginTransmission(address);
  return Wire.endTransmission() == 0;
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
  VL53L4CX_Error status =
      rangeSensor.VL53L4CX_GetMeasurementDataReady(&newDataReady);

  if (status != VL53L4CX_ERROR_NONE) {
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
  status = rangeSensor.VL53L4CX_GetMultiRangingData(&data);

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
  const int thermalReadStatus = mlx.getFrame(mlxFrame);
  const unsigned long readDoneMs = millis();
  Wire.setClock(100000UL);
  thermalDiagReadMs = readDoneMs - readStartMs;
  if (thermalReadStatus != 0) {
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
  bool hasData = audioWindowHasData;
  int16_t localMin = audioWindowMin;
  int16_t localMax = audioWindowMax;
  audioWindowMin = 32767;
  audioWindowMax = -32768;
  audioWindowHasData = false;
  interrupts();

  if (!hasData) return;
  int32_t amplitude = (int32_t)localMax - (int32_t)localMin;
  if (amplitude < 1) amplitude = 1;
  currentDB = 25.0f * log10((double)amplitude);
  lastAudioSampleTime = now;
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
  uint32_t rtcEpoch = rtc_connected ? rtc.now().unixtime() : 0;

  Serial1.print("SYS1,");
  Serial1.print(rtcEpoch); Serial1.print(',');
  Serial1.print(internalTempC, 2); Serial1.print(',');
  Serial1.print(internalHumidity, 2); Serial1.print(',');
  Serial1.print(aht_connected ? 1 : 0); Serial1.print(',');
  Serial1.print(rtc_connected ? 1 : 0); Serial1.print(',');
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
  bool thermalValid = thermalReadingValid;

  // Keep the existing distance + thermal fields in the same positions so the
  // current Tricorder parser remains backward-compatible. UV is appended.
  Serial1.print("EXT1,");
  Serial1.print(range_connected ? 1 : 0); Serial1.print(',');
  Serial1.print(distanceValid ? cachedDistanceM : -1.0f, 2); Serial1.print(',');
  Serial1.print(mlx_connected ? 1 : 0); Serial1.print(',');
  Serial1.print(thermalValid ? 1 : 0); Serial1.print(',');
  Serial1.print(thermalValid ? thermalCenterC : -999.0f, 2); Serial1.print(',');
  Serial1.print(thermalValid ? thermalMinC : -999.0f, 2); Serial1.print(',');
  Serial1.print(thermalValid ? thermalMaxC : -999.0f, 2); Serial1.print(',');
  Serial1.print(ltr_connected ? 1 : 0); Serial1.print(',');
  Serial1.print(uvReadingValid ? 1 : 0); Serial1.print(',');
  Serial1.print(uvReadingValid ? uvRaw : 0); Serial1.print(',');
  Serial1.println(uvReadingValid ? uvIndex : -1.0f, 3);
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
  Serial1.println(currentDB, 2);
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

void sendUVTelemetry() {
  Serial1.print("UV1,");
  Serial1.print(lastUvSampleTime); Serial1.print(',');
  Serial1.print(uvReadingValid ? 1 : 0); Serial1.print(',');
  Serial1.print(uvReadingValid ? uvRaw : 0); Serial1.print(',');
  Serial1.println(uvReadingValid ? uvIndex : -1.0f, 3);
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

  // Preview has its own throttle; AUD1 science data retains its existing rate.
  sendPcmPreview();

  if (distanceSampleSequence != lastDistancePacketSequence) {
    lastDistancePacketSequence = distanceSampleSequence;
    sendDistanceTelemetry();
  }

  if (uvSampleSequence != lastUvPacketSequence) {
    lastUvPacketSequence = uvSampleSequence;
    sendUVTelemetry();
  }

  // Thermal acquisition is scheduled once in loop(). UART simply publishes
  // each newly completed cached frame; it never initiates a camera read.
  if (thermalSampleSequence != lastThermalPacketSequence) {
    lastThermalPacketSequence = thermalSampleSequence;
    sendThermalTelemetry();
  }
  // Ship the whole compact image immediately after fast sensor packets.
  // This is intentionally one bounded burst per acquired camera frame.
  sendThermalFrameChunk();
  // Optional 2-second diagnostic packet; all existing packet schemas retained.
  const unsigned long diagNowMs=millis();
  if(diagNowMs-lastThermalDiagPacketTime>=2000UL){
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

void startBleUartPeripheral() {
  Bluefruit.begin(1, 0);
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

// ---------------- Fast Mode Transition ----------------
void showModeTransition() {
  GFXcanvas16 *canvas = arcada.getCanvas();
  canvas->fillScreen(ARCADA_BLACK);

  // New mode 2: blank display once on entry; no repeated screen redraws.
  // Buttons continue to work, so RIGHT/LEFT can return to MOIRE/LAMBDA.
  if (currentMode == 2) {
    arcada.blitFrameBuffer(0, 0, false, true);
    return;
  }
  const char *label = currentMode == 1 ? "LAMBDA" : "MOIRE";
  drawCenteredStatusLine(canvas, label, ARCADA_TFT_HEIGHT / 2 - 8, TITLE_COLOR);
  arcada.blitFrameBuffer(0, 0, false, true);
}

// ---------------- Setup and Main Loop ----------------

void setup() {
  Serial.begin(115200);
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

  ltr_connected = ltr.begin();
  if (ltr_connected) {
    ltr.setMode(LTR390_MODE_UVS);
    ltr.setGain(LTR390_GAIN_18);
    ltr.setResolution(LTR390_RESOLUTION_20BIT);
    Serial.println("LTR390 UV ONLINE");
  } else {
    Serial.println("LTR390 UV OFFLINE");
  }

rtc_connected = rtc.begin();

if (rtc_connected) {
  Serial.println("PCF8523 RTC ONLINE");

  rtc.start();

  // TEMPORARY - uncomment this ONCE to set the clock
  // rtc.adjust(DateTime(2026, 9, 10, 10, 30, 0));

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

  pinMode(WHITE_LED, OUTPUT);
  digitalWrite(WHITE_LED, LOW);
  pinMode(BUZZER_PIN, OUTPUT);

  redBuffer.clear();
  greenBuffer.clear();
  blueBuffer.clear();
  lastSampleTime = millis();

  currentMode = 0;
  Serial.println("Modes:");
  Serial.println(" 0 = Moire");
  Serial.println(" 1 = Lambda / Color");
  Serial.println(" Thermal + Range: background telemetry only");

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
}

void loop() {
  // Keep D1/TX inactive during power-up, then start telemetry after both boards boot.
  if (!pyportalUartStarted && millis() >= PYPORTAL_UART_START_DELAY_MS) {
    Serial1.begin(PYPORTAL_BAUD);
    pyportalUartStarted = true;
    lastTelemetryTime = millis();
    Serial.println("PSP telemetry active on CLUE D1/TX at 115200 baud");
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
    if (currentMode > 2) currentMode = 0;
    digitalWrite(WHITE_LED, LOW);
    modeChanged = true;
  }

  if (buttons & ARCADA_BUTTONMASK_LEFT) {
    currentMode--;
    if (currentMode < 0) currentMode = 2;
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
  if (currentMode == 0) updateMotionCache(false);
  if (currentMode == 1) updateColorCache(false);

  uint32_t now = millis();

  // ----------------------------------------------------------------------
  // SINGLE THERMAL ACQUISITION SCHEDULER
  // ----------------------------------------------------------------------
  // Exactly one place is allowed to request a new MLX90640 frame. The local
  // display and PSP UART both consume that same completed cached frame, so
  // their timers cannot drift in and out of phase.
  // In THERMAL QUIET mode (2), keep all thermal/background science telemetry.
  unsigned long thermalSampleInterval=THERMAL_BACKGROUND_SAMPLE_INTERVAL_MS;

  if (now - lastThermalServiceTime >= thermalSampleInterval) {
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
      displayDirty = true;
    }
  }

  // ----------------------------------------------------------------------
  // PRIORITY 3: RATE-LIMITED DISPLAY RENDERING
  // ----------------------------------------------------------------------
  // Quiet thermal mode: the mode transition already cleared the CLUE to
  // black. No framebuffer processing/blits until the operator leaves mode 2.
  if (currentMode == 2) {
    displayDirty = false;
    lastDisplayRenderTime = millis();
  }

  bool rendered = false;
  unsigned long renderInterval = MOIRE_RENDER_INTERVAL_MS;
  if (currentMode == 1) renderInterval = COLOR_RENDER_INTERVAL_MS;


  bool renderDue = (currentMode != 2) && displayDirty;
  if (currentMode != 2 && now - lastDisplayRenderTime >= renderInterval) {
    renderDue = true;
  }

  if (renderDue) {
    if (currentMode == 0) {
      rendered = displayRadialMoire();
    } else if (currentMode == 1) {
      plotColorBuffer(arcada.getCanvas(), redBuffer, greenBuffer, blueBuffer, "LAMBDA");
      rendered = true;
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
  updateAmbientReading(false);
  updatePowerCellTelemetry(false);
  updateUVSensor();
  serviceRangeSensor();
  processBleUartInput();
  sendFastSensorTelemetry();

  // ----------------------------------------------------------------------
  // PRIORITY 5: LEGACY 1 Hz UART TELEMETRY
  // CLUE1/SYS1/EXT1 remain for compatibility while 007 also sends the
  // sensor-specific high-rate records above. External telemetry uses
  // the latest caches so transmission does not initiate a blocking LiDAR wait.
  // ----------------------------------------------------------------------
  if (pyportalUartStarted && millis() - lastTelemetryTime >= TELEMETRY_INTERVAL_MS) {
    lastTelemetryTime = millis();

    sendPyPortalTelemetry();
    sendSystemTelemetry();
    sendExternalTelemetry();
    sendHardwareInventory();
  }

  yield();
}
