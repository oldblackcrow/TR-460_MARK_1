/*
  TR-460 XIAO ESP32-C6 -- live PA1010D GPS + STEMMA QT OLED + ESP-NOW
  C6 Rev003: add the LTR390 UV sensor to the existing PA1010D/OLED bus.
  Rev002 GPS, OLED presentation and ESP-NOW GPS format stay unchanged.

  Wiring (3.3 V I2C):
    XIAO D4 / GPIO22 -> STEMMA QT SDA (blue)
    XIAO D5 / GPIO23 -> STEMMA QT SCL (yellow)
    XIAO 3V3 -> STEMMA QT red; XIAO GND -> STEMMA QT black
    OLED, PA1010D and LTR390 share the same bus via STEMMA QT cables.
    LTR390 UV: I2C 0x53 (no multiplexer needed; addresses are distinct).

  Hardware, confirmed from original QT Py CircuitPython sketch:
    SSD1306 OLED: 128x64, I2C 0x3D
    PA1010D GPS: I2C 0x10; RMC + GGA; 1 Hz

  Arduino libraries (install via Library Manager):
    Adafruit GPS Library
    Adafruit SSD1306
    Adafruit GFX Library (plus any prompted dependencies)
    Adafruit LTR390 Library

  MaTouch Rev134+ GPS protocol (unchanged):
    TR460_GPS,seq=N,lat=...,lon=...,fix=0|1
  MaTouch Rev137 UV packet (sent separately, never packed into GPS message):
    TR460_UV,seq=N,online=0|1,valid=0|1,raw=N
  Valid=1 means a fresh 20-bit UV measurement. Raw counts are calibrated
  into UVI on MaTouch, preserving its existing UV calibration settings.
  Sends automatically once per second on ESP-NOW channel 1. A valid GPS fix
  is required for fix=1; missing, invalid, or stale GPS reports fix=0.
  The older test-only TR460_GPS_TEST packet is never sent by this sketch.
  Type 's' in the C6 Serial Monitor (115200 baud) for an immediate live send.

  Only one-way C6 -> MaTouch reporting is used. ESP_OK from esp_now_send()
  confirms queueing, NOT reception; verify the MaTouch Serial Monitor.
*/

#include <Arduino.h>
#include <Wire.h>
#include <WiFi.h>
#include <esp_now.h>
#include <esp_wifi.h>
#include <Adafruit_GPS.h>
#include <Adafruit_GFX.h>
#include <Adafruit_SSD1306.h>
#include <Adafruit_LTR390.h>
#include <cmath>
#include <cstdio>
#include <cstring>

namespace {
constexpr int kSdaPin = 22;  // XIAO ESP32-C6 D4
constexpr int kSclPin = 23;  // XIAO ESP32-C6 D5
constexpr uint8_t kGpsAddress = 0x10;
constexpr uint8_t kOledAddress = 0x3D;
constexpr uint8_t kUvAddress = 0x53;
constexpr uint8_t kEspNowChannel = 1;
constexpr uint32_t kUpdateIntervalMs = 1000;
constexpr uint32_t kFixFreshnessMs = 4000;
constexpr uint32_t kUvReadIntervalMs = 250;
constexpr uint32_t kUvProbeIntervalMs = 5000;
constexpr uint32_t kUvSampleFreshMs = 5000;
constexpr uint32_t kUvStaggerMs = 250;
constexpr uint32_t kUvRawMax = 1048575UL;
constexpr uint8_t kBroadcastAddress[6] = {
  0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF
};

Adafruit_GPS gps(&Wire);
Adafruit_SSD1306 oled(128, 64, &Wire, -1);
Adafruit_LTR390 ltr;

bool gpsOnline = false;
bool oledOnline = false;
bool radioOnline = false;
bool haveRecentPosition = false;
uint32_t lastPositionMs = 0;
uint32_t lastUpdateMs = 0;
uint32_t sequence = 0;
uint32_t uvSequence = 0;
uint32_t uvRaw = 0;
bool uvOnline = false, uvValid = false;
uint32_t lastUvSampleMs = 0, lastUvReadMs = 0;
uint32_t lastUvProbeMs = 0, lastUvSendMs = 0;

bool probeI2c(uint8_t address) {
  Wire.beginTransmission(address);
  return Wire.endTransmission() == 0;
}

bool coordinatesValid() {
  const double latitude = gps.latitudeDegrees;
  const double longitude = gps.longitudeDegrees;
  return std::isfinite(latitude) && std::isfinite(longitude) &&
         latitude >= -90.0 && latitude <= 90.0 &&
         longitude >= -180.0 && longitude <= 180.0;
}

bool freshFix() {
  return gpsOnline && haveRecentPosition && gps.fix &&
         (uint32_t)(millis() - lastPositionMs) <= kFixFreshnessMs &&
         coordinatesValid();
}

// Gregorian date helpers, ported from the original QT Py OLED sketch.
// Eastern daylight time: second Sunday in March 07:00 UTC through
// first Sunday in November 06:00 UTC; otherwise Eastern standard time.
int daysInMonth(int month, int year) {
  if (month == 2) {
    const bool leap = year % 4 == 0 &&
                      (year % 100 != 0 || year % 400 == 0);
    return leap ? 29 : 28;
  }
  if (month == 4 || month == 6 || month == 9 || month == 11) return 30;
  return 31;
}

int weekdayMondayZero(int year, int month, int day) {
  if (month < 3) { --year; month += 12; }
  const int k = year % 100, j = year / 100;
  const int h = (day + (13 * (month + 1)) / 5 +
                 k + k / 4 + j / 4 + 5 * j) % 7;
  return (h + 5) % 7;
}

uint64_t dateKey(int y, int mo, int d, int h, int mi, int s) {
  return (((((uint64_t)y * 100 + mo) * 100 + d) * 100 + h) *
          100 + mi) * 100 + s;
}

void localDateTime(char *out, size_t capacity) {
  if (capacity == 0) return;
  snprintf(out, capacity, "--/--/---- --:--:--");
  if (!freshFix()) return;

  int y = 2000 + gps.year;
  int mo = gps.month, d = gps.day;
  int h = gps.hour, mi = gps.minute, s = gps.seconds;
  if (y < 2020 || y > 2099 || mo < 1 || mo > 12 ||
      d < 1 || d > daysInMonth(mo, y) ||
      h > 23 || mi > 59 || s > 60) return;

  const int firstMarchSunday =
      1 + (6 - weekdayMondayZero(y, 3, 1)) % 7;
  const int secondMarchSunday = firstMarchSunday + 7;
  const int firstNovemberSunday =
      1 + (6 - weekdayMondayZero(y, 11, 1)) % 7;
  const uint64_t now = dateKey(y, mo, d, h, mi, s);
  const bool daylight =
      now >= dateKey(y, 3, secondMarchSunday, 7, 0, 0) &&
      now < dateKey(y, 11, firstNovemberSunday, 6, 0, 0);
  h += daylight ? -4 : -5;

  if (h < 0) {
    h += 24;
    --d;
    if (d == 0) {
      --mo;
      if (mo == 0) { mo = 12; --y; }
      d = daysInMonth(mo, y);
    }
  }
  snprintf(out, capacity, "%02d/%02d/%04d %02d:%02d:%02d",
           mo, d, y, h, mi, s);
}

void drawOled() {
  if (!oledOnline) return;

  oled.clearDisplay();
  oled.drawRect(0, 0, 128, 64, SSD1306_WHITE);
  oled.setTextSize(1);
  oled.setTextColor(SSD1306_WHITE);

  char line[32];
  oled.setCursor(4, 3);
  if (!gpsOnline) {
    oled.print("GPS I2C OFFLINE");
  } else if (freshFix()) {
    snprintf(line, sizeof(line), "GPS FIX %02u SAT",
             (unsigned)gps.satellites);
    oled.print(line);
  } else {
    snprintf(line, sizeof(line), "GPS SEARCH %02u SAT",
             (unsigned)gps.satellites);
    oled.print(line);
  }

  localDateTime(line, sizeof(line));
  oled.setCursor(4, 16);
  oled.print(line);
  oled.setCursor(4, 29);
  if (freshFix()) {
    snprintf(line, sizeof(line), "Lat: %.6f", (double)gps.latitudeDegrees);
  } else {
    snprintf(line, sizeof(line), "Lat: --.------");
  }
  oled.print(line);

  oled.setCursor(4, 41);
  if (freshFix()) {
    snprintf(line, sizeof(line), "Lon: %.6f", (double)gps.longitudeDegrees);
  } else {
    snprintf(line, sizeof(line), "Lon: --.------");
  }
  oled.print(line);

  oled.setCursor(4, 53);
  if (freshFix()) {
    snprintf(line, sizeof(line), "Alt: %.1f m", (double)gps.altitude);
  } else {
    snprintf(line, sizeof(line), "Alt: ----.- m");
  }
  oled.print(line);
  oled.display();
}

void readGps() {
  if (!gpsOnline) return;
  // Service GPS continuously; don't delay a full second between NMEA reads.
  for (int i = 0; i < 96; ++i) {
    const char character = gps.read();
    if (!character) break;
    if (!gps.newNMEAreceived()) continue;

    char *sentence = gps.lastNMEA();
    if (!gps.parse(sentence)) continue;

    if (!gps.fix) {
      haveRecentPosition = false;
    } else if (coordinatesValid()) {
      haveRecentPosition = true;
      lastPositionMs = millis();
    }
  }
}

bool startRadio() {
  WiFi.mode(WIFI_STA);
  WiFi.disconnect();
  const esp_err_t channelResult =
      esp_wifi_set_channel(kEspNowChannel, WIFI_SECOND_CHAN_NONE);
  if (channelResult != ESP_OK) {
    Serial.printf("ERROR: ESP-NOW channel setup: %d\n",
                  (int)channelResult);
    return false;
  }
  if (esp_now_init() != ESP_OK) {
    Serial.println("ERROR: ESP-NOW initialization failed");
    return false;
  }

  esp_now_peer_info_t broadcastPeer = {};
  memcpy(broadcastPeer.peer_addr, kBroadcastAddress,
         sizeof(kBroadcastAddress));
  broadcastPeer.channel = kEspNowChannel;
  broadcastPeer.ifidx = WIFI_IF_STA;
  broadcastPeer.encrypt = false;

  if (esp_now_add_peer(&broadcastPeer) != ESP_OK) {
    Serial.println("ERROR: ESP-NOW broadcast peer setup failed");
    esp_now_deinit();
    return false;
  }
  Serial.print("ESP-NOW ready; C6 MAC: ");
  Serial.println(WiFi.macAddress());
  Serial.printf("ESP-NOW channel: %u\n", (unsigned)kEspNowChannel);
  return true;
}

void sendGpsPacket(const char *reason) {
  const bool valid = freshFix();
  const double latitude = valid ? gps.latitudeDegrees : 0.0;
  const double longitude = valid ? gps.longitudeDegrees : 0.0;
  char packet[112];
  const int n = snprintf(packet, sizeof(packet),
                         "TR460_GPS,seq=%lu,lat=%.6f,lon=%.6f,fix=%u",
                         (unsigned long)++sequence, latitude, longitude,
                         (unsigned)(valid ? 1 : 0));
  if (n <= 0 || (size_t)n >= sizeof(packet)) {
    Serial.println("ERROR: GPS packet formatting failed");
    return;
  }
  Serial.printf("%s: %s\n", reason, packet);
  if (!radioOnline) {
    Serial.println("ESP-NOW offline; nothing transmitted");
    return;
  }

  const esp_err_t result =
      esp_now_send(kBroadcastAddress, (const uint8_t *)packet, (size_t)n + 1);
  if (result != ESP_OK) {
    Serial.printf("ERROR: ESP-NOW send queue failed: %d\n", (int)result);
  }
}


// One shared I2C bus: no additional GPIOs, mux selection or bus instance.
// Never change the OLED or PA1010D initialization while probing LTR390.
void uvProbe() {
  const bool present = probeI2c(kUvAddress);
  if (!present) {
    if (uvOnline) Serial.println("LTR390 UV disconnected");
    uvOnline = false;
    uvValid = false;
    return;
  }
  if (!uvOnline) {
    if (!ltr.begin()) {
      Serial.println("LTR390 UV detected but initialization failed");
      uvValid = false;
      return;
    }
    ltr.setMode(LTR390_MODE_UVS);
    ltr.setGain(LTR390_GAIN_18);
    ltr.setResolution(LTR390_RESOLUTION_20BIT);
    uvOnline = true;
    uvValid = false;
    Serial.println("LTR390 UV ONLINE at 0x53");
  }
}

void uvService() {
  const uint32_t now = millis();
  if ((uint32_t)(now - lastUvProbeMs) >= kUvProbeIntervalMs) {
    lastUvProbeMs = now;
    uvProbe();
  }
  if (!uvOnline) return;
  if ((uint32_t)(now - lastUvReadMs) >= kUvReadIntervalMs) {
    lastUvReadMs = now;
    if (ltr.newDataAvailable()) {
      const uint32_t raw = ltr.readUVS();
      if (raw <= kUvRawMax) {
        uvRaw = raw;
        uvValid = true;
        lastUvSampleMs = millis();
      } else {
        uvValid = false;
        Serial.printf("LTR390 rejected out-of-range 20-bit raw: %lu\n",
                      (unsigned long)raw);
      }
    }
  }
  if (!lastUvSampleMs ||
      (uint32_t)(millis() - lastUvSampleMs) > kUvSampleFreshMs)
    uvValid = false;
}

void sendUvPacket(const char *reason) {
  const bool valid = uvOnline && uvValid && lastUvSampleMs &&
                     (uint32_t)(millis() - lastUvSampleMs) <= kUvSampleFreshMs;
  char packet[112];
  const int n = snprintf(packet, sizeof(packet),
                         "TR460_UV,seq=%lu,online=%u,valid=%u,raw=%lu",
                         (unsigned long)++uvSequence,
                         (unsigned)(uvOnline ? 1 : 0),
                         (unsigned)(valid ? 1 : 0),
                         (unsigned long)(valid ? uvRaw : 0));
  if (n <= 0 || (size_t)n >= sizeof(packet)) {
    Serial.println("ERROR: UV packet formatting failed");
    return;
  }
  Serial.printf("%s: %s\n", reason, packet);
  if (!radioOnline) return;
  const esp_err_t result =
      esp_now_send(kBroadcastAddress, (const uint8_t *)packet, (size_t)n + 1);
  if (result != ESP_OK)
    Serial.printf("ERROR: UV ESP-NOW send queue failed: %d\n", (int)result);
}

}  // namespace

void setup() {
  Serial.begin(115200);
  delay(1000);
  Serial.println("\nTR-460 XIAO ESP32-C6 -- LIVE GPS + OLED + UV / REV003");

  Wire.begin(kSdaPin, kSclPin);
  Wire.setClock(100000);
  Serial.printf("I2C SDA D4/GPIO%d; SCL D5/GPIO%d\n",
                kSdaPin, kSclPin);

  if (probeI2c(kOledAddress)) {
    oledOnline = oled.begin(SSD1306_SWITCHCAPVCC,
                            kOledAddress, false, false);
  }
  Serial.printf("SSD1306 at 0x%02X: %s\n", kOledAddress,
                oledOnline ? "ready" : "not detected");

  if (probeI2c(kGpsAddress)) {
    gpsOnline = gps.begin(kGpsAddress);
  }
  Serial.printf("PA1010D at 0x%02X: %s\n", kGpsAddress,
                gpsOnline ? "ready" : "not detected");
  if (gpsOnline) {
    gps.sendCommand(PMTK_SET_NMEA_OUTPUT_RMCGGA);
    gps.sendCommand(PMTK_SET_NMEA_UPDATE_1HZ);
  }

  // Initialize after GPS and OLED, retaining their established startup order.
  lastUvProbeMs = millis();
  uvProbe();
  radioOnline = startRadio();
  lastUpdateMs = millis();
  lastUvSendMs = lastUpdateMs - (kUpdateIntervalMs - kUvStaggerMs);
  drawOled();
  Serial.println("GPS transmits automatically every 1 second.");
  Serial.println("Type s in Serial Monitor for an immediate live GPS packet.");
  Serial.println("No GPS fix: fix=0; MaTouch Rev134 will not save coordinates.");
  Serial.println("UV reporting uses a separate TR460_UV ESP-NOW packet.");
}

void loop() {
  readGps();
  uvService();

  while (Serial.available() > 0) {
    const char command = (char)Serial.read();
    if (command == 's' || command == 'S') {
      sendGpsPacket("Manual");
      sendUvPacket("Manual");
    }
  }

  const uint32_t now = millis();
  if ((uint32_t)(now - lastUpdateMs) >= kUpdateIntervalMs) {
    lastUpdateMs = now;
    drawOled();
    sendGpsPacket("Automatic");
  }
  if ((uint32_t)(now - lastUvSendMs) >= kUpdateIntervalMs) {
    lastUvSendMs = now;
    sendUvPacket("Automatic");
  }
  delay(2);
}
