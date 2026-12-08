/*
  TR-460 XIAO ESP32-C6 -- live PA1010D GPS + STEMMA QT OLED + ESP-NOW
  C6 Rev005: retain Rev004 UV/OTA; add bounded GPS UTC BLE beacon for ASP RTC recovery.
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

  Rev004: normal telemetry stays broadcast; maintenance uses authenticated
  unicast frames and application acknowledgements. Provision once over USB.
  OTA writes only an inactive OTA application slot and validates before boot.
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
#include <Preferences.h>
#include <esp_ota_ops.h>
#include <esp_app_format.h>
#include <mbedtls/md.h>
#include <freertos/queue.h>
#include <stddef.h>
#include <BLEDevice.h>
#include <BLEAdvertising.h>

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
uint32_t lastUvRecoveryMs = 0;
uint32_t uvRecoveryCount = 0;
uint32_t gpsUtcEpoch=0,gpsUtcReceivedAt=0;
BLEAdvertising *rtcBeacon=nullptr;
bool rtcBeaconInitAttempted=false,rtcBeaconOn=false;
uint32_t rtcBeaconUpdated=0,rtcBeaconWindowStart=0;
bool rtcBeaconWindowStarted=false;

// Identical wire structures on PSP and C6. HMAC covers every byte before tag.
// Never put device-specific pairing material in the repository.
constexpr uint32_t kMaintMagic=0x34364d54UL, kAckMagic=0x3436414bUL;
enum MaintOp : uint8_t { M_UV_RESET=1,M_BEGIN=2,M_DATA=3,M_END=4,M_ABORT=5 };
struct __attribute__((packed)) MaintFrame {
  uint32_t magic,session,offset;
  uint16_t length;
  uint8_t op,reserved;
  uint8_t data[200],tag[16];
};
struct __attribute__((packed)) MaintAck {
  uint32_t magic,session,offset;
  uint8_t op,status;
  uint8_t tag[16];
};
static_assert(sizeof(MaintFrame)==232,"maintenance frame size");
static_assert(sizeof(MaintAck)==30,"maintenance ack size");
uint8_t pspMac[6]={}, maintKey[16]={};
bool maintPaired=false;
QueueHandle_t maintQueue=nullptr;
uint32_t otaSession=0,otaSize=0,otaWritten=0,otaActivity=0,otaRebootAt=0;
uint32_t lastResetSession=0,completedSession=0,completedSize=0;
bool otaActive=false,otaRestart=false;
esp_ota_handle_t otaHandle=0;
const esp_partition_t *otaPartition=nullptr;
String serialLine;
bool macEqual(const uint8_t *a,const uint8_t *b){return memcmp(a,b,6)==0;}
bool maintTag(const void *bytes,size_t len,uint8_t *tag){
  uint8_t digest[32];
  const mbedtls_md_info_t *md=mbedtls_md_info_from_type(MBEDTLS_MD_SHA256);
  if(!md || mbedtls_md_hmac(md,maintKey,sizeof(maintKey),
       static_cast<const unsigned char*>(bytes),len,digest)!=0)return false;
  memcpy(tag,digest,16);return true;
}
bool tagEqual(const uint8_t *a,const uint8_t *b){
  uint8_t delta=0;for(int i=0;i<16;i++)delta|=a[i]^b[i];return delta==0;
}
void maintReceive(const esp_now_recv_info_t *info,const uint8_t *data,int length){
  if(!maintPaired||!maintQueue||!info||!data||length!=sizeof(MaintFrame)||
     !macEqual(info->src_addr,pspMac))return;
  MaintFrame f;memcpy(&f,data,sizeof(f));
  if(f.magic==kMaintMagic)(void)xQueueSend(maintQueue,&f,0);
}
bool maintPeer(){
  if(!maintPaired)return false;
  if(esp_now_is_peer_exist(pspMac))esp_now_del_peer(pspMac);
  esp_now_peer_info_t p={};memcpy(p.peer_addr,pspMac,6);
  p.channel=kEspNowChannel;p.ifidx=WIFI_IF_STA;p.encrypt=true;
  memcpy(p.lmk,maintKey,16);
  return esp_now_add_peer(&p)==ESP_OK;
}
void maintLoad(){
  Preferences pref;
  if(!pref.begin("tr460link",true))return;
  uint8_t blob[22];
  maintPaired=pref.getBytesLength("pair")==sizeof(blob)&&
              pref.getBytes("pair",blob,sizeof(blob))==sizeof(blob);
  if(maintPaired){memcpy(pspMac,blob,6);memcpy(maintKey,blob+6,16);}
  pref.end();
}
int hexNibble(char c){
  if(c>='0'&&c<='9')return c-'0';
  if(c>='a'&&c<='f')return c-'a'+10;
  if(c>='A'&&c<='F')return c-'A'+10;
  return -1;
}
void maintProvision(const String &line){
  // Physical USB provisioning only: PAIR followed by 44 hex digits.
  if(otaActive||otaRestart||line.length()!=49||!line.startsWith("PAIR "))return;
  uint8_t blob[22];
  for(int i=0;i<22;i++){
    int hi=hexNibble(line[5+i*2]),lo=hexNibble(line[6+i*2]);
    if(hi<0||lo<0){Serial.println("PAIR INVALID");return;}
    blob[i]=(hi<<4)|lo;
  }
  if(blob[0]&1){Serial.println("PAIR INVALID MAC");return;}
  Preferences pref;
  if(!pref.begin("tr460link",false)){Serial.println("PAIR NVS FAILED");return;}
  bool ok=pref.putBytes("pair",blob,sizeof(blob))==sizeof(blob);pref.end();
  if(!ok){Serial.println("PAIR NVS FAILED");return;}
  if(maintPaired&&esp_now_is_peer_exist(pspMac))esp_now_del_peer(pspMac);
  memcpy(pspMac,blob,6);memcpy(maintKey,blob+6,16);
  maintPaired=true;
  Serial.println(maintPeer()?"PAIR SAVED / PEER READY":"PAIR SAVED / RESTART REQUIRED");
}
void maintAck(const MaintFrame &f,uint8_t status,uint32_t offset){
  MaintAck a={};a.magic=kAckMagic;a.session=f.session;
  a.offset=offset;a.op=f.op;a.status=status;
  if(maintTag(&a,offsetof(MaintAck,tag),a.tag))
    esp_now_send(pspMac,reinterpret_cast<const uint8_t*>(&a),sizeof(a));
}
void otaAbort(){
  if(otaActive)esp_ota_abort(otaHandle);
  otaActive=false;otaSession=otaSize=otaWritten=0;otaPartition=nullptr;
}
void uvRecover();
void maintService(){
  if(otaRestart){if((int32_t)(millis()-otaRebootAt)>=0)ESP.restart();return;}
  if(otaActive&&(uint32_t)(millis()-otaActivity)>15000UL){
    Serial.println("GPS OTA timeout; retaining current firmware");otaAbort();
  }
  if(!maintQueue)return;
  MaintFrame f;
  for(int n=0;n<4&&xQueueReceive(maintQueue,&f,0)==pdTRUE;n++){
    uint8_t tag[16];
    if(!maintTag(&f,offsetof(MaintFrame,tag),tag)||!tagEqual(tag,f.tag)||
       !f.session||f.reserved||f.length>sizeof(f.data))continue;
    if(f.op==M_UV_RESET&&f.length==0&&!otaActive){
      if(f.session!=lastResetSession){lastResetSession=f.session;uvRecover();}
      maintAck(f,0,0);continue;
    }
    if(f.op==M_BEGIN&&f.length==0){
      if(otaActive){
        maintAck(f,f.session==otaSession&&f.offset==otaSize?0:1,otaWritten);
        if(f.session==otaSession)otaActivity=millis();
        continue;
      }
      const esp_partition_t *running=esp_ota_get_running_partition();
      otaPartition=esp_ota_get_next_update_partition(nullptr);
      if(!otaPartition||!running||otaPartition->address==running->address||
         !f.offset||f.offset>otaPartition->size){maintAck(f,2,0);continue;}
      if(esp_ota_begin(otaPartition,f.offset,&otaHandle)!=ESP_OK){
        maintAck(f,3,0);continue;
      }
      otaActive=true;otaSession=f.session;otaSize=f.offset;
      otaWritten=0;otaActivity=millis();
      maintAck(f,0,0);continue;
    }
    if(!otaActive||f.session!=otaSession){maintAck(f,4,0);continue;}
    otaActivity=millis();
    if(f.op==M_ABORT&&f.length==0){otaAbort();maintAck(f,0,0);continue;}
    if(f.op==M_DATA&&f.length){
      if(f.offset<otaWritten && f.length==otaWritten-f.offset){
        maintAck(f,0,otaWritten);continue; // retransmitted final chunk
      }
      if(f.offset!=otaWritten||f.length>otaSize-otaWritten){
        maintAck(f,5,otaWritten);continue;
      }
      if(otaWritten==0){
        esp_image_header_t header={};
        if(f.length<sizeof(header)){otaAbort();maintAck(f,6,0);continue;}
        memcpy(&header,f.data,sizeof(header));
        if(header.magic!=ESP_IMAGE_HEADER_MAGIC||header.chip_id!=ESP_CHIP_ID_ESP32C6){
          otaAbort();maintAck(f,6,0);continue;
        }
      }
      if(esp_ota_write(otaHandle,f.data,f.length)!=ESP_OK){
        otaAbort();maintAck(f,7,0);continue;
      }
      otaWritten+=f.length;maintAck(f,0,otaWritten);continue;
    }
    if(f.op==M_END&&f.length==0&&f.offset==otaWritten&&otaWritten==otaSize){
      const esp_partition_t *target=otaPartition;
      const uint32_t bytes=otaWritten;
      esp_err_t result=esp_ota_end(otaHandle);otaActive=false;
      if(result==ESP_OK)result=esp_ota_set_boot_partition(target);
      if(result!=ESP_OK){otaAbort();maintAck(f,8,0);continue;}
      completedSession=f.session;completedSize=bytes;
      otaRestart=true;otaRebootAt=millis()+2000UL;maintAck(f,0,bytes);
      Serial.println("GPS OTA validated; rebooting into new slot");return;
    }
    maintAck(f,9,otaWritten);
  }
}
void maintRepeatEnd(){
  if(!otaRestart||!maintQueue)return;
  MaintFrame f;
  while(xQueueReceive(maintQueue,&f,0)==pdTRUE){
    uint8_t tag[16];
    if(f.op==M_END&&f.session==completedSession&&f.offset==completedSize&&
       maintTag(&f,offsetof(MaintFrame,tag),tag)&&tagEqual(tag,f.tag))
      maintAck(f,0,completedSize);
  }
}
void sendFirmwareStatus(){
  if(!radioOnline)return;
  const esp_partition_t *p=esp_ota_get_next_update_partition(nullptr);
  char packet[112];
  snprintf(packet,sizeof(packet),"TR460_GPSFW,rev=005,slot=%lu,paired=%u,uvrec=%lu",
    (unsigned long)(p?p->size:0),(unsigned)maintPaired,(unsigned long)uvRecoveryCount);
  esp_now_send(kBroadcastAddress,(const uint8_t*)packet,strlen(packet)+1);
}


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

// Accept a date only from a freshly parsed, valid RMC sentence, not GGA
// retaining a previous date. Compute UTC without local-time/DST conversion.
void updateGpsUtc(){
  if(!gps.fix||!coordinatesValid()){gpsUtcEpoch=0;return;}
  const int year=2000+gps.year,month=gps.month,day=gps.day;
  if(year<2024||year>2099||month<1||month>12||day<1||
     day>daysInMonth(month,year)||gps.hour>23||gps.minute>59||gps.seconds>59){
    gpsUtcEpoch=0;return;
  }
  uint32_t days=0;
  for(int y=1970;y<year;y++)days+=365+(y%4==0&&(y%100!=0||y%400==0));
  for(int m=1;m<month;m++)days+=daysInMonth(m,year);
  days+=day-1;
  gpsUtcEpoch=days*86400UL+gps.hour*3600UL+gps.minute*60UL+gps.seconds;
  gpsUtcReceivedAt=millis();
}
void rtcBeaconStop(){
  if(rtcBeaconOn&&rtcBeacon){rtcBeacon->stop();rtcBeaconOn=false;}
}
void rtcBeaconService(){
  const uint32_t now=millis();
  if(!gpsUtcEpoch||!freshFix()||now-gpsUtcReceivedAt>4000UL){
    rtcBeaconStop();return;
  }
  // 12-second burst every 30 seconds. Only initialize BLE after fresh UTC.
  // No GATT service or connection is required; normal GPS/UV telemetry stays live.
  if(!rtcBeaconWindowStarted||now-rtcBeaconWindowStart>=30000UL){
    rtcBeaconWindowStarted=true;rtcBeaconWindowStart=now;
  }
  if(now-rtcBeaconWindowStart>=12000UL){rtcBeaconStop();return;}
  if(!rtcBeaconInitAttempted){
    rtcBeaconInitAttempted=true;
    BLEDevice::init("TR460 GPS UTC");
    rtcBeacon=BLEDevice::getAdvertising();
    if(rtcBeacon){
#if defined(CONFIG_NIMBLE_ENABLED)
      rtcBeacon->setAdvertisementType(0); // BLE_GAP_CONN_MODE_NON
#else
      rtcBeacon->setAdvertisementType(3); // ADV_TYPE_NONCONN_IND
#endif
      rtcBeacon->setScanResponse(false);
      rtcBeacon->setMinInterval(320);rtcBeacon->setMaxInterval(480);
    }
    Serial.println(rtcBeacon?"GPS UTC BLE beacon ready":"GPS UTC BLE unavailable");
  }
  if(!rtcBeacon)return;
  if(rtcBeaconOn&&now-rtcBeaconUpdated<3000UL)return;
  rtcBeaconStop();
  char name[24];
  snprintf(name,sizeof(name),"TR460UTC%010lu",
           (unsigned long)(gpsUtcEpoch+(now-gpsUtcReceivedAt)/1000UL));
  BLEAdvertisementData data;
  data.setName(String(name));rtcBeacon->setAdvertisementData(data);
  rtcBeacon->start();rtcBeaconOn=true;rtcBeaconUpdated=now;
}

void readGps() {
  if (!gpsOnline) return;
  // Service GPS continuously; don't delay a full second between NMEA reads.
  for (int i = 0; i < 96; ++i) {
    const char character = gps.read();
    if (!character) break;
    if (!gps.newNMEAreceived()) continue;

    char *sentence = gps.lastNMEA();
    const bool rmc=sentence && strlen(sentence)>=6 && !strncmp(sentence+3,"RMC",3);
    if (!gps.parse(sentence)) continue;
    if(rmc)updateGpsUtc();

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
  maintQueue=xQueueCreate(6,sizeof(MaintFrame));
  if(!maintQueue||esp_now_register_recv_cb(maintReceive)!=ESP_OK){
    Serial.println("MAINT RX OFFLINE");
  }else if(maintPaired&&!maintPeer())Serial.println("MAINT PEER OFFLINE");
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
    lastUvSampleMs = 0;
    lastUvRecoveryMs = millis();
    Serial.println("LTR390 UV ONLINE at 0x53");
  }
}

void uvRecover() {
  lastUvRecoveryMs=millis();
  lastUvSampleMs=0;uvOnline=false;uvValid=false;
  ++uvRecoveryCount;
  Serial.println("LTR390 UV recovery: reinitializing sensor only");
  uvProbe();
}

void uvService() {
  const uint32_t now = millis();
  if ((uint32_t)(now - lastUvProbeMs) >= kUvProbeIntervalMs) {
    lastUvProbeMs = now;
    uvProbe();
  }
  if (!uvOnline) return;
  if ((uint32_t)(now-lastUvRecoveryMs)>=10000UL &&
      (!lastUvSampleMs || (uint32_t)(now-lastUvSampleMs)>=10000UL)){
    uvRecover();return;
  }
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
  Serial.println("\nTR-460 XIAO ESP32-C6 -- LIVE GPS + OLED + UV / REV005");
  maintLoad();
  const esp_partition_t *slot=esp_ota_get_next_update_partition(nullptr);
  Serial.printf("OTA inactive slot: %lu bytes; pairing: %s\n",(unsigned long)(slot?slot->size:0),maintPaired?"SAVED":"REQUIRED");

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
  maintService();maintRepeatEnd();
  if(otaActive||otaRestart){
    rtcBeaconStop();
    static uint32_t lastOtaDraw=0;
    if(oledOnline && millis()-lastOtaDraw>=500){
      lastOtaDraw=millis();oled.clearDisplay();oled.setTextSize(1);oled.setTextColor(SSD1306_WHITE);
      oled.setCursor(0,8);oled.print("FIRMWARE UPDATE");oled.setCursor(0,26);
      oled.print(otaRestart?"RESTARTING":String(otaSize?((uint64_t)otaWritten*100/otaSize):0)+"%");oled.display();
    }
    delay(2);return;
  }
  readGps();
  uvService();
  rtcBeaconService();

  while (Serial.available() > 0) {
    const char command = (char)Serial.read();
    if(command=='\r'||command=='\n'){
      if(serialLine=="s"||serialLine=="S"){sendGpsPacket("Manual");sendUvPacket("Manual");}
      else if(serialLine=="U")uvRecover();
      else if(serialLine.startsWith("PAIR "))maintProvision(serialLine);
      serialLine="";
    }else if(serialLine.length()<80)serialLine+=command;
    else serialLine="";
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
    sendFirmwareStatus();
  }
  delay(2);
}
