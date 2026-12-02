#include <Arduino.h>
#include <Wire.h>

#include <BLEDevice.h>
#include <BLEClient.h>
#include <BLEUtils.h>
#include <BLEScan.h>
#include <BLEAdvertisedDevice.h>

// ---------- SETTINGS ----------
#define DEVICE_NAME "XIAO GAS TX"
#define SGP30_ADDR 0x58

// Seeed XIAO ESP32-C6:
// D4 = SDA / GPIO22
// D5 = SCL / GPIO23
#define SDA_PIN 22
#define SCL_PIN 23

// Nordic UART Service UUIDs
#define UART_SERVICE_UUID "6E400001-B5A3-F393-E0A9-E50E24DCCA9E"
#define UART_RX_UUID      "6E400002-B5A3-F393-E0A9-E50E24DCCA9E"  // central writes here
#define UART_TX_UUID      "6E400003-B5A3-F393-E0A9-E50E24DCCA9E"  // unused here

const unsigned long MEASURE_INTERVAL_MS = 1000;
const unsigned long SEND_INTERVAL_MS    = 1000;
const unsigned long RESCAN_INTERVAL_MS  = 3000;

// ---------- BLE ----------
static BLEUUID uartServiceUUID(UART_SERVICE_UUID);
static BLEUUID uartRxUUID(UART_RX_UUID);

BLEAdvertisedDevice *targetDevice = nullptr;
BLEClient *client = nullptr;
BLERemoteCharacteristic *remoteRx = nullptr;

bool doConnect = false;
bool connected = false;
bool useWriteResponse = true;
unsigned long lastScan = 0;

// ---------- SENSOR ----------
uint16_t eco2 = 400;
uint16_t tvoc = 0;

unsigned long lastMeasure = 0;
unsigned long lastSend = 0;

// ---------- SGP30 ----------
uint8_t sgp30CRC(uint8_t msb, uint8_t lsb) {
  uint8_t crc = 0xFF;
  uint8_t data[2] = { msb, lsb };

  for (int i = 0; i < 2; i++) {
    crc ^= data[i];
    for (int bit = 0; bit < 8; bit++) {
      if (crc & 0x80) {
        crc = (crc << 1) ^ 0x31;
      } else {
        crc <<= 1;
      }
    }
  }

  return crc;
}

bool sgp30Command(uint16_t cmd) {
  Wire.beginTransmission(SGP30_ADDR);
  Wire.write((cmd >> 8) & 0xFF);
  Wire.write(cmd & 0xFF);
  return Wire.endTransmission() == 0;
}

bool scanForSGP30() {
  Wire.beginTransmission(SGP30_ADDR);
  return Wire.endTransmission() == 0;
}

bool readSGP30(uint16_t &eco2Out, uint16_t &tvocOut) {
  if (!sgp30Command(0x2008)) {
    return false;
  }

  delay(50);

  uint8_t data[6];
  int count = Wire.requestFrom(SGP30_ADDR, (uint8_t)6);

  if (count != 6) {
    return false;
  }

  for (int i = 0; i < 6; i++) {
    data[i] = Wire.read();
  }

  if (sgp30CRC(data[0], data[1]) != data[2]) {
    Serial.println("SGP30 eCO2 CRC reject");
    return false;
  }

  if (sgp30CRC(data[3], data[4]) != data[5]) {
    Serial.println("SGP30 TVOC CRC reject");
    return false;
  }

  eco2Out = ((uint16_t)data[0] << 8) | data[1];
  tvocOut = ((uint16_t)data[3] << 8) | data[4];

  return true;
}

// ---------- BLE CALLBACKS ----------
class ClientCallbacks : public BLEClientCallbacks {
  void onConnect(BLEClient *pclient) {
    Serial.println("Connected to CLUE");
  }

  void onDisconnect(BLEClient *pclient) {
    connected = false;
    remoteRx = nullptr;
    Serial.println("Disconnected from CLUE");
  }
};

class AdvertisedDeviceCallbacks : public BLEAdvertisedDeviceCallbacks {
  void onResult(BLEAdvertisedDevice advertisedDevice) {
    if (advertisedDevice.haveServiceUUID() && advertisedDevice.isAdvertisingService(uartServiceUUID)) {
      Serial.println("CLUE BLE UART found. Stopping scan.");
      BLEDevice::getScan()->stop();

      if (targetDevice != nullptr) {
        delete targetDevice;
        targetDevice = nullptr;
      }

      targetDevice = new BLEAdvertisedDevice(advertisedDevice);
      doConnect = true;
    }
  }
};

bool connectToClue() {
  if (targetDevice == nullptr) {
    return false;
  }

  Serial.println("Connecting to CLUE BLE UART...");

  client = BLEDevice::createClient();
  client->setClientCallbacks(new ClientCallbacks());

  if (!client->connect(targetDevice)) {
    Serial.println("CLUE connect failed");
    return false;
  }

  BLERemoteService *remoteService = client->getService(uartServiceUUID);
  if (remoteService == nullptr) {
    Serial.println("CLUE UART service not found after connect");
    client->disconnect();
    return false;
  }

  remoteRx = remoteService->getCharacteristic(uartRxUUID);
  if (remoteRx == nullptr) {
    Serial.println("CLUE UART RX characteristic not found");
    client->disconnect();
    return false;
  }

  bool canWriteWithResponse = remoteRx->canWrite();
  bool canWriteNoResponse = remoteRx->canWriteNoResponse();

  if (!canWriteWithResponse && !canWriteNoResponse) {
    Serial.println("CLUE UART RX cannot write");
    client->disconnect();
    return false;
  }

  useWriteResponse = canWriteWithResponse;
  connected = true;
  Serial.println("CLUE UART ready for writes");
  return true;
}

void startScan() {
  BLEScan *scan = BLEDevice::getScan();
  scan->setAdvertisedDeviceCallbacks(new AdvertisedDeviceCallbacks());
  scan->setInterval(100);
  scan->setWindow(99);
  scan->setActiveScan(true);

  Serial.println("Scanning for CLUE BLE UART...");
  scan->start(2, false);
  lastScan = millis();
}

void sendPayload() {
  if (!connected || remoteRx == nullptr) {
    char payload[11];
    snprintf(payload, sizeof(payload), "%05u%05u", eco2, tvoc);
    Serial.print("Waiting for CLUE. Latest: ");
    Serial.println(payload);
    return;
  }

  char payload[11];
  snprintf(payload, sizeof(payload), "%05u%05u", eco2, tvoc);

  remoteRx->writeValue((uint8_t *)payload, 10, useWriteResponse);

  Serial.print("WROTE: ");
  Serial.println(payload);
}

// ---------- SETUP ----------
void setup() {
  Serial.begin(115200);
  delay(1500);

  Serial.println();
  Serial.println("XIAO ESP32-C6 SGP30 BLE UART CLIENT WRITER");
  Serial.println("Starting...");

  Wire.begin(SDA_PIN, SCL_PIN);
  Wire.setClock(100000);

  delay(100);

  if (!scanForSGP30()) {
    Serial.println("SGP30 not found at 0x58. Stop.");
    while (true) {
      delay(1000);
    }
  }

  Serial.println("SGP30 found at 0x58");

  if (!sgp30Command(0x2003)) {
    Serial.println("SGP30 IAQ init failed. Stop.");
    while (true) {
      delay(1000);
    }
  }

  delay(1000);
  Serial.println("SGP30 initialized");

  BLEDevice::init(DEVICE_NAME);
  startScan();
}

// ---------- LOOP ----------
void loop() {
  unsigned long now = millis();

  if (doConnect) {
    doConnect = false;
    connectToClue();
  }

  if (!connected && !doConnect && now - lastScan >= RESCAN_INTERVAL_MS) {
    startScan();
  }

  if (now - lastMeasure >= MEASURE_INTERVAL_MS) {
    lastMeasure = now;

    uint16_t newEco2;
    uint16_t newTvoc;

    if (readSGP30(newEco2, newTvoc)) {
      eco2 = newEco2;
      tvoc = newTvoc;
    } else {
      Serial.println("SGP30 read error");
    }
  }

  if (now - lastSend >= SEND_INTERVAL_MS) {
    lastSend = now;
    sendPayload();
  }

  delay(20);
}
