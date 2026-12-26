#include <Arduino.h>
#include <Wire.h>
#include <ESP8266WiFi.h>
#include <WiFiUdp.h>

// Copy include/wifi_credentials.example.h -> wifi_credentials.h, then edit.
#include "wifi_credentials.h"

#ifndef TRACKER_ID
#error "Build PlatformIO environment 'upper' or 'forearm'"
#endif

#if TRACKER_ID == 1
static const char TRACKER_NAME[] = "IMU_UPPER";
static constexpr uint16_t UDP_PORT = 5001;
#elif TRACKER_ID == 2
static const char TRACKER_NAME[] = "IMU_FOREARM";
static constexpr uint16_t UDP_PORT = 5002;
#else
#error "Unknown TRACKER_ID"
#endif

static constexpr uint8_t MPU_ADDR = 0x68;
static constexpr uint32_t BAUD = 115200;
static constexpr uint32_t SAMPLE_PERIOD_US = 10000; // 100 Hz
static constexpr uint32_t WIFI_RETRY_MS = 12000;

WiFiUDP udp;
float gyroBiasX = 0.0f, gyroBiasY = 0.0f, gyroBiasZ = 0.0f;
uint32_t nextSampleUs = 0;
uint32_t sequence = 0;
uint32_t lastWifiRetryMs = 0;
uint32_t lastStatusMs = 0;
bool udpReady = false;

bool writeReg(uint8_t reg, uint8_t value) {
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(reg);
  Wire.write(value);
  return Wire.endTransmission() == 0;
}

bool readMPU(int16_t &ax, int16_t &ay, int16_t &az,
             int16_t &gx, int16_t &gy, int16_t &gz) {
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(0x3B);
  if (Wire.endTransmission(false) != 0) return false;
  if (Wire.requestFrom(MPU_ADDR, static_cast<uint8_t>(14)) != 14) return false;

  ax = static_cast<int16_t>((Wire.read() << 8) | Wire.read());
  ay = static_cast<int16_t>((Wire.read() << 8) | Wire.read());
  az = static_cast<int16_t>((Wire.read() << 8) | Wire.read());
  Wire.read(); Wire.read(); // Temperature
  gx = static_cast<int16_t>((Wire.read() << 8) | Wire.read());
  gy = static_cast<int16_t>((Wire.read() << 8) | Wire.read());
  gz = static_cast<int16_t>((Wire.read() << 8) | Wire.read());
  return true;
}

void calibrateGyro() {
  Serial.printf("# %s: keep stationary for 1.5 s gyro bias calibration\n", TRACKER_NAME);
  int64_t sumX = 0, sumY = 0, sumZ = 0;
  int valid = 0;
  for (int i = 0; i < 300; ++i) {
    int16_t ax, ay, az, gx, gy, gz;
    if (readMPU(ax, ay, az, gx, gy, gz)) {
      sumX += gx; sumY += gy; sumZ += gz;
      ++valid;
    }
    delay(5);
  }
  if (valid > 0) {
    gyroBiasX = static_cast<float>(sumX) / valid;
    gyroBiasY = static_cast<float>(sumY) / valid;
    gyroBiasZ = static_cast<float>(sumZ) / valid;
  }
  Serial.printf("# gyro bias: %d valid readings\n", valid);
}

void maintainWifi() {
  if (WiFi.status() == WL_CONNECTED) {
    if (!udpReady) {
      udpReady = udp.begin(UDP_PORT) != 0;
      if (udpReady) {
        Serial.printf("# %s: Wi-Fi IP %s, broadcasting UDP port %u\n",
                      TRACKER_NAME, WiFi.localIP().toString().c_str(), UDP_PORT);
      }
    }
  } else {
    if (udpReady) {
      udp.stop();
      udpReady = false;
      Serial.println(F("# Wi-Fi lost; resuming when reconnected"));
    }
    const uint32_t now = millis();
    if (now - lastWifiRetryMs >= WIFI_RETRY_MS) {
      lastWifiRetryMs = now;
      WiFi.reconnect();
    }
  }
}

void setup() {
  Serial.begin(BAUD);
  delay(300);
  Serial.printf("# Starting %s: Wi-Fi UDP IMU tracker\n", TRACKER_NAME);
  Wire.begin(D2, D1);           // SDA = D2/GPIO4, SCL = D1/GPIO5
  Wire.setClock(100000);        // 100 kHz for wearable wiring
  bool ok = true;
  ok &= writeReg(0x6B, 0x01);   // Wake, gyroscope X clock
  ok &= writeReg(0x1A, 0x03);   // Approx 42 Hz digital lowpass
  ok &= writeReg(0x19, 0x09);   // 100 Hz sampled sensor data
  ok &= writeReg(0x1B, 0x00);   // +/- 250 deg/s gyroscope
  ok &= writeReg(0x1C, 0x00);   // +/- 2 g accelerometer
  if (!ok) {
    Serial.println(F("# ERROR: MPU6050 configuration failed"));
    while (true) delay(1000);
  }

  delay(100);
  calibrateGyro();

  WiFi.persistent(false);
  WiFi.mode(WIFI_STA);
  WiFi.setAutoReconnect(true);
  WiFi.setSleepMode(WIFI_NONE_SLEEP); // Best latency; more battery usage
  WiFi.begin(IMU_WIFI_SSID, IMU_WIFI_PASSWORD);
  lastWifiRetryMs = millis();
  nextSampleUs = micros() + SAMPLE_PERIOD_US;
}

void loop() {
  maintainWifi();
  const uint32_t now = micros();
  if (static_cast<int32_t>(now - nextSampleUs) < 0) {
    delay(0); // Yield to ESP8266 Wi-Fi stack
    return;
  }
  nextSampleUs += SAMPLE_PERIOD_US;
  if (static_cast<int32_t>(now - nextSampleUs) > 0) {
    nextSampleUs = now + SAMPLE_PERIOD_US; // Skip late samples
  }

  int16_t ax, ay, az, gx, gy, gz;
  if (!readMPU(ax, ay, az, gx, gy, gz)) return;
  const uint32_t ms = millis();
  ++sequence;
  constexpr float A_SCALE = 1.0f / 16384.0f;
  constexpr float G_SCALE = 1.0f / 131.0f;

  if (udpReady && WiFi.status() == WL_CONNECTED) {
    // NAME,seq,ms,ax,ay,az,gx,gy,gz (units g and deg/s)
    char payload[150];
    const int n = snprintf(payload, sizeof(payload),
       "%s,%lu,%lu,%.5f,%.5f,%.5f,%.4f,%.4f,%.4f",
       TRACKER_NAME, static_cast<unsigned long>(sequence),
       static_cast<unsigned long>(ms),
       ax * A_SCALE, ay * A_SCALE, az * A_SCALE,
       (gx - gyroBiasX) * G_SCALE,
       (gy - gyroBiasY) * G_SCALE,
       (gz - gyroBiasZ) * G_SCALE);
    if (n > 0 && static_cast<size_t>(n) < sizeof(payload)) {
      // Directed subnet broadcast: no laptop IP needs to be configured.
      const IPAddress broadcast(static_cast<uint32_t>(WiFi.localIP()) |
                                ~static_cast<uint32_t>(WiFi.subnetMask()));
      if (udp.beginPacket(broadcast, UDP_PORT)) {
        udp.write(reinterpret_cast<const uint8_t*>(payload), static_cast<size_t>(n));
        udp.endPacket();
      }
    }
  }

  if (ms - lastStatusMs >= 5000) {
    lastStatusMs = ms;
    Serial.printf("# %s seq=%lu wifi=%s\n", TRACKER_NAME,
                  static_cast<unsigned long>(sequence),
                  WiFi.status() == WL_CONNECTED ? "connected" : "connecting");
  }
}
