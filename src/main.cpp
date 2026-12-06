#include <Arduino.h>
#include <Wire.h>
#include <WiFi.h>
#include <WiFiMulti.h>
#include <PubSubClient.h>
#include <TinyGPSPlus.h>
#include <esp_task_wdt.h>
#include <esp_arduino_version.h>
#include "secrets.h"     // WiFi names + passwords (not on GitHub)

// ---------- WiFi / MQTT ----------
const char *MQTT_HOST = "broker.hivemq.com";
const int   MQTT_PORT = 1883;
const char *TOPIC_EVENT  = "faiq/roadsense/event";
const char *TOPIC_STATUS = "faiq/roadsense/status";

// ---------- Settings ----------
#define MPU 0x68
#define GPS_RX 16
#define GPS_TX 17
const float TH_LOW = 0.45, TH_MED = 0.80, TH_HIGH = 1.30;
const uint32_t BURST_END_MS = 150, HOLDOFF_MS = 800;
const float MIN_SPEED_KMH = 8.0;
const bool BENCH_MODE = true;    // true = desk test, false = real ride

// ---------- Shared data ----------
struct ImuSample { uint32_t t; float mag; };
struct GpsData   { bool fix; double lat, lng; float spd; int sats; };
struct Event     { char sev[8]; float peak; GpsData g; };

QueueHandle_t qImu;              // imuTask    -> detectTask
QueueHandle_t qEvt;              // detectTask -> netTask
SemaphoreHandle_t gpsLock;       // protects gpsShared
GpsData gpsShared = {false, 0, 0, 0, 0};
volatile uint32_t eventCount = 0;

TinyGPSPlus gps;
WiFiClient net;
PubSubClient mqtt(net);
WiFiMulti wifiMulti;

// ---------- MPU-6050 ----------
void wr(uint8_t reg, uint8_t val) {
  Wire.beginTransmission(MPU); Wire.write(reg); Wire.write(val); Wire.endTransmission();
}

float readMag() {
  Wire.beginTransmission(MPU); Wire.write(0x3B); Wire.endTransmission(false);
  Wire.requestFrom(MPU, 6);
  int16_t x = Wire.read() << 8 | Wire.read();
  int16_t y = Wire.read() << 8 | Wire.read();
  int16_t z = Wire.read() << 8 | Wire.read();
  float ax = x / 4096.0, ay = y / 4096.0, az = z / 4096.0;
  return sqrt(ax*ax + ay*ay + az*az);
}

GpsData getGps() {
  GpsData g = {false, 0, 0, 0, 0};
  if (xSemaphoreTake(gpsLock, pdMS_TO_TICKS(5)) == pdTRUE) { g = gpsShared; xSemaphoreGive(gpsLock); }
  return g;
}

// ---------- Task 1: read sensor at 100 Hz ----------
void imuTask(void *) {
  esp_task_wdt_add(NULL);
  TickType_t last = xTaskGetTickCount();
  for (;;) {
    vTaskDelayUntil(&last, pdMS_TO_TICKS(10));
    esp_task_wdt_reset();
    ImuSample s = { millis(), readMag() };
    xQueueSend(qImu, &s, 0);
  }
}

// ---------- Task 2: detect potholes ----------
void detectTask(void *) {
  esp_task_wdt_add(NULL);
  ImuSample s;

  Serial.println("[detect] calibrating... keep still for 2 s");
  float sum = 0; int n = 0;
  while (n < 200) {
    esp_task_wdt_reset();
    if (xQueueReceive(qImu, &s, pdMS_TO_TICKS(100)) == pdTRUE) { sum += s.mag; n++; }
  }
  float baseline = sum / n;
  Serial.printf("[detect] baseline = %.2f g. Ready!\n", baseline);

  bool inBurst = false;
  float peak = 0;
  uint32_t lastAbove = 0, lastEvent = 0;

  for (;;) {
    esp_task_wdt_reset();
    if (xQueueReceive(qImu, &s, pdMS_TO_TICKS(100)) != pdTRUE) continue;

    float dev = fabs(s.mag - baseline);
    if (dev > TH_LOW) {
      if (!inBurst) { inBurst = true; peak = 0; }
      if (dev > peak) peak = dev;
      lastAbove = s.t;
      continue;
    }

    baseline += 0.002f * (s.mag - baseline);

    if (inBurst && s.t - lastAbove > BURST_END_MS) {
      inBurst = false;
      if (s.t - lastEvent < HOLDOFF_MS) continue;

      GpsData g = getGps();
      bool moving = g.fix && g.spd >= MIN_SPEED_KMH;
      if (!BENCH_MODE && !moving) continue;

      lastEvent = s.t;
      eventCount++;
      Event e;
      strcpy(e.sev, peak >= TH_HIGH ? "HIGH" : peak >= TH_MED ? "MEDIUM" : "LOW");
      e.peak = peak;
      e.g = g;
      Serial.printf("[detect] POTHOLE %s peak=%.2f g\n", e.sev, e.peak);
      xQueueSend(qEvt, &e, 0);
    }
  }
}

// ---------- Task 3: read GPS ----------
void gpsTask(void *) {
  Serial2.begin(9600, SERIAL_8N1, GPS_RX, GPS_TX);
  uint32_t lastUpd = 0;
  for (;;) {
    while (Serial2.available()) gps.encode(Serial2.read());
    if (millis() - lastUpd > 200) {
      lastUpd = millis();
      GpsData g;
      g.fix  = gps.location.isValid() && gps.location.age() < 2000;
      g.lat  = gps.location.lat();
      g.lng  = gps.location.lng();
      g.spd  = gps.speed.kmph();
      g.sats = gps.satellites.value();
      if (xSemaphoreTake(gpsLock, pdMS_TO_TICKS(5)) == pdTRUE) { gpsShared = g; xSemaphoreGive(gpsLock); }
    }
    vTaskDelay(pdMS_TO_TICKS(10));
  }
}

// ---------- Task 4: WiFi + MQTT ----------
void netTask(void *) {
  WiFi.mode(WIFI_STA);
  WiFi.setAutoReconnect(false);                  // let WiFiMulti choose the network
  wifiMulti.addAP(WIFI_SSID, WIFI_PASS);         // home WiFi
  wifiMulti.addAP(HOTSPOT_SSID, HOTSPOT_PASS);   // phone hotspot (for rides)
  mqtt.setServer(MQTT_HOST, MQTT_PORT);
  mqtt.setSocketTimeout(3);
  String id = "roadsense-" + String((uint32_t)ESP.getEfuseMac(), HEX);

  uint32_t lastTry = 0, lastStatus = 0, lastWifiTry = 0;
  char msg[160];
  Event e;

  for (;;) {
    // connect to whichever known network is available
    if (WiFi.status() != WL_CONNECTED && millis() - lastWifiTry > 5000) {
      lastWifiTry = millis();
      Serial.println("[net] WiFi not connected, scanning...");
      WiFi.disconnect();
      if (wifiMulti.run(8000) == WL_CONNECTED)
        Serial.printf("[net] WiFi connected: %s\n", WiFi.SSID().c_str());
      else
        Serial.println("[net] no known WiFi found");
    }

    if (WiFi.status() == WL_CONNECTED && !mqtt.connected() && millis() - lastTry > 3000) {
      lastTry = millis();
      if (mqtt.connect(id.c_str())) Serial.println("[net] MQTT connected");
      else Serial.printf("[net] MQTT failed, state=%d\n", mqtt.state());
    }
    mqtt.loop();

    // send waiting events (they stay in the queue while offline)
    while (mqtt.connected() && xQueuePeek(qEvt, &e, 0) == pdTRUE) {
      snprintf(msg, sizeof(msg),
               "{\"sev\":\"%s\",\"peak\":%.2f,\"fix\":%s,\"lat\":%.6f,\"lng\":%.6f,\"spd\":%.1f}",
               e.sev, e.peak, e.g.fix ? "true" : "false", e.g.lat, e.g.lng, e.g.spd);
      if (!mqtt.publish(TOPIC_EVENT, msg)) break;
      xQueueReceive(qEvt, &e, 0);
      Serial.printf("[net] SENT %s\n", msg);
    }

    if (millis() - lastStatus > 5000) {
      lastStatus = millis();
      GpsData g = getGps();
      snprintf(msg, sizeof(msg),
               "{\"up_s\":%lu,\"events\":%lu,\"fix\":%s,\"sats\":%d,\"rssi\":%d,\"heap\":%lu}",
               millis() / 1000, (unsigned long)eventCount, g.fix ? "true" : "false",
               g.sats, WiFi.RSSI(), (unsigned long)ESP.getFreeHeap());
      if (mqtt.connected()) mqtt.publish(TOPIC_STATUS, msg);
      Serial.printf("[net] STATUS %s\n", msg);
    }

    vTaskDelay(pdMS_TO_TICKS(20));
  }
}

// ---------- Setup ----------
void setup() {
  Serial.begin(115200);
  delay(500);
  Serial.println("\n=== RoadSense (FreeRTOS) ===");

  Wire.begin(21, 22);
  wr(0x6B, 0x00);
  wr(0x1A, 0x03);
  wr(0x1C, 0x10);

  // watchdog: reboot if imu/detect task hangs for 5 s
#if ESP_ARDUINO_VERSION_MAJOR >= 3
  esp_task_wdt_config_t cfg = {.timeout_ms = 5000, .idle_core_mask = 0, .trigger_panic = true};
  esp_task_wdt_reconfigure(&cfg);
#else
  esp_task_wdt_init(5, true);
#endif

  qImu = xQueueCreate(64, sizeof(ImuSample));
  qEvt = xQueueCreate(32, sizeof(Event));
  gpsLock = xSemaphoreCreateMutex();

  //                      function    name     stack  param prio handle core
  xTaskCreatePinnedToCore(imuTask,    "imu",    3072, NULL, 5,   NULL,  1);
  xTaskCreatePinnedToCore(detectTask, "detect", 4096, NULL, 4,   NULL,  1);
  xTaskCreatePinnedToCore(gpsTask,    "gps",    3072, NULL, 3,   NULL,  1);
  xTaskCreatePinnedToCore(netTask,    "net",    6144, NULL, 2,   NULL,  0);
}

void loop() {
  vTaskDelete(NULL);   // everything runs in tasks
}