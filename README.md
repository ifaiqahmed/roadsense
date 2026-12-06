# RoadSense – Real-Time Road Anomaly (Pothole) Detector

A small device that you fix in a car or on a bike. It detects potholes and bumps from acceleration spikes, tags each one with its GPS position, and shows it live on a web map.

**Stack:** ESP32 · FreeRTOS · MPU-6050 (I2C, register-level) · NEO-7M GPS (UART) · MQTT · Leaflet web dashboard

## Features

- 100 Hz acceleration sampling with self-calibration at power-on (works in any mounting position)
- Pothole detection with 3 severity levels (LOW / MEDIUM / HIGH)
- GPS position + speed on every event; events below 8 km/h are ignored
- Live events over WiFi/MQTT (home WiFi or phone hotspot, auto-switch)
- Offline buffer: events wait in a queue while offline and are sent on reconnect
- Task watchdog: the board restarts by itself if the sensing pipeline hangs
- Live map dashboard in the browser, coloured by severity

## Firmware architecture

Four FreeRTOS tasks, connected by queues:

| Task | Core | Priority | Job |
|---|---|---|---|
| `imuTask` | 1 | 5 | Reads the MPU-6050 every 10 ms → `qImu` |
| `detectTask` | 1 | 4 | Baseline tracking + burst detection → `qEvt` |
| `gpsTask` | 1 | 3 | Parses NMEA, updates shared GPS data (mutex) |
| `netTask` | 0 | 2 | WiFi + MQTT; publishes events and a status heartbeat |

`imuTask` and `detectTask` are watched by the task watchdog (5 s).

### Detection

1. The magnitude |a| = √(ax² + ay² + az²) is used, so mounting orientation does not matter.
2. A 2 s calibration sets the baseline; afterwards it follows slow drift.
3. A deviation above 0.45 g starts a "burst". The burst ends after 150 ms below the threshold.
4. The burst peak sets the severity: LOW < 0.80 g ≤ MEDIUM < 1.30 g ≤ HIGH.

## Hardware and wiring

| Module | Pin | ESP32 (NodeMCU-32S) |
|---|---|---|
| MPU-6050 | VCC / GND | 3V3 / GND |
| MPU-6050 | SDA / SCL | GPIO 21 / GPIO 22 |
| NEO-7M | VCC / GND | 3V3 / GND |
| NEO-7M | TX → ESP32 RX | GPIO 16 |
| NEO-7M | RX ← ESP32 TX | GPIO 17 |

Power: USB (power bank or car charger).

## MQTT

Broker: `broker.hivemq.com` (port 1883 for the device, 8884 WebSocket for the dashboard)

| Topic | Example payload |
|---|---|
| `faiq/roadsense/event` | `{"sev":"HIGH","peak":1.73,"fix":true,"lat":53.0793,"lng":8.8017,"spd":24.5}` |
| `faiq/roadsense/status` | `{"up_s":25,"events":2,"fix":true,"sats":7,"rssi":-53,"heap":238056}` |

## Getting started

1. Open the project in VS Code with PlatformIO.
2. Copy `include/secrets.example.h` to `include/secrets.h` and fill in your WiFi and hotspot.
3. Set `BENCH_MODE = true` in `src/main.cpp` for desk testing (speed check off), `false` for real rides.
4. Upload, open the serial monitor (115200), and keep the board still for 2 s.
5. Open `dashboard/index.html` in a browser and tap the device: a point appears on the map.

## Roadmap

- [x] Sensor driver, detection, GPS, MQTT
- [x] FreeRTOS tasks, watchdog, offline buffer
- [x] Live map dashboard
- [ ] Test rides and threshold tuning
- [ ] Veroboard build in an enclosure
- [ ] Custom PCB (KiCad → JLCPCB)
- [ ] microSD logging, battery power
