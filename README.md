# Smart Museum Security System — Laser Tripwire & Acoustic Threat Detection

ESP8266 firmware that protects a museum artefact display zone with two detection layers and GSM
alerting:

- **Layer 1 (laser tripwires)**: two always-on laser diodes aimed at IR receiver modules. Breaking
  either beam triggers the alarm.
- **Layer 2 (acoustic)**: a KY-037 sound sensor (digital comparator plus analog level) detects
  impacts and glass-break events.

When a sensor triggers, the system:

1. sounds a passive buzzer (two-tone siren) until every sensor reads clear again;
2. calls the security contact through a SIM800L, rings for 15 s and hangs up;
3. sends a detailed SOS SMS (artefact, zone, trigger, time and action line, kept within 160 characters);
4. records the event in an on-board alert history.

A Wi-Fi access point hosts a live dashboard at `http://192.168.4.1` (`/` page and `/api` JSON).

## Key behaviour

- **Debounced sensors**: a sensor state is believed only after 3 agreeing samples (sampled every 10 ms).
- **Edge-triggered alerts** with a 30 s cooldown, so a flapping sensor cannot repeatedly re-dial.
- **Arming delay**: for the first 10 s after boot, detections sound the buzzer and are logged, but no call
  or SMS is made. This covers modem registration and laser alignment.
- **SMS reliability**: the firmware waits for the call to release before sending the SMS (avoiding
  `+CMS ERROR` rejections), makes up to 3 send attempts, and supports an optional SMSC override.
- Uptime tracking survives the 49.7-day `millis()` rollover.
- A serial heartbeat at 115200 baud supports threshold tuning.

## Hardware

| Component | NodeMCU pin | GPIO |
|---|---|---|
| IR receiver 1 OUT (tripwire 1) | D2 | 4 |
| IR receiver 2 OUT (tripwire 2) | D1 | 5 |
| KY-037 DO / AO | D5 / A0 | 14 / A0 |
| Passive buzzer | D6 | 12 |
| SIM800L TXD → ESP RX | D7 | 13 |
| SIM800L RXD ← ESP TX | D8 | 15 |
| Laser diodes 1 and 2 | 3V3 or VIN (always on, not driven by the ESP8266) | — |

Wiring notes:

- GPIO15 (D8) must be LOW at boot. Do not add a pull-up to the SIM800L RX line.
- SIM800L logic is 2.8 V. A 1 kΩ / 2.2 kΩ divider on ESP TX → SIM RX is the safe build.
- The SIM800L needs its own 4 V supply rated for 2 A bursts.
- Sensor polarity varies between module batches. If a sensor never fires, or fires constantly, flip
  `IR_ACTIVE_LOW` / `SOUND_D_ACTIVE_LOW` first. With the default setting, a lit receiver LED (beam
  present) means clear and an unlit LED means alarm.

## Software requirements

- Arduino IDE with the **ESP8266 core**. Board manager URL:
  `https://arduino.esp8266.com/stable/package_esp8266com_index.json`
- Board: **NodeMCU 1.0 (ESP-12E Module)**
- Library: EspSoftwareSerial (bundled with the ESP8266 core)

## Configuration

All settings are in the `CONFIGURATION` block at the top of `MuseumGuardESP8266/MuseumGuardESP8266.ino`:

| Group | Settings |
|---|---|
| Pins and polarity | `IR1_PIN`, `IR2_PIN`, `SOUND_D_PIN`, `SOUND_A_PIN`, `BUZZER_PIN`, `SIM800_*_PIN`, `IR_ACTIVE_LOW`, `SOUND_D_ACTIVE_LOW` |
| Detection | `SOUND_ANALOG_THRESHOLD` (0–1023, set above the idle level), `DEBOUNCE_COUNT`, `SENSOR_SAMPLE_MS` |
| Alarm | `ALERT_COOLDOWN_MS`, `BUZZER_SIREN`, siren frequencies and step |
| GSM | `PHONE` (security contact, **set your own number**), `CALL_RING_MS`, SMS timeouts and retries, `SMSC_NUMBER`, `ARM_DELAY_MS` |
| Identity | `ARTIFACT_NAME`, `MUSEUM_SECTION`, `PROTECTION_MODE`, `SMS_ACTION_TEXT` |
| Wi-Fi | `AP_SSID` (`Museum Guard`), `AP_PASSWORD` (change from the default) |

## Build and upload

1. Open `MuseumGuardESP8266/MuseumGuardESP8266.ino` in the Arduino IDE.
2. Select **NodeMCU 1.0 (ESP-12E Module)** and the port, then upload.
3. Open the serial monitor at **115200 baud** and watch the heartbeat while aligning the lasers and
   setting `SOUND_ANALOG_THRESHOLD`.
4. Join the `Museum Guard` Wi-Fi network and browse to `http://192.168.4.1`.

## Project structure

```
smart-museum-security-system/
├── MuseumGuardESP8266/          Current firmware (ESP8266 NodeMCU)
├── legacy/uno_prototype/        Earlier Arduino Uno implementation (single IR receiver + SIM800L on
│                                SoftwareSerial); kept as a hardware-behaviour reference
└── docs/dissertation-chapter-1.md   Background, problem statement, aims and objectives
```
