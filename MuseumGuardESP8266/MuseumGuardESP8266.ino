/*
 * ============================================================================
 *  MUSEUM ARTIFACT GUARD SYSTEM  -  ESP8266 NodeMCU
 * ============================================================================
 *
 *  Dual-layer artefact protection:
 *    Layer 1  Two laser tripwires. The laser diodes are wired straight to
 *             power and are ALWAYS ON - the ESP8266 never drives them.
 *             The IR receiver modules facing each laser are the actual
 *             detectors; the ESP8266 only reads their digital outputs.
 *    Layer 2  KY-037 acoustic sensor (digital threshold + analog level) for
 *             impact / glass-break events.
 *
 *  On a trigger the system:
 *    1. Sounds the passive buzzer until every sensor reads clear again.
 *    2. Places a voice call to the security contact, rings for 15 s, hangs up.
 *    3. Immediately sends a detailed SOS SMS.
 *    4. Records the event in the on-board alert history.
 *
 *  A Wi-Fi access point hosts a live dashboard at http://192.168.4.1
 *
 *  ---------------------------------------------------------------------------
 *  BUILD
 *    Board manager URL : https://arduino.esp8266.com/stable/package_esp8266com_index.json
 *    Board             : NodeMCU 1.0 (ESP-12E Module)
 *    Libraries         : EspSoftwareSerial (bundled with the ESP8266 core)
 *
 *  WIRING                                  ESP8266 pin      GPIO
 *    IR receiver 1 OUT ................... D2 ............. 4
 *    IR receiver 2 OUT ................... D1 ............. 5
 *    KY-037 DO ........................... D5 ............. 14
 *    KY-037 AO ........................... A0 ............. A0
 *    Passive buzzer + ................... D6 ............. 12
 *    SIM800L TXD ........................ D7 ............. 13   (ESP RX)
 *    SIM800L RXD ........................ D8 ............. 15   (ESP TX)
 *    Laser diode 1 / 2 .................. 3V3 or VIN, always on
 *
 *  WIRING NOTES - these bite in practice:
 *    * GPIO15 (D8) must be LOW at boot or the ESP8266 will not start. It is
 *      used here as an OUTPUT to the SIM800L RX input, which is high-impedance,
 *      so this is fine - but do not add a pull-up to that line.
 *    * SIM800L logic is 2.8 V. The ESP8266's 3.3 V TX into SIM800L RX works on
 *      most modules but a divider (1k / 2k2) on that line is the safe build.
 *    * SIM800L needs its own 4 V supply capable of 2 A bursts. Powering it from
 *      the NodeMCU's regulator will brown out the ESP8266 during a call.
 *    * Sensor logic polarity varies between module batches - see
 *      IR_ACTIVE_LOW / SOUND_D_ACTIVE_LOW below before debugging anything else.
 * ============================================================================
 */

#include <ESP8266WiFi.h>
#include <ESP8266WebServer.h>
#include <SoftwareSerial.h>

/* ==========================================================================
 *  CONFIGURATION  -  everything tunable lives here
 * ========================================================================== */

/* ---- Pin map (raw GPIO numbers so the sketch builds for any ESP8266 variant) */
#define IR1_PIN         4     // D2  - laser tripwire 1 receiver
#define IR2_PIN         5     // D1  - laser tripwire 2 receiver
#define SOUND_D_PIN     14    // D5  - KY-037 digital comparator output
#define SOUND_A_PIN     A0    //       KY-037 analog level
#define BUZZER_PIN      12    // D6  - passive buzzer
#define SIM800_RX_PIN   13    // D7  - ESP RX  <- SIM800L TX
#define SIM800_TX_PIN   15    // D8  - ESP TX  -> SIM800L RX

/* ---- Sensor polarity -----------------------------------------------------
 * If a sensor never fires, or fires constantly, flip the matching flag here
 * FIRST - that is nearly always the cause, not the detection logic.
 *
 * IR_ACTIVE_LOW is false, which gives the required behaviour for this rig:
 *
 *     module IS detecting  (indicator LED ON)   -> Clear,     no alarm
 *     module NOT detecting (indicator LED OFF)  -> Triggered, ALARM
 *
 * So with both beams landing on their receivers, both LEDs are lit and the
 * system is quiet. Losing either one - LED off - is the alarm condition.
 * This is intentional and is the specified behaviour, not a workaround.
 * The KY-037 is unaffected and stays active-low.
 */
#define IR_ACTIVE_LOW       false
#define SOUND_D_ACTIVE_LOW  true

/* ---- Detection tuning --------------------------------------------------- */
// KY-037 analog trip level (0-1023). Depends on the module's sensitivity pot
// and the room noise floor - watch the serial heartbeat and set this above
// the idle reading with headroom.
const int      SOUND_ANALOG_THRESHOLD = 380;
// Consecutive agreeing samples required before a sensor is believed.
const uint8_t  DEBOUNCE_COUNT         = 3;
// How often sensors are sampled.
const uint16_t SENSOR_SAMPLE_MS       = 10;

/* ---- Alarm behaviour ---------------------------------------------------- */
// Minimum gap between two alert sequences. An alert is edge-triggered (fires
// on clear -> triggered), so this only guards against a flapping sensor
// re-dialling security every few seconds.
const uint32_t ALERT_COOLDOWN_MS      = 30000;
// Passive buzzer. Siren mode alternates two tones - far more audible than a
// steady note. Set BUZZER_SIREN false for one continuous tone.
const bool     BUZZER_SIREN           = true;
const uint16_t BUZZER_FREQ_LOW_HZ     = 1400;
const uint16_t BUZZER_FREQ_HIGH_HZ    = 2400;
const uint16_t BUZZER_SIREN_STEP_MS   = 350;

/* ---- GSM ---------------------------------------------------------------- */
// const char     PHONE[]                = "+263771393916";
const char     PHONE[]                = "+263771271133";
const uint32_t CALL_RING_MS           = 15000;  // ring this long, then hang up
const uint32_t AT_TIMEOUT_MS          = 5000;   // default per-command timeout
const uint32_t SMS_SEND_TIMEOUT_MS    = 20000;  // CMGS can be slow on a weak cell
const uint32_t GSM_POLL_MS            = 30000;  // re-check registration + signal
// The network will reject an SMS submitted while the voice call is still
// tearing down - that shows up as "+CMS ERROR: Short message transfer
// rejected". Let the call release completely before touching CMGS.
const uint32_t POST_CALL_SETTLE_MS    = 3000;
// Retries for a rejected SMS. Network-side rejections are often transient.
const uint8_t  SMS_MAX_ATTEMPTS       = 3;
const uint32_t SMS_RETRY_DELAY_MS     = 4000;
// A single text-mode SMS is capped at 160 characters. The identity strings
// below are sized so the worst-case body fits; setup() prints the worst-case
// length at boot and warns if a change has pushed it over.
const size_t   SMS_MAX_LEN            = 160;
// Service centre number. Leave empty to use whatever the SIM is provisioned
// with (correct for almost all networks). Only set this if AT+CSCA? comes back
// blank or wrong at boot - a bad SMSC is a classic cause of rejected SMS.
const char     SMSC_NUMBER[]          = "";

/* ---- Arming -------------------------------------------------------------
 * Detections during this window after boot sound the buzzer and are logged,
 * but do not call or text. This covers the interval where the modem has not
 * yet registered on the network and the laser beams may not be aligned - the
 * system must never dial security with a modem that cannot place the call.
 */
const uint32_t ARM_DELAY_MS           = 10000;

/* ---- Site / artefact identity ------------------------------------------- */
const char ARTIFACT_NAME[]   = "Golden Mask of King Mzilikazi";
const char MUSEUM_SECTION[]  = "Hall of Kings - Section B";
const char PROTECTION_MODE[] = "Dual Laser Tripwire + Acoustic";
// Closing line of the SMS - carries both the status and the required action in
// one line rather than two, which is where most of the 160-character budget
// used to go. Everything above it is the artefact, zone, trigger and time.
const char SMS_ACTION_TEXT[] = "THEFT RISK - RESPOND NOW";

/* ---- Wi-Fi access point ------------------------------------------------- */
const char AP_SSID[]     = "Museum Guard";
const char AP_PASSWORD[] = "12345678";   // WPA2 requires 8 characters minimum

/* ---- Diagnostics -------------------------------------------------------- */
const uint32_t SERIAL_HEARTBEAT_MS = 1000;
const uint8_t  HISTORY_SIZE        = 8;

/* ==========================================================================
 *  GLOBAL STATE
 * ========================================================================== */

SoftwareSerial   sim800(SIM800_RX_PIN, SIM800_TX_PIN);
ESP8266WebServer server(80);

/* ---- Debounced sensor state --------------------------------------------- */
struct Sensor {
  bool    stable;        // debounced value
  bool    lastRaw;
  uint8_t agreeCount;
};
Sensor irSensor1  = {false, false, 0};
Sensor irSensor2  = {false, false, 0};
Sensor soundInput = {false, false, 0};

int  soundAnalogLevel = 0;      // most recent raw analog reading
bool alarmActive      = false;  // buzzer latched on

/* ---- Alert bookkeeping --------------------------------------------------- */
uint32_t lastAlertMs      = 0;
bool     hasAlerted       = false;
char     lastCause[48]    = "None";
char     lastAlertTime[12]= "--:--:--";
uint16_t alertsInWindow   = 0;
uint64_t alertWindowStart = 0;   // seconds of uptime

struct AlertRecord {
  char time[12];
  char cause[48];
  char action[24];
};
AlertRecord history[HISTORY_SIZE];
uint8_t     historyCount = 0;    // total ever recorded (may exceed HISTORY_SIZE)

/* ---- Uptime that survives the 49.7-day millis() rollover ----------------- */
uint32_t rolloverCount   = 0;
uint32_t lastMillisSample = 0;

/* ==========================================================================
 *  UPTIME
 * ========================================================================== */

// Must be called every loop so a rollover is never missed.
uint64_t uptimeMs()
{
  uint32_t now = millis();
  if (now < lastMillisSample) rolloverCount++;
  lastMillisSample = now;
  return ((uint64_t)rolloverCount << 32) | now;
}

void formatUptime(char *out, size_t len)
{
  uint64_t total = uptimeMs() / 1000ULL;
  uint32_t h = (uint32_t)(total / 3600ULL);
  uint8_t  m = (uint8_t)((total % 3600ULL) / 60ULL);
  uint8_t  s = (uint8_t)(total % 60ULL);
  snprintf(out, len, "%02u:%02u:%02u", h, m, s);
}

/* ==========================================================================
 *  MODEM  -  non-blocking AT command engine
 *
 *  Every AT exchange is driven from loop() by modemPump(): a command is sent,
 *  bytes are collected into a fixed buffer as they arrive, and the caller
 *  polls atFinished() until a terminator appears or the deadline passes.
 *  Nothing here blocks, so the web server and sensors stay responsive even
 *  while a 15-second call is ringing.
 * ========================================================================== */

#define MODEM_BUF_SIZE 320
char     modemBuf[MODEM_BUF_SIZE];
size_t   modemLen     = 0;
uint32_t atDeadline   = 0;
bool     atInFlight   = false;

// Registration / signal, refreshed by the periodic status poll.
bool     gsmRegistered = false;
int      gsmSignal     = -1;     // CSQ 0-31, or -1 if unknown
char     gsmStateText[24] = "Checking...";
char     smsLastError[72] = "";

/* ---- Modem ownership ----------------------------------------------------
 * Three things want to drive the modem: the boot diagnostics, the periodic
 * status poll, and the alert sequence. They share one response buffer, so
 * only one may be in flight at a time. These flags are declared here, ahead
 * of every user, so the ordering is explicit rather than accidental.
 */
bool     bootDone     = false;   // boot diagnostics finished
uint8_t  gsmPollStage = 0;       // 0 = idle, 1 = CSQ sent, 2 = CREG sent
uint32_t armedAt      = 0;       // millis() when the boot sequence completed

// The system may only call or text once the modem has finished booting AND
// the arming delay has elapsed. Detection and the buzzer are always live.
bool systemArmed()
{
  return bootDone && (millis() - armedAt) >= ARM_DELAY_MS;
}

// Drain the modem's serial output into modemBuf and mirror it to the monitor.
void modemPump()
{
  while (sim800.available()) {
    char c = sim800.read();
    Serial.write(c);
    if (modemLen < MODEM_BUF_SIZE - 1) {
      modemBuf[modemLen++] = c;
      modemBuf[modemLen]   = '\0';
    } else {
      // Keep the tail: the terminator we are waiting for is always at the end.
      memmove(modemBuf, modemBuf + (MODEM_BUF_SIZE / 2), MODEM_BUF_SIZE / 2);
      modemLen = MODEM_BUF_SIZE / 2 - 1;
      modemBuf[modemLen] = '\0';
    }
  }
}

void atSend(const char *cmd, uint32_t timeout = AT_TIMEOUT_MS)
{
  modemLen   = 0;
  modemBuf[0] = '\0';
  Serial.print(F("\n>> "));
  Serial.println(cmd);
  sim800.println(cmd);
  atDeadline = millis() + timeout;
  atInFlight = true;
}

bool bufContains(const char *needle)
{
  return strstr(modemBuf, needle) != NULL;
}

// Throw away anything still sitting in the modem's output, then clear the
// buffer. Used before starting a new exchange so a late "OK" from an abandoned
// command cannot be mistaken for the answer to the next one.
void modemDiscard()
{
  while (sim800.available()) sim800.read();
  modemLen    = 0;
  modemBuf[0] = '\0';
  atInFlight  = false;
}

// True once the modem has answered or the deadline expired.
bool atFinished()
{
  if (!atInFlight) return true;
  if (bufContains("OK") || bufContains("ERROR")) { atInFlight = false; return true; }
  if ((int32_t)(millis() - atDeadline) >= 0)     { atInFlight = false; return true; }
  return false;
}

// Pull "+CSQ: 17,0" and "+CREG: 0,1" out of whatever the modem last said.
void parseModemStatus()
{
  const char *csq = strstr(modemBuf, "+CSQ:");
  if (csq) {
    int rssi = atoi(csq + 5);
    gsmSignal = (rssi == 99) ? -1 : rssi;   // 99 means "not detectable"
  }

  const char *creg = strstr(modemBuf, "+CREG:");
  if (creg) {
    const char *comma = strchr(creg, ',');
    if (comma) {
      int stat = atoi(comma + 1);
      gsmRegistered = (stat == 1 || stat == 5);   // 1 = home, 5 = roaming
      strncpy(gsmStateText,
              gsmRegistered ? "Ready" : "Not registered",
              sizeof(gsmStateText) - 1);
      gsmStateText[sizeof(gsmStateText) - 1] = '\0';
    }
  }
}

/* ==========================================================================
 *  SENSORS
 * ========================================================================== */

bool readIr(uint8_t pin)
{
  int state = digitalRead(pin);
  return IR_ACTIVE_LOW ? (state == LOW) : (state == HIGH);
}

bool readSoundDigital()
{
  int state = digitalRead(SOUND_D_PIN);
  return SOUND_D_ACTIVE_LOW ? (state == LOW) : (state == HIGH);
}

bool readSoundAnalog()
{
  soundAnalogLevel = analogRead(SOUND_A_PIN);
  return soundAnalogLevel > SOUND_ANALOG_THRESHOLD;
}

// Advance one debounced sensor. Returns true if the stable value just changed.
bool debounce(Sensor &s, bool raw)
{
  if (raw == s.lastRaw) {
    if (s.agreeCount < DEBOUNCE_COUNT) s.agreeCount++;
  } else {
    s.lastRaw    = raw;
    s.agreeCount = 1;
  }

  if (s.agreeCount >= DEBOUNCE_COUNT && s.stable != raw) {
    s.stable = raw;
    return true;
  }
  return false;
}

void sampleSensors()
{
  debounce(irSensor1,  readIr(IR1_PIN));
  debounce(irSensor2,  readIr(IR2_PIN));
  // Either KY-037 output counts as an acoustic event.
  debounce(soundInput, readSoundDigital() || readSoundAnalog());
}

bool anySensorTriggered()
{
  return irSensor1.stable || irSensor2.stable || soundInput.stable;
}

/* Build the human-readable cause exactly as the alert spec requires. */
void buildCause(char *out, size_t len)
{
  bool laser = irSensor1.stable || irSensor2.stable;
  bool sound = soundInput.stable;

  if (laser && sound) {
    strncpy(out, "Laser Beam Interrupted + Loud Impact", len - 1);
  } else if (irSensor1.stable && irSensor2.stable) {
    strncpy(out, "Laser Beams 1 + 2 Interrupted", len - 1);
  } else if (irSensor1.stable) {
    strncpy(out, "Laser Beam 1 Interrupted", len - 1);
  } else if (irSensor2.stable) {
    strncpy(out, "Laser Beam 2 Interrupted", len - 1);
  } else if (sound) {
    strncpy(out, "Possible Glass Break Detected", len - 1);
  } else {
    strncpy(out, "Unknown", len - 1);
  }
  out[len - 1] = '\0';
}

/*
 * Compact form of the same cause, for the SMS only.
 *
 * A text-mode SMS is a hard 160 characters. The verbose strings above are
 * right for the dashboard and the serial log, where there is no budget, but
 * "Laser Beam Interrupted + Loud Impact" alone is 36 of those 160. These say
 * the same thing in half the space; longest is 18 characters.
 */
void buildCauseShort(char *out, size_t len)
{
  bool laser = irSensor1.stable || irSensor2.stable;
  bool sound = soundInput.stable;

  if (laser && sound) {
    strncpy(out, "Beam + glass break", len - 1);
  } else if (irSensor1.stable && irSensor2.stable) {
    strncpy(out, "Beams 1+2 broken", len - 1);
  } else if (irSensor1.stable) {
    strncpy(out, "Beam 1 broken", len - 1);
  } else if (irSensor2.stable) {
    strncpy(out, "Beam 2 broken", len - 1);
  } else if (sound) {
    strncpy(out, "Glass break", len - 1);
  } else {
    strncpy(out, "Unknown", len - 1);
  }
  out[len - 1] = '\0';
}

/* ==========================================================================
 *  BUZZER
 * ========================================================================== */

uint32_t buzzerStepAt   = 0;
bool     buzzerHighTone = false;

void buzzerStart()
{
  buzzerHighTone = false;
  buzzerStepAt   = millis();
  tone(BUZZER_PIN, BUZZER_SIREN ? BUZZER_FREQ_LOW_HZ : BUZZER_FREQ_HIGH_HZ);
}

void buzzerStop()
{
  noTone(BUZZER_PIN);
  digitalWrite(BUZZER_PIN, LOW);
}

void buzzerService()
{
  if (!alarmActive || !BUZZER_SIREN) return;
  if (millis() - buzzerStepAt < BUZZER_SIREN_STEP_MS) return;

  buzzerStepAt   = millis();
  buzzerHighTone = !buzzerHighTone;
  tone(BUZZER_PIN, buzzerHighTone ? BUZZER_FREQ_HIGH_HZ : BUZZER_FREQ_LOW_HZ);
}

/* ==========================================================================
 *  ALERT HISTORY
 * ========================================================================== */

void recordHistory(const char *time, const char *cause, const char *action)
{
  // Newest first; shift the rest down and drop the oldest.
  for (int i = HISTORY_SIZE - 1; i > 0; i--) history[i] = history[i - 1];

  strncpy(history[0].time,   time,   sizeof(history[0].time)   - 1);
  strncpy(history[0].cause,  cause,  sizeof(history[0].cause)  - 1);
  strncpy(history[0].action, action, sizeof(history[0].action) - 1);
  history[0].time[sizeof(history[0].time) - 1]     = '\0';
  history[0].cause[sizeof(history[0].cause) - 1]   = '\0';
  history[0].action[sizeof(history[0].action) - 1] = '\0';

  if (historyCount < HISTORY_SIZE) historyCount++;
}

// Alerts counted over a rolling 24 h of uptime. There is no RTC on this
// build, so "today" can only mean "since the last 24 h boundary".
void countAlertInWindow()
{
  uint64_t nowSec = uptimeMs() / 1000ULL;
  if (nowSec - alertWindowStart >= 86400ULL) {
    alertWindowStart = nowSec;
    alertsInWindow   = 0;
  }
  alertsInWindow++;
}

/* ==========================================================================
 *  ALERT SEQUENCE  -  call, hang up, then SMS. Fully non-blocking.
 * ========================================================================== */

enum AlertStep {
  AS_IDLE,
  AS_DIAL,          // issue ATD
  AS_RINGING,       // let it ring for CALL_RING_MS
  AS_HANGUP,        // issue ATH
  AS_CALL_SETTLE,   // wait for the call to release before touching SMS
  AS_SMS_TEXT_MODE, // AT+CMGF=1
  AS_SMS_ADDRESS,   // AT+CMGS="+263..." then wait for the '>' prompt
  AS_SMS_BODY,      // write body + Ctrl+Z
  AS_SMS_WAIT,      // wait for +CMGS / OK
  AS_SMS_RETRY,     // hold off, then try the message again
  AS_FINISH
};

AlertStep alertStep    = AS_IDLE;
uint32_t  alertStepAt  = 0;
char      alertCause[48];        // verbose, for the log, history and dashboard
char      alertCauseShort[24];   // compact, for the 160-character SMS
char      alertTime[12];
bool      callConnected = false;
bool      smsSent         = false;
uint8_t   smsAttempt      = 0;
bool      settleAnnounced = false;

const char *modemActivity()
{
  switch (alertStep) {
    case AS_IDLE:          return "Idle";
    case AS_DIAL:
    case AS_RINGING:       return "Calling security";
    case AS_HANGUP:
    case AS_CALL_SETTLE:   return "Ending call";
    case AS_SMS_TEXT_MODE:
    case AS_SMS_ADDRESS:
    case AS_SMS_BODY:
    case AS_SMS_WAIT:
    case AS_SMS_RETRY:     return "Sending SMS";
    default:               return "Finishing";
  }
}

/*
 * The alert SMS. Five lines, everything a responding officer needs and
 * nothing else: what, where, what happened, when, and what to do.
 *
 *     MUSEUM ALERT
 *     Item: Golden Mask of King Mzilikazi
 *     Zone: Hall of Kings - Section B
 *     Cause: Beam + glass break
 *     Time: T+00:42:33
 *     THEFT RISK - RESPOND NOW
 *
 * Worst case with the stock identity strings is ~148 of the 160 available.
 * "T+" is deliberate: there is no RTC on this build, so the only honest
 * timestamp is time since power-up, not a wall clock.
 */
void composeSmsFor(char *out, size_t len, const char *shortCause, const char *timeStr)
{
  snprintf(out, len,
           "MUSEUM ALERT\n"
           "Item: %s\n"
           "Zone: %s\n"
           "Cause: %s\n"
           "Time: T+%s\n"
           "%s",
           ARTIFACT_NAME, MUSEUM_SECTION, shortCause, timeStr, SMS_ACTION_TEXT);

  if (strlen(out) > SMS_MAX_LEN) {
    Serial.print(F("[sms] body is "));
    Serial.print(strlen(out));
    Serial.println(F(" chars - clipping to 160. Shorten ARTIFACT_NAME,"
                     " MUSEUM_SECTION or SMS_ACTION_TEXT; text-mode SMS"
                     " cannot concatenate."));
    out[SMS_MAX_LEN] = '\0';
  }
}

void composeSms(char *out, size_t len)
{
  composeSmsFor(out, len, alertCauseShort, alertTime);
}

// Boot-time check: compose the longest message this configuration can ever
// produce and report the spare budget, so an over-length body is caught on the
// bench rather than during a real intrusion.
void checkSmsLength()
{
  char probe[240];
  composeSmsFor(probe, sizeof(probe), "Beam + glass break", "00:00:00");
  size_t n = strlen(probe);

  Serial.print(F("SMS worst case: "));
  Serial.print(n);
  Serial.print(F("/"));
  Serial.print(SMS_MAX_LEN);
  if (n > SMS_MAX_LEN) {
    Serial.println(F(" chars  *** OVER - WILL BE CLIPPED ***"));
  } else {
    Serial.print(F(" chars, "));
    Serial.print(SMS_MAX_LEN - n);
    Serial.println(F(" spare"));
  }
}

/*
 * Called on the clear -> triggered edge.
 *
 * The buzzer fires on EVERY detection. Only the call/SMS dispatch is rate
 * limited - a second intrusion moments after the first must never be silent
 * just because the modem is busy or still inside its cooldown window.
 */
void onIntrusionDetected()
{
  char cause[48];
  char causeShort[24];
  char timeStr[12];
  buildCause(cause, sizeof(cause));
  buildCauseShort(causeShort, sizeof(causeShort));
  formatUptime(timeStr, sizeof(timeStr));

  alarmActive = true;
  buzzerStart();

  strncpy(lastCause, cause, sizeof(lastCause) - 1);
  lastCause[sizeof(lastCause) - 1] = '\0';
  strncpy(lastAlertTime, timeStr, sizeof(lastAlertTime) - 1);
  lastAlertTime[sizeof(lastAlertTime) - 1] = '\0';
  countAlertInWindow();

  Serial.println();
  Serial.println(F("################################"));
  Serial.println(F("ALARM TRIGGERED"));
  Serial.print  (F("Cause: "));
  Serial.println(cause);
  Serial.println(F("################################"));

  // GSM dispatch is skipped if the modem is not ready, is mid-sequence, or is
  // still cooling down, but the event is still logged so nothing goes
  // unrecorded.
  //
  // The readiness gate matters: dialling before the boot diagnostics have
  // finished puts two state machines on one modem and one shared response
  // buffer, which is exactly how a call ends up placed against an unregistered
  // network and the follow-up SMS gets rejected.
  if (!systemArmed()) {
    Serial.println(F("[alert] system still arming (modem not ready) - buzzer only"));
    recordHistory(timeStr, cause, "Buzzer (arming)");
    return;
  }
  if (alertStep != AS_IDLE) {
    Serial.println(F("[alert] modem busy with the previous alert - buzzer only"));
    recordHistory(timeStr, cause, "Buzzer (modem busy)");
    return;
  }
  if (hasAlerted && (millis() - lastAlertMs) < ALERT_COOLDOWN_MS) {
    uint32_t left = (ALERT_COOLDOWN_MS - (millis() - lastAlertMs)) / 1000;
    Serial.print(F("[alert] call/SMS suppressed by cooldown, "));
    Serial.print(left);
    Serial.println(F("s remaining - buzzer only"));
    recordHistory(timeStr, cause, "Buzzer (cooldown)");
    return;
  }

  lastAlertMs = millis();
  hasAlerted  = true;

  strncpy(alertCause, cause, sizeof(alertCause) - 1);
  alertCause[sizeof(alertCause) - 1] = '\0';
  strncpy(alertCauseShort, causeShort, sizeof(alertCauseShort) - 1);
  alertCauseShort[sizeof(alertCauseShort) - 1] = '\0';
  strncpy(alertTime, timeStr, sizeof(alertTime) - 1);
  alertTime[sizeof(alertTime) - 1] = '\0';

  // Abandon any status poll in flight so it cannot answer into our buffer.
  gsmPollStage  = 0;
  atInFlight    = false;

  callConnected   = false;
  smsSent         = false;
  smsAttempt      = 0;
  settleAnnounced = false;
  alertStep       = AS_DIAL;
  alertStepAt     = millis();
}

/*
 * Capture why the modem refused the message. With AT+CMEE=2 the SIM800L
 * answers in words ("+CMS ERROR: Short message transfer rejected"), which is
 * the single most useful thing on the wire when SMS stops working - so it is
 * pulled out verbatim, echoed, and surfaced on the dashboard.
 */
void reportSmsFailure()
{
  const char *err = strstr(modemBuf, "+CMS ERROR");
  if (!err) err   = strstr(modemBuf, "+CME ERROR");
  if (!err) err   = strstr(modemBuf, "ERROR");

  if (err) {
    size_t i = 0;
    while (err[i] && err[i] != '\r' && err[i] != '\n' &&
           i < sizeof(smsLastError) - 1) {
      smsLastError[i] = err[i];
      i++;
    }
    smsLastError[i] = '\0';
  } else {
    strncpy(smsLastError, "No response from modem", sizeof(smsLastError) - 1);
    smsLastError[sizeof(smsLastError) - 1] = '\0';
  }

  Serial.print(F("[sms] attempt "));
  Serial.print(smsAttempt);
  Serial.print(F(" failed: "));
  Serial.println(smsLastError);

  alertStepAt = millis();   // retry hold-off is measured from the failure
}

void alertService()
{
  switch (alertStep) {

    case AS_IDLE:
      return;

    case AS_DIAL: {
      Serial.println(F("Calling security..."));
      modemDiscard();
      sim800.print(F("ATD"));
      sim800.print(PHONE);
      sim800.println(F(";"));
      alertStepAt = millis();
      alertStep   = AS_RINGING;
      break;
    }

    case AS_RINGING: {
      // Bail out early if the network already told us the call failed.
      if (bufContains("NO CARRIER") || bufContains("BUSY") ||
          bufContains("NO ANSWER")  || bufContains("ERROR")) {
        callConnected = false;
        alertStep     = AS_HANGUP;
        break;
      }
      if (millis() - alertStepAt >= CALL_RING_MS) {
        // Rang the full window without a failure response - treat as delivered.
        callConnected = true;
        alertStep     = AS_HANGUP;
      }
      break;
    }

    case AS_HANGUP: {
      atSend("ATH", 3000);
      alertStepAt = millis();      // settle window is measured from the hangup
      alertStep   = AS_CALL_SETTLE;
      break;
    }

    case AS_CALL_SETTLE: {
      if (!atFinished()) break;
      // Announce the call outcome once, not on every pass through the wait.
      if (!settleAnnounced) {
        settleAnnounced = true;
        Serial.println(F("Call Ended"));
        Serial.print  (F("Call result: "));
        Serial.println(callConnected ? F("RANG / LIKELY DELIVERED") : F("FAILED"));
      }
      // Give the network time to release the call. Submitting CMGS into a
      // half-torn-down voice call is what produces "Short message transfer
      // rejected".
      if (millis() - alertStepAt < POST_CALL_SETTLE_MS) break;
      Serial.println(F("Sending SMS..."));
      alertStep = AS_SMS_TEXT_MODE;
      break;
    }

    case AS_SMS_TEXT_MODE: {
      smsAttempt++;
      modemDiscard();
      atSend("AT+CMGF=1", 3000);
      alertStep = AS_SMS_ADDRESS;
      break;
    }

    case AS_SMS_ADDRESS: {
      if (!atFinished()) break;
      modemDiscard();
      sim800.print(F("AT+CMGS=\""));
      sim800.print(PHONE);
      sim800.println(F("\""));
      alertStepAt = millis();
      alertStep   = AS_SMS_BODY;
      break;
    }

    case AS_SMS_BODY: {
      // The modem answers with '>' when it is ready for the message body.
      bool prompt  = bufContains(">");
      bool timeout = (millis() - alertStepAt) >= AT_TIMEOUT_MS;
      if (!prompt && !timeout) break;

      if (!prompt) {
        Serial.println(F("[sms] no '>' prompt from modem"));
        reportSmsFailure();
        alertStep = AS_SMS_RETRY;
        break;
      }

      char body[240];
      composeSms(body, sizeof(body));
      modemDiscard();
      sim800.print(body);
      sim800.write(26);            // Ctrl+Z ends the message
      alertStepAt = millis();
      alertStep   = AS_SMS_WAIT;
      break;
    }

    case AS_SMS_WAIT: {
      // Check for failure first: a "+CMS ERROR" line can arrive alongside the
      // echoed body, and treating a stray "OK" as success would hide it.
      if (bufContains("ERROR")) {
        reportSmsFailure();
        alertStep = AS_SMS_RETRY;
      } else if (bufContains("+CMGS")) {
        smsSent          = true;
        smsLastError[0]  = '\0';   // clear any error from a previous attempt
        Serial.println(F("SMS Sent Successfully"));
        alertStep = AS_FINISH;
      } else if ((millis() - alertStepAt) >= SMS_SEND_TIMEOUT_MS) {
        Serial.println(F("[sms] timed out waiting for +CMGS"));
        reportSmsFailure();
        alertStep = AS_SMS_RETRY;
      }
      break;
    }

    case AS_SMS_RETRY: {
      if (smsAttempt >= SMS_MAX_ATTEMPTS) {
        Serial.print(F("SMS FAILED after "));
        Serial.print(smsAttempt);
        Serial.println(F(" attempts"));
        smsSent   = false;
        alertStep = AS_FINISH;
        break;
      }
      if (millis() - alertStepAt < SMS_RETRY_DELAY_MS) {
        break;   // hold off before hitting the network again
      }
      Serial.print(F("[sms] retrying, attempt "));
      Serial.print(smsAttempt + 1);
      Serial.print(F(" of "));
      Serial.println(SMS_MAX_ATTEMPTS);
      alertStep = AS_SMS_TEXT_MODE;
      break;
    }

    case AS_FINISH: {
      const char *action = callConnected
                             ? (smsSent ? "Call + SMS Sent" : "Call Sent, SMS Failed")
                             : (smsSent ? "Call Failed, SMS Sent" : "Call + SMS Failed");
      recordHistory(alertTime, alertCause, action);
      Serial.print(F("[alert] complete - "));
      Serial.println(action);
      alertStep = AS_IDLE;
      break;
    }
  }
}

/* ==========================================================================
 *  WEB DASHBOARD
 * ========================================================================== */

const char INDEX_HTML[] PROGMEM = R"HTML(<!doctype html>
<html lang="en">
<head>
<meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1">
<title>Museum Guard</title>
<style>
  :root{
    --bg:#0e1116; --panel:#171c24; --line:#252c38; --text:#e6ebf2;
    --muted:#8b96a7; --ok:#2ecc8f; --warn:#f5a623; --bad:#ff4d5e; --accent:#5b9dff;
  }
  *{box-sizing:border-box}
  body{margin:0;font:15px/1.5 system-ui,-apple-system,Segoe UI,Roboto,sans-serif;
       background:var(--bg);color:var(--text);padding:16px}
  header{display:flex;flex-wrap:wrap;align-items:baseline;gap:10px;margin-bottom:14px}
  h1{font-size:19px;margin:0;letter-spacing:.2px}
  .sub{color:var(--muted);font-size:13px}
  #banner{display:none;background:var(--bad);color:#fff;font-weight:700;
          padding:12px 14px;border-radius:10px;margin-bottom:14px;
          animation:pulse 1s infinite}
  #banner.on{display:block}
  @keyframes pulse{50%{opacity:.55}}
  .grid{display:grid;gap:12px;grid-template-columns:repeat(auto-fit,minmax(230px,1fr))}
  .card{background:var(--panel);border:1px solid var(--line);border-radius:12px;padding:14px}
  .card h2{font-size:12px;text-transform:uppercase;letter-spacing:.09em;
           color:var(--muted);margin:0 0 10px}
  .row{display:flex;justify-content:space-between;gap:12px;padding:5px 0;
       border-bottom:1px solid var(--line)}
  .row:last-child{border-bottom:0}
  .row span:first-child{color:var(--muted)}
  .row span:last-child{font-weight:600;text-align:right}
  .ok{color:var(--ok)} .bad{color:var(--bad)} .warn{color:var(--warn)}
  table{width:100%;border-collapse:collapse;font-size:14px}
  th{text-align:left;font-size:11px;text-transform:uppercase;letter-spacing:.08em;
     color:var(--muted);font-weight:600;padding:6px 8px 6px 0;border-bottom:1px solid var(--line)}
  td{padding:8px 8px 8px 0;border-bottom:1px solid var(--line);vertical-align:top}
  tr:last-child td{border-bottom:0}
  .wrap{overflow-x:auto}
  footer{color:var(--muted);font-size:12px;margin-top:16px}
  .dot{display:inline-block;width:8px;height:8px;border-radius:50%;
       background:var(--ok);margin-right:7px;vertical-align:middle}
  .dot.bad{background:var(--bad)}
</style>
</head>
<body>
<header>
  <h1>Museum Artifact Guard</h1>
  <span class="sub" id="hdrSection">--</span>
</header>

<div id="banner">ALARM ACTIVE - ARTIFACT UNDER ATTACK</div>

<div class="grid">
  <div class="card">
    <h2>Artifact</h2>
    <div class="row"><span>Name</span><span id="artifact">--</span></div>
    <div class="row"><span>Section</span><span id="section">--</span></div>
    <div class="row"><span>Protection</span><span id="protection">--</span></div>
    <div class="row"><span>Status</span><span id="artifactStatus">--</span></div>
  </div>

  <div class="card">
    <h2>Live Status</h2>
    <div class="row"><span>System</span><span id="system">--</span></div>
    <div class="row"><span>IR Sensor 1</span><span id="ir1">--</span></div>
    <div class="row"><span>IR Sensor 2</span><span id="ir2">--</span></div>
    <div class="row"><span>Sound Sensor</span><span id="sound">--</span></div>
    <div class="row"><span>Sound Level</span><span id="soundLevel">--</span></div>
  </div>

  <div class="card">
    <h2>Communications</h2>
    <div class="row"><span>GSM</span><span id="gsm">--</span></div>
    <div class="row"><span>GSM Signal</span><span id="gsmSignal">--</span></div>
    <div class="row"><span>Modem</span><span id="modem">--</span></div>
    <div class="row"><span>Last SMS Error</span><span id="smsError">--</span></div>
    <div class="row"><span>Wi-Fi</span><span id="wifi">--</span></div>
    <div class="row"><span>Clients</span><span id="clients">--</span></div>
  </div>

  <div class="card">
    <h2>Alerts</h2>
    <div class="row"><span>Last Trigger</span><span id="lastCause">--</span></div>
    <div class="row"><span>Last Alert</span><span id="lastAlert">--</span></div>
    <div class="row"><span>Alerts (24h)</span><span id="alerts24h">--</span></div>
    <div class="row"><span>Uptime</span><span id="uptime">--</span></div>
  </div>
</div>

<div class="card" style="margin-top:12px">
  <h2>Alert History</h2>
  <div class="wrap">
    <table>
      <thead><tr><th>Time</th><th>Trigger</th><th>Action Taken</th></tr></thead>
      <tbody id="history"><tr><td colspan="3">No alerts recorded.</td></tr></tbody>
    </table>
  </div>
</div>

<footer><span class="dot" id="link"></span><span id="linkText">connecting...</span></footer>

<script>
function paint(el, text, good){
  el.textContent = text;
  el.className = good === null ? '' : (good ? 'ok' : 'bad');
}
function refresh(){
  fetch('/api').then(r=>r.json()).then(d=>{
    document.getElementById('hdrSection').textContent = d.section;
    document.getElementById('artifact').textContent   = d.artifact;
    document.getElementById('section').textContent    = d.section;
    document.getElementById('protection').textContent = d.protection;

    paint(document.getElementById('artifactStatus'), d.artifactStatus, d.artifactStatus==='Safe');
    paint(document.getElementById('system'),  d.system, !d.alarm);
    paint(document.getElementById('ir1'),     d.ir1,    d.ir1==='Clear');
    paint(document.getElementById('ir2'),     d.ir2,    d.ir2==='Clear');
    paint(document.getElementById('sound'),   d.sound,  d.sound==='Normal');
    paint(document.getElementById('gsm'),     d.gsm,    d.gsmReady);

    document.getElementById('soundLevel').textContent = d.soundLevel + ' / 1023';
    document.getElementById('gsmSignal').textContent  = d.gsmSignal;
    document.getElementById('modem').textContent      = d.modem;
    paint(document.getElementById('smsError'), d.smsError, d.smsError==='None');
    document.getElementById('wifi').textContent       = d.wifi;
    document.getElementById('clients').textContent    = d.clients;
    document.getElementById('lastCause').textContent  = d.lastCause;
    document.getElementById('lastAlert').textContent  = d.lastAlert;
    document.getElementById('alerts24h').textContent  = d.alerts24h;
    document.getElementById('uptime').textContent     = d.uptime;

    document.getElementById('banner').className = d.alarm ? 'on' : '';

    var tb = document.getElementById('history');
    if(!d.history.length){
      tb.innerHTML = '<tr><td colspan="3">No alerts recorded.</td></tr>';
    } else {
      tb.innerHTML = d.history.map(function(h){
        return '<tr><td>'+h.t+'</td><td>'+h.c+'</td><td>'+h.a+'</td></tr>';
      }).join('');
    }
    document.getElementById('link').className = 'dot';
    document.getElementById('linkText').textContent = 'live - updated every 2s';
  }).catch(function(){
    document.getElementById('link').className = 'dot bad';
    document.getElementById('linkText').textContent = 'connection lost';
  });
}
refresh();
setInterval(refresh, 2000);
</script>
</body>
</html>
)HTML";

void handleRoot()
{
  server.send_P(200, "text/html", INDEX_HTML);
}

void handleApi()
{
  char uptime[12];
  formatUptime(uptime, sizeof(uptime));

  char signalText[16];
  if (gsmSignal < 0) strncpy(signalText, "Unknown", sizeof(signalText));
  else               snprintf(signalText, sizeof(signalText), "%d / 31", gsmSignal);

  static char json[1800];
  int n = snprintf(json, sizeof(json),
    "{\"artifact\":\"%s\",\"section\":\"%s\",\"protection\":\"%s\","
    "\"system\":\"%s\",\"alarm\":%s,\"artifactStatus\":\"%s\","
    "\"ir1\":\"%s\",\"ir2\":\"%s\",\"sound\":\"%s\",\"soundLevel\":%d,"
    "\"gsm\":\"%s\",\"gsmReady\":%s,\"gsmSignal\":\"%s\",\"modem\":\"%s\","
    "\"smsError\":\"%s\","
    "\"wifi\":\"AP: %s (%s)\",\"clients\":%d,"
    "\"lastCause\":\"%s\",\"lastAlert\":\"%s\",\"alerts24h\":%u,\"uptime\":\"%s\","
    "\"history\":[",
    ARTIFACT_NAME, MUSEUM_SECTION, PROTECTION_MODE,
    alarmActive ? "Alarm Active" : (systemArmed() ? "Armed" : "Arming"),
    alarmActive ? "true" : "false",
    alarmActive ? "Under Attack" : "Safe",
    irSensor1.stable  ? "Triggered" : "Clear",
    irSensor2.stable  ? "Triggered" : "Clear",
    soundInput.stable ? "Loud Noise Detected" : "Normal",
    soundAnalogLevel,
    gsmStateText, gsmRegistered ? "true" : "false", signalText, modemActivity(),
    smsLastError[0] ? smsLastError : "None",
    AP_SSID, WiFi.softAPIP().toString().c_str(), WiFi.softAPgetStationNum(),
    lastCause, lastAlertTime, alertsInWindow, uptime);

  for (uint8_t i = 0; i < historyCount && n < (int)sizeof(json) - 120; i++) {
    n += snprintf(json + n, sizeof(json) - n,
                  "%s{\"t\":\"%s\",\"c\":\"%s\",\"a\":\"%s\"}",
                  i ? "," : "", history[i].time, history[i].cause, history[i].action);
  }
  snprintf(json + n, sizeof(json) - n, "]}");

  server.send(200, "application/json", json);
}

void startDashboard()
{
  WiFi.mode(WIFI_AP);
  WiFi.softAP(AP_SSID, AP_PASSWORD);

  server.on("/",    handleRoot);
  server.on("/api", handleApi);
  server.onNotFound([]() { server.send(404, "text/plain", "Not found"); });
  server.begin();

  Serial.println();
  Serial.println(F("Wi-Fi access point started"));
  Serial.print  (F("  SSID     : ")); Serial.println(AP_SSID);
  Serial.print  (F("  Password : ")); Serial.println(AP_PASSWORD);
  Serial.print  (F("  Dashboard: http://")); Serial.println(WiFi.softAPIP());
}

/* ==========================================================================
 *  BOOT MODEM DIAGNOSTICS  -  runs once, non-blocking, results on Serial
 * ========================================================================== */

const char *const BOOT_COMMANDS[] = {
  "AT",                  // is the modem alive
  "ATE0",                // stop echoing our own commands back
  "AT+CMEE=2",           // verbose errors - do this early so the rest report properly
  "ATI",                 // module identity
  "AT+CPIN?",            // is the SIM unlocked
  "AT+CREG?",            // network registration
  "AT+CSQ",              // signal quality
  "AT+COPS?",            // which operator
  "AT+CMGF=1",           // SMS text mode
  "AT+CSCS=\"GSM\"",     // 7-bit alphabet; UCS2 would cap the body at 70 chars
  "AT+CSMP=17,167,0,0",  // SMS submit params + 24h validity. Some networks
                         // reject messages sent with the modem's defaults.
  "AT+CSCA?",            // report the service centre - a blank or wrong SMSC
                         // is a classic cause of rejected SMS
  "AT+CLIP=1"            // caller ID on
};
const uint8_t BOOT_COMMAND_COUNT = sizeof(BOOT_COMMANDS) / sizeof(BOOT_COMMANDS[0]);

uint8_t  bootIndex     = 0;
bool     bootStarted   = false;
bool     smscApplied   = false;
uint32_t modemReadyAt  = 0;   // SIM800L needs a moment after power-up

void bootModemService()
{
  if (bootDone) return;

  if (!bootStarted) {
    if (millis() < modemReadyAt) return;
    bootStarted = true;
    Serial.println();
    Serial.println(F("-- SIM800L diagnostics --"));
    atSend(BOOT_COMMANDS[bootIndex]);
    return;
  }

  if (!atFinished()) return;

  parseModemStatus();
  bootIndex++;

  if (bootIndex >= BOOT_COMMAND_COUNT) {
    // Optional service-centre override, applied once if one was configured.
    if (SMSC_NUMBER[0] != '\0' && !smscApplied) {
      smscApplied = true;
      char cmd[40];
      snprintf(cmd, sizeof(cmd), "AT+CSCA=\"%s\"", SMSC_NUMBER);
      atSend(cmd, 3000);
      return;
    }
    bootDone = true;
    armedAt  = millis();
    Serial.println();
    Serial.println(F("================================"));
    Serial.print  (F("GSM: "));
    Serial.println(gsmRegistered ? F("Registered") : F("NOT registered"));
    if (!gsmRegistered) {
      Serial.println(F("WARNING: not registered - calls and SMS will fail."));
      Serial.println(F("Check antenna, SIM seating, and the 4V/2A supply."));
    }
    Serial.print  (F("Arming in "));
    Serial.print  (ARM_DELAY_MS / 1000);
    Serial.println(F("s - detection and buzzer are live now, call/SMS after."));
    Serial.println(F("================================"));
    return;
  }
  atSend(BOOT_COMMANDS[bootIndex]);
}

/* ---- Periodic registration / signal refresh ------------------------------ */
uint32_t lastGsmPoll  = 0;

void gsmPollService()
{
  // Never interfere with an alert in progress or the boot sequence.
  if (!bootDone || alertStep != AS_IDLE) return;

  if (gsmPollStage == 0) {
    if (millis() - lastGsmPoll < GSM_POLL_MS) return;
    lastGsmPoll = millis();
    atSend("AT+CSQ", 3000);
    gsmPollStage = 1;
    return;
  }

  if (!atFinished()) return;
  parseModemStatus();

  if (gsmPollStage == 1) {
    atSend("AT+CREG?", 3000);
    gsmPollStage = 2;
  } else {
    gsmPollStage = 0;
  }
}

/* ==========================================================================
 *  SERIAL HEARTBEAT
 * ========================================================================== */

uint32_t lastHeartbeat = 0;

void heartbeatService()
{
  if (millis() - lastHeartbeat < SERIAL_HEARTBEAT_MS) return;
  lastHeartbeat = millis();

  char uptime[12];
  formatUptime(uptime, sizeof(uptime));

  Serial.print(F("IR1: "));           Serial.print(irSensor1.stable  ? F("TRIGGERED") : F("CLEAR"));
  Serial.print(F(" | IR2: "));        Serial.print(irSensor2.stable  ? F("TRIGGERED") : F("CLEAR"));
  Serial.print(F(" | Sound Analog: "));Serial.print(soundAnalogLevel);
  Serial.print(F(" | Sound Digital: "));Serial.print(digitalRead(SOUND_D_PIN) ? F("HIGH") : F("LOW"));
  Serial.print(F(" | GSM: "));        Serial.print(gsmRegistered ? F("Registered") : F("Not registered"));
  Serial.print(F(" | Armed: "));      Serial.print(systemArmed() ? F("YES") : F("no"));
  Serial.print(F(" | Alarm: "));      Serial.print(alarmActive ? F("ON") : F("OFF"));
  Serial.print(F(" | Up: "));         Serial.print(uptime);
  Serial.print(F(" | Heap: "));       Serial.println(ESP.getFreeHeap());
}

/* ==========================================================================
 *  SETUP / LOOP
 * ========================================================================== */

void setup()
{
  Serial.begin(115200);
  sim800.begin(9600);

  pinMode(IR1_PIN,     INPUT);
  pinMode(IR2_PIN,     INPUT);
  pinMode(SOUND_D_PIN, INPUT);
  pinMode(BUZZER_PIN,  OUTPUT);
  buzzerStop();
  // SOUND_A_PIN needs no pinMode - it is read with analogRead().
  // The laser diodes are hard-wired to power and are never driven from here.

  for (uint8_t i = 0; i < HISTORY_SIZE; i++) {
    history[i].time[0] = history[i].cause[0] = history[i].action[0] = '\0';
  }

  Serial.println();
  Serial.println();
  Serial.println(F("================================"));
  Serial.println(F("MUSEUM ARTIFACT GUARD - BOOT"));
  Serial.print  (F("Artifact: ")); Serial.println(ARTIFACT_NAME);
  Serial.print  (F("Section : ")); Serial.println(MUSEUM_SECTION);
  checkSmsLength();
  Serial.println(F("================================"));

  startDashboard();

  // Give the SIM800L time to attach before talking to it, without blocking.
  modemReadyAt     = millis() + 5000;
  alertWindowStart = 0;
}

void loop()
{
  uptimeMs();          // keep the rollover counter honest
  modemPump();         // always drain the modem first
  server.handleClient();

  /* ---- Sensors ---------------------------------------------------------- */
  static uint32_t lastSample = 0;
  if (millis() - lastSample >= SENSOR_SAMPLE_MS) {
    lastSample = millis();

    bool wasTriggered = anySensorTriggered();
    sampleSensors();
    bool nowTriggered = anySensorTriggered();

    // Edge-triggered: fire once when the zone goes from clear to breached.
    if (!wasTriggered && nowTriggered) {
      onIntrusionDetected();
    }

    // The buzzer latches on until every sensor has returned to normal.
    if (alarmActive && !nowTriggered) {
      alarmActive = false;
      buzzerStop();
      Serial.println(F("[alarm] all sensors clear - buzzer off"));
    }
  }

  buzzerService();
  bootModemService();
  alertService();
  gsmPollService();
  heartbeatService();

  /* ---- Manual AT passthrough -------------------------------------------
   * Typing an AT command into the Serial Monitor forwards it to the modem.
   * Only allowed while the modem is idle so it cannot corrupt an alert.
   */
  if (bootDone && alertStep == AS_IDLE && gsmPollStage == 0) {
    while (Serial.available()) {
      sim800.write(Serial.read());
    }
  }

  yield();
}
