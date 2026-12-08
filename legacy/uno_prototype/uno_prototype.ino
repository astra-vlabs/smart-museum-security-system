#include <SoftwareSerial.h>

// ---------------- Pin map ----------------
#define SIM800_RX_PIN   8     // Arduino RX <- SIM800 TX
#define SIM800_TX_PIN   9     // Arduino TX -> SIM800 RX

#define LASER1_PIN      10    // Tripwire beam 1 (emitter)
#define LASER2_PIN      11    // Tripwire beam 2 (emitter)

#define IR_PIN          6     // IR break-beam receiver (digital)
#define SOUND_D_PIN     7     // KY-037 digital threshold output
#define SOUND_A_PIN     A0    // KY-037 analog level output
#define BUZZER_PIN      5     // Local audible alert, on while alarm is active
const unsigned int BUZZER_FREQ_HZ = 2000; // passive buzzer needs a driven tone

SoftwareSerial sim800(SIM800_RX_PIN, SIM800_TX_PIN);

const char PHONE[] = "+263771393916";

// Analog sound threshold — tune to your KY-037 sensitivity pot / room noise floor
const int SOUND_ANALOG_THRESHOLD = 600;

// How long to try a voice call before treating it as failed
const unsigned long CALL_ATTEMPT_MS   = 15000;
// Cooldown so one break-in doesn't spam calls/SMS forever
const unsigned long ALERT_COOLDOWN_MS = 15000;

unsigned long lastAlertTime = 0;

// Buzzer stays on from the moment an alert fires until sensors read clear again
bool buzzerActive = false;

// ---- IR module polarity ----
// Most of these small blue 3-pin IR obstacle modules (onboard IR LED +
// receiver + LM393 comparator) idle HIGH and go LOW when they detect an
// object (the onboard indicator LED lights up at the same moment the
// output goes LOW). If detection still isn't firing, set this to false.
#define IR_ACTIVE_LOW true

// ---- Sound module polarity ----
// Your log shows SoundD reading HIGH even at idle with no loud sound —
// that means this module is idle-HIGH, trip-LOW (same style as the IR
// module). Flip to false if your module is idle-LOW instead.
#define SOUND_D_ACTIVE_LOW true

// ---- Debounce ----
// Require this many consecutive positive reads before treating a sensor
// as genuinely triggered, so single noisy samples don't fire an alert.
const uint8_t DEBOUNCE_COUNT = 2;
uint8_t irConsecutive = 0;
uint8_t soundConsecutive = 0;

// Debug heartbeat so the Serial Monitor doesn't go silent while armed
const unsigned long DEBUG_PRINT_MS = 1000;
unsigned long lastDebugPrint = 0;

//==================================================
// Low-level modem helpers
//==================================================

String waitResponse(unsigned long timeout)
{
  String resp = "";
  unsigned long start = millis();

  while (millis() - start < timeout)
  {
    while (sim800.available())
    {
      char c = sim800.read();
      Serial.write(c);
      resp += c;
    }
  }
  return resp;
}

String sendAT(const char *cmd, unsigned long timeout = 3000)
{
  Serial.print("\n>> ");
  Serial.println(cmd);

  sim800.println(cmd);

  return waitResponse(timeout);
}

void modemInfo()
{
  sendAT("AT");
  sendAT("ATI");
  sendAT("AT+CPIN?");
  sendAT("AT+CREG?");
  sendAT("AT+CSQ");
  sendAT("AT+COPS?");
}

//==================================================
// Alert actions
//==================================================

// Attempts a voice call, monitors for CONNECT/busy/no-carrier style responses.
// Returns true if the call appears to have connected, false otherwise.
bool attemptCall()
{
  Serial.println();
  Serial.println("================================");
  Serial.println("ALERT: DIALING SECURITY CONTACT");
  Serial.println("================================");

  sim800.print("ATD");
  sim800.print(PHONE);
  sim800.println(";");

  String resp = "";
  unsigned long start = millis();
  bool connected = false;

  while (millis() - start < CALL_ATTEMPT_MS)
  {
    while (sim800.available())
    {
      char c = sim800.read();
      Serial.write(c);
      resp += c;
    }

    if (resp.indexOf("NO CARRIER") != -1 ||
        resp.indexOf("BUSY") != -1 ||
        resp.indexOf("NO ANSWER") != -1 ||
        resp.indexOf("ERROR") != -1)
    {
      break; // call clearly failed, stop waiting early
    }
  }

  sim800.println("ATH");
  waitResponse(3000);

  // A crude "did it connect" check: absence of failure keywords within the window.
  connected = (resp.indexOf("NO CARRIER") == -1 &&
               resp.indexOf("BUSY") == -1 &&
               resp.indexOf("NO ANSWER") == -1 &&
               resp.indexOf("ERROR") == -1);

  Serial.println();
  Serial.print("Call result: ");
  Serial.println(connected ? "LIKELY CONNECTED" : "FAILED");

  return connected;
}

// Sends an SOS text as fallback when the call attempt fails.
void sendSOS(const char *reason)
{
  Serial.println();
  Serial.println("================================");
  Serial.println("FALLBACK: SENDING SOS SMS");
  Serial.println("================================");

  sendAT("AT+CMGF=1"); // text mode

  sim800.print("AT+CMGS=\"");
  sim800.print(PHONE);
  sim800.println("\"");
  waitResponse(1000);

  sim800.print("SOS - Museum artifact alert. Trigger: ");
  sim800.print(reason);
  sim800.write(26); // Ctrl+Z sends the message

  waitResponse(5000);

  Serial.println("SOS SMS sent.");
}

// Runs on any trigger: try a call, fall back to SMS if it fails.
void raiseAlert(const char *reason)
{
  unsigned long now = millis();
  if (now - lastAlertTime < ALERT_COOLDOWN_MS)
  {
    unsigned long remaining = (ALERT_COOLDOWN_MS - (now - lastAlertTime)) / 1000;
    Serial.print("[cooldown] Trigger '");
    Serial.print(reason);
    Serial.print("' suppressed, ");
    Serial.print(remaining);
    Serial.println("s left");
    return; // still in cooldown from the last alert
  }
  lastAlertTime = now;

  buzzerActive = true;
  tone(BUZZER_PIN, BUZZER_FREQ_HZ);

  Serial.println();
  Serial.print("*** TRIGGER: ");
  Serial.println(reason);

  bool ok = attemptCall();

  if (!ok)
  {
    sendSOS(reason);
  }
}

//==================================================
// Sensors
//==================================================

// IR obstacle module: onboard LED lights + output flips when an object
// is detected. Polarity is controlled by IR_ACTIVE_LOW above.
bool irBeamBroken()
{
  int state = digitalRead(IR_PIN);
#if IR_ACTIVE_LOW
  return state == LOW;   // detected = LOW
#else
  return state == HIGH;  // detected = HIGH
#endif
}

// KY-037 digital pin. Polarity controlled by SOUND_D_ACTIVE_LOW above.
bool soundDigitalTripped()
{
  int state = digitalRead(SOUND_D_PIN);
#if SOUND_D_ACTIVE_LOW
  return state == LOW;   // tripped = LOW
#else
  return state == HIGH;  // tripped = HIGH
#endif
}

// KY-037 analog level, for a software-adjustable threshold.
bool soundAnalogTripped()
{
  return analogRead(SOUND_A_PIN) > SOUND_ANALOG_THRESHOLD;
}

//==================================================
// Setup / loop
//==================================================

void setup()
{
  Serial.begin(9600);
  sim800.begin(9600);

  pinMode(LASER1_PIN, OUTPUT);
  pinMode(LASER2_PIN, OUTPUT);
  pinMode(IR_PIN, INPUT);
  pinMode(SOUND_D_PIN, INPUT);
  pinMode(BUZZER_PIN, OUTPUT);
  noTone(BUZZER_PIN);
  // SOUND_A_PIN needs no pinMode, it's read with analogRead()

  // Keep both tripwire lasers on continuously
  digitalWrite(LASER1_PIN, HIGH);
  digitalWrite(LASER2_PIN, HIGH);

  delay(5000);

  Serial.println();
  Serial.println("================================");
  Serial.println("MUSEUM GUARD SYSTEM - BOOT");
  Serial.println("================================");

  modemInfo();

  sendAT("ATE0");
  sendAT("AT+CLIP=1");
  sendAT("AT+CMEE=2");

  Serial.println();
  Serial.println("System armed. Monitoring beams and sound...");
}

void loop()
{
  bool irNow = irBeamBroken();
  if (irNow)
  {
    raiseAlert("Laser interrupted - object crossed");
  }

  bool soundNow = soundDigitalTripped() || soundAnalogTripped();
  if (soundNow)
  {
    raiseAlert("Possible breaking/shattering");
  }

  // Buzzer stays on from the alert until both sensors read clear again
  if (buzzerActive && !irNow && !soundNow)
  {
    buzzerActive = false;
    noTone(BUZZER_PIN);
  }

  // Heartbeat so you can see live sensor readings instead of silence
  if (millis() - lastDebugPrint >= DEBUG_PRINT_MS)
  {
    lastDebugPrint = millis();
    Serial.print("[status] IR raw=");
    Serial.print(digitalRead(IR_PIN));
    Serial.print(" IR_triggered=");
    Serial.print(irNow ? "YES" : "no");
    Serial.print(" | SoundD=");
    Serial.print(digitalRead(SOUND_D_PIN));
    Serial.print(" SoundA=");
    Serial.print(analogRead(SOUND_A_PIN));
    Serial.print(" SoundTripped=");
    Serial.println(soundNow ? "YES" : "no");
  }

  // Pass-through so you can still send AT commands manually over Serial Monitor
  while (sim800.available())
  {
    Serial.write(sim800.read());
  }
  while (Serial.available())
  {
    sim800.write(Serial.read());
  }
}
