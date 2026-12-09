#include <Arduino.h>
// ============================================================================
// Shaker gripper firmware v3
// ----------------------------------------------------------------------------
// Goal of v3 (vs sketch_sep15a / v2):
//   * Keep the EXACT same wire protocol, pins, MAC/IP and default behavior.
//   * Push every close / force-sensing constant out to runtime so they can be
//     changed from Python over HTTP (or USB serial) WITHOUT re-flashing.
//   * Emit a rich trace in EVERY HTTP reply: what the FSR read, the baseline,
//     the active thresholds, how far the actuator travelled (mag + steps),
//     how long the close took, and WHY it stopped. The PC (Python) is expected
//     to poll /state and persist these traces to disk; the Arduino keeps NOTHING
//     on flash/SD so it can never run out of memory.
//
// Step size, extra squeeze, force thresholds, and timeout match v2 / sketch_sep15a.
// magMin is one 15 us step tighter than that sketch (1185 vs 1200) so a close
// that never sees the force sensor can still finish tighter, and a /more step
// is not refused until that new floor. The force STOP is intentionally stricter: a close stops
// on force only after confirmNeed consecutive averaged hits, holding position
// while the count is still short. confirmNeed=1 and avgN=1 restores the old
// single-sample stop, with no reflash.
// ============================================================================

// ---- Defaults (compiled-in). Runtime globals are initialised from these and
//      a /reset restores actuator position to initialMag. Changing a global via
//      HTTP/serial overrides the default until the next power cycle. ----------
#define DEFAULT_INITIAL_MAG   1600   // open / fully-retracted actuator position (us)
#define DEFAULT_MAG_MIN       1185   // most-closed position allowed (us). One step tighter than 1200.
#define DEFAULT_MAG_DELTA     15     // per-step retract amount while closing (us)
#define DEFAULT_FORCE_LIMIT   150    // stop when FSR reading < this (absolute)
#define DEFAULT_FORCE_DELTA   40     // stop when (baseline - reading) >= this
#define DEFAULT_CLOSE_MAX_MS  25000UL// abort a close that runs longer than this
#define DEFAULT_EXTRA_CLOSE   8      // extra squeeze (us) applied once on force trip
#define DEFAULT_CHECK_MS      500    // ms between close steps
#define DEFAULT_USE_HARD      1      // enable absolute force-limit criterion
#define DEFAULT_USE_DROP      1      // enable relative force-drop criterion
#define DEFAULT_CONFIRM       3      // consecutive checks required before a force stop
#define DEFAULT_AVG_N         8      // analog reads averaged into each force sample

// Coroutine framework
#include <AceRoutine.h>
using namespace ace_routine;

// Communication configuration
#define USE_ETHERNET 1 // 1 = HTTP on port 80 (AlabOS driver); 0 = USB serial only
#include <EtherCard.h>
#define NIP 192, 168, 1, 189
static byte mymac[] = { 0x74, 0x69, 0x30, 0x2F, 0x22, 0x31 }; // MAC address of the device
static byte myip[] = { NIP };
// v3 reply carries a much larger trace than v2, so the buffer grows back up.
// The target board is an Arduino Uno (ATmega328P, 2 KB SRAM). Sized to the
// worst-case reply (core trace ~472 B incl. headers; /config ~421 B) with a
// safety margin, and NOT bigger. Every status/reason string is kept in flash
// (F()/$F), so this leaves a healthy stack on the Uno.
static byte Ethernet::buffer[500];
BufferFiller bfill;

// Active command (enum avoids Arduino String heap use)
enum Command : uint8_t {
  CMD_NONE = 0,
  CMD_START_SHAKER,
  CMD_STOP_SHAKER,
  CMD_OPEN_GRIPPER,
  CMD_CLOSE_GRIPPER,
  CMD_RESET
};

// Gripper
#include <Servo.h>
#define analogIn A0 //Force sensing resistor
#define output5 9 //PWM for actuator
#define outputRelay5V 3 // For relay power
#define outputPower 2 // For power cutoff
Servo actuator;
bool gripper_detect = false;
int16_t mag = DEFAULT_INITIAL_MAG;
int16_t force_reading;
int16_t force_baseline = 1023;
unsigned long gripperTime, gripperTimePrev;
unsigned long closeStartTime;

// ---- Runtime-tunable close / force parameters (were #defines in v2) ----------
int16_t  initialMag    = DEFAULT_INITIAL_MAG;
int16_t  magMin        = DEFAULT_MAG_MIN;
int16_t  magDelta      = DEFAULT_MAG_DELTA;
int16_t  forceHardLimit= DEFAULT_FORCE_LIMIT;
int16_t  forceDropDelta= DEFAULT_FORCE_DELTA;
unsigned long closeMaxMs = DEFAULT_CLOSE_MAX_MS;
int16_t  extraCloseUs  = DEFAULT_EXTRA_CLOSE;
uint16_t gripperCheckMs= DEFAULT_CHECK_MS;
uint8_t  useHardLimit  = DEFAULT_USE_HARD;
uint8_t  useDropDelta  = DEFAULT_USE_DROP;
uint8_t  confirmNeed   = DEFAULT_CONFIRM; // consecutive force hits required to stop
uint8_t  avgN          = DEFAULT_AVG_N;   // analog reads averaged per sample
uint8_t  forceConfirms = 0;               // hits so far in the current close

bool extraClosePending = false;
bool extraApplied      = false;   // did the last close apply the extra squeeze?
uint8_t moreStepsPending = 0;

// ---- Trace of the most recent / in-progress close ---------------------------
int16_t closeSteps = 0;           // number of magDelta retract steps taken
unsigned long closeElapsedMs = 0; // elapsed time of the close when it stopped

enum GripperState : uint8_t { OPEN, CLOSE };
GripperState gripperState = OPEN;

// Why did the gripper last stop / what is it doing right now?
enum StopReason : uint8_t {
  SR_NONE = 0,
  SR_CLOSING,
  SR_FORCE_HARD,     // absolute FSR limit tripped
  SR_FORCE_DROP,     // relative FSR drop tripped
  SR_MAG_MIN,        // reached magMin without detecting the object (ERROR)
  SR_TIMEOUT,        // close ran longer than closeMaxMs (ERROR)
  SR_OPENED,         // gripper opened
  SR_MORE,           // finished extra /more steps
  SR_RESET           // system reset
};
StopReason stopReason = SR_NONE;

const __FlashStringHelper* gripperStateToString(GripperState state);
static const char* gripperStateJson(GripperState state);

const __FlashStringHelper* gripperStateToString(GripperState state) {
  switch (state) {
    case OPEN:  return F("OPEN");
    case CLOSE: return F("CLOSE");
    default:    return F("UNKNOWN");
  }
}

void readForceSensor() {
  // Average so one noisy conversion cannot trip the drop threshold or set the
  // close baseline. avgN is clamped at the setter; the guard is for safety.
  uint8_t n = avgN;
  if (n < 1) {
    n = 1;
  }
  unsigned long sum = 0;
  for (uint8_t i = 0; i < n; i++) {
    sum += (unsigned long)analogRead(analogIn);
  }
  force_reading = (int16_t)(sum / n);
  static unsigned long lastPrintMs = 0;
  unsigned long now = millis();
  if ((now - lastPrintMs) >= 5000) {
    lastPrintMs = now;
    Serial.print(F("Analog reading:"));
    Serial.println(force_reading);
  }
}

// Which force criterion (if any) says resistance is high enough to stop.
// 0 = none, 1 = absolute hard limit, 2 = relative drop from baseline.
uint8_t resistanceCode() {
  if (useHardLimit && force_reading < forceHardLimit) {
    return 1;
  }
  if (useDropDelta && (force_baseline - force_reading) >= forceDropDelta) {
    return 2;
  }
  return 0;
}

bool resistanceTooHigh() {
  return resistanceCode() != 0;
}

void holdGripperPosition() {
  actuator.writeMicroseconds(mag);
}

void printForceSettings() {
  Serial.print(F("force="));
  Serial.print(force_reading);
  Serial.print(F(" base="));
  Serial.print(force_baseline);
  Serial.print(F(" limit="));
  Serial.print(forceHardLimit);
  Serial.print(F(" delta="));
  Serial.print(forceDropDelta);
  Serial.print(F(" mag="));
  Serial.print(mag);
  Serial.print(F(" steps="));
  Serial.println(closeSteps);
}

void resetSystemState();

void stopCloseOnResistance(const __FlashStringHelper* reason) {
  holdGripperPosition();
  gripper_detect = true;
  gripperState = CLOSE;
  Serial.println(reason);
  Serial.print(F("holding mag="));
  Serial.println(mag);
  printForceSettings();
  resetSystemState();
}

bool retractOneStep() {
  if (mag < magMin + magDelta) {
    mag = magMin;
    actuator.writeMicroseconds(mag);
    return false;
  }
  mag = mag - magDelta;
  actuator.writeMicroseconds(mag);
  gripper_detect = true;
  gripperState = CLOSE;
  return true;
}

// Shaker
#define output1 19 //Start
#define output2 20 //Stop
unsigned long shakerTime, shakerTimePrev;
const uint16_t shakerDuration = 5000;
enum ShakerState : uint8_t { STARTING, STOPPING, ON, OFF };
ShakerState shakerState = OFF;

const __FlashStringHelper* shakerStateToString(ShakerState state);
static const char* shakerStateJson(ShakerState state);

const __FlashStringHelper* shakerStateToString(ShakerState state) {
  switch (state) {
    case STARTING: return F("STARTING");
    case STOPPING: return F("STOPPING");
    case ON:       return F("ON");
    case OFF:      return F("OFF");
    default:       return F("UNKNOWN");
  }
}

// Reset
unsigned long resetTime, resetTimePrev;
const uint16_t resetDuration = 5000;

// System state management
Command command = CMD_NONE;
enum SystemState : uint8_t { RUNNING, IDLE, ERROR };
SystemState systemState = IDLE;

const __FlashStringHelper* systemStateToString(SystemState state);
static const char* systemStateJson(SystemState state);

const __FlashStringHelper* systemStateToString(SystemState state) {
  switch (state) {
    case RUNNING: return F("RUNNING");
    case IDLE:    return F("IDLE");
    case ERROR:   return F("ERROR");
    default:      return F("UNKNOWN");
  }
}

// Flash-resident labels for JSON (EtherCard $F)
const char JSON_RUNNING[] PROGMEM = "RUNNING";
const char JSON_IDLE[] PROGMEM = "IDLE";
const char JSON_ERROR[] PROGMEM = "ERROR";
const char JSON_UNKNOWN[] PROGMEM = "UNKNOWN";
const char JSON_OPEN[] PROGMEM = "OPEN";
const char JSON_CLOSE[] PROGMEM = "CLOSE";
const char JSON_STARTING[] PROGMEM = "STARTING";
const char JSON_STOPPING[] PROGMEM = "STOPPING";
const char JSON_ON[] PROGMEM = "ON";
const char JSON_OFF[] PROGMEM = "OFF";
const char JSON_SR_NONE[] PROGMEM = "NONE";
const char JSON_SR_CLOSING[] PROGMEM = "CLOSING";
const char JSON_SR_FHARD[] PROGMEM = "FORCE_HARD_LIMIT";
const char JSON_SR_FDROP[] PROGMEM = "FORCE_DROP_DELTA";
const char JSON_SR_MAGMIN[] PROGMEM = "MAG_MIN_NO_DETECT";
const char JSON_SR_TIMEOUT[] PROGMEM = "TIMEOUT";
const char JSON_SR_OPENED[] PROGMEM = "OPENED";
const char JSON_SR_MORE[] PROGMEM = "MORE_DONE";
const char JSON_SR_RESET[] PROGMEM = "RESET";

static const char* systemStateJson(SystemState state) {
  switch (state) {
    case RUNNING: return JSON_RUNNING;
    case IDLE:    return JSON_IDLE;
    case ERROR:   return JSON_ERROR;
    default:      return JSON_UNKNOWN;
  }
}

static const char* gripperStateJson(GripperState state) {
  switch (state) {
    case OPEN:  return JSON_OPEN;
    case CLOSE: return JSON_CLOSE;
    default:    return JSON_UNKNOWN;
  }
}

static const char* shakerStateJson(ShakerState state) {
  switch (state) {
    case STARTING: return JSON_STARTING;
    case STOPPING: return JSON_STOPPING;
    case ON:       return JSON_ON;
    case OFF:      return JSON_OFF;
    default:       return JSON_UNKNOWN;
  }
}

static const char* stopReasonJson(StopReason s) {
  switch (s) {
    case SR_NONE:      return JSON_SR_NONE;
    case SR_CLOSING:   return JSON_SR_CLOSING;
    case SR_FORCE_HARD:return JSON_SR_FHARD;
    case SR_FORCE_DROP:return JSON_SR_FDROP;
    case SR_MAG_MIN:   return JSON_SR_MAGMIN;
    case SR_TIMEOUT:   return JSON_SR_TIMEOUT;
    case SR_OPENED:    return JSON_SR_OPENED;
    case SR_MORE:      return JSON_SR_MORE;
    case SR_RESET:     return JSON_SR_RESET;
    default:           return JSON_UNKNOWN;
  }
}

// ----------------------------------------------------------------------------
// Rich JSON reply. Every endpoint returns this full snapshot so that each
// command the PC sends gets back the sensor readings, the active thresholds,
// how far the actuator closed (mag, close_steps, travel = initial_mag - mag),
// how long it took (close_ms), and why it stopped (stop_reason).
//
// Backward compatible: the keys the AlabOS ShakerWMC driver reads
// (communication_status, reason, system_status, gripper_status, shaker_status,
// force_reading, mag) are all still present with identical meaning. Extra keys
// are additive and safe for existing JSON parsing.
//
// $S = RAM string, $F = PROGMEM string, $D = signed 16-bit int.
// Note: close_ms / close_max_ms are emitted as 16-bit ints; values above 32767
// (i.e. timeouts beyond ~32.7 s) will wrap in the display only, not in logic.
// ----------------------------------------------------------------------------
// communicationStatus and reason are PROGMEM strings (pass with F("...")) so the
// many reason literals live in flash, not the Uno's scarce SRAM.
//
// To keep the reply buffer small on the 2 KB Uno, the payload is split into two
// shapes that share nothing but the header:
//   * CORE  (sendHTTPJSONReply): returned by every motion/command + /state. It
//     carries status, what the FSR read (force_reading/baseline + the active
//     thresholds), how far the actuator closed (mag, close_steps), how long it
//     took (close_ms) and WHY it stopped (stop_reason). This is the "what each
//     sensor read / to what extent it closed / why" trace the PC logs.
//   * CONFIG (sendConfigReply): returned by the setter endpoints and /config. It
//     echoes every runtime tunable so Python can read/verify them on demand.
static void emitHttpHeader(int httpStatusCode, BufferFiller& buf) {
  if (httpStatusCode == 200) {
    buf.emit_p(PSTR(
        "HTTP/1.0 200 OK\r\n"
        "Content-Type: application/json\r\n"
        "\r\n"));
  } else {
    buf.emit_p(PSTR(
        "HTTP/1.0 404 Not Found\r\n"
        "Content-Type: application/json\r\n"
        "\r\n"));
  }
}

static void sendHTTPJSONReply(int httpStatusCode, const __FlashStringHelper* communicationStatus, const __FlashStringHelper* reason, BufferFiller& buf) {
  emitHttpHeader(httpStatusCode, buf);
  buf.emit_p(PSTR(
      "{\"communication_status\":\"$F\",\"reason\":\"$F\","
      "\"system_status\":\"$F\",\"gripper_status\":\"$F\",\"shaker_status\":\"$F\","
      "\"stop_reason\":\"$F\","
      "\"force_reading\":\"$D\",\"force_baseline\":\"$D\","
      "\"force_limit\":\"$D\",\"force_delta\":\"$D\","
      "\"mag\":\"$D\",\"close_steps\":\"$D\",\"close_ms\":\"$D\","
      "\"extra_applied\":\"$D\",\"more_pending\":\"$D\","
      "\"force_confirms\":\"$D\"}"),
      reinterpret_cast<const char*>(communicationStatus),
      reinterpret_cast<const char*>(reason),
      systemStateJson(systemState),
      gripperStateJson(gripperState),
      shakerStateJson(shakerState),
      stopReasonJson(stopReason),
      (int)force_reading,
      (int)force_baseline,
      (int)forceHardLimit,
      (int)forceDropDelta,
      (int)mag,
      (int)closeSteps,
      (int)closeElapsedMs,
      (int)(extraApplied ? 1 : 0),
      (int)moreStepsPending,
      (int)forceConfirms);
}

// Full dump of the runtime-tunable close / force parameters (plus live mag and
// force for context). Returned by the setter endpoints and GET /config.
static void sendConfigReply(int httpStatusCode, const __FlashStringHelper* communicationStatus, const __FlashStringHelper* reason, BufferFiller& buf) {
  emitHttpHeader(httpStatusCode, buf);
  buf.emit_p(PSTR(
      "{\"communication_status\":\"$F\",\"reason\":\"$F\","
      "\"force_limit\":\"$D\",\"force_delta\":\"$D\","
      "\"use_hard\":\"$D\",\"use_drop\":\"$D\","
      "\"mag\":\"$D\",\"mag_min\":\"$D\",\"mag_delta\":\"$D\",\"initial_mag\":\"$D\","
      "\"extra_close_us\":\"$D\",\"check_ms\":\"$D\",\"close_max_ms\":\"$D\","
      "\"confirm_need\":\"$D\",\"avg_n\":\"$D\","
      "\"force_reading\":\"$D\"}"),
      reinterpret_cast<const char*>(communicationStatus),
      reinterpret_cast<const char*>(reason),
      (int)forceHardLimit,
      (int)forceDropDelta,
      (int)useHardLimit,
      (int)useDropDelta,
      (int)mag,
      (int)magMin,
      (int)magDelta,
      (int)initialMag,
      (int)extraCloseUs,
      (int)gripperCheckMs,
      (int)closeMaxMs,
      (int)confirmNeed,
      (int)avgN,
      (int)force_reading);
}

static void getState(const char* data, BufferFiller& buf) {
  sendHTTPJSONReply(200, F("SUCCESS"), F("Communication with the device is successful."), buf);
}

static void getConfig(const char* data, BufferFiller& buf) {
  sendConfigReply(200, F("SUCCESS"), F("Current configuration."), buf);
}

static void page_404(const char* data, BufferFiller& buf) {
  sendHTTPJSONReply(404, F("FAILED"), F("Requested endpoint not found."), buf);
}

void resetSystemState() {
  systemState = IDLE;
  command = CMD_NONE;
}

void shakerStart() {
  Serial.println(F("Clicker starts the shaker"));
  systemState = RUNNING;
  shakerTime = millis();
  shakerTimePrev = shakerTime;
  command = CMD_START_SHAKER;
}

static void shakerStart(const char* data, BufferFiller& buf) {
  shakerStart();
  sendHTTPJSONReply(200, F("SUCCESS"), F("Communication with the device is successful."), buf);
}

void shakerStop() {
  Serial.println(F("Machine stops"));
  systemState = RUNNING;
  shakerTime = millis();
  shakerTimePrev = shakerTime;
  command = CMD_STOP_SHAKER;
}

static void shakerStop(const char* data, BufferFiller& buf) {
  shakerStop();
  sendHTTPJSONReply(200, F("SUCCESS"), F("Communication with the device is successful."), buf);
}

COROUTINE(shaker) {
  COROUTINE_LOOP() {
    COROUTINE_DELAY(30);
    if (systemState == RUNNING && command == CMD_START_SHAKER) {
      shakerTime = millis();
      digitalWrite(outputRelay5V, HIGH);
      digitalWrite(outputPower, HIGH);
      digitalWrite(output1, HIGH);
      shakerState = STARTING;
      if ((shakerTime - shakerTimePrev) > shakerDuration) {
        shakerTimePrev = shakerTime;
        digitalWrite(output1, LOW);
        resetSystemState();
        shakerState = ON;
      }
    }
    else if (systemState == RUNNING && command == CMD_STOP_SHAKER) {
      shakerTime = millis();
      digitalWrite(outputRelay5V, HIGH);
      digitalWrite(outputPower, LOW);
      digitalWrite(output2, HIGH);
      shakerState = STOPPING;
      if ((shakerTime - shakerTimePrev) > shakerDuration) {
        shakerTimePrev = shakerTime;
        digitalWrite(output2, LOW);
        resetSystemState();
        shakerState = OFF;
      }
    }
    else {
      digitalWrite(outputRelay5V, HIGH);
      digitalWrite(outputPower, HIGH);
      digitalWrite(output1, LOW);
      digitalWrite(output2, LOW);
    }
  }
}

COROUTINE(gripper) {
  COROUTINE_LOOP() {
    COROUTINE_DELAY(30);
    readForceSensor();
    COROUTINE_DELAY(30);

    if (moreStepsPending > 0) {
      gripperTime = millis();
      if ((gripperTime - gripperTimePrev) > gripperCheckMs) {
        gripperTimePrev = gripperTime;
        if (!retractOneStep()) {
          Serial.println(F("more: already at magMin."));
          moreStepsPending = 0;
        } else {
          moreStepsPending--;
          closeSteps++;
          Serial.print(F("more step mag="));
          Serial.print(mag);
          Serial.print(F(" remaining="));
          Serial.println(moreStepsPending);
          printForceSettings();
        }
        if (moreStepsPending == 0) {
          holdGripperPosition();
          stopReason = SR_MORE;
          resetSystemState();
        }
      }
    }
    else if (systemState == RUNNING && command == CMD_OPEN_GRIPPER) {
      Serial.println(F("opening gripper."));
      mag = initialMag;
      actuator.writeMicroseconds(mag);
      COROUTINE_DELAY(3000);
      Serial.println(F("opened."));
      gripper_detect = false;
      gripperState = OPEN;
      stopReason = SR_OPENED;
      closeSteps = 0;
      extraApplied = false;
      forceConfirms = 0;
      resetSystemState();
    }
    else if (systemState == RUNNING && command == CMD_CLOSE_GRIPPER) {
      gripperTime = millis();
      closeElapsedMs = gripperTime - closeStartTime;
      if ((gripperTime - closeStartTime) > closeMaxMs) {
        Serial.println(F("close timed out; stopping retraction."));
        gripperState = CLOSE;
        systemState = ERROR;
        stopReason = SR_TIMEOUT;
        command = CMD_NONE;
      }
      else if ((gripperTime - gripperTimePrev) > gripperCheckMs) {
        gripperTimePrev = gripperTime;
        readForceSensor();

        uint8_t rc = resistanceCode();
        if (rc) {
          // Hold in place until the same condition has held for confirmNeed
          // checks. A one-sample glitch resets on the next quiet read below.
          if (forceConfirms < 255) {
            forceConfirms++;
          }
          if (forceConfirms >= confirmNeed) {
            if (extraClosePending && mag >= (magMin + extraCloseUs)) {
              extraClosePending = false;
              mag = mag - extraCloseUs;
              actuator.writeMicroseconds(mag);
              extraApplied = true;
              Serial.print(F("extra close mag="));
              Serial.println(mag);
            }
            extraClosePending = false;
            stopReason = (rc == 1) ? SR_FORCE_HARD : SR_FORCE_DROP;
            stopCloseOnResistance(F("resistance limit reached; stopped closing."));
          } else {
            holdGripperPosition();
            Serial.print(F("force confirm "));
            Serial.print(forceConfirms);
            Serial.print(F("/"));
            Serial.println(confirmNeed);
          }
        }
        else if (mag >= magMin) {
          forceConfirms = 0;
          mag = mag - magDelta;
          actuator.writeMicroseconds(mag);
          closeSteps++;
          Serial.print(F("close step mag="));
          Serial.println(mag);
        }
        else {
          Serial.println(F("closed to maximum but program failed to detect the object."));
          gripperState = CLOSE;
          systemState = ERROR;
          stopReason = SR_MAG_MIN;
          command = CMD_NONE;
        }
      }
    }
    else if (gripperState == CLOSE) {
      holdGripperPosition();
    }
  }
}

void gripperOpen() {
  Serial.println(F("Opening the gripper"));
  systemState = RUNNING;
  moreStepsPending = 0;
  gripperTime = millis();
  gripperTimePrev = gripperTime;
  command = CMD_OPEN_GRIPPER;
}

static void gripperOpen(const char* data, BufferFiller& buf) {
  gripperOpen();
  sendHTTPJSONReply(200, F("SUCCESS"), F("Communication with the device is successful."), buf);
}

void gripperClose() {
  Serial.println(F("Close function called"));
  systemState = RUNNING;
  gripper_detect = false;
  extraClosePending = true;
  extraApplied = false;
  moreStepsPending = 0;
  closeSteps = 0;
  closeElapsedMs = 0;
  forceConfirms = 0;
  stopReason = SR_CLOSING;
  gripperTime = millis();
  gripperTimePrev = gripperTime;
  closeStartTime = gripperTime;
  readForceSensor();
  force_baseline = force_reading;
  Serial.print(F("Close force baseline: "));
  Serial.println(force_baseline);
  printForceSettings();
  command = CMD_CLOSE_GRIPPER;
}

static void gripperClose(const char* data, BufferFiller& buf) {
  gripperClose();
  sendHTTPJSONReply(200, F("SUCCESS"), F("Communication with the device is successful."), buf);
}

void gripperMore(int steps) {
  if (steps < 1) {
    steps = 1;
  }
  if (steps > 20) {
    steps = 20;
  }
  if (systemState == RUNNING && command == CMD_CLOSE_GRIPPER) {
    Serial.println(F("more: ignored while a close is in progress; wait for stop."));
    return;
  }
  moreStepsPending = (uint8_t)(moreStepsPending + steps);
  if (moreStepsPending > 20) {
    moreStepsPending = 20;
  }
  systemState = RUNNING;
  gripperTime = millis();
  gripperTimePrev = gripperTime;
  Serial.print(F("more: queued "));
  Serial.print(steps);
  Serial.print(F(" step(s), total pending="));
  Serial.println(moreStepsPending);
}

static void gripperMore(const char* data, BufferFiller& buf) {
  // Optional count: "GET /more/3"; defaults to 1. Guard against the '/' in the
  // trailing "HTTP/1.0" by only reading a digit that immediately follows /more.
  int steps = 1;
  if (data[9] == '/' && data[10] >= '0' && data[10] <= '9') {
    steps = atoi(data + 10);
  }
  gripperMore(steps);
  sendHTTPJSONReply(200, F("SUCCESS"), F("Queued extra retract step(s)."), buf);
}

// ---- Runtime setters (clamped to safe ranges) -------------------------------
static int clampi(int v, int lo, int hi) {
  if (v < lo) return lo;
  if (v > hi) return hi;
  return v;
}

void setForceHardLimit(int value) {
  forceHardLimit = (int16_t)clampi(value, 0, 1023);
  Serial.print(F("forceHardLimit set to "));
  Serial.println(forceHardLimit);
  printForceSettings();
}

void setForceDropDelta(int value) {
  forceDropDelta = (int16_t)clampi(value, 0, 1023);
  Serial.print(F("forceDropDelta set to "));
  Serial.println(forceDropDelta);
  printForceSettings();
}

void setInitialMag(int value) {
  initialMag = (int16_t)clampi(value, 1000, 2000);
  Serial.print(F("initialMag set to "));
  Serial.println(initialMag);
}

void setMagMin(int value) {
  magMin = (int16_t)clampi(value, 800, 2000);
  Serial.print(F("magMin set to "));
  Serial.println(magMin);
}

void setMagDelta(int value) {
  magDelta = (int16_t)clampi(value, 1, 100);
  Serial.print(F("magDelta set to "));
  Serial.println(magDelta);
}

void setExtraClose(int value) {
  extraCloseUs = (int16_t)clampi(value, 0, 200);
  Serial.print(F("extraCloseUs set to "));
  Serial.println(extraCloseUs);
}

void setCheckMs(int value) {
  gripperCheckMs = (uint16_t)clampi(value, 10, 5000);
  Serial.print(F("gripperCheckMs set to "));
  Serial.println(gripperCheckMs);
}

void setCloseMaxMs(long value) {
  if (value < 1000) value = 1000;
  if (value > 600000L) value = 600000L;
  closeMaxMs = (unsigned long)value;
  Serial.print(F("closeMaxMs set to "));
  Serial.println(closeMaxMs);
}

void setUseHard(int value) {
  useHardLimit = value ? 1 : 0;
  Serial.print(F("useHardLimit set to "));
  Serial.println(useHardLimit);
}

void setUseDrop(int value) {
  useDropDelta = value ? 1 : 0;
  Serial.print(F("useDropDelta set to "));
  Serial.println(useDropDelta);
}

void setConfirmNeed(int value) {
  confirmNeed = (uint8_t)clampi(value, 1, 10);
  Serial.print(F("confirmNeed set to "));
  Serial.println(confirmNeed);
}

void setAvgN(int value) {
  avgN = (uint8_t)clampi(value, 1, 16);
  Serial.print(F("avgN set to "));
  Serial.println(avgN);
}

COROUTINE(reset) {
  COROUTINE_LOOP() {
    COROUTINE_DELAY(30);
    if (systemState == RUNNING && command == CMD_RESET) {
      resetTime = millis();
      digitalWrite(output2, HIGH);
      if ((resetTime - resetTimePrev) > resetDuration) {
        resetTimePrev = resetTime;
        digitalWrite(output2, LOW);
        gripperState = OPEN;
        mag = initialMag;
        actuator.writeMicroseconds(mag);
        stopReason = SR_RESET;
        closeSteps = 0;
        extraApplied = false;
        forceConfirms = 0;
        COROUTINE_DELAY(3000);
        resetSystemState();
      }
    }
  }
}

void resetSystem() {
  Serial.println(F("Resetting the system."));
  systemState = RUNNING;
  resetTime = millis();
  resetTimePrev = resetTime;
  command = CMD_RESET;
}

static void resetSystem(const char* data, BufferFiller& buf) {
  resetSystem();
  sendHTTPJSONReply(200, F("SUCCESS"), F("Communication with the device is successful."), buf);
}

void applySerialCommand(char* line) {
  for (char* p = line; *p; p++) {
    if (*p >= 'A' && *p <= 'Z') {
      *p = *p - 'A' + 'a';
    }
  }
  if (strcmp(line, "open") == 0) {
    gripperOpen();
  } else if (strcmp(line, "close") == 0) {
    gripperClose();
  } else if (strncmp(line, "more", 4) == 0) {
    int steps = 1;
    if (line[4] == ' ' || line[4] == '\t') {
      steps = atoi(line + 5);
    }
    gripperMore(steps);
  } else if (strncmp(line, "limit ", 6) == 0) {
    setForceHardLimit(atoi(line + 6));
  } else if (strcmp(line, "limit") == 0) {
    printForceSettings();
  } else if (strncmp(line, "delta ", 6) == 0) {
    setForceDropDelta(atoi(line + 6));
  } else if (strcmp(line, "delta") == 0) {
    printForceSettings();
  } else if (strncmp(line, "magmin ", 7) == 0) {
    setMagMin(atoi(line + 7));
  } else if (strncmp(line, "magdelta ", 9) == 0) {
    setMagDelta(atoi(line + 9));
  } else if (strncmp(line, "initmag ", 8) == 0) {
    setInitialMag(atoi(line + 8));
  } else if (strncmp(line, "extra ", 6) == 0) {
    setExtraClose(atoi(line + 6));
  } else if (strncmp(line, "checkms ", 8) == 0) {
    setCheckMs(atoi(line + 8));
  } else if (strncmp(line, "closemax ", 9) == 0) {
    setCloseMaxMs(atol(line + 9));
  } else if (strncmp(line, "usehard ", 8) == 0) {
    setUseHard(atoi(line + 8));
  } else if (strncmp(line, "usedrop ", 8) == 0) {
    setUseDrop(atoi(line + 8));
  } else if (strncmp(line, "confirm ", 8) == 0) {
    setConfirmNeed(atoi(line + 8));
  } else if (strncmp(line, "avgn ", 5) == 0) {
    setAvgN(atoi(line + 5));
  } else if (strcmp(line, "start") == 0) {
    shakerStart();
  } else if (strcmp(line, "stop") == 0) {
    shakerStop();
  } else if (strcmp(line, "reset") == 0) {
    resetSystem();
  } else if (strcmp(line, "state") == 0) {
    Serial.print(F("system="));
    Serial.print(systemStateToString(systemState));
    Serial.print(F(" gripper="));
    Serial.print(gripperStateToString(gripperState));
    Serial.print(F(" shaker="));
    Serial.print(shakerStateToString(shakerState));
    Serial.print(F(" "));
    printForceSettings();
  } else if (line[0] != '\0') {
    Serial.println(F("cmds: open close more[n] limit[n] delta[n] magmin[n] magdelta[n]"));
    Serial.println(F("  initmag[n] extra[n] checkms[n] closemax[n] usehard[0/1] usedrop[0/1]"));
    Serial.println(F("  confirm[n] avgn[n] start stop reset state"));
  }
}

COROUTINE(handleSerialCommand) {
  COROUTINE_LOOP() {
    COROUTINE_DELAY(30);
    static char buf[28];
    static uint8_t idx = 0;
    while (Serial.available()) {
      char c = Serial.read();
      if (c == '\r') {
        continue;
      }
      if (c == '\n') {
        buf[idx] = '\0';
        idx = 0;
        applySerialCommand(buf);
      } else if (idx < sizeof(buf) - 1) {
        buf[idx++] = c;
      }
    }
  }
}

COROUTINE(handleRemoteRequest) {
  COROUTINE_LOOP() {
    COROUTINE_DELAY(30);
#if USE_ETHERNET
    word len = ether.packetReceive();
    word pos = ether.packetLoop(len);

    if (pos) {
      bfill = ether.tcpOffset();
      char* data = (char *) Ethernet::buffer + pos;

      if (strncmp("GET /start", data, 10) == 0) {
        shakerStart(data, bfill);
      }
      else if (strncmp("GET /stop", data, 9) == 0) {
        shakerStop(data, bfill);
      }
      else if (strncmp("GET /state", data, 10) == 0) {
        getState(data, bfill);
      }
      else if (strncmp("GET /gripper-open", data, 17) == 0) {
        gripperOpen(data, bfill);
      }
      else if (strncmp("GET /gripper-close", data, 18) == 0) {
        gripperClose(data, bfill);
      }
      else if (strncmp("GET /more", data, 9) == 0) {
        gripperMore(data, bfill);
      }
      else if (strncmp("GET /config", data, 11) == 0) {
        getConfig(data, bfill);
      }
      else if (strncmp("GET /limit/", data, 11) == 0) {
        setForceHardLimit(atoi(data + 11));
        sendConfigReply(200, F("SUCCESS"), F("Force hard limit updated."), bfill);
      }
      else if (strncmp("GET /delta/", data, 11) == 0) {
        setForceDropDelta(atoi(data + 11));
        sendConfigReply(200, F("SUCCESS"), F("Force drop delta updated."), bfill);
      }
      else if (strncmp("GET /magmin/", data, 12) == 0) {
        setMagMin(atoi(data + 12));
        sendConfigReply(200, F("SUCCESS"), F("magMin updated."), bfill);
      }
      else if (strncmp("GET /magdelta/", data, 14) == 0) {
        setMagDelta(atoi(data + 14));
        sendConfigReply(200, F("SUCCESS"), F("magDelta updated."), bfill);
      }
      else if (strncmp("GET /initmag/", data, 13) == 0) {
        setInitialMag(atoi(data + 13));
        sendConfigReply(200, F("SUCCESS"), F("initialMag updated."), bfill);
      }
      else if (strncmp("GET /extraclose/", data, 16) == 0) {
        setExtraClose(atoi(data + 16));
        sendConfigReply(200, F("SUCCESS"), F("extraCloseUs updated."), bfill);
      }
      else if (strncmp("GET /checkms/", data, 13) == 0) {
        setCheckMs(atoi(data + 13));
        sendConfigReply(200, F("SUCCESS"), F("gripperCheckMs updated."), bfill);
      }
      else if (strncmp("GET /closemax/", data, 14) == 0) {
        setCloseMaxMs(atol(data + 14));
        sendConfigReply(200, F("SUCCESS"), F("closeMaxMs updated."), bfill);
      }
      else if (strncmp("GET /usehard/", data, 13) == 0) {
        setUseHard(atoi(data + 13));
        sendConfigReply(200, F("SUCCESS"), F("useHardLimit updated."), bfill);
      }
      else if (strncmp("GET /usedrop/", data, 13) == 0) {
        setUseDrop(atoi(data + 13));
        sendConfigReply(200, F("SUCCESS"), F("useDropDelta updated."), bfill);
      }
      else if (strncmp("GET /confirm/", data, 13) == 0) {
        setConfirmNeed(atoi(data + 13));
        sendConfigReply(200, F("SUCCESS"), F("confirmNeed updated."), bfill);
      }
      else if (strncmp("GET /avgn/", data, 10) == 0) {
        setAvgN(atoi(data + 10));
        sendConfigReply(200, F("SUCCESS"), F("avgN updated."), bfill);
      }
      else if (strncmp("GET /reset", data, 10) == 0) {
        resetSystem(data, bfill);
      }
      else {
        page_404(data, bfill);
      }
      ether.httpServerReply(bfill.position());
    }
#endif
  }
}

void setup()
{
  Serial.begin(9600);

  Serial.println(F("Micro turned on. (shaker gripper v3)"));

#if USE_ETHERNET
  if (ether.begin(sizeof Ethernet::buffer, mymac) == 0)
    Serial.println(F("Failed to access Ethernet controller"));
  else {
    ether.staticSetup(myip);
    Serial.print(F("IP was set to: "));
    for (uint8_t i = 0; i < 4; i++) {
      Serial.print(myip[i]);
      if (i < 3) Serial.print('.');
    }
    Serial.println();
    Serial.println(F("HTTP: /start /stop /state /gripper-open /gripper-close /more[/n] /reset"));
    Serial.println(F("      /limit/N /delta/N /magmin/N /magdelta/N /initmag/N"));
    Serial.println(F("      /extraclose/N /checkms/N /closemax/N /usehard/N /usedrop/N"));
    Serial.println(F("      /confirm/N /avgn/N /config"));
  }
#else
  Serial.println(F("Ethernet disabled; using USB serial."));
#endif
  actuator.attach(output5);
  pinMode(analogIn, INPUT_PULLUP);
  pinMode(output1, OUTPUT);
  pinMode(output2, OUTPUT);
  digitalWrite(output1, LOW);
  digitalWrite(output2, LOW);
  pinMode(outputRelay5V, OUTPUT);
  pinMode(outputPower, OUTPUT);
  digitalWrite(outputPower, HIGH);
  shakerStop();
  actuator.writeMicroseconds(mag);
  gripperState = OPEN;
  Serial.println(F("shaker and gripper started."));
  gripperTime = millis();
  gripperTimePrev = millis();
  shakerTime = millis();
  shakerTimePrev = millis();
  resetTime = millis();
  resetTimePrev = millis();
  readForceSensor();
}

void loop()
{
  digitalWrite(outputRelay5V, HIGH);
  handleSerialCommand.runCoroutine();
  handleRemoteRequest.runCoroutine();
  gripper.runCoroutine();
  shaker.runCoroutine();
  reset.runCoroutine();
}
