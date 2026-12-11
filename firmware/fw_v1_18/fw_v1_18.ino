/*
  Lionel O27 Controller — Arduino Nano ESP32
  Firmware: FW v1.18
  Compatible UI: UI v1.11
  Date: 2026-12-10
  Status: TESTED CURRENT RELEASE — user-confirmed hardware test.

  PURPOSE OF FW v1.18
  -------------------
  Replace the MG90S throttle servo with the ordered HOOYIJ MG90D-270
  positional servo while preserving the live FW v1.17 control architecture:

    - Nano ESP32 native LEDC servo PWM on D2
    - 0% = HOME; 1..100% = linear START..MAX
    - HOME / START / MAX calibration over BLE
    - calibration stored in NVS
    - startup HOME command, then PWM release
    - Remote -> Local soft pickup
    - Local -> Remote bumpless handoff
    - Reverse relay on D6, active-HIGH through 2N2222
    - Whistle relay on D7, active-HIGH through 2N2222
    - Local/Remote toggle on D8
    - Local throttle pot on A0
    - existing BLE UUIDs and command protocol

  ORDERED SERVO
  -------------
  HOOYIJ MG90D-270, positional digital servo
  Published control pulse: 500..2500 us
  Published signal period: 20 ms / 50 Hz
  Published travel: 270 degrees across 500..2500 us
  Published neutral: 1500 us
  Published direction: increasing pulse moves counterclockwise.

  IMPORTANT MIGRATION DECISION
  ----------------------------
  The default HOME / START / MAX values remain 1000 / 1876 / 2200 us.
  This preserves the established controller geometry and gives a conservative
  first operating range. The MG90D can then be calibrated farther toward its
  2500 us limit to obtain the additional speed-control travel.

  FW v1.18 uses a NEW NVS namespace ("o27d270"). This is deliberate:
  previously saved MG90S HOME/START/MAX calibration values are NOT imported
  automatically into the MG90D installation.

  MG90D absolute hard pulse limits:
      500 us minimum
     2500 us maximum

  Before coupling the new servo to the native pot, verify on the actual servo
  that decreasing pulse moves clockwise and increasing pulse moves
  counterclockwise as expected. If the delivered servo behaves differently,
  do not couple it until the direction strategy is revised.

  UI NOTE
  -------
  UI v1.11 is the tested/current UI paired with this firmware. Throttle remains
  one byte 0..100 and the BLE calibration/status protocol is unchanged.
  UI v1.11 exposes HOME and MAX calibration controls; FW v1.18 retains the
  internal START calibration point used by its throttle mapping.
*/

#include <Arduino.h>
#include "esp_arduino_version.h"
#include <BLEDevice.h>
#include <BLEServer.h>
#include <BLEUtils.h>
#include <BLE2902.h>
#include <Preferences.h>

// ============================================================================
// Pin assignments — Arduino Nano ESP32 silkscreen names
// ============================================================================

#define SERVO_PIN D2
#define RELAY_REVERSE_PIN D6
#define RELAY_WHISTLE_PIN D7
#define LOCAL_REMOTE_TOGGLE_PIN D8
#define LOCAL_POT_PIN A0

// LOW on D8 means Local with the present panel wiring.
#define TOGGLE_LOW_MEANS_LOCAL true

// ============================================================================
// MG90D-270 throttle configuration
// ============================================================================

// Defaults intentionally retained from FW v1.17 so the servo swap starts from
// the established controller geometry. Working values are loaded from the
// NEW MG90D NVS namespace at boot.
#define SERVO_HOME_DEFAULT_US 1000
#define SERVO_START_DEFAULT_US 1876
#define SERVO_MAX_DEFAULT_US 2200

// Ordered HOOYIJ MG90D-270 is specified for 500..2500 us.
#define SERVO_ABS_MIN_US 500
#define SERVO_ABS_MAX_US 2500

// HOME may be calibrated over a broad safe software range, but must remain
// below START. The actual mechanism establishes the practical limit.
#define SERVO_HOME_MIN_US SERVO_ABS_MIN_US
#define SERVO_HOME_MAX_US 2000

// Minimum gaps preserve ordered calibration points.
#define SERVO_START_MIN_GAP_US 20
#define SERVO_MAX_MIN_GAP_US 100

// Fresh namespace prevents MG90S calibration values from being reused.
#define NVS_NAMESPACE "o27d270"

// Standard analog/digital positional-servo frame.
#define SERVO_PWM_FREQ_HZ 50
#define SERVO_PWM_FRAME_US 20000UL
#define SERVO_PWM_RES_BITS 14

// Same live-lineage slew behavior as FW v1.17.
#define SERVO_UPDATE_INTERVAL_MS 20
#define SERVO_SLEW_STEP_US 6
#define SERVO_GAP_SLEW_STEP_US 18

// Ordered MG90D is specified around 0.12 s / 60 degrees at 4.8 V, so 1.2 s
// remains ample for a startup return over its full travel under no load.
#define STARTUP_HOME_HOLD_MS 1200

#if ESP_ARDUINO_VERSION_MAJOR < 3
#define SERVO_LEDC_CHANNEL 0
#endif

// ============================================================================
// Local control / soft takeover
// ============================================================================

#define LOCAL_PICKUP_TOLERANCE_PERCENT 3
#define MODE_SWITCH_DEBOUNCE_MS 35
#define LOCAL_POT_REVERSED false
#define LOCAL_POT_AVERAGE_SAMPLES 16
#define LOCAL_POT_DEADBAND_PERMILLE 10
#define LOCAL_POT_END_PERMILLE 2

// ============================================================================
// Relay configuration — unchanged from tested v1.17 lineage
// ============================================================================

#define RELAY_ACTIVE_LEVEL HIGH
#define RELAY_INACTIVE_LEVEL LOW
#define RELAY_PULSE_MS 150
#define HORN_MAX_HOLD_MS 5000

// ============================================================================
// BLE — unchanged protocol / UUIDs
// ============================================================================

#define BLE_DEVICE_NAME "O27 Controller"

#define SERVICE_UUID        "0027aaa0-0001-4000-8000-00805f9b0027"
#define THROTTLE_CHAR_UUID  "0027aaa1-0001-4000-8000-00805f9b0027"
#define HORN_CHAR_UUID      "0027aaa2-0001-4000-8000-00805f9b0027"
#define DIRECTION_CHAR_UUID "0027aaa3-0001-4000-8000-00805f9b0027"
#define STATUS_CHAR_UUID    "0027aaa4-0001-4000-8000-00805f9b0027"
#define CAL_CHAR_UUID       "0027aaa5-0001-4000-8000-00805f9b0027"

#define CAL_CMD_ENTER  0x01
#define CAL_CMD_CANCEL 0x02
#define CAL_CMD_SAVE   0x03
#define CAL_CMD_RESET  0x04
#define CAL_CMD_NUDGE  0x05
#define CAL_CMD_SELECT 0x06

#define CAL_TARGET_HOME  0
#define CAL_TARGET_START 1
#define CAL_TARGET_MAX   2
#define CAL_NUDGE_MAX_US 50

BLEServer *pServer = nullptr;
BLECharacteristic *pThrottleChar = nullptr;
BLECharacteristic *pHornChar = nullptr;
BLECharacteristic *pDirectionChar = nullptr;
BLECharacteristic *pStatusChar = nullptr;
BLECharacteristic *pCalChar = nullptr;

volatile bool bleClientConnected = false;
volatile uint8_t remoteThrottlePercent = 0;
volatile bool directionRequested = false;
volatile bool hornHeld = false;

// ============================================================================
// Servo / calibration state
// ============================================================================

bool servoPwmAttached = false;
bool startupHomeReleasePending = false;
unsigned long startupHomeCommandedAtMs = 0;

uint16_t homeUs = SERVO_HOME_DEFAULT_US;
uint16_t startUs = SERVO_START_DEFAULT_US;
uint16_t maxUs = SERVO_MAX_DEFAULT_US;

bool calActive = false;
uint8_t calTarget = CAL_TARGET_HOME;
uint16_t calWorkingUs = SERVO_HOME_DEFAULT_US;
Preferences prefs;

#define CAL_QUEUE_SIZE 16
struct CalCmd {
  uint8_t cmd;
  int8_t arg;
};

volatile CalCmd calQueue[CAL_QUEUE_SIZE];
volatile uint8_t calQueueHead = 0;
volatile uint8_t calQueueTail = 0;
volatile bool calCancelOnDisconnect = false;

bool statusNotifyForced = false;

uint16_t currentServoUs = SERVO_HOME_DEFAULT_US;
uint8_t throttleTargetPercent = 0;
unsigned long lastServoUpdateMs = 0;

// ============================================================================
// Local / Remote state
// ============================================================================

bool stableLocalMode = false;
bool lastRawLocalMode = false;
unsigned long modeRawChangedAtMs = 0;

bool localPickupPending = false;
uint8_t localPickupTargetPercent = 0;
uint8_t previousLocalPotPercent = 0;

int16_t potAcceptedPermille = 0;
bool potFilterValid = false;

// ============================================================================
// Relay state
// ============================================================================

bool reverseRelayActive = false;
unsigned long reverseRelayOffAtMs = 0;

bool hornHeldPrev = false;
bool hornSafetyCutoffLatched = false;
unsigned long hornHeldStartMs = 0;

// ============================================================================
// Status timing
// ============================================================================

unsigned long lastStatusNotifyMs = 0;
const unsigned long STATUS_NOTIFY_INTERVAL_MS = 250;

// ============================================================================
// Calibration-point helpers
// ============================================================================

uint16_t effHomeUs() {
  return (calActive && calTarget == CAL_TARGET_HOME) ? calWorkingUs : homeUs;
}

uint16_t effStartUs() {
  return (calActive && calTarget == CAL_TARGET_START) ? calWorkingUs : startUs;
}

uint16_t effMaxUs() {
  return (calActive && calTarget == CAL_TARGET_MAX) ? calWorkingUs : maxUs;
}

// 0% = HOME. 1..100% = linear START..MAX.
uint16_t throttlePercentToUs(uint8_t percent) {
  if (percent > 100) percent = 100;

  if (percent == 0) {
    return homeUs;
  }

  long span = (long)maxUs - (long)startUs;
  long pulse =
      (long)startUs + (((long)(percent - 1) * span + 49L) / 99L);

  if (pulse < (long)startUs) pulse = startUs;
  if (pulse > (long)maxUs) pulse = maxUs;

  return (uint16_t)pulse;
}

uint8_t servoUsToThrottlePercent(uint16_t pulseUs) {
  if (pulseUs < startUs) {
    return 0;
  }

  if (pulseUs > maxUs) pulseUs = maxUs;

  long span = (long)maxUs - (long)startUs;
  if (span <= 0) {
    return 0;
  }

  long percent =
      1L + ((((long)pulseUs - (long)startUs) * 99L + (span / 2L)) / span);

  if (percent < 1) percent = 1;
  if (percent > 100) percent = 100;

  return (uint8_t)percent;
}

uint8_t currentThrottlePercent() {
  return servoUsToThrottlePercent(currentServoUs);
}

// ============================================================================
// Native LEDC servo PWM
// ============================================================================

uint32_t servoPulseUsToDuty(uint16_t pulseUs) {
  const uint32_t dutyLevels = (1UL << SERVO_PWM_RES_BITS);

  uint64_t numerator = (uint64_t)pulseUs * dutyLevels;
  uint32_t duty =
      (uint32_t)((numerator + (SERVO_PWM_FRAME_US / 2UL)) /
                 SERVO_PWM_FRAME_US);

  if (duty >= dutyLevels) {
    duty = dutyLevels - 1;
  }

  return duty;
}

bool attachServoPwm() {
  if (servoPwmAttached) {
    return true;
  }

  pinMode(SERVO_PIN, OUTPUT);
  digitalWrite(SERVO_PIN, LOW);

#if ESP_ARDUINO_VERSION_MAJOR >= 3
  bool attached =
      ledcAttach(SERVO_PIN, SERVO_PWM_FREQ_HZ, SERVO_PWM_RES_BITS);
  if (!attached) {
    return false;
  }
#else
  double actualFrequency =
      ledcSetup(SERVO_LEDC_CHANNEL, SERVO_PWM_FREQ_HZ, SERVO_PWM_RES_BITS);

  if (actualFrequency <= 0.0) {
    return false;
  }

  ledcAttachPin(SERVO_PIN, SERVO_LEDC_CHANNEL);
#endif

  servoPwmAttached = true;
  return true;
}

bool detachServoPwm() {
  if (!servoPwmAttached) {
    return true;
  }

#if ESP_ARDUINO_VERSION_MAJOR >= 3
  bool detached = ledcDetach(SERVO_PIN);
  if (!detached) {
    return false;
  }
#else
  ledcDetachPin(SERVO_PIN);
#endif

  pinMode(SERVO_PIN, OUTPUT);
  digitalWrite(SERVO_PIN, LOW);
  servoPwmAttached = false;

  return true;
}

bool writeServoPulseUs(uint16_t pulseUs) {
  if (!servoPwmAttached) {
    return false;
  }

  if (pulseUs < SERVO_ABS_MIN_US) pulseUs = SERVO_ABS_MIN_US;
  if (pulseUs > SERVO_ABS_MAX_US) pulseUs = SERVO_ABS_MAX_US;

  uint32_t duty = servoPulseUsToDuty(pulseUs);

#if ESP_ARDUINO_VERSION_MAJOR >= 3
  bool ok = ledcWrite(SERVO_PIN, duty);
#else
  ledcWrite(SERVO_LEDC_CHANNEL, duty);
  bool ok = true;
#endif

  if (ok) {
    currentServoUs = pulseUs;
  }

  return ok;
}

bool setupServoPwm() {
  if (!attachServoPwm()) {
    return false;
  }

  currentServoUs = homeUs;
  throttleTargetPercent = 0;

  if (!writeServoPulseUs(homeUs)) {
    return false;
  }

  startupHomeCommandedAtMs = millis();
  startupHomeReleasePending = true;

  return true;
}

void setThrottleTargetPercent(uint8_t percent) {
  throttleTargetPercent = (uint8_t)constrain(percent, 0, 100);
}

void serviceStartupHomeRelease() {
  if (!startupHomeReleasePending) {
    return;
  }

  if (throttleTargetPercent != 0 || currentServoUs != homeUs) {
    startupHomeReleasePending = false;
    return;
  }

  if (millis() - startupHomeCommandedAtMs < STARTUP_HOME_HOLD_MS) {
    return;
  }

  if (detachServoPwm()) {
    Serial.println(
        "[SERVO] Startup HOME reached; PWM detached / holding torque released");
  } else {
    Serial.println(
        "[SERVO] WARNING: could not detach PWM after startup HOME");
  }

  startupHomeReleasePending = false;
}

void serviceServoMotion() {
  unsigned long now = millis();

  if (now - lastServoUpdateMs < SERVO_UPDATE_INTERVAL_MS) {
    return;
  }

  lastServoUpdateMs = now;

  uint16_t targetUs =
      calActive ? calWorkingUs : throttlePercentToUs(throttleTargetPercent);

  if (currentServoUs == targetUs) {
    return;
  }

  if (!servoPwmAttached) {
    if (!attachServoPwm()) {
      Serial.println("[SERVO] ERROR: could not re-attach LEDC PWM");
      return;
    }

    if (!writeServoPulseUs(currentServoUs)) {
      Serial.println("[SERVO] ERROR: could not restore servo PWM command");
      return;
    }

    Serial.println("[SERVO] PWM re-attached for movement");
  }

  uint16_t stepUs =
      (currentServoUs < effStartUs()) ? SERVO_GAP_SLEW_STEP_US
                                      : SERVO_SLEW_STEP_US;

  uint16_t nextUs = currentServoUs;

  if (currentServoUs < targetUs) {
    uint16_t remaining = targetUs - currentServoUs;
    nextUs =
        currentServoUs + min((uint16_t)stepUs, remaining);
  } else {
    uint16_t remaining = currentServoUs - targetUs;
    nextUs =
        currentServoUs - min((uint16_t)stepUs, remaining);
  }

  if (!writeServoPulseUs(nextUs)) {
    Serial.println("[SERVO] ERROR: LEDC duty write failed");
  }
}

// ============================================================================
// Local pot / Local-Remote switch
// ============================================================================

bool readRawLocalMode() {
  bool pinIsLow = (digitalRead(LOCAL_REMOTE_TOGGLE_PIN) == LOW);
  return TOGGLE_LOW_MEANS_LOCAL ? pinIsLow : !pinIsLow;
}

void resetLocalPotFilter() {
  potFilterValid = false;
}

uint8_t readLocalPotPercent() {
  uint32_t sum = 0;

  for (uint8_t i = 0; i < LOCAL_POT_AVERAGE_SAMPLES; ++i) {
    sum += analogRead(LOCAL_POT_PIN);
  }

  uint16_t raw = (uint16_t)(sum / LOCAL_POT_AVERAGE_SAMPLES);

  int16_t permille =
      (int16_t)(((uint32_t)raw * 1000UL) / 4095UL);

  if (permille < 0) permille = 0;
  if (permille > 1000) permille = 1000;

  if (LOCAL_POT_REVERSED) {
    permille = 1000 - permille;
  }

  if (!potFilterValid) {
    potAcceptedPermille = permille;
    potFilterValid = true;
  } else if (permille != potAcceptedPermille) {
    int16_t diff = permille - potAcceptedPermille;
    if (diff < 0) diff = -diff;

    bool atEnd =
        (permille <= LOCAL_POT_END_PERMILLE) ||
        (permille >= (1000 - LOCAL_POT_END_PERMILLE));

    if (diff >= LOCAL_POT_DEADBAND_PERMILLE || atEnd) {
      potAcceptedPermille = permille;
    }
  }

  return (uint8_t)(potAcceptedPermille / 10);
}

void beginLocalPickup(uint8_t heldPercent) {
  localPickupTargetPercent = heldPercent;

  resetLocalPotFilter();
  previousLocalPotPercent = readLocalPotPercent();

  localPickupPending = true;

  Serial.print("[MODE] Local pickup waiting at ");
  Serial.print(localPickupTargetPercent);
  Serial.print("%; local pot currently ");
  Serial.print(previousLocalPotPercent);
  Serial.println("%");
}

bool localPotReachedOrCrossedTarget(uint8_t currentLocalPercent) {
  int target = localPickupTargetPercent;
  int previous = previousLocalPotPercent;
  int current = currentLocalPercent;

  bool withinTolerance =
      abs(current - target) <= LOCAL_PICKUP_TOLERANCE_PERCENT;

  bool crossed =
      ((previous < target) && (current >= target)) ||
      ((previous > target) && (current <= target));

  return withinTolerance || crossed;
}

void handleModeTransition(bool newLocalMode) {
  uint8_t heldPercent = currentThrottlePercent();

  setThrottleTargetPercent(heldPercent);

  if (newLocalMode) {
    Serial.print("[MODE] Remote -> Local; holding ");
    Serial.print(heldPercent);
    Serial.println("% until local pot pickup");

    beginLocalPickup(heldPercent);
  } else {
    remoteThrottlePercent = heldPercent;
    localPickupPending = false;

    Serial.print("[MODE] Local -> Remote; holding ");
    Serial.print(heldPercent);
    Serial.println("% until next remote throttle command");
  }
}

void serviceModeSwitch() {
  bool rawLocal = readRawLocalMode();
  unsigned long now = millis();

  if (rawLocal != lastRawLocalMode) {
    lastRawLocalMode = rawLocal;
    modeRawChangedAtMs = now;
  }

  if ((rawLocal != stableLocalMode) &&
      (now - modeRawChangedAtMs >= MODE_SWITCH_DEBOUNCE_MS)) {
    stableLocalMode = rawLocal;
    handleModeTransition(stableLocalMode);
  }
}

void serviceThrottleSource() {
  if (calActive) {
    return;
  }

  if (!stableLocalMode) {
    setThrottleTargetPercent(remoteThrottlePercent);
    return;
  }

  uint8_t localPercent = readLocalPotPercent();

  if (localPickupPending) {
    if (localPotReachedOrCrossedTarget(localPercent)) {
      localPickupPending = false;
      setThrottleTargetPercent(localPercent);

      Serial.print("[MODE] Local pickup acquired at ");
      Serial.print(localPercent);
      Serial.println("%");
    }

    previousLocalPotPercent = localPercent;
    return;
  }

  setThrottleTargetPercent(localPercent);
}

// ============================================================================
// HOME / START / MAX calibration
// ============================================================================

long targetMinUs(uint8_t target) {
  switch (target) {
    case CAL_TARGET_START:
      return (long)homeUs + SERVO_START_MIN_GAP_US;

    case CAL_TARGET_MAX:
      return (long)startUs + SERVO_MAX_MIN_GAP_US;

    default:
      return SERVO_HOME_MIN_US;
  }
}

long targetMaxUs(uint8_t target) {
  switch (target) {
    case CAL_TARGET_START:
      return (long)maxUs - SERVO_MAX_MIN_GAP_US;

    case CAL_TARGET_MAX:
      return SERVO_ABS_MAX_US;

    default: {
      long m = (long)startUs - SERVO_START_MIN_GAP_US;
      return (m < SERVO_HOME_MAX_US) ? m : SERVO_HOME_MAX_US;
    }
  }
}

uint16_t clampTargetUs(uint8_t target, long us) {
  long lo = targetMinUs(target);
  long hi = targetMaxUs(target);

  if (hi < lo) hi = lo;

  if (us < lo) us = lo;
  if (us > hi) us = hi;

  return (uint16_t)us;
}

uint16_t targetDefaultUs(uint8_t target) {
  switch (target) {
    case CAL_TARGET_START:
      return SERVO_START_DEFAULT_US;

    case CAL_TARGET_MAX:
      return SERVO_MAX_DEFAULT_US;

    default:
      return SERVO_HOME_DEFAULT_US;
  }
}

uint16_t targetSavedUs(uint8_t target) {
  switch (target) {
    case CAL_TARGET_START:
      return startUs;

    case CAL_TARGET_MAX:
      return maxUs;

    default:
      return homeUs;
  }
}

const char *targetName(uint8_t target) {
  switch (target) {
    case CAL_TARGET_START:
      return "START";

    case CAL_TARGET_MAX:
      return "MAX";

    default:
      return "HOME";
  }
}

const char *targetKey(uint8_t target) {
  switch (target) {
    case CAL_TARGET_START:
      return "startUs";

    case CAL_TARGET_MAX:
      return "maxUs";

    default:
      return "homeUs";
  }
}

void loadCalibrationFromNvs() {
  homeUs = SERVO_HOME_DEFAULT_US;
  startUs = SERVO_START_DEFAULT_US;
  maxUs = SERVO_MAX_DEFAULT_US;

  if (!prefs.begin(NVS_NAMESPACE, false)) {
    Serial.println(
        "[CAL] WARNING: could not open MG90D NVS; using defaults");
    return;
  }

  uint16_t storedHome =
      prefs.getUShort("homeUs", SERVO_HOME_DEFAULT_US);
  uint16_t storedStart =
      prefs.getUShort("startUs", SERVO_START_DEFAULT_US);
  uint16_t storedMax =
      prefs.getUShort("maxUs", SERVO_MAX_DEFAULT_US);

  bool hasHome = prefs.isKey("homeUs");
  bool hasStart = prefs.isKey("startUs");
  bool hasMax = prefs.isKey("maxUs");

  prefs.end();

  long h = storedHome;

  if (h < SERVO_HOME_MIN_US) h = SERVO_HOME_MIN_US;
  if (h > SERVO_HOME_MAX_US) h = SERVO_HOME_MAX_US;

  long s = storedStart;

  if (s < h + SERVO_START_MIN_GAP_US) {
    s = h + SERVO_START_MIN_GAP_US;
  }

  if (s > (long)SERVO_ABS_MAX_US - SERVO_MAX_MIN_GAP_US) {
    s = (long)SERVO_ABS_MAX_US - SERVO_MAX_MIN_GAP_US;
  }

  long m = storedMax;

  if (m < s + SERVO_MAX_MIN_GAP_US) {
    m = s + SERVO_MAX_MIN_GAP_US;
  }

  if (m > SERVO_ABS_MAX_US) {
    m = SERVO_ABS_MAX_US;
  }

  homeUs = (uint16_t)h;
  startUs = (uint16_t)s;
  maxUs = (uint16_t)m;

  Serial.print("[CAL] NVS namespace ");
  Serial.print(NVS_NAMESPACE);
  Serial.print(": HOME ");
  Serial.print(hasHome ? "saved " : "default ");
  Serial.print(storedHome);
  Serial.print(" -> ");
  Serial.print(homeUs);

  Serial.print(" | START ");
  Serial.print(hasStart ? "saved " : "default ");
  Serial.print(storedStart);
  Serial.print(" -> ");
  Serial.print(startUs);

  Serial.print(" | MAX ");
  Serial.print(hasMax ? "saved " : "default ");
  Serial.print(storedMax);
  Serial.print(" -> ");
  Serial.print(maxUs);
  Serial.println(" us");

  if ((hasHome && h != storedHome) ||
      (hasStart && s != storedStart) ||
      (hasMax && m != storedMax)) {
    Serial.println(
        "[CAL] WARNING: stored MG90D value was clamped");
  }
}

bool saveTargetToNvs(uint8_t target, uint16_t us) {
  if (!prefs.begin(NVS_NAMESPACE, false)) {
    Serial.println("[CAL] ERROR: could not open NVS for writing");
    return false;
  }

  prefs.putUShort(targetKey(target), us);

  uint16_t back =
      prefs.getUShort(targetKey(target), 0);

  prefs.end();

  return back == us;
}

void leaveCalibrationToZeroThrottle() {
  calActive = false;
  calTarget = CAL_TARGET_HOME;

  remoteThrottlePercent = 0;
  setThrottleTargetPercent(0);

  if (stableLocalMode) {
    beginLocalPickup(0);
  } else {
    localPickupPending = false;
  }
}

void calEnter() {
  if (calActive) {
    Serial.println("[CAL] Already in calibration mode");
    return;
  }

  startupHomeReleasePending = false;

  if (!servoPwmAttached) {
    if (!attachServoPwm() ||
        !writeServoPulseUs(currentServoUs)) {
      Serial.println(
          "[CAL] ERROR: could not attach servo PWM; calibration not entered");
      return;
    }
  }

  calTarget = CAL_TARGET_HOME;
  calWorkingUs = homeUs;
  calActive = true;

  Serial.print("[CAL] ENTER; target HOME, working = ");
  Serial.print(calWorkingUs);
  Serial.println(" us");
}

void calSelect(int target) {
  if (!calActive) {
    Serial.println("[CAL] Select ignored (not in calibration)");
    return;
  }

  if (target < CAL_TARGET_HOME ||
      target > CAL_TARGET_MAX) {
    Serial.print("[CAL] Select ignored; bad target ");
    Serial.println(target);
    return;
  }

  if ((uint8_t)target != calTarget) {
    Serial.print("[CAL] Discarding unsaved ");
    Serial.print(targetName(calTarget));
    Serial.print(" edit; saved = ");
    Serial.print(targetSavedUs(calTarget));
    Serial.println(" us");
  }

  calTarget = (uint8_t)target;
  calWorkingUs = targetSavedUs(calTarget);

  Serial.print("[CAL] SELECT ");
  Serial.print(targetName(calTarget));
  Serial.print("; driving to ");
  Serial.print(calWorkingUs);
  Serial.println(" us");
}

void calNudge(int delta) {
  if (!calActive) {
    Serial.println("[CAL] Nudge ignored (not in calibration)");
    return;
  }

  if (delta > CAL_NUDGE_MAX_US) delta = CAL_NUDGE_MAX_US;
  if (delta < -CAL_NUDGE_MAX_US) delta = -CAL_NUDGE_MAX_US;

  calWorkingUs =
      clampTargetUs(calTarget,
                    (long)calWorkingUs + delta);

  Serial.print("[CAL] NUDGE ");
  Serial.print(delta);
  Serial.print(" -> ");
  Serial.print(targetName(calTarget));
  Serial.print(" = ");
  Serial.print(calWorkingUs);
  Serial.println(" us");
}

void calReset() {
  if (!calActive) {
    Serial.println("[CAL] Reset ignored (not in calibration)");
    return;
  }

  calWorkingUs =
      clampTargetUs(calTarget,
                    targetDefaultUs(calTarget));

  Serial.print("[CAL] RESET ");
  Serial.print(targetName(calTarget));
  Serial.print(" -> default ");
  Serial.print(calWorkingUs);
  Serial.println(" us (not saved until SAVE)");
}

void calCancel(const char *why) {
  if (!calActive) {
    return;
  }

  Serial.print("[CAL] CANCEL (");
  Serial.print(why);
  Serial.print("); saved ");
  Serial.print(targetName(calTarget));
  Serial.print(" remains ");
  Serial.print(targetSavedUs(calTarget));
  Serial.println(" us");

  leaveCalibrationToZeroThrottle();
}

void calSave() {
  if (!calActive) {
    Serial.println("[CAL] Save ignored (not in calibration)");
    return;
  }

  uint16_t value =
      clampTargetUs(calTarget, calWorkingUs);

  if (!saveTargetToNvs(calTarget, value)) {
    Serial.println(
        "[CAL] ERROR: NVS save failed/verify mismatch; staying in calibration");
    return;
  }

  switch (calTarget) {
    case CAL_TARGET_START:
      startUs = value;
      break;

    case CAL_TARGET_MAX:
      maxUs = value;
      break;

    default:
      homeUs = value;
      break;
  }

  Serial.print("[CAL] SAVED ");
  Serial.print(targetName(calTarget));
  Serial.print(" = ");
  Serial.print(value);
  Serial.println(" us");

  leaveCalibrationToZeroThrottle();
}

void processCalCommand(uint8_t cmd, int8_t arg) {
  switch (cmd) {
    case CAL_CMD_ENTER:
      calEnter();
      break;

    case CAL_CMD_CANCEL:
      calCancel("user");
      break;

    case CAL_CMD_SAVE:
      calSave();
      break;

    case CAL_CMD_RESET:
      calReset();
      break;

    case CAL_CMD_NUDGE:
      calNudge(arg);
      break;

    case CAL_CMD_SELECT:
      calSelect((int)(uint8_t)arg);
      break;

    default:
      Serial.print("[CAL] Unknown command 0x");
      Serial.println(cmd, HEX);
      break;
  }

  statusNotifyForced = true;
}

void serviceCalibrationCommands() {
  if (calCancelOnDisconnect) {
    calCancelOnDisconnect = false;

    if (calActive) {
      calCancel("BLE disconnect");
      statusNotifyForced = true;
    }
  }

  while (calQueueTail != calQueueHead) {
    CalCmd c;

    c.cmd = calQueue[calQueueTail].cmd;
    c.arg = calQueue[calQueueTail].arg;

    calQueueTail =
        (uint8_t)((calQueueTail + 1) % CAL_QUEUE_SIZE);

    processCalCommand(c.cmd, c.arg);
  }
}

// ============================================================================
// Relay helpers
// ============================================================================

void initializeRelayPin(uint8_t pin) {
  digitalWrite(pin, RELAY_INACTIVE_LEVEL);
  pinMode(pin, OUTPUT);
  digitalWrite(pin, RELAY_INACTIVE_LEVEL);
}

void setRelay(uint8_t pin, bool active) {
  digitalWrite(
      pin,
      active ? RELAY_ACTIVE_LEVEL : RELAY_INACTIVE_LEVEL);
}

void startRelayPulse(
    uint8_t pin,
    bool &activeFlag,
    unsigned long &offAtMs) {

  setRelay(pin, true);

  activeFlag = true;
  offAtMs = millis() + RELAY_PULSE_MS;

  Serial.print("[Relay] Pulse start, pin=");
  Serial.println(pin);
}

void serviceRelayPulse(
    uint8_t pin,
    bool &activeFlag,
    unsigned long &offAtMs) {

  if (activeFlag &&
      (long)(millis() - offAtMs) >= 0) {

    setRelay(pin, false);
    activeFlag = false;

    Serial.print("[Relay] Pulse end, pin=");
    Serial.println(pin);
  }
}

// ============================================================================
// BLE callbacks
// ============================================================================

class ServerCallbacks : public BLEServerCallbacks {
  void onConnect(BLEServer *server) override {
    bleClientConnected = true;
    Serial.println("[BLE] Client connected");
  }

  void onDisconnect(BLEServer *server) override {
    bleClientConnected = false;

    hornHeld = false;
    directionRequested = false;
    calCancelOnDisconnect = true;

    server->getAdvertising()->start();

    Serial.println(
        "[BLE] Client disconnected; advertising restarted");
  }
};

class ThrottleCallbacks : public BLECharacteristicCallbacks {
  void onWrite(BLECharacteristic *characteristic) override {
    auto value = characteristic->getValue();

    if (value.length() >= 1) {
      uint8_t percent = (uint8_t)value[0];

      if (percent > 100) {
        percent = 100;
      }

      remoteThrottlePercent = percent;

      Serial.print("[BLE] Throttle write received: ");
      Serial.print(percent);
      Serial.println("%");
    }
  }
};

class HornCallbacks : public BLECharacteristicCallbacks {
  void onWrite(BLECharacteristic *characteristic) override {
    auto value = characteristic->getValue();

    bool held =
        (value.length() >= 1) &&
        ((uint8_t)value[0] != 0);

    hornHeld = held;

    Serial.print("[BLE] Horn write received, held=");
    Serial.println(held ? "true" : "false");
  }
};

class DirectionCallbacks : public BLECharacteristicCallbacks {
  void onWrite(BLECharacteristic *characteristic) override {
    directionRequested = true;
    Serial.println("[BLE] Direction write received");
  }
};

class CalCallbacks : public BLECharacteristicCallbacks {
  void onWrite(BLECharacteristic *characteristic) override {
    auto value = characteristic->getValue();

    if (value.length() < 1) {
      return;
    }

    uint8_t cmd = (uint8_t)value[0];
    int8_t arg =
        (value.length() >= 2) ? (int8_t)value[1] : 0;

    uint8_t next =
        (uint8_t)((calQueueHead + 1) % CAL_QUEUE_SIZE);

    if (next == calQueueTail) {
      Serial.println(
          "[CAL] Command queue full; command dropped");
      return;
    }

    calQueue[calQueueHead].cmd = cmd;
    calQueue[calQueueHead].arg = arg;
    calQueueHead = next;
  }
};

// ============================================================================
// BLE setup / status
// ============================================================================

void setupBle() {
  BLEDevice::init(BLE_DEVICE_NAME);

  pServer = BLEDevice::createServer();
  pServer->setCallbacks(new ServerCallbacks());

  BLEService *service =
      pServer->createService(SERVICE_UUID);

  pThrottleChar =
      service->createCharacteristic(
          THROTTLE_CHAR_UUID,
          BLECharacteristic::PROPERTY_WRITE);

  pThrottleChar->setCallbacks(
      new ThrottleCallbacks());

  pHornChar =
      service->createCharacteristic(
          HORN_CHAR_UUID,
          BLECharacteristic::PROPERTY_WRITE);

  pHornChar->setCallbacks(
      new HornCallbacks());

  pDirectionChar =
      service->createCharacteristic(
          DIRECTION_CHAR_UUID,
          BLECharacteristic::PROPERTY_WRITE);

  pDirectionChar->setCallbacks(
      new DirectionCallbacks());

  pCalChar =
      service->createCharacteristic(
          CAL_CHAR_UUID,
          BLECharacteristic::PROPERTY_WRITE);

  pCalChar->setCallbacks(
      new CalCallbacks());

  pStatusChar =
      service->createCharacteristic(
          STATUS_CHAR_UUID,
          BLECharacteristic::PROPERTY_READ |
          BLECharacteristic::PROPERTY_NOTIFY);

  pStatusChar->addDescriptor(
      new BLE2902());

  service->start();

  BLEAdvertising *advertising =
      BLEDevice::getAdvertising();

  advertising->addServiceUUID(SERVICE_UUID);
  advertising->setScanResponse(true);

  BLEDevice::startAdvertising();
}

void publishStatus() {
  char out[128];

  snprintf(
      out,
      sizeof(out),
      "{\"throttle\":%u,\"mode\":\"%s\",\"cal\":%u,"
      "\"home\":%u,\"start\":%u,\"max\":%u,\"calTarget\":%u}",
      currentThrottlePercent(),
      stableLocalMode ? "local" : "remote",
      calActive ? 1U : 0U,
      (unsigned)effHomeUs(),
      (unsigned)effStartUs(),
      (unsigned)effMaxUs(),
      (unsigned)(calActive ? calTarget : 0));

  pStatusChar->setValue(out);

  if (bleClientConnected) {
    pStatusChar->notify();
  }
}

// ============================================================================
// Setup
// ============================================================================

void setup() {
  Serial.begin(115200);
  delay(800);

  Serial.println();
  Serial.println("==================================================");
  Serial.println(
      " Lionel O27 Controller - Nano ESP32 FW v1.18 TESTED CURRENT RELEASE");
  Serial.println(
      " MG90D-270 | UI v1.11 | HOME/START/MAX calibration");
  Serial.println("==================================================");

#ifdef ESP_ARDUINO_VERSION_STR
  Serial.print("ESP32 Arduino core: ");
  Serial.println(ESP_ARDUINO_VERSION_STR);
#endif

  initializeRelayPin(RELAY_REVERSE_PIN);
  initializeRelayPin(RELAY_WHISTLE_PIN);

  setRelay(RELAY_REVERSE_PIN, false);
  setRelay(RELAY_WHISTLE_PIN, false);

  Serial.println(
      "Relay control: ACTIVE HIGH (D6 Reverse, D7 Whistle)");

  pinMode(LOCAL_REMOTE_TOGGLE_PIN, INPUT_PULLUP);
  analogReadResolution(12);

  loadCalibrationFromNvs();

  Serial.print("[SERVO] MG90D absolute range = ");
  Serial.print(SERVO_ABS_MIN_US);
  Serial.print("..");
  Serial.print(SERVO_ABS_MAX_US);
  Serial.println(" us");

  if (!setupServoPwm()) {
    Serial.println(
        "[FATAL] Could not initialize MG90D LEDC PWM on D2.");
    Serial.println(
        "[FATAL] BLE/control startup halted for safety.");

    setRelay(RELAY_REVERSE_PIN, false);
    setRelay(RELAY_WHISTLE_PIN, false);

    while (true) {
      delay(1000);
    }
  }

  Serial.print("[SERVO] HOME commanded at ");
  Serial.print(homeUs);
  Serial.println(" us");

  Serial.print("[SERVO] Startup HOME hold = ");
  Serial.print(STARTUP_HOME_HOLD_MS);
  Serial.println(" ms, then PWM is released");

  Serial.print("[SERVO] START = ");
  Serial.print(startUs);
  Serial.print(" us, MAX = ");
  Serial.print(maxUs);
  Serial.print(" us, MG90D hard cap = ");
  Serial.print(SERVO_ABS_MAX_US);
  Serial.println(" us");

  stableLocalMode = readRawLocalMode();
  lastRawLocalMode = stableLocalMode;
  modeRawChangedAtMs = millis();

  remoteThrottlePercent = 0;
  setThrottleTargetPercent(0);

  if (stableLocalMode) {
    beginLocalPickup(0);

    Serial.println(
        "[MODE] Power-up mode: LOCAL (pickup required from HOME)");
  } else {
    localPickupPending = false;

    Serial.println(
        "[MODE] Power-up mode: REMOTE (holding HOME)");
  }

  setupBle();

  Serial.println(
      "[BLE] Advertising started as \"O27 Controller\"");
}

// ============================================================================
// Main loop
// ============================================================================

void loop() {
  serviceCalibrationCommands();

  serviceModeSwitch();
  serviceThrottleSource();

  serviceStartupHomeRelease();
  serviceServoMotion();

  // ------------------------------------------------------------------------
  // Reverse
  // ------------------------------------------------------------------------

  if (directionRequested && !reverseRelayActive) {
    Serial.println(
        "[Relay] Reverse triggered from BLE request");

    startRelayPulse(
        RELAY_REVERSE_PIN,
        reverseRelayActive,
        reverseRelayOffAtMs);

    directionRequested = false;
  }

  serviceRelayPulse(
      RELAY_REVERSE_PIN,
      reverseRelayActive,
      reverseRelayOffAtMs);

  // ------------------------------------------------------------------------
  // Whistle
  // ------------------------------------------------------------------------

  bool hornHeldNow = hornHeld;

  if (hornHeldNow && !hornHeldPrev) {
    hornHeldStartMs = millis();
    hornSafetyCutoffLatched = false;

    Serial.println("[Relay] Horn ON");
  }

  if (!hornHeldNow && hornHeldPrev) {
    hornSafetyCutoffLatched = false;

    Serial.println("[Relay] Horn OFF");
  }

  bool hornSafetyExpired =
      hornHeldNow &&
      (millis() - hornHeldStartMs >
       HORN_MAX_HOLD_MS);

  if (hornSafetyExpired &&
      !hornSafetyCutoffLatched) {

    hornSafetyCutoffLatched = true;

    Serial.println(
        "[Relay] Horn safety cutoff hit - forcing OFF");
  }

  setRelay(
      RELAY_WHISTLE_PIN,
      hornHeldNow &&
      !hornSafetyCutoffLatched);

  hornHeldPrev = hornHeldNow;

  // ------------------------------------------------------------------------
  // Status
  // ------------------------------------------------------------------------

  unsigned long now = millis();

  if (statusNotifyForced ||
      (now - lastStatusNotifyMs >=
       STATUS_NOTIFY_INTERVAL_MS)) {

    publishStatus();

    lastStatusNotifyMs = now;
    statusNotifyForced = false;
  }
}
