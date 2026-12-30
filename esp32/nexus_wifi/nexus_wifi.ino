/*
  NEXUS-4 / ARIA Truck — WiFi STA Motor Controller (Raspberry Pi 5 AP)
  ----------------------------------------------------------------------
  Connects as a WiFi STATION to the Raspberry Pi 5 AP "NEXUS-4-PI" at
  static IP 192.168.50.2 (gateway/DNS 192.168.50.1). The Pi drives this
  board over HTTP via GET /drive?t=&r= (and /cmd, /motor, /config, /ping,
  /odom, /odom/reset, /health, /estop, /clear, /gains). A 500 ms command
  watchdog plus a 400 ms failsafe ramp stops the motors if commands stop
  or the WiFi link drops. If the Pi AP is unreachable at boot, the board
  falls back to recovery AP "NEXUS-RC" (RECOVERY_AP_PASS below) so it stays
  recoverable and serves the same HTTP API and phone UI.

  NO EXTERNAL LIBRARIES — WiFi.h, WebServer.h, Preferences.h only.

  CLOSED_LOOP_ENABLED is false (no encoders wired yet); the closed-loop
  PID / odometry path is intact and can be enabled once encoders are fitted.

  Board: ESP32-WROOM-32DA / ESP32-WROOM
  Core: Arduino-ESP32 v2.x or v3.x
*/

#include <WiFi.h>
#include <WebServer.h>
#include <Preferences.h>
#if __has_include(<esp_arduino_version.h>)
#include <esp_arduino_version.h>
#endif
#ifndef ESP_ARDUINO_VERSION_MAJOR
#define ESP_ARDUINO_VERSION_MAJOR 2
#endif

// ===========================================================================
//  WiFi STA — Raspberry Pi 5 AP (static IP) + recovery AP fallback
// ===========================================================================
const char* AP_SSID = "NEXUS-4-PI";
const char* AP_PASS = "change-me-pi-ap-password";  // must match Pi hostapd $NEXUS4_AP_PASSWORD; set before flashing

const IPAddress STA_IP      (192, 168, 50, 2);
const IPAddress STA_GATEWAY (192, 168, 50, 1);
const IPAddress STA_SUBNET  (255, 255, 255, 0);
const IPAddress STA_DNS     (192, 168, 50, 1);

const char* RECOVERY_AP_SSID = "NEXUS-RC";
const char* RECOVERY_AP_PASS = "change-me-recovery-password";  // set before flashing; not committed

const uint32_t WIFI_CONNECT_TIMEOUT_MS    = 15000;
const uint32_t WIFI_RECONNECT_INTERVAL_MS = 3000;
bool     wifiIsSTA          = false;   // true = STA on Pi AP, false = recovery AP
uint32_t lastWifiReconnectMs = 0;

// ===========================================================================
//  Motor driver pins (unchanged)
//  Exactly TWO BTS7960 channels exist: the L_* pins drive BOTH left motors
//  wired in parallel to that module's M+/M- output, R_* drives both right
//  motors. There is no per-wheel PWM, trim or reverse in firmware or
//  hardware - leftMotorReversed/rightMotorReversed flip a whole SIDE.
//  If one wheel of a side runs backwards, swap that motor's two leads at
//  the driver output (wiring fix); it cannot be corrected in software.
//  Verify with pi/wheel_sync_test.py (rover lifted) after any motor work.
// ===========================================================================
#define L_RPWM 18
#define L_LPWM 26
#define L_REN  27
#define L_LEN  14
#define R_RPWM 32
#define R_LPWM 33
#define R_REN  12
#define R_LEN  13

// ===========================================================================
//  Encoder pins (NEW — change if your wiring differs)
//  Both A and B on interrupt-capable GPIOs with internal pull-ups.
// ===========================================================================
#define L_ENCA 4
#define L_ENCB 5
#define R_ENCA 17
#define R_ENCB 19

// ===========================================================================
//  Closed loop enable
//  false  -> exactly your original behavior (direct PWM, no PID)
//  true   -> PID tracks a wheel-speed setpoint derived from /drive
// ===========================================================================
#define CLOSED_LOOP_ENABLED false

// ===========================================================================
//  Calibration defaults
//  Rewired hardware working config: leftReverse=true, rightReverse=true,
//  both trims 1.0. These defaults only seed a fresh/erased NVS; the
//  saved NVS keys (leftRev/rightRev/leftTrim/rightTrim) are preserved.
// ===========================================================================
const bool  DEFAULT_LEFT_MOTOR_REVERSED  = true;
const bool  DEFAULT_RIGHT_MOTOR_REVERSED = true;
const float DEFAULT_LEFT_TRIM  = 1.0f;
const float DEFAULT_RIGHT_TRIM = 1.0f;
const int   DEFAULT_DRIVE_SPEED = 180;
const int   MAX_DRIVE_SPEED     = 255;

bool  leftMotorReversed  = DEFAULT_LEFT_MOTOR_REVERSED;
bool  rightMotorReversed = DEFAULT_RIGHT_MOTOR_REVERSED;
float leftTrim  = DEFAULT_LEFT_TRIM;
float rightTrim = DEFAULT_RIGHT_TRIM;

// ===========================================================================
//  PWM (LEDC) config (unchanged)
// ===========================================================================
const int PWM_FREQ       = 20000;
const int PWM_RESOLUTION = 8;
const int L_RPWM_CH = 0, L_LPWM_CH = 1, R_RPWM_CH = 2, R_LPWM_CH = 3;

// ===========================================================================
//  Safety / timing
//  CMD_TIMEOUT_MS matches your original; the failsafe ramp is added on top.
// ===========================================================================
unsigned long lastCmdTime = 0;
const unsigned long CMD_TIMEOUT_MS   = 500;
const unsigned long FAILSAFE_RAMP_MS = 400;

const float CONTROL_HZ = 100.0f;
const float CONTROL_DT = 1.0f / CONTROL_HZ;
const uint32_t CONTROL_PERIOD_US = (uint32_t)(1000000.0f / CONTROL_HZ);

// Command slew limits (normalized units per second). Protects the BTS7960s
// and the battery from inrush. Only active in closed-loop mode.
const float THROTTLE_SLEW_PER_SEC = 3.0f;
const float TURN_SLEW_PER_SEC     = 8.0f;

// Deadband compensation: small PID outputs still turn the motor.
const float MOTOR_DEADBAND = 0.06f;

// ===========================================================================
//  Drivetrain geometry (NEW — calibrate with /motor + /odom)
//  LEFT_TPR  = encoder ticks per ONE OUTPUT-SHAFT revolution, AFTER x4
//              decoding. For a motor-shaft encoder: ppr * 4 * gear_ratio.
// ===========================================================================
const float LEFT_TPR      = 1320.0f;
const float RIGHT_TPR     = 1320.0f;
// User-measured chassis geometry (2026-12-30): 72 mm wheels and 40 mm from
// the motor axle to the front body (pose origin is the axle centre).
const float WHEEL_DIA_M   = 0.072f;
const float MOTOR_TO_FRONT_BODY_M = 0.040f;
const float TRACK_M       = 0.420f;    // inherited; verify against chassis
const float MAX_WHEEL_TPS = 4000.0f;   // ticks/s at full-scale command

// ===========================================================================
//  PID gains (live-tunable via /gains)
// ===========================================================================
float L_KP  = 0.00035f, L_KI  = 0.00220f, L_KD  = 0.000008f, L_KFF = 0.000260f;
float R_KP  = 0.00035f, R_KI  = 0.00220f, R_KD  = 0.000008f, R_KFF = 0.000260f;

const float SPEED_LPF_ALPHA = 0.30f;
const float D_FILTER_ALPHA  = 0.12f;

// ===========================================================================
//  Global state
// ===========================================================================
WebServer   server(80);
Preferences preferences;

// --- encoder counters (written by ISRs, read by loop) ---
volatile int32_t leftCount  = 0;
volatile int32_t rightCount = 0;
volatile uint8_t leftPrevState  = 0;
volatile uint8_t rightPrevState = 0;

static const int8_t QENC_LUT[16] = {
   0, -1,  1,  0,
   1,  0,  0, -1,
  -1,  0,  0,  1,
   0,  1, -1,  0
};

// --- command mailbox (set from HTTP handlers, read by control loop) ---
volatile float cmdThrottle = 0.0f;   // normalized -1..+1
volatile float cmdTurn     = 0.0f;   // normalized -1..+1

// --- calibration test mode ---
volatile bool testMode     = false;
volatile int  testLeftRaw  = 0;      // -255..+255, direct PWM
volatile int  testRightRaw = 0;

// --- estop ---
volatile bool estopped = false;

// --- slewed/failsafe state (control loop only) ---
float activeThrottle  = 0.0f;
float activeTurn      = 0.0f;
float failsafeThrottle = 0.0f;
float failsafeTurn     = 0.0f;
uint32_t failsafeStartMs = 0;
bool     inFailsafe   = false;

// --- PID state ---
struct PIDState {
  float integral = 0.0f;
  float prevMeas = 0.0f;
  float dFilt    = 0.0f;
  bool  primed   = false;
  float out      = 0.0f;
};
PIDState pidL, pidR;

// --- speed estimation and odometry ---
float speedL = 0.0f, speedR = 0.0f;
int32_t prevLeftCount = 0, prevRightCount = 0;
int32_t totalLeftTicks = 0, totalRightTicks = 0;
float odomX = 0.0f, odomY = 0.0f, odomH = 0.0f, odomD = 0.0f;

// --- loop rate telemetry ---
uint32_t loopHz = 0;
uint32_t loopCounter = 0;
uint32_t hzWindowMs = 0;
uint32_t faultCount = 0;
float lastDutyL = 0.0f, lastDutyR = 0.0f;

// ===========================================================================
//  PWM helpers (unchanged)
// ===========================================================================
#if ESP_ARDUINO_VERSION_MAJOR >= 3
void attachPwmPin(int pin, int /*channel*/) { ledcAttach(pin, PWM_FREQ, PWM_RESOLUTION); }
void writePwmPin(int pin, int duty)         { ledcWrite(pin, duty); }
#else
void attachPwmPin(int pin, int channel) {
  ledcSetup(channel, PWM_FREQ, PWM_RESOLUTION);
  ledcAttachPin(pin, channel);
}
void writePwmPin(int pin, int duty) {
  int channel = -1;
  if      (pin == L_RPWM) channel = L_RPWM_CH;
  else if (pin == L_LPWM) channel = L_LPWM_CH;
  else if (pin == R_RPWM) channel = R_RPWM_CH;
  else if (pin == R_LPWM) channel = R_LPWM_CH;
  if (channel >= 0) ledcWrite(channel, duty);
}
#endif

void writeBts7960(int rpwmPin, int lpwmPin, int speed) {
  speed = constrain(speed, -255, 255);
  if (speed > 0)      { writePwmPin(rpwmPin, speed); writePwmPin(lpwmPin, 0); }
  else if (speed < 0) { writePwmPin(rpwmPin, 0); writePwmPin(lpwmPin, -speed); }
  else                { writePwmPin(rpwmPin, 0); writePwmPin(lpwmPin, 0); }
}

// ---------------------------------------------------------------------------
//  DIRECT motor writers — used by /motor calibration and open-loop mode.
//  Trim and reverse are applied here, exactly as in your original sketch.
// ---------------------------------------------------------------------------
void setLeftMotorDirect(int speed) {
  speed = constrain(speed, -255, 255);
  speed = (int)(speed * leftTrim);
  if (leftMotorReversed) speed = -speed;
  writeBts7960(L_RPWM, L_LPWM, speed);
}

void setRightMotorDirect(int speed) {
  speed = constrain(speed, -255, 255);
  speed = (int)(speed * rightTrim);
  if (rightMotorReversed) speed = -speed;
  writeBts7960(R_RPWM, R_LPWM, speed);
}

// ---------------------------------------------------------------------------
//  DUTY writers — used by the PID path. Input is -1..+1.
//  Reverse is applied (mechanical orientation), trim is applied as a
//  max-speed cap, and deadband compensation makes small outputs move.
// ---------------------------------------------------------------------------
void setLeftMotorDuty(float duty) {
  duty = constrain(duty, -1.0f, 1.0f);
  if (leftMotorReversed) duty = -duty;
  duty *= leftTrim;

  float mag = fabsf(duty);
  if (mag < 1e-4f) { writeBts7960(L_RPWM, L_LPWM, 0); return; }
  float scaled = MOTOR_DEADBAND + mag * (1.0f - MOTOR_DEADBAND);
  scaled = constrain(scaled, 0.0f, 1.0f);
  int pwm = (int)lroundf(scaled * 255.0f);
  writeBts7960(L_RPWM, L_LPWM, duty > 0 ? pwm : -pwm);
}

void setRightMotorDuty(float duty) {
  duty = constrain(duty, -1.0f, 1.0f);
  if (rightMotorReversed) duty = -duty;
  duty *= rightTrim;

  float mag = fabsf(duty);
  if (mag < 1e-4f) { writeBts7960(R_RPWM, R_LPWM, 0); return; }
  float scaled = MOTOR_DEADBAND + mag * (1.0f - MOTOR_DEADBAND);
  scaled = constrain(scaled, 0.0f, 1.0f);
  int pwm = (int)lroundf(scaled * 255.0f);
  writeBts7960(R_RPWM, R_LPWM, duty > 0 ? pwm : -pwm);
}

void stopMotors() {
  writeBts7960(L_RPWM, L_LPWM, 0);
  writeBts7960(R_RPWM, R_LPWM, 0);
}

// ---------------------------------------------------------------------------
//  driveRover — kept for API compatibility. Now sets normalized targets that
//  the control loop consumes. In open-loop mode the loop just applies them.
// ---------------------------------------------------------------------------
void driveRover(int throttle, int turn) {
  throttle = constrain(throttle, -255, 255);
  turn     = constrain(turn,     -255, 255);
  cmdThrottle = (float)throttle / 255.0f;
  cmdTurn     = (float)turn     / 255.0f;
  testMode    = false;
  testLeftRaw = testRightRaw = 0;
}

// Drop every queued drive/test command so a stop, estop, config change
// or rejected request can never resume stale motion on the next tick.
void clearMotionCommands() {
  cmdThrottle = cmdTurn = 0.0f;
  activeThrottle = activeTurn = 0.0f;
  failsafeThrottle = failsafeTurn = 0.0f;
  inFailsafe = false;
  testMode = false;
  testLeftRaw = testRightRaw = 0;
}

// ===========================================================================
//  Encoder ISRs
// ===========================================================================
void IRAM_ATTR leftEncoderISR() {
  uint8_t s = (uint8_t)((digitalRead(L_ENCA) << 1) | digitalRead(L_ENCB));
  leftCount += QENC_LUT[(leftPrevState << 2) | s];
  leftPrevState = s;
}

void IRAM_ATTR rightEncoderISR() {
  uint8_t s = (uint8_t)((digitalRead(R_ENCA) << 1) | digitalRead(R_ENCB));
  rightCount += QENC_LUT[(rightPrevState << 2) | s];
  rightPrevState = s;
}

// ===========================================================================
//  PID — feed-forward + derivative-on-measurement + conditional integration
// ===========================================================================
static float pidUpdate(PIDState& s, float sp, float meas, float dt,
                       float kp, float ki, float kd, float kff) {
  if (dt <= 0.0f) return s.out;

  const float err = sp - meas;

  const float p  = kp * err;
  const float ff = kff * sp;

  if (!s.primed) { s.prevMeas = meas; s.primed = true; }
  const float dMeas = (meas - s.prevMeas) / dt;
  s.prevMeas = meas;
  s.dFilt += D_FILTER_ALPHA * (dMeas - s.dFilt);
  const float d = -kd * s.dFilt;

  const float iStep     = ki * err * dt;
  const float unclamped = ff + p + s.integral + iStep + d;
  const bool  satHigh   = unclamped >  1.0f;
  const bool  satLow    = unclamped < -1.0f;

  if (!((satHigh && err > 0.0f) || (satLow && err < 0.0f))) {
    s.integral += iStep;
    s.integral  = constrain(s.integral, -1.0f, 1.0f);
  }

  s.out = constrain(ff + p + s.integral + d, -1.0f, 1.0f);
  return s.out;
}

static void pidReset(PIDState& s, float meas) {
  s.integral = 0.0f;
  s.prevMeas = meas;
  s.dFilt    = 0.0f;
  s.out      = 0.0f;
  s.primed   = true;
}

// ===========================================================================
//  Control loop — 100 Hz, called from loop()
// ===========================================================================
void runControlLoop(float dt) {
  // -------- 1. Sample encoders --------
  noInterrupts();
  const int32_t lc = leftCount;
  const int32_t rc = rightCount;
  interrupts();

  const int32_t dL = lc - prevLeftCount;
  const int32_t dR = rc - prevRightCount;
  prevLeftCount  = lc;
  prevRightCount = rc;

  const float rawL = (float)dL / dt;
  const float rawR = (float)dR / dt;
  speedL += SPEED_LPF_ALPHA * (rawL - speedL);
  speedR += SPEED_LPF_ALPHA * (rawR - speedR);

  // -------- 2. Odometry (always runs, even in estop/failsafe) --------
  totalLeftTicks  += dL;
  totalRightTicks += dR;

  const float mPerTickL = (float)M_PI * WHEEL_DIA_M / LEFT_TPR;
  const float mPerTickR = (float)M_PI * WHEEL_DIA_M / RIGHT_TPR;
  const float dLm = (float)dL * mPerTickL;
  const float dRm = (float)dR * mPerTickR;
  const float dC  = 0.5f * (dLm + dRm);

  odomX += dC * cosf(odomH);
  odomY += dC * sinf(odomH);
  odomD += dC;
  odomH += (dRm - dLm) / TRACK_M;
  while (odomH >  (float)M_PI) odomH -= 2.0f * (float)M_PI;
  while (odomH < -(float)M_PI) odomH += 2.0f * (float)M_PI;

  // -------- 3. Safety state --------
  const uint32_t now = millis();
  const uint32_t age = now - lastCmdTime;

  if (estopped) {
    stopMotors();
    pidReset(pidL, speedL);
    pidReset(pidR, speedR);
    activeThrottle = activeTurn = 0.0f;
    inFailsafe = false;
    lastDutyL = lastDutyR = 0.0f;
    loopCounter++;
    if (now - hzWindowMs >= 1000) { loopHz = loopCounter; loopCounter = 0; hzWindowMs = now; }
    return;
  }

  if (age > CMD_TIMEOUT_MS) {
    if (!inFailsafe) {
      inFailsafe = true;
      failsafeStartMs = now;
      failsafeThrottle = activeThrottle;
      failsafeTurn     = activeTurn;
      faultCount++;
    }
    const float k = constrain(
        (float)(now - failsafeStartMs) / (float)FAILSAFE_RAMP_MS, 0.0f, 1.0f);
    activeThrottle = failsafeThrottle * (1.0f - k);
    activeTurn     = failsafeTurn     * (1.0f - k);
  } else {
    inFailsafe = false;
#if CLOSED_LOOP_ENABLED
    // Slew limits are a closed-loop feature (see THROTTLE_SLEW_PER_SEC):
    // in open-loop mode apply the command directly, as documented for
    // CLOSED_LOOP_ENABLED=false. Applying slew here made pulsed open-loop
    // drives lag the Pi's instant-PWM dead-reckoning by 0.17-0.33 s and
    // decayed throttle/turn at different rates on every stop.
    const float dT = THROTTLE_SLEW_PER_SEC * dt;
    const float dR = TURN_SLEW_PER_SEC     * dt;
    activeThrottle += constrain(cmdThrottle - activeThrottle, -dT, dT);
    activeTurn     += constrain(cmdTurn     - activeTurn,     -dR, dR);
#else
    activeThrottle = cmdThrottle;
    activeTurn     = cmdTurn;
#endif
  }

  // -------- 4a. Calibration test mode (direct PWM, bypasses PID) --------
  if (testMode && age > CMD_TIMEOUT_MS) {
    // The watchdog must also govern /motor: without this, a phone that
    // disconnects mid-hold left testLeftRaw/testRightRaw driving forever.
    clearMotionCommands();
    stopMotors();
    lastDutyL = lastDutyR = 0.0f;
    pidReset(pidL, speedL);
    pidReset(pidR, speedR);
    loopCounter++;
    if (now - hzWindowMs >= 1000) { loopHz = loopCounter; loopCounter = 0; hzWindowMs = now; }
    return;
  }
  if (testMode) {
    setLeftMotorDirect(testLeftRaw);
    setRightMotorDirect(testRightRaw);
    lastDutyL = (float)testLeftRaw  / 255.0f;
    lastDutyR = (float)testRightRaw / 255.0f;
    pidReset(pidL, speedL);
    pidReset(pidR, speedR);
    loopCounter++;
    if (now - hzWindowMs >= 1000) { loopHz = loopCounter; loopCounter = 0; hzWindowMs = now; }
    return;
  }

  // -------- 4b. Mix throttle/turn -> left/right --------
  float mixL = activeThrottle + activeTurn;
  float mixR = activeThrottle - activeTurn;
  const float peak = fmaxf(fabsf(mixL), fabsf(mixR));
  if (peak > 1.0f) { mixL /= peak; mixR /= peak; }

#if CLOSED_LOOP_ENABLED
  const float setL_tps = mixL * MAX_WHEEL_TPS;
  const float setR_tps = mixR * MAX_WHEEL_TPS;

  const float dutyL = pidUpdate(pidL, setL_tps, speedL, dt,
                                L_KP, L_KI, L_KD, L_KFF);
  const float dutyR = pidUpdate(pidR, setR_tps, speedR, dt,
                                R_KP, R_KI, R_KD, R_KFF);

  setLeftMotorDuty(dutyL);
  setRightMotorDuty(dutyR);
  lastDutyL = dutyL;
  lastDutyR = dutyR;
#else
  // Open-loop fallback: identical feel to the original sketch.
  setLeftMotorDirect((int)lroundf(mixL * 255.0f));
  setRightMotorDirect((int)lroundf(mixR * 255.0f));
  lastDutyL = mixL;
  lastDutyR = mixR;
  pidReset(pidL, speedL);
  pidReset(pidR, speedR);
#endif

  // -------- 5. Loop rate metric --------
  loopCounter++;
  if (now - hzWindowMs >= 1000) {
    loopHz = loopCounter;
    loopCounter = 0;
    hzWindowMs = now;
  }
}

// ===========================================================================
//  Calibration helpers (unchanged)
// ===========================================================================
float clampTrim(float v) { return v < 0.50f ? 0.50f : (v > 1.00f ? 1.00f : v); }

bool readBoolArg(const char* name, bool cur) {
  if (!server.hasArg(name)) return cur;
  String v = server.arg(name);
  v.trim();
  v.toLowerCase();
  if (v == "1" || v == "true" || v == "on" || v == "yes") return true;
  if (v == "0" || v == "false" || v == "off" || v == "no") return false;
  return cur;  // malformed value must never flip polarity
}

float readTrimArg(const char* name, float cur) {
  if (!server.hasArg(name)) return cur;
  String raw = server.arg(name);
  raw.trim();
  if (raw.length() == 0) return cur;
  const char* start = raw.c_str();
  char* end = NULL;
  float v = strtof(start, &end);
  if (end == start || *end != '\0' || !(v == v)) return cur;
  return clampTrim(v);
}

void loadDriveConfig() {
  preferences.begin("drive", false);
  leftMotorReversed  = preferences.getBool ("leftRev",  DEFAULT_LEFT_MOTOR_REVERSED);
  rightMotorReversed = preferences.getBool ("rightRev", DEFAULT_RIGHT_MOTOR_REVERSED);
  leftTrim  = clampTrim(preferences.getFloat("leftTrim",  DEFAULT_LEFT_TRIM));
  rightTrim = clampTrim(preferences.getFloat("rightTrim", DEFAULT_RIGHT_TRIM));
}

void saveDriveConfig() {
  preferences.putBool ("leftRev",  leftMotorReversed);
  preferences.putBool ("rightRev", rightMotorReversed);
  preferences.putFloat("leftTrim",  leftTrim);
  preferences.putFloat("rightTrim", rightTrim);
}

void resetDriveConfig() {
  leftMotorReversed  = DEFAULT_LEFT_MOTOR_REVERSED;
  rightMotorReversed = DEFAULT_RIGHT_MOTOR_REVERSED;
  leftTrim  = DEFAULT_LEFT_TRIM;
  rightTrim = DEFAULT_RIGHT_TRIM;
  saveDriveConfig();
}

String driveConfigJson() {
  String j = "{";
  j += "\"leftReverse\":";  j += (leftMotorReversed  ? "true" : "false");
  j += ",\"rightReverse\":"; j += (rightMotorReversed ? "true" : "false");
  j += ",\"leftTrim\":";     j += String(leftTrim, 2);
  j += ",\"rightTrim\":";    j += String(rightTrim, 2);
  j += ",\"defaultSpeed\":"; j += String(DEFAULT_DRIVE_SPEED);
  j += ",\"maxSpeed\":";     j += String(MAX_DRIVE_SPEED);
  j += ",\"closedLoop\":";   j += (CLOSED_LOOP_ENABLED ? "true" : "false");
  j += "}";
  return j;
}

// ===========================================================================
//  HTML (unchanged — same phone UI)
// ===========================================================================
const char index_html[] PROGMEM = R"=====(
<!DOCTYPE html>
<html>
<head>
<meta name="viewport" content="width=device-width, initial-scale=1, user-scalable=no">
<title>NEXUS RC Control</title>
<style>
  *{box-sizing:border-box}
  html,body{margin:0;min-height:100%;background:#101216;color:#f1f4f8;font-family:Arial,sans-serif;overscroll-behavior:none;-webkit-user-select:none;user-select:none}
  body{display:flex;justify-content:center;padding:14px}
  main{width:min(440px,100%)}
  h1{margin:4px 0 6px;font-size:24px;text-align:center;letter-spacing:0}
  h2{margin:0 0 10px;font-size:16px}
  .status{margin:0 auto 12px;width:max-content;min-width:120px;padding:7px 12px;border-radius:6px;background:#18251d;color:#75f0a3;text-align:center;font-size:14px}
  .pad{display:grid;grid-template-columns:1fr 1fr 1fr;gap:10px;margin-bottom:12px}
  .btn{height:82px;border:0;border-radius:8px;background:#1479d6;color:white;font-size:15px;font-weight:700;touch-action:none;box-shadow:0 4px 0 #0b477d}
  .btn:active,.btn.active{transform:translateY(3px);box-shadow:0 1px 0 #0b477d}
  .btn.stop{height:82px;background:#c93636;box-shadow:0 4px 0 #7b1f1f;font-size:18px}
  .blank{height:82px}
  .panel{margin-top:12px;padding:12px;border:1px solid #2c3440;border-radius:8px;background:#171b22}
  .row{display:flex;align-items:center;justify-content:space-between;gap:12px;margin:9px 0}
  .check{justify-content:flex-start}
  label{font-size:14px;color:#d8dde6}
  output{min-width:46px;text-align:right;color:#99c7ff;font-size:14px}
  input[type=range]{width:100%;accent-color:#38bdf8}
  input[type=checkbox]{width:22px;height:22px;accent-color:#38bdf8}
  .tests{display:grid;grid-template-columns:1fr 1fr;gap:8px}
  .testBtn{height:46px;border:0;border-radius:8px;background:#2f3a49;color:#f1f4f8;font-weight:700;touch-action:none}
  .smallBtn{height:42px;width:100%;border:0;border-radius:8px;background:#28313d;color:#f1f4f8;font-weight:700}
</style>
</head>
<body>
<main>
  <h1>NEXUS RC</h1>
  <div id="status" class="status">ready</div>

  <section class="pad">
    <div class="blank"></div>
    <button class="btn" id="btnF">FORWARD</button>
    <div class="blank"></div>
    <button class="btn" id="btnL">LEFT</button>
    <button class="btn stop" id="btnStop">STOP</button>
    <button class="btn" id="btnR">RIGHT</button>
    <div class="blank"></div>
    <button class="btn" id="btnB">BACK</button>
    <div class="blank"></div>
  </section>

  <section class="panel">
    <div class="row">
      <label for="speed">Drive speed</label>
      <output id="speedValue">180</output>
    </div>
    <input id="speed" type="range" min="80" max="255" value="180">
  </section>

  <section class="panel">
    <h2>Calibration</h2>
    <label class="row check"><input id="leftReverse" type="checkbox" disabled> Reverse left side</label>
    <label class="row check"><input id="rightReverse" type="checkbox" disabled> Reverse right side</label>

    <div class="row">
      <label for="leftTrim">Left trim</label>
      <output id="leftTrimValue">100%</output>
    </div>
    <input id="leftTrim" type="range" min="50" max="100" value="100" disabled>

    <div class="row">
      <label for="rightTrim">Right trim</label>
      <output id="rightTrimValue">100%</output>
    </div>
    <input id="rightTrim" type="range" min="50" max="100" value="100" disabled>

    <div class="tests">
      <button class="testBtn" id="leftFwd">LEFT FWD</button>
      <button class="testBtn" id="rightFwd">RIGHT FWD</button>
      <button class="testBtn" id="leftBack">LEFT BACK</button>
      <button class="testBtn" id="rightBack">RIGHT BACK</button>
    </div>
    <div class="row">
      <button class="smallBtn" id="resetConfig" disabled>RESET CALIBRATION</button>
    </div>
  </section>
</main>

<script>
var holdTimer = null;
var configLoaded = false;
var statusEl = document.getElementById("status");

function el(id) {
  return document.getElementById(id);
}

function setStatus(text) {
  statusEl.textContent = text;
}

function currentSpeed() {
  return Number(el("speed").value) || 0;
}

function request(path) {
  return fetch(path, {cache:"no-store"})
    .then(function(){ setStatus("connected"); })
    .catch(function(){ setStatus("connection lost"); });
}

function sendDrive(throttle, turn) {
  request("/drive?t=" + throttle + "&r=" + turn);
}

function sendMotor(side, speed) {
  request("/motor?side=" + side + "&speed=" + speed);
}

function startRepeat(fn) {
  clearInterval(holdTimer);
  fn();
  holdTimer = setInterval(fn, 120);
}

function stopHold() {
  clearInterval(holdTimer);
  holdTimer = null;
  sendDrive(0, 0);
}

function bindHold(id, startFn) {
  var node = el(id);
  var down = false;

  node.addEventListener("pointerdown", function(event) {
    event.preventDefault();
    down = true;
    node.classList.add("active");
    startFn();
  });

  function release(event) {
    if (!down) {
      return;
    }
    event.preventDefault();
    down = false;
    node.classList.remove("active");
    stopHold();
  }

  node.addEventListener("pointerup", release);
  node.addEventListener("pointercancel", release);
  node.addEventListener("pointerleave", release);
}

function updateSpeedLabel() {
  el("speedValue").textContent = el("speed").value;
}

function updateTrimLabels() {
  el("leftTrimValue").textContent = el("leftTrim").value + "%";
  el("rightTrimValue").textContent = el("rightTrim").value + "%";
}

function setCalibrationEnabled(enabled) {
  ["leftReverse", "rightReverse", "leftTrim", "rightTrim", "resetConfig"].forEach(function(id) {
    el(id).disabled = !enabled;
  });
}

function applyConfig(key, value) {
  // Send only the control the user changed: omitted fields keep their
  // saved ESP32 values, and out-of-order requests cannot clobber each other.
  if (!configLoaded) {
    return;
  }
  updateTrimLabels();
  request("/config?" + key + "=" + encodeURIComponent(value));
}

function loadConfig() {
  fetch("/config", {cache:"no-store"})
    .then(function(response){ return response.json(); })
    .then(function(config) {
      el("leftReverse").checked = !!config.leftReverse;
      el("rightReverse").checked = !!config.rightReverse;
      el("leftTrim").value = Math.round((config.leftTrim || 1) * 100);
      el("rightTrim").value = Math.round((config.rightTrim || 1) * 100);
      el("speed").value = config.defaultSpeed || 180;
      updateSpeedLabel();
      updateTrimLabels();
      configLoaded = true;
      setCalibrationEnabled(true);
      setStatus("connected");
    })
    .catch(function(){
      // Never post calibration values before the ESP32's saved config is known.
      configLoaded = false;
      setCalibrationEnabled(false);
      setStatus("connection lost");
      setTimeout(loadConfig, 2000);
    });
}

bindHold("btnF", function(){ startRepeat(function(){ sendDrive(currentSpeed(), 0); }); });
bindHold("btnB", function(){ startRepeat(function(){ sendDrive(-currentSpeed(), 0); }); });
bindHold("btnL", function(){ startRepeat(function(){ sendDrive(0, -currentSpeed()); }); });
bindHold("btnR", function(){ startRepeat(function(){ sendDrive(0, currentSpeed()); }); });
bindHold("leftFwd", function(){ startRepeat(function(){ sendMotor("left", currentSpeed()); }); });
bindHold("rightFwd", function(){ startRepeat(function(){ sendMotor("right", currentSpeed()); }); });
bindHold("leftBack", function(){ startRepeat(function(){ sendMotor("left", -currentSpeed()); }); });
bindHold("rightBack", function(){ startRepeat(function(){ sendMotor("right", -currentSpeed()); }); });

el("btnStop").addEventListener("pointerdown", function(event) {
  event.preventDefault();
  stopHold();
});
el("btnStop").addEventListener("click", stopHold);
el("speed").addEventListener("input", updateSpeedLabel);
el("leftReverse").addEventListener("change", function() {
  applyConfig("leftReverse", el("leftReverse").checked ? 1 : 0);
});
el("rightReverse").addEventListener("change", function() {
  applyConfig("rightReverse", el("rightReverse").checked ? 1 : 0);
});
el("leftTrim").addEventListener("change", function() {
  applyConfig("leftTrim", (Number(el("leftTrim").value) / 100).toFixed(2));
});
el("rightTrim").addEventListener("change", function() {
  applyConfig("rightTrim", (Number(el("rightTrim").value) / 100).toFixed(2));
});
el("leftTrim").addEventListener("input", updateTrimLabels);
el("rightTrim").addEventListener("input", updateTrimLabels);
el("resetConfig").addEventListener("click", function() {
  if (!configLoaded) {
    return;
  }
  request("/config?reset=1").then(loadConfig);
});

document.addEventListener("visibilitychange", function(){
  if (document.hidden) {
    stopHold();
  }
});
window.addEventListener("blur", stopHold);

setInterval(function(){
  fetch("/ping", {cache:"no-store"})
    .then(function(){ setStatus("connected"); })
    .catch(function(){ setStatus("connection lost"); });
}, 1000);

loadConfig();
</script>
</body>
</html>
)=====";

// ===========================================================================
//  HTTP handlers
// ===========================================================================
void handleRoot() { server.send(200, "text/html", index_html); }

int readSignedSpeedArg(const char* primary, const char* alt, int def) {
  String v;
  if (server.hasArg(primary))                 v = server.arg(primary);
  else if (alt != NULL && server.hasArg(alt)) v = server.arg(alt);
  else                                        return def;
  return constrain(v.toInt(), -MAX_DRIVE_SPEED, MAX_DRIVE_SPEED);
}

// /cmd?dir=fwd|back|left|right&speed=0..255 — button protocol (unchanged)
void handleCmd() {
  if (server.hasArg("dir")) {
    String dir = server.arg("dir");
    int reqSpeed = readSignedSpeedArg("speed", "s", DEFAULT_DRIVE_SPEED);
    int spd = abs(reqSpeed);

    int throttle = 0, turn = 0;
    if      (dir == "fwd")   throttle =  spd;
    else if (dir == "back")  throttle = -spd;
    else if (dir == "left")  turn     = -spd;
    else if (dir == "right") turn     =  spd;

    driveRover(throttle, turn);
    lastCmdTime = millis();
  }
  server.send(200, "text/plain", "ok");
}

// /drive?t=-255..255&r=-255..255 — same signature as before
void handleDrive() {
  int throttle = readSignedSpeedArg("throttle", "t", 0);
  int turn     = readSignedSpeedArg("turn",     "r", 0);

  driveRover(throttle, turn);
  lastCmdTime = millis();
  server.send(200, "text/plain", "ok");
}

// /motor?side=left|right&speed=-255..255 — calibration, bypasses PID
void handleMotorTest() {
  if (!server.hasArg("side")) {
    clearMotionCommands();
    stopMotors();
    server.send(400, "text/plain", "missing side");
    return;
  }

  String side = server.arg("side");
  int speed = readSignedSpeedArg("speed", "s", DEFAULT_DRIVE_SPEED);

  if (side == "left" || side == "l") {
    clearMotionCommands();
    testLeftRaw  = speed;
    testRightRaw = 0;
    testMode = true;
  } else if (side == "right" || side == "r") {
    clearMotionCommands();
    testLeftRaw  = 0;
    testRightRaw = speed;
    testMode = true;
  } else {
    clearMotionCommands();
    stopMotors();
    server.send(400, "text/plain", "bad side");
    return;
  }

  lastCmdTime = millis();
  server.send(200, "text/plain", "ok");
}

void handleConfig() {
  bool changed = false;

  if (server.hasArg("reset") && readBoolArg("reset", false)) {
    resetDriveConfig();
    changed = true;
  } else {
    bool  newLeftReverse  = readBoolArg("leftReverse",  leftMotorReversed);
    bool  newRightReverse = readBoolArg("rightReverse", rightMotorReversed);
    float newLeftTrim  = readTrimArg("leftTrim",  leftTrim);
    float newRightTrim = readTrimArg("rightTrim", rightTrim);

    changed = newLeftReverse != leftMotorReversed ||
              newRightReverse != rightMotorReversed ||
              newLeftTrim != leftTrim ||
              newRightTrim != rightTrim;

    leftMotorReversed  = newLeftReverse;
    rightMotorReversed = newRightReverse;
    leftTrim  = newLeftTrim;
    rightTrim = newRightTrim;

    if (changed) saveDriveConfig();
  }

  if (changed) {
    clearMotionCommands();
    stopMotors();
    lastCmdTime = millis();
  }

  server.sendHeader("Cache-Control", "no-store");
  server.send(200, "application/json", driveConfigJson());
}

// /ping — deliberately does NOT touch lastCmdTime (your original reasoning
// is correct: a stuck touchscreen releasing a button must not keep motors on)
void handlePing() { server.send(200, "text/plain", "ok"); }

// ---------------------------------------------------------------------------
//  NEW endpoints
// ---------------------------------------------------------------------------

// /odom — the ONLY window the Pi gets into the drivetrain
void handleOdom() {
  float leftMps  = speedL / LEFT_TPR  * (float)M_PI * WHEEL_DIA_M;
  float rightMps = speedR / RIGHT_TPR * (float)M_PI * WHEEL_DIA_M;
  float linMps   = 0.5f * (leftMps + rightMps);
  float angRps   = (rightMps - leftMps) / TRACK_M;

  char buf[224];
  snprintf(buf, sizeof(buf),
    "{\"lt\":%ld,\"rt\":%ld,\"ls\":%.1f,\"rs\":%.1f,"
    "\"v\":%.4f,\"w\":%.4f,\"d\":%.4f,\"h\":%.4f,\"x\":%.4f,\"y\":%.4f}",
    (long)totalLeftTicks, (long)totalRightTicks,
    (double)speedL, (double)speedR,
    (double)linMps, (double)angRps,
    (double)odomD, (double)odomH,
    (double)odomX, (double)odomY);
  server.sendHeader("Access-Control-Allow-Origin", "*");
  server.sendHeader("Cache-Control", "no-store");
  server.send(200, "application/json", buf);
}

void handleOdomReset() {
  noInterrupts();
  totalLeftTicks = totalRightTicks = 0;
  leftCount = rightCount = 0;
  prevLeftCount = prevRightCount = 0;
  interrupts();
  odomX = odomY = odomH = odomD = 0.0f;
  server.send(200, "application/json", "{\"ok\":true}");
}

void handleHealth() {
  const char* st = estopped ? "ESTOP" : (inFailsafe ? "FAILSAFE" : "RUN");
  const char* wifiMode = wifiIsSTA ? "STA" : "AP";
  const IPAddress ip = wifiIsSTA ? WiFi.localIP() : WiFi.softAPIP();
  char ipStr[16];
  snprintf(ipStr, sizeof(ipStr), "%u.%u.%u.%u", ip[0], ip[1], ip[2], ip[3]);

  char buf[320];
  snprintf(buf, sizeof(buf),
    "{\"ok\":true,\"s\":\"%s\",\"hz\":%lu,\"age\":%lu,\"faults\":%lu,"
    "\"rssi\":%d,\"wifi\":\"%s\",\"ip\":\"%s\","
    "\"heap\":%lu,\"up\":%lu,\"l\":%.3f,\"r\":%.3f,"
    "\"ltps\":%.1f,\"rtps\":%.1f}",
    st,
    (unsigned long)loopHz,
    (unsigned long)(millis() - lastCmdTime),
    (unsigned long)faultCount,
    WiFi.RSSI(), wifiMode, ipStr,
    (unsigned long)ESP.getFreeHeap(),
    (unsigned long)(millis() / 1000),
    (double)lastDutyL, (double)lastDutyR,
    (double)speedL, (double)speedR);
  server.sendHeader("Access-Control-Allow-Origin", "*");
  server.sendHeader("Cache-Control", "no-store");
  server.send(200, "application/json", buf);
}

void handleEstop() {
  estopped = true;
  clearMotionCommands();
  stopMotors();
  faultCount++;
  server.send(200, "application/json", "{\"ok\":true,\"s\":\"ESTOP\"}");
}

void handleClearEstop() {
  estopped = false;
  clearMotionCommands();
  pidReset(pidL, speedL);
  pidReset(pidR, speedR);
  lastCmdTime = millis();
  server.send(200, "application/json", "{\"ok\":true,\"s\":\"cleared\"}");
}

void handleGains() {
  bool left = !(server.hasArg("side") && server.arg("side") == "r");
  if (server.hasArg("kp"))  { float v = server.arg("kp").toFloat();  if (left) L_KP  = v; else R_KP  = v; }
  if (server.hasArg("ki"))  { float v = server.arg("ki").toFloat();  if (left) L_KI  = v; else R_KI  = v; }
  if (server.hasArg("kd"))  { float v = server.arg("kd").toFloat();  if (left) L_KD  = v; else R_KD  = v; }
  if (server.hasArg("kff")) { float v = server.arg("kff").toFloat(); if (left) L_KFF = v; else R_KFF = v; }

  char buf[192];
  snprintf(buf, sizeof(buf),
    "{\"ok\":true,\"side\":\"%s\",\"kp\":%.6f,\"ki\":%.6f,\"kd\":%.6f,\"kff\":%.6f}",
    left ? "l" : "r",
    (double)(left ? L_KP  : R_KP),
    (double)(left ? L_KI  : R_KI),
    (double)(left ? L_KD  : R_KD),
    (double)(left ? L_KFF : R_KFF));
  server.send(200, "application/json", buf);
}

// ===========================================================================
//  Setup / loop
// ===========================================================================
void setup() {
  Serial.begin(115200);
  delay(150);
  Serial.println();
  Serial.println(F("[NEXUS-RC] booting"));

  loadDriveConfig();

  // PWM channels
  attachPwmPin(L_RPWM, L_RPWM_CH);
  attachPwmPin(L_LPWM, L_LPWM_CH);
  attachPwmPin(R_RPWM, R_RPWM_CH);
  attachPwmPin(R_LPWM, R_LPWM_CH);

  // BTS7960 enable lines
  pinMode(L_REN, OUTPUT);
  pinMode(L_LEN, OUTPUT);
  pinMode(R_REN, OUTPUT);
  pinMode(R_LEN, OUTPUT);
  digitalWrite(L_REN, HIGH);
  digitalWrite(L_LEN, HIGH);
  digitalWrite(R_REN, HIGH);
  digitalWrite(R_LEN, HIGH);

  stopMotors();

#if CLOSED_LOOP_ENABLED
  // Encoders — both channels on CHANGE for x4 decoding
  pinMode(L_ENCA, INPUT_PULLUP);
  pinMode(L_ENCB, INPUT_PULLUP);
  pinMode(R_ENCA, INPUT_PULLUP);
  pinMode(R_ENCB, INPUT_PULLUP);

  leftPrevState  = (uint8_t)((digitalRead(L_ENCA) << 1) | digitalRead(L_ENCB));
  rightPrevState = (uint8_t)((digitalRead(R_ENCA) << 1) | digitalRead(R_ENCB));

  attachInterrupt(digitalPinToInterrupt(L_ENCA), leftEncoderISR,  CHANGE);
  attachInterrupt(digitalPinToInterrupt(L_ENCB), leftEncoderISR,  CHANGE);
  attachInterrupt(digitalPinToInterrupt(R_ENCA), rightEncoderISR, CHANGE);
  attachInterrupt(digitalPinToInterrupt(R_ENCB), rightEncoderISR, CHANGE);

  pidReset(pidL, 0.0f);
  pidReset(pidR, 0.0f);
  Serial.println(F("[NEXUS-RC] closed-loop mode: encoders enabled"));
#else
  Serial.println(F("[NEXUS-RC] open-loop mode: encoders disabled"));
#endif

  // WiFi — persistent hybrid AP+STA. The recovery AP always stays up and
  // the STA interface keeps retrying the Pi AP in the background (library
  // managed reconnect). The previous design flipped WiFi.mode() between
  // AP and STA with a 3 s connect window per attempt; associations often
  // started but never reached WL_CONNECTED in time, so the board could
  // sit in recovery AP indefinitely while the Pi AP was healthy.
  WiFi.mode(WIFI_AP_STA);
  WiFi.config(STA_IP, STA_GATEWAY, STA_SUBNET, STA_DNS);
  WiFi.begin(AP_SSID, AP_PASS);
  WiFi.softAP(RECOVERY_AP_SSID, RECOVERY_AP_PASS);
  Serial.print(F("[NEXUS-RC] WiFi STA connecting to "));
  Serial.print(AP_SSID);
  Serial.print(F(" at http://")); Serial.print(STA_IP);
  Serial.println(F("/"));

  const uint32_t connectStart = millis();
  while (WiFi.status() != WL_CONNECTED &&
         (millis() - connectStart) < WIFI_CONNECT_TIMEOUT_MS) {
    delay(250);
    Serial.print('.');
  }
  Serial.println();

  if (WiFi.status() == WL_CONNECTED) {
    wifiIsSTA = true;
    lastWifiReconnectMs = millis();
    Serial.println(F("[NEXUS-RC] MODE: WIFI STA (Pi AP connected)"));
    Serial.print(F("[NEXUS-RC] IP: http://")); Serial.println(WiFi.localIP());
    Serial.print(F("[NEXUS-RC] RSSI: ")); Serial.println(WiFi.RSSI());
  } else {
    wifiIsSTA = false;
    Serial.println(F("[NEXUS-RC] MODE: RECOVERY AP (Pi AP unavailable)"));
    Serial.print(F("[NEXUS-RC] AP: ")); Serial.println(RECOVERY_AP_SSID);
    Serial.print(F("[NEXUS-RC] IP: http://")); Serial.println(WiFi.softAPIP());
  }

  // Routes — all of your originals plus the new ones
  server.on("/",           handleRoot);
  server.on("/cmd",        handleCmd);
  server.on("/drive",      handleDrive);
  server.on("/motor",      handleMotorTest);
  server.on("/config",     handleConfig);
  server.on("/ping",       handlePing);
  server.on("/odom",       handleOdom);
  server.on("/odom/reset", handleOdomReset);
  server.on("/health",     handleHealth);
  server.on("/estop",      handleEstop);
  server.on("/clear",      handleClearEstop);
  server.on("/gains",      handleGains);
  server.begin();

  lastCmdTime = millis();
  hzWindowMs  = millis();
}

void loop() {
  // ---- WiFi STA link supervision (non-blocking reconnect) ----
  // AP+STA hybrid: the library retries the Pi AP association in the
  // background on WiFi.reconnect(), so there is no connect window to race.
  // If the Pi AP link drops after being connected, stop the motors
  // immediately and keep the command watchdog latched so nothing can
  // stick on while reconnecting.
  if (WiFi.status() == WL_CONNECTED) {
    if (!wifiIsSTA) {
      wifiIsSTA = true;
      Serial.println(F("[NEXUS-RC] Pi AP found — switched to WIFI STA"));
      Serial.print(F("[NEXUS-RC] IP: http://")); Serial.println(WiFi.localIP());
      Serial.print(F("[NEXUS-RC] RSSI: ")); Serial.println(WiFi.RSSI());
    }
    lastWifiReconnectMs = millis();
  } else {
    if (wifiIsSTA) {
      wifiIsSTA = false;
      clearMotionCommands();
      stopMotors();
      lastCmdTime = 0;
      Serial.println(F("[NEXUS-RC] STA link lost — WiFi.reconnect()"));
    }
    const uint32_t nowMs = millis();
    if (nowMs - lastWifiReconnectMs >= WIFI_RECONNECT_INTERVAL_MS) {
      lastWifiReconnectMs = nowMs;
      WiFi.reconnect();
    }
  }

  // ---- 100 Hz control tick (drift-corrected micros pacing) ----
#if CLOSED_LOOP_ENABLED
  static uint32_t nextTickUs = 0;
  const uint32_t nowUs = micros();
  if ((int32_t)(nowUs - nextTickUs) >= 0) {
    nextTickUs += CONTROL_PERIOD_US;
    // If we fell badly behind, resync rather than burst-schedule
    if ((int32_t)(nowUs - nextTickUs) > (int32_t)CONTROL_PERIOD_US) {
      nextTickUs = nowUs + CONTROL_PERIOD_US;
    }
    runControlLoop(CONTROL_DT);
  }
#endif

  // ---- HTTP (WebServer is fine on the main task at this rate) ----
  server.handleClient();

#if !CLOSED_LOOP_ENABLED
  // Original behavior: open-loop slew + watchdog
  static uint32_t nextTickUsOL = 0;
  const uint32_t nowUs = micros();
  if ((int32_t)(nowUs - nextTickUsOL) >= 0) {
    nextTickUsOL = nowUs + CONTROL_PERIOD_US;
    runControlLoop(CONTROL_DT);
  }
#endif
}
