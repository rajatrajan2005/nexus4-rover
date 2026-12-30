/*
 * ESP32 motor controller for the tour-guide rover.
 *
 * DEFAULT (MODE 1): talks to the Pi on the board's labeled TX / RX pins (UART0).
 *   Works on EVERY ESP32 board, including ones with no RX2/TX2 silkscreen.
 *   Pi GPIO14 (TXD) -> ESP32 RX
 *   Pi GPIO15 (RXD) <- ESP32 TX
 *   Pi GND          <-> ESP32 GND
 *   Note: UART0 is shared with USB/flashing, so do NOT open Serial Monitor
 *   while the Pi is wired, and unplug the Pi's TX/RX wires while flashing.
 *
 * OPTIONAL (MODE 2): uncomment the LINK_ON_GPIO block below to use a second
 *   UART on two free GPIOs instead. That keeps USB debug free, but needs an
 *   ESP32 variant that has UART1/UART2 and two safe spare pins (see README).
 *
 * Protocol: one ASCII command per line, 115200 baud, 8N1.
 *   PING                 -> PONG
 *   STATUS               -> STATUS:ok,<uptime_ms>,<battery_mv>,<left>,<right>
 *   MOTOR:<left>:<right> -> OK:MOTOR or ERR:<reason>   (speeds -255..255)
 *   STOP                 -> OK:STOP
 *   EVENT:<text>         -> OK:EVENT:<text>
 *   Unsolicited: EVT:<text>  (e.g. EVT:ESP32_READY, EVT:WATCHDOG_STOP)
 */

#include <Arduino.h>

// ===== Link configuration =====
// Mode 1 (default): labeled TX/RX pins, no pin numbers needed
#define LINK Serial

// Mode 2 (optional): second UART on arbitrary free GPIOs
// #define LINK_ON_GPIO
// #define LINK Serial2                 // classic ESP32 WROOM / WROVER
// #define LINK Serial1                 // ESP32-C3 / C6 / S3 (UART0 + UART1 only)
// #define LINK_RX_PIN 4                // <- Pi GPIO14 (TXD)
// #define LINK_TX_PIN 5                // -> Pi GPIO15 (RXD)
// =================================

static const uint32_t LINK_BAUD = 115200;
static const size_t MAX_LINE = 128;

// ---------- Motor driver pins (adapt to your H-bridge / driver) ----------
// Example: L298N or TB6612FNG style (IN1/IN2 direction + EN PWM).
// These numbers are for a classic ESP32 DevKit (WROOM). If your board is
// ESP32-C3 / C6 / S3, replace them with pins that actually exist on your board
// (e.g. 4, 5, 6, 7, 8, 10) and set BATTERY_PIN to a valid ADC pin.
static const int LEFT_IN1  = 25;
static const int LEFT_IN2  = 26;
static const int LEFT_EN   = 27;
static const int RIGHT_IN1 = 32;
static const int RIGHT_IN2 = 33;
static const int RIGHT_EN  = 14;

static const int BATTERY_PIN = 34;  // ADC1, optional voltage divider

static const uint32_t WATCHDOG_MS = 2000; // stop motors if Pi goes silent
static const int PWM_FREQ = 20000;
static const int PWM_BITS = 8;
static const int PWM_CHANNEL_L = 0;
static const int PWM_CHANNEL_R = 1;

String rxLine;
int leftSpeed = 0, rightSpeed = 0;
uint32_t lastCommandMs = 0;

// ---------- Motor output ----------

static void initPwm(int pin, int channel) {
#if defined(ESP_ARDUINO_VERSION_MAJOR) && ESP_ARDUINO_VERSION_MAJOR >= 3
  ledcAttachChannel(pin, PWM_FREQ, PWM_BITS, channel);
#else
  ledcSetup(channel, PWM_FREQ, PWM_BITS);
  ledcAttachPin(pin, channel);
#endif
}

static void writePwm(int pin, int channel, int duty) {
#if defined(ESP_ARDUINO_VERSION_MAJOR) && ESP_ARDUINO_VERSION_MAJOR >= 3
  ledcWriteChannel(channel, duty);
#else
  ledcWrite(channel, duty);
#endif
  (void)pin;
}

void setMotor(int in1, int in2, int enPin, int channel, int speed) {
  speed = constrain(speed, -255, 255);
  if (speed > 0) {
    digitalWrite(in1, HIGH);
    digitalWrite(in2, LOW);
  } else if (speed < 0) {
    digitalWrite(in1, LOW);
    digitalWrite(in2, HIGH);
  } else {
    digitalWrite(in1, LOW);
    digitalWrite(in2, LOW);
  }
  writePwm(enPin, channel, abs(speed));
}

void setMotors(int left, int right) {
  leftSpeed = left;
  rightSpeed = right;
  setMotor(LEFT_IN1, LEFT_IN2, LEFT_EN, PWM_CHANNEL_L, left);
  setMotor(RIGHT_IN1, RIGHT_IN2, RIGHT_EN, PWM_CHANNEL_R, right);
  lastCommandMs = millis();
}

void stopMotors(const char *reason = nullptr) {
  setMotors(0, 0);
  if (reason) {
    LINK.printf("EVT:%s\n", reason);
  }
}

// ---------- Protocol ----------

void replyOK(const String &cmd) {
  LINK.printf("OK:%s\n", cmd.c_str());
}

void replyErr(const String &reason) {
  LINK.printf("ERR:%s\n", reason.c_str());
}

static bool parseIntStrict(const String &s, int &out) {
  const char *start = s.c_str();
  char *end = nullptr;
  long v = strtol(start, &end, 10);
  if (end == start) return false;
  while (*end == ' ' || *end == '\t') ++end;
  if (*end != '\0') return false;
  if (v < -100000L || v > 100000L) return false;
  out = (int)v;
  return true;
}

void processLine(const String &line) {
  if (line == "PING") {
    lastCommandMs = millis(); // valid traffic counts as "Pi alive"
    LINK.println("PONG");
    return;
  }
  if (line == "STOP") {
    stopMotors();
    replyOK("STOP");
    return;
  }
  if (line == "STATUS") {
    lastCommandMs = millis();
    int batteryMv = analogReadMilliVolts(BATTERY_PIN); // 0 if no divider attached
    LINK.printf("STATUS:ok,%lu,%d,%d,%d\n",
                (unsigned long)millis(), batteryMv, leftSpeed, rightSpeed);
    return;
  }
  if (line.startsWith("MOTOR:")) {
    int firstColon = line.indexOf(':');
    int secondColon = line.indexOf(':', firstColon + 1);
    if (secondColon < 0) {
      replyErr("MOTOR_FORMAT");
      return;
    }
    int l = 0, r = 0;
    if (!parseIntStrict(line.substring(firstColon + 1, secondColon), l) ||
        !parseIntStrict(line.substring(secondColon + 1), r)) {
      replyErr("MOTOR_FORMAT");
      return;
    }
    if (l < -255 || l > 255 || r < -255 || r > 255) {
      replyErr("MOTOR_RANGE");
      return;
    }
    setMotors(l, r);
    replyOK("MOTOR");
    return;
  }
  if (line.startsWith("EVENT:")) {
    lastCommandMs = millis();
    replyOK(line.substring(0, 24));
    return;
  }
  replyErr("UNKNOWN_CMD");  // malformed traffic must not feed the watchdog
}

// ---------- Arduino lifecycle ----------

void setup() {
#ifdef LINK_ON_GPIO
  LINK.begin(LINK_BAUD, SERIAL_8N1, LINK_RX_PIN, LINK_TX_PIN);
#else
  LINK.begin(LINK_BAUD);
#endif

  pinMode(LEFT_IN1, OUTPUT);
  pinMode(LEFT_IN2, OUTPUT);
  pinMode(RIGHT_IN1, OUTPUT);
  pinMode(RIGHT_IN2, OUTPUT);
  initPwm(LEFT_EN, PWM_CHANNEL_L);
  initPwm(RIGHT_EN, PWM_CHANNEL_R);
  stopMotors();

  rxLine.reserve(MAX_LINE);
  lastCommandMs = millis();

  LINK.println("EVT:ESP32_READY");
}

void loop() {
  static bool overflow = false;
  // Read bytes from the Pi without blocking
  while (LINK.available() > 0) {
    char c = (char)LINK.read();
    if (c == '\n' || c == '\r') {
      if (overflow) {
        overflow = false;
        rxLine = "";
        continue;
      }
      if (rxLine.length() > 0) {
        String cmd = rxLine;
        cmd.trim();
        rxLine = "";
        processLine(cmd);
      }
    } else if (overflow) {
      continue;  // ignore the rest of an overlong line
    } else if (rxLine.length() < MAX_LINE) {
      rxLine += c;
    } else {
      rxLine = ""; // overflow: drop the malformed line, report once
      overflow = true;
      replyErr("LINE_TOO_LONG");
    }
  }

  // Safety watchdog: if the Pi stops talking, don't keep driving
  if ((leftSpeed != 0 || rightSpeed != 0) && (millis() - lastCommandMs > WATCHDOG_MS)) {
    stopMotors("WATCHDOG_STOP");
  }
}
