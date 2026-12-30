// NEXUS-4 motor firmware (ESP32-WROOM, Arduino-ESP32 core 3.x or newer)
// GPIO UART on RX=GPIO16, 115200 baud: send "left right\n", each -255..255.
// If commands stop arriving, the rover stops.

struct Side {
  int rpwm, lpwm, ren, len;
  float scale;          // sign = direction, size = trim (0.5 to 1.0)
  int target, output;
};

Side sides[] = {
  {18, 26, 27, 14, -1.0f},  // left: reversed after rewiring
  {32, 33, 12, 13, -1.0f},  // right: mirrored, so reversed
};

const unsigned long TIMEOUT_MS = 500;
const int RAMP_STEP = 8;  // per 10 ms: 0 to 255 in about 0.3 s, limits current spikes
unsigned long lastCmd = 0;

void update(Side &s, bool alive) {
  int goal = alive ? s.target : 0;  // watchdog covers every command, no bypass
  s.output += constrain(goal - s.output, -RAMP_STEP, RAMP_STEP);
  int duty = s.output * s.scale;
  ledcWrite(s.rpwm, max(duty, 0));   // BTS7960: one input per direction,
  ledcWrite(s.lpwm, max(-duty, 0));  // the other must be 0
}

void setup() {
  Serial2.begin(115200, SERIAL_8N1, 16, 17);  // RX=16, TX=17 (unused)
  for (Side &s : sides) {
    ledcAttach(s.rpwm, 20000, 8);  // 20 kHz is above hearing; starts at duty 0
    ledcAttach(s.lpwm, 20000, 8);
    pinMode(s.ren, OUTPUT);
    pinMode(s.len, OUTPUT);
    digitalWrite(s.ren, HIGH);     // enable only after both PWM pins are low
    digitalWrite(s.len, HIGH);
  }
}

void loop() {
  static char line[16];
  static size_t n = 0;
  static bool overflow = false;
  static unsigned long lastTick = 0;

  while (Serial2.available()) {  // never blocks, so the watchdog always runs
    char c = Serial2.read();
    if (c != '\n') {
      if (c == '\r') continue;
      if (overflow) continue;
      if (n < sizeof(line) - 1) line[n++] = c;
      else overflow = true;  // drop the whole overlong line
      continue;
    }
    if (overflow) {
      overflow = false;
      n = 0;
      continue;  // overlong line must not be parsed as a valid command
    }
    line[n] = '\0';
    n = 0;
    int l, r;
    char junk;  // a third field means a corrupted line
    if (sscanf(line, "%d %d %c", &l, &r, &junk) != 2) continue;
    sides[0].target = constrain(l, -255, 255);
    sides[1].target = constrain(r, -255, 255);
    lastCmd = millis();
  }

  if (millis() - lastTick < 10) return;
  lastTick = millis();
  bool alive = millis() - lastCmd < TIMEOUT_MS;
  for (Side &s : sides) update(s, alive);
}
