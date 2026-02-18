#include <Arduino.h>
#include <Wire.h>
#include <LiquidCrystal_I2C.h>
#include <Adafruit_NeoPixel.h>
#include <NewPing.h>

/* =========================
   LCD (16x2)
   ========================= */
LiquidCrystal_I2C lcd(0x27, 16, 2);

/* =========================
   NeoPixel
   ========================= */
#define NEOPIXEL_PIN        D4
#define NEOPIXEL_COUNT      14
Adafruit_NeoPixel strip(NEOPIXEL_COUNT, NEOPIXEL_PIN, NEO_GRB + NEO_KHZ800);

// Deep purple
static const uint8_t PURPLE_R = 80;
static const uint8_t PURPLE_G = 0;
static const uint8_t PURPLE_B = 120;

/* =========================
   Ultrasonic (NewPing)
   ========================= */
#define TRIGGER_PIN         D6
#define ECHO_PIN            D7
#define MAX_DISTANCE_CM     200
NewPing sonar(TRIGGER_PIN, ECHO_PIN, MAX_DISTANCE_CM);

#define TRIGGER_DISTANCE_CM 30
#define PING_INTERVAL_MS    80UL

/* =========================
   Manual Servo PWM (no Servo library)
   ========================= */
#define SERVO_PIN           D5
#define SERVO_ACTIVE_HIGH   1

#define SERVO_FRAME_US      20000UL
#define SERVO_MIN_PULSE_US  500UL
#define SERVO_MAX_PULSE_US  2500UL

#define ANGLE_CLOSED_DEG    90
#define ANGLE_OPEN_DEG      15

#define STEP_DEG            5
#define STEP_HOLD_MS        60UL

#define PREOPEN_MS          3000UL    // 3 seconds safety countdown
#define HOLD_OPEN_MS        104000UL   // 15 seconds open hold
#define HOLD_CLOSED_MS      300UL

/* =========================
   State machine
   ========================= */
enum State : uint8_t {
  ST_READY = 0,
  ST_PRE_OPEN,      // 3-second safety countdown (LOCKED)
  ST_OPENING,
  ST_HOLD_OPEN,
  ST_CLOSING,
  ST_DONE
};

static State st = ST_READY;
static bool armed = true;

/* =========================
   LCD centered helpers (16x2)
   ========================= */
static char last0[17] = {0};
static char last1[17] = {0};

static void centerText16(const char* src, char out16[17]) {
  char tmp[33];
  size_t n = strlen(src);
  if (n > 32) n = 32;
  memcpy(tmp, src, n);
  tmp[n] = '\0';

  char* s = tmp;
  while (*s == ' ') s++;

  size_t len = strlen(s);
  while (len > 0 && s[len - 1] == ' ') {
    s[len - 1] = '\0';
    len--;
  }

  if (len > 16) {
    len = 16;
    s[16] = '\0';
  }

  for (int i = 0; i < 16; i++) out16[i] = ' ';
  out16[16] = '\0';

  int leftPad = (16 - (int)len) / 2;
  for (int i = 0; i < (int)len; i++) out16[leftPad + i] = s[i];
}

static void lcdWriteCentered(uint8_t row, const char* text) {
  char buf[17];
  centerText16(text, buf);

  if (row == 0) {
    if (strncmp(last0, buf, 16) == 0) return;
    strncpy(last0, buf, 16);
  } else {
    if (strncmp(last1, buf, 16) == 0) return;
    strncpy(last1, buf, 16);
  }

  lcd.setCursor(0, row);
  lcd.print(buf);
}

static void uiCenter(const char* l0, const char* l1) {
  lcdWriteCentered(0, l0);
  lcdWriteCentered(1, l1);
}

/* =========================
   Human-friendly UI (English only)
   ========================= */
static void uiBoot() {
  uiCenter("Starting...", "Please wait");
}

static void uiReady() {
  uiCenter("Ready", "Place hand near");
}

static void uiSafetyCountdown(uint32_t startMs) {
  uint32_t now = millis();
  uint32_t elapsed = now - startMs;
  uint32_t remain = (elapsed >= PREOPEN_MS) ? 0 : (PREOPEN_MS - elapsed);
  uint32_t sec = (remain + 999) / 1000; // 3..2..1..0

  char line2[17];
  snprintf(line2, sizeof(line2), "Opening in %lu", (unsigned long)sec);
  uiCenter("Move hand away", line2);
}

static void uiOpening() {
  uiCenter("Opening", "Please wait");
}

static void uiHoldingCountdown(uint32_t startMs) {
  uint32_t now = millis();
  uint32_t elapsed = now - startMs;
  uint32_t remain = (elapsed >= HOLD_OPEN_MS) ? 0 : (HOLD_OPEN_MS - elapsed);
  uint32_t sec = (remain + 999) / 1000;

  char line2[17];
  snprintf(line2, sizeof(line2), "%lu sec left", (unsigned long)sec);
  uiCenter("In Progress", line2);
}

static void uiClosing() {
  uiCenter("Closing", "Thank you");
}

static void uiDone() {
  uiCenter("Completed", "Thank you");
}

/* =========================
   NeoPixel helpers
   ========================= */
static void neoBeginOnce() {
  static bool inited = false;
  if (!inited) {
    strip.begin();
    strip.setBrightness(80);
    strip.clear();
    strip.show();
    inited = true;
    yield();
  }
}

static void neoOff() {
  neoBeginOnce();
  strip.clear();
  strip.show();
  yield();
}

static void neoOnPurple() {
  neoBeginOnce();
  uint32_t c = strip.Color(PURPLE_R, PURPLE_G, PURPLE_B);
  for (uint16_t i = 0; i < NEOPIXEL_COUNT; i++) strip.setPixelColor(i, c);
  strip.show();
  yield();
}

/* =========================
   Servo helpers
   ========================= */
static int clampInt(int v, int lo, int hi) {
  if (v < lo) return lo;
  if (v > hi) return hi;
  return v;
}

static uint32_t angleToPulseUs(int angleDeg) {
  angleDeg = clampInt(angleDeg, 0, 180);
  const uint32_t range = (SERVO_MAX_PULSE_US - SERVO_MIN_PULSE_US);
  return SERVO_MIN_PULSE_US + ((uint32_t)angleDeg * range) / 180UL;
}

static void servoWriteBlocking(int angleDeg) {
  uint32_t pulseUs = angleToPulseUs(angleDeg);

  digitalWrite(SERVO_PIN, SERVO_ACTIVE_HIGH ? HIGH : LOW);
  delayMicroseconds((uint16_t)pulseUs);

  digitalWrite(SERVO_PIN, SERVO_ACTIVE_HIGH ? LOW : HIGH);

  uint32_t restUs = SERVO_FRAME_US - pulseUs;
  while (restUs > 0) {
    uint16_t chunk = (restUs > 16000UL) ? 16000U : (uint16_t)restUs;
    delayMicroseconds(chunk);
    restUs -= chunk;
  }
  yield();
}

static void servoHoldMs(int angleDeg, uint32_t holdMs) {
  uint32_t frames = (holdMs + 19UL) / 20UL;
  for (uint32_t i = 0; i < frames; i++) {
    servoWriteBlocking(angleDeg);
  }
}

static void servoMoveSmoothBlocking(int fromDeg, int toDeg) {
  if (fromDeg < toDeg) {
    for (int a = fromDeg; a <= toDeg; a += STEP_DEG) servoHoldMs(a, STEP_HOLD_MS);
  } else if (fromDeg > toDeg) {
    for (int a = fromDeg; a >= toDeg; a -= STEP_DEG) servoHoldMs(a, STEP_HOLD_MS);
  } else {
    servoHoldMs(fromDeg, STEP_HOLD_MS);
  }
}

/* =========================
   Distance read (rate-limited)
   ========================= */
static uint32_t lastPingMs = 0;
static int lastDistanceCm = 9999;

static int readDistanceCmRateLimited() {
  uint32_t now = millis();
  if (now - lastPingMs < PING_INTERVAL_MS) return lastDistanceCm;

  lastPingMs = now;
  unsigned int cm = sonar.ping_cm();
  lastDistanceCm = (cm == 0) ? 9999 : (int)cm;
  return lastDistanceCm;
}

/* =========================
   State timing
   ========================= */
static int servoAngle = ANGLE_CLOSED_DEG;
static uint32_t stateStartMs = 0;
static uint32_t lastUiTickMs = 0;

static void setState(State ns) {
  st = ns;
  stateStartMs = millis();
  lastUiTickMs = 0;
}

/* =========================
   Actions
   ========================= */
static void doOpenTo15() {
  neoOff();          // OFF during movement
  uiOpening();
  servoMoveSmoothBlocking(servoAngle, ANGLE_OPEN_DEG);
  servoAngle = ANGLE_OPEN_DEG;
}

static void doCloseTo90() {
  neoOff();          // OFF during movement
  uiClosing();
  servoMoveSmoothBlocking(servoAngle, ANGLE_CLOSED_DEG);
  servoAngle = ANGLE_CLOSED_DEG;

  neoOnPurple();     // ON only at 90
  servoHoldMs(ANGLE_CLOSED_DEG, HOLD_CLOSED_MS);
}

void setup() {
  Serial.begin(115200);
  delay(50);

  lcd.begin();
  lcd.backlight();

  pinMode(SERVO_PIN, OUTPUT);
  digitalWrite(SERVO_PIN, SERVO_ACTIVE_HIGH ? LOW : HIGH);

  // Start closed at 90deg (LED ON)
  neoOnPurple();
  servoHoldMs(ANGLE_CLOSED_DEG, 300);
  servoAngle = ANGLE_CLOSED_DEG;

  uiBoot();
  delay(700);

  setState(ST_READY);
  uiReady();

  Serial.println("[DEV] Boot OK");
}

void loop() {
  readDistanceCmRateLimited();

  if (st == ST_READY) {
    uiReady();

    if (lastDistanceCm <= TRIGGER_DISTANCE_CM) {
      if (armed) {
        armed = false;          // trigger once
        neoOff();               // OFF during countdown/move/hold open
        setState(ST_PRE_OPEN);  // LOCKED countdown (will NOT cancel)
        uiSafetyCountdown(stateStartMs);
      }
    } else {
      armed = true;             // re-arm only when no trigger
    }
  }
  else if (st == ST_PRE_OPEN) {
    // Keep servo closed during countdown
    servoWriteBlocking(ANGLE_CLOSED_DEG);

    uint32_t now = millis();
    if (now - lastUiTickMs >= 150UL) {
      lastUiTickMs = now;
      uiSafetyCountdown(stateStartMs);
    }

    // IMPORTANT: NO CANCEL HERE (locked sequence)
    if (now - stateStartMs >= PREOPEN_MS) {
      setState(ST_OPENING);
    }
  }
  else if (st == ST_OPENING) {
    doOpenTo15();
    setState(ST_HOLD_OPEN);
    uiHoldingCountdown(stateStartMs);
  }
  else if (st == ST_HOLD_OPEN) {
    // Keep servo signal alive while holding open
    servoWriteBlocking(ANGLE_OPEN_DEG);

    uint32_t now = millis();
    if (now - lastUiTickMs >= 250UL) {
      lastUiTickMs = now;
      uiHoldingCountdown(stateStartMs);
    }

    if (now - stateStartMs >= HOLD_OPEN_MS) {
      setState(ST_CLOSING);
    }
  }
  else if (st == ST_CLOSING) {
    doCloseTo90();
    setState(ST_DONE);
    uiDone();
  }
  else if (st == ST_DONE) {
    if (millis() - stateStartMs >= 800UL) {
      setState(ST_READY);
      uiReady();
    }
  }

  yield();
}
