/*
 * ╔══════════════════════════════════════════════════════════╗
 * ║            ROADSIDE SPEED TRAP  v1.0                    ║
 * ║  ESP32 + dual IR break-beam sensors + SSD1306 OLED      ║
 * ╚══════════════════════════════════════════════════════════╝
 *
 * How it works:
 *   Vehicle breaks Beam 1 → timestamp recorded (t1)
 *   Vehicle breaks Beam 2 → timestamp recorded (t2)
 *   speed = (1 m / (t2 - t1) µs) × 1,000,000 × 2.23694  → MPH
 *
 * Required libraries (Arduino Library Manager):
 *   • Adafruit SSD1306
 *   • Adafruit GFX Library
 *
 * Sensor logic: beam INTACT = HIGH, beam BROKEN = LOW
 *   If your module is inverted (broken = HIGH), change FALLING → RISING
 *   in attachInterrupt() calls and swap HIGH/LOW in setup beam-check.
 */

#include <Wire.h>
#include <Adafruit_GFX.h>
#include <Adafruit_SSD1306.h>

// ─── Pin Definitions ──────────────────────────────────────────────────────────
#define SENSOR1_PIN   4    // IR receiver 1  (first beam vehicle hits)
#define SENSOR2_PIN   5    // IR receiver 2  (second beam, 1 m downstream)
#define I2C_SDA       21   // OLED SDA — ESP32 default
#define I2C_SCL       22   // OLED SCL — ESP32 default

// ─── OLED ─────────────────────────────────────────────────────────────────────
#define SCREEN_W    128
#define SCREEN_H    64
#define OLED_ADDR   0x3C   // try 0x3D if display blank

Adafruit_SSD1306 oled(SCREEN_W, SCREEN_H, &Wire, -1 /*no reset pin*/);

// ─── Tuning Constants ─────────────────────────────────────────────────────────
static const float    DISTANCE_M       = 1.0f;        // meters between beams
static const float    MPS_TO_MPH       = 2.23694f;    // m/s → mph conversion
static const uint64_t DEBOUNCE_US      = 100000ULL;   // 100 ms debounce window
static const uint64_t BEAM_TIMEOUT_US  = 10000000ULL; // reset if beam 2 never fires (10 s)
static const uint32_t DISPLAY_HOLD_MS  = 3000;        // hold speed on screen (ms)
static const float    MIN_SPEED_MPH    = 1.0f;        // reject slower (likely noise)
static const float    MAX_SPEED_MPH    = 200.0f;      // reject faster (false trigger)

// ─── State Machine ────────────────────────────────────────────────────────────
enum class State : uint8_t { WAITING, TIMING, DISPLAYING };
volatile State gState = State::WAITING;

// ─── ISR ↔ Loop Shared Variables (volatile) ───────────────────────────────────
volatile uint64_t gT1 = 0, gT2 = 0;
volatile bool     gGot1 = false, gGot2 = false;

// Debounce timestamps — written only inside their respective ISRs
static uint64_t gLast1 = 0;
static uint64_t gLast2 = 0;

// ─── ISR: Beam 1 ──────────────────────────────────────────────────────────────
void IRAM_ATTR isrBeam1() {
  uint64_t now = esp_timer_get_time();           // µs since boot, safe in ISR
  if ((now - gLast1) < DEBOUNCE_US) return;     // ignore bounce
  gLast1 = now;

  if (gState == State::WAITING) {
    gT1    = now;
    gGot1  = true;
    gGot2  = false;                              // clear stale second-beam flag
    gState = State::TIMING;
  }
}

// ─── ISR: Beam 2 ──────────────────────────────────────────────────────────────
void IRAM_ATTR isrBeam2() {
  uint64_t now = esp_timer_get_time();
  if ((now - gLast2) < DEBOUNCE_US) return;
  gLast2 = now;

  if (gState == State::TIMING && gGot1) {
    gT2    = now;
    gGot2  = true;
    gState = State::DISPLAYING;
  }
}

// ─── Display: Idle Screen ─────────────────────────────────────────────────────
void drawWaiting() {
  oled.clearDisplay();

  // "-- MPH" centered
  oled.setTextSize(3);
  oled.setCursor(20, 8);
  oled.print("-- ");

  oled.setTextSize(2);
  oled.setCursor(34, 46);
  oled.print("MPH");

  // Thin separator line
  oled.drawFastHLine(0, 40, SCREEN_W, SSD1306_WHITE);

  oled.display();
}

// ─── Display: Speed Result ────────────────────────────────────────────────────
void drawSpeed(float mph) {
  oled.clearDisplay();

  char    buf[10];
  uint8_t textSize, x;

  // Pick font size and format based on magnitude
  if (mph < 10.0f) {
    snprintf(buf, sizeof(buf), "%.1f", mph);  // "9.7"
    textSize = 4;                              // 24 px/char
    x = (SCREEN_W - (uint8_t)strlen(buf) * 24) / 2;
  } else if (mph < 100.0f) {
    snprintf(buf, sizeof(buf), "%.1f", mph);  // "42.3"
    textSize = 3;                              // 18 px/char
    x = (SCREEN_W - (uint8_t)strlen(buf) * 18) / 2;
  } else {
    snprintf(buf, sizeof(buf), "%.0f", mph);  // "115"
    textSize = 4;
    x = (SCREEN_W - (uint8_t)strlen(buf) * 24) / 2;
  }

  oled.setTextSize(textSize);
  oled.setCursor(x, 4);
  oled.print(buf);

  oled.drawFastHLine(0, 40, SCREEN_W, SSD1306_WHITE);

  oled.setTextSize(2);
  oled.setCursor(34, 46);
  oled.print("MPH");

  oled.display();
}

// ─── Display: Error / Status ──────────────────────────────────────────────────
void drawMessage(const char* l1, const char* l2 = nullptr) {
  oled.clearDisplay();
  oled.setTextSize(1);
  oled.setCursor(0, l2 ? 18 : 26);
  oled.print(l1);
  if (l2) {
    oled.setCursor(0, 34);
    oled.print(l2);
  }
  oled.display();
}

// ─── Reset to WAITING ─────────────────────────────────────────────────────────
void resetToWaiting() {
  noInterrupts();
  gGot1 = gGot2 = false;
  gT1   = gT2   = 0;
  gState = State::WAITING;
  interrupts();

  drawWaiting();
  Serial.println("[READY] Waiting for vehicle...");
}

// ─── Setup ────────────────────────────────────────────────────────────────────
void setup() {
  Serial.begin(115200);
  Serial.println("\n=== Speed Trap v1.0 ===");

  // IR sensors — active LOW (beam broken pulls line LOW)
  pinMode(SENSOR1_PIN, INPUT_PULLUP);
  pinMode(SENSOR2_PIN, INPUT_PULLUP);
  attachInterrupt(digitalPinToInterrupt(SENSOR1_PIN), isrBeam1, FALLING);
  attachInterrupt(digitalPinToInterrupt(SENSOR2_PIN), isrBeam2, FALLING);

  // OLED
  Wire.begin(I2C_SDA, I2C_SCL);
  if (!oled.begin(SSD1306_SWITCHCAPVCC, OLED_ADDR)) {
    Serial.println("ERROR: OLED not found. Check wiring + I2C address.");
    while (true) delay(1000);
  }
  oled.setTextColor(SSD1306_WHITE);

  // Startup splash
  drawMessage("Speed Trap v1.0", "Initializing...");
  delay(1200);

  // Quick beam-check: warn if either beam is already broken at startup
  bool b1ok = digitalRead(SENSOR1_PIN) == HIGH;
  bool b2ok = digitalRead(SENSOR2_PIN) == HIGH;
  if (!b1ok || !b2ok) {
    Serial.printf("WARNING: Beam %s%s appears broken at startup!\n",
                  b1ok ? "" : "1 ", b2ok ? "" : "2");
    drawMessage(!b1ok ? "!BEAM 1 BLOCKED" : "!BEAM 2 BLOCKED",
                "Check alignment");
    delay(2000);
  }

  resetToWaiting();
}

// ─── Main Loop ────────────────────────────────────────────────────────────────
static uint32_t sDisplayStart = 0;
static bool     sFirstDisplay  = true;  // flag: have we computed for this reading?

void loop() {
  switch (gState) {

    // ── WAITING ──────────────────────────────────────────────────────────────
    case State::WAITING:
      sFirstDisplay = true;   // arm calculation flag for next vehicle
      break;

    // ── TIMING ───────────────────────────────────────────────────────────────
    case State::TIMING: {
      uint64_t elapsed = esp_timer_get_time() - gT1;
      if (elapsed > BEAM_TIMEOUT_US) {
        Serial.println("[TIMEOUT] Beam 2 never triggered — resetting.");
        resetToWaiting();
      }
      break;
    }

    // ── DISPLAYING ───────────────────────────────────────────────────────────
    case State::DISPLAYING: {
      // Compute speed on first entry only
      if (sFirstDisplay) {
        sFirstDisplay = false;

        uint64_t dt  = gT2 - gT1;                            // µs
        float    mph = (DISTANCE_M / (float)dt) * 1e6f * MPS_TO_MPH;

        Serial.printf("[SPEED] dt=%llu µs  →  %.1f MPH\n", dt, mph);

        // Sanity check
        if (mph < MIN_SPEED_MPH || mph > MAX_SPEED_MPH) {
          Serial.printf("[REJECT] %.1f MPH out of [%.0f, %.0f] range\n",
                        mph, MIN_SPEED_MPH, MAX_SPEED_MPH);
          resetToWaiting();
          break;
        }

        drawSpeed(mph);
        sDisplayStart = millis();
      }

      // Hold display, then reset
      if ((millis() - sDisplayStart) >= DISPLAY_HOLD_MS) {
        resetToWaiting();
      }
      break;
    }
  }
}
