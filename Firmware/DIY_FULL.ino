#include <Wire.h>
#include "MAX30105.h"
#include "spo2.h"

static const uint32_t PRINT_INTERVAL_MS = 500;
static const int32_t FINGER_RED_THRESHOLD = 12000;

#define USE_OLED
#ifdef USE_OLED
#include <Adafruit_GFX.h>
#include <Adafruit_SSD1306.h>
#define SCREEN_WIDTH 128
#define SCREEN_HEIGHT 32
#define OLED_RESET -1
#define SCREEN_ADDRESS 0x3C
Adafruit_SSD1306 display(SCREEN_WIDTH, SCREEN_HEIGHT, &Wire, OLED_RESET);
#endif

MAX30105 sensor;
spo2_system spo2;
uint32_t lastPrint = 0;

static void oled_init() {
#ifdef USE_OLED
  if (!display.begin(SSD1306_SWITCHCAPVCC, SCREEN_ADDRESS)) return;
  display.clearDisplay();
  display.setTextColor(SSD1306_WHITE);
  display.display();
#endif
}

static void oled_update(uint8_t hr, uint8_t sp, bool fingerPresent) {
#ifdef USE_OLED
  if (!display.width()) return;

  display.invertDisplay(fingerPresent);
  display.clearDisplay();
  display.setTextSize(1);
  display.setTextColor(SSD1306_WHITE);

  display.setCursor(0, 0);
  display.print("HR: ");
  if (fingerPresent && hr > 10) display.print(hr);
  else display.print("---");

  display.setCursor(0, 10);
  display.print("IR: ");
  if (fingerPresent) {
    long irAbs = labs((long)spo2.average_ir);
    display.print(irAbs / 1000);
    display.print("k");
  } else {
    display.print("---");
  }

  display.setCursor(0, 20);
  display.print("SPO2: ");
  if (fingerPresent && sp > 0) display.print(sp);
  else display.print("--");

  display.display();
#endif
}

static void max3010x_init(MAX30105 *ps) {
  if (!ps->begin(Wire, I2C_SPEED_FAST)) {
    // No Serial needed for standalone operation:
#ifdef USE_OLED
    if (display.width()) {
      display.invertDisplay(false);
      display.clearDisplay();
      display.setTextSize(1);
      display.setCursor(0, 12);
      display.print("MAX3010x FAIL");
      display.display();
    }
#endif
    while (1) { delay(1000); }
  }

  byte ledBrightness = 0x1F;
  byte sampleAverage = 4;
  byte ledMode = 2;
  int sampleRate = 3200;
  int pulseWidth = 411;
  int adcRange = 2048;

  ps->setup(ledBrightness, sampleAverage, ledMode, sampleRate, pulseWidth, adcRange);
}

void setup() {
  Serial.begin(115200);
  unsigned long t0 = millis();
  while (!Serial && (millis() - t0 < 1500)) { delay(10); } // <-- FIX: don't hang on chargers

  Wire.begin();
  oled_init();

  max3010x_init(&sensor);
  spo2_init(&spo2);

  // Optional: quick “boot ok” flash on OLED
#ifdef USE_OLED
  if (display.width()) {
    display.invertDisplay(false);
    display.clearDisplay();
    display.setTextSize(1);
    display.setCursor(0, 12);
    display.print("READY");
    display.display();
    delay(300);
  }
#endif
}

void loop() {
  spo2_new_measurement(&sensor, &spo2);
  spo2_update_all(&spo2);

  bool fingerPresent = (abs(spo2.average_red) > FINGER_RED_THRESHOLD);
  oled_update(spo2.current_hr, spo2.current_spo2, fingerPresent);

  uint32_t now = millis();
  if (now - lastPrint >= PRINT_INTERVAL_MS) {
    lastPrint = now;
    if (Serial) {
      Serial.print(now); Serial.print(", ");
      Serial.print(spo2.current_hr); Serial.print(", ");
      Serial.print(spo2.current_spo2); Serial.print(", ");
      Serial.print(spo2.average_ir); Serial.print(", ");
      Serial.println(fingerPresent ? 1 : 0);
    }
  }
}