#include <Arduino.h>
#include <math.h>
#include <Arduino_GFX_Library.h>
#include <Wire.h>
#include <Adafruit_VCNL4040.h>
#include <Adafruit_INA3221.h>
#include "driver/mcpwm.h"

Adafruit_INA3221 ina3221;

// ---------------- Fan / pump pins ----------------
const int FAN1_PIN = 42;
const int FAN2_PIN = 37;
const int PUMP_PIN = 41;

// ---------------- Thermistor pins ----------------
const int TH1_PIN = 1;
const int TH2_PIN = 2;
const int TH3_PIN = 3;

// ---------------- Water sensor pin ----------------
const int WATER_PIN = 21;

// ---------------- VCNL4040 ----------------
const int VCNL_SDA_PIN = 8;
const int VCNL_SCL_PIN = 9;
const int VCNL_INT_PIN = 6;
const uint8_t VCNL_ADDR = 0x60;

Adafruit_VCNL4040 vcnl4040;

// ---------------- RS485 ----------------
const int RS485_DE_PIN = 16;
const int RS485_TX_PIN = 17;
const int RS485_RX_PIN = 18;

// ---------------- TFT backlight ----------------
const int TFT_BL_FREQ       = 5000;
const int TFT_BL_RESOLUTION = 8;
const uint8_t TFT_BL_BRIGHT = 255;
const uint8_t TFT_BL_DIM    = 0;

const uint16_t PROX_WAKE_THRESHOLD      = 3;
const unsigned long SCREEN_DIM_DELAY_MS = 5000;

uint8_t currentBacklight        = TFT_BL_BRIGHT;
unsigned long lastBrightEventMs = 0;
bool screenDimmed               = false;
uint16_t lastProx               = 0;
bool lastProxValid              = false;

// ---------------- TFT pins ----------------
#define TFT_CS   38
#define TFT_DC   47
#define TFT_RST  48
#define TFT_MOSI 19
#define TFT_SCLK 20
#define TFT_BL   39

// ---------------- H-Bridge pins ----------------
//
// TEC Bank 1 (J2 / J4):
//   U1 (G1) drives Q1 (high side) + Q3 (low side) — left leg
//   U3 (G2) drives Q5 (high side) + Q7 (low side) — right leg
//   HEAT: G1_IN_HI = PWM,  G2_IN_LO = HIGH
//   COOL: G2_IN_HI = PWM,  G1_IN_LO = HIGH
//
// TEC Bank 2 (J1 / J3):
//   U2 (G3) drives Q2 (high side) + Q4 (low side) — left leg
//   U4 (G4) drives Q6 (high side) + Q8 (low side) — right leg
//   HEAT: G3_IN_HI = PWM,  G4_IN_LO = HIGH
//   COOL: G4_IN_HI = PWM,  G3_IN_LO = HIGH

#define G1_IN_HI 10
#define G1_IN_LO 15
#define G2_IN_HI  5
#define G2_IN_LO  4
#define G3_IN_HI 14
#define G3_IN_LO 13
#define G4_IN_HI 11
#define G4_IN_LO 12

// ---------------- TEC mode ----------------
typedef enum {
  TEC_NEUTRAL,
  TEC_HEAT,
  TEC_COOL
} TecMode;

volatile TecMode currentTecMode = TEC_NEUTRAL;

// ---------------- PWM settings ----------------
const int PWM_FREQ               = 20000;
const int PWM_RESOLUTION         = 8;
const uint8_t TEC_HIGH_SIDE_DUTY = 240; // 94% — 6% off-time aids bootstrap
const float TEC_DUTY_PERCENT     = (TEC_HIGH_SIDE_DUTY * 100.0f) / 255.0f;
const uint32_t TEC_DEADTIME_100NS = 5; // 500 ns; verify on scope before load

struct TecHalfBridge {
  const char *name;
  mcpwm_unit_t unit;
  mcpwm_timer_t timer;
  mcpwm_io_signals_t hiSignal;
  mcpwm_io_signals_t loSignal;
  int hiPin;
  int loPin;
};

TecHalfBridge tecG1 = {"G1", MCPWM_UNIT_0, MCPWM_TIMER_0, MCPWM0A, MCPWM0B, G1_IN_HI, G1_IN_LO};
TecHalfBridge tecG2 = {"G2", MCPWM_UNIT_0, MCPWM_TIMER_1, MCPWM1A, MCPWM1B, G2_IN_HI, G2_IN_LO};
TecHalfBridge tecG3 = {"G3", MCPWM_UNIT_0, MCPWM_TIMER_2, MCPWM2A, MCPWM2B, G3_IN_HI, G3_IN_LO};
TecHalfBridge tecG4 = {"G4", MCPWM_UNIT_1, MCPWM_TIMER_0, MCPWM0A, MCPWM0B, G4_IN_HI, G4_IN_LO};

// ---------------- Thermistor settings ----------------
const float SERIES_RESISTOR = 12100.0f;
const float THERM_NOMINAL   = 10000.0f;
const float TEMP_NOMINAL_C  = 20.0f;
const float BETA            = 3435.0f;

// ---------------- Fan / pump duty ----------------
uint8_t fan1Duty        = 255;
uint8_t fan2Duty        = 255;
const uint8_t PUMP_DUTY = 220;

// ---------------- TFT ----------------
Arduino_DataBus *bus = new Arduino_HWSPI(TFT_DC, TFT_CS, TFT_SCLK, TFT_MOSI, -1);
Arduino_GFX *gfx     = new Arduino_ST7789(bus, TFT_RST, 0, true, 170, 320, 35, 0, 35, 0);

// ---------------- Colors ----------------
#define COLOR_BG       0x0000
#define COLOR_ACCENT   0x07FF
#define COLOR_WHITE    0xFFFF
#define COLOR_GREY     0x8410
#define COLOR_DARKGREY 0x4208
#define COLOR_GREEN    0x07E0
#define COLOR_RED      0xF800
#define COLOR_YELLOW   0xFFE0
#define COLOR_BLUE     0x001F

// ---------------- Function prototypes ----------------
float readThermistorC(int pin);
void setFanDutyInverted(int pin, uint8_t duty);
void showBootScreen();
void drawStaticNoise();
void drawDashboard(float t1, float t2, float t3, bool waterPresent);
void drawLabelValue(int x, int y, const char* label, float value, const char* unit, uint16_t valueColor);
void drawStatusBar(bool waterPresent);
void initTecPwmHardware();
void initTecHalfBridge(TecHalfBridge &hb);
void tecHalfBridgePwm(TecHalfBridge &hb);
void tecHalfBridgeLowSideOn(TecHalfBridge &hb);
void tecHalfBridgeOff(TecHalfBridge &hb);
void tecAllHalfBridgesOff();
void tecNeutral();
void forceTecMode(TecMode newMode);
void setTecMode(TecMode newMode);
void setBacklight(uint8_t duty);
void fadeBacklightTo(uint8_t target, uint8_t stepDelayMs = 6);
void updateScreenDimming(uint16_t prox);
void setupRS485();
void handleRS485Receive();

// -------------------------------------------------------
//  Setup
// -------------------------------------------------------
void setup() {
  // H-Bridge: all pins low before anything else
  pinMode(G1_IN_HI, OUTPUT); digitalWrite(G1_IN_HI, LOW);
  pinMode(G1_IN_LO, OUTPUT); digitalWrite(G1_IN_LO, LOW);
  pinMode(G2_IN_HI, OUTPUT); digitalWrite(G2_IN_HI, LOW);
  pinMode(G2_IN_LO, OUTPUT); digitalWrite(G2_IN_LO, LOW);
  pinMode(G3_IN_HI, OUTPUT); digitalWrite(G3_IN_HI, LOW);
  pinMode(G3_IN_LO, OUTPUT); digitalWrite(G3_IN_LO, LOW);
  pinMode(G4_IN_HI, OUTPUT); digitalWrite(G4_IN_HI, LOW);
  pinMode(G4_IN_LO, OUTPUT); digitalWrite(G4_IN_LO, LOW);

  Serial.begin(115200);
  delay(1000);

  setupRS485();
  initTecPwmHardware();

  // VCNL4040
  pinMode(VCNL_INT_PIN, INPUT_PULLUP);
  Wire.begin(VCNL_SDA_PIN, VCNL_SCL_PIN);

  if (!vcnl4040.begin(VCNL_ADDR, &Wire)) {
    Serial.println("ERROR: VCNL4040 not found on I2C 0x60");
  } else {
    Serial.println("VCNL4040 online");
  }

  analogReadResolution(12);
  pinMode(WATER_PIN, INPUT_PULLUP);

  // Backlight PWM
  ledcAttach(TFT_BL, TFT_BL_FREQ, TFT_BL_RESOLUTION);
  setBacklight(TFT_BL_BRIGHT);
  lastBrightEventMs = millis();
  screenDimmed = false;

  // TFT init
  gfx->begin();
  gfx->setRotation(1);
  gfx->fillScreen(COLOR_BG);

  showBootScreen();
  delay(2500);

  unsigned long start = millis();
  while (millis() - start < 2500) {
    drawStaticNoise();
  }

  gfx->fillScreen(COLOR_BG);
  drawDashboard(0, 0, 0, false);

  // Fan and pump PWM
  ledcAttach(FAN1_PIN, PWM_FREQ, PWM_RESOLUTION);
  ledcAttach(FAN2_PIN, PWM_FREQ, PWM_RESOLUTION);
  ledcAttach(PUMP_PIN, PWM_FREQ, PWM_RESOLUTION);

  setFanDutyInverted(FAN1_PIN, fan1Duty);
  setFanDutyInverted(FAN2_PIN, fan2Duty);
  setFanDutyInverted(PUMP_PIN, 0);

  // INA3221
  if (!ina3221.begin(0x40, &Wire)) {
    Serial.println("ERROR: INA3221 not found at 0x40");
  } else {
    ina3221.setShuntResistance(0, 0.001);
    ina3221.setShuntResistance(1, 0.002);
    ina3221.setShuntResistance(2, 0.002);
    Serial.println("INA3221 online");
  }

  // TEC startup
  setTecMode(TEC_HEAT);

  Serial.println("FUTUREBLUEBASE starting...");
}

// -------------------------------------------------------
//  Loop
// -------------------------------------------------------
void loop() {
  handleRS485Receive();

  bool waterPresent = true; // digitalRead(WATER_PIN) == LOW;

  if (waterPresent) {
    setFanDutyInverted(PUMP_PIN, PUMP_DUTY);
  } else {
    setFanDutyInverted(PUMP_PIN, 0);
  }

  float t1 = readThermistorC(TH1_PIN);
  float t2 = readThermistorC(TH2_PIN);
  float t3 = readThermistorC(TH3_PIN);

  uint16_t prox  = vcnl4040.getProximity();
  uint16_t als   = vcnl4040.getAmbientLight();
  uint16_t white = vcnl4040.getWhiteLight();
  uint16_t lux   = vcnl4040.getLux();

  updateScreenDimming(prox);

  static unsigned long lastINA = 0;
  if (millis() - lastINA >= 500) {
    lastINA = millis();
    for (int ch = 0; ch < 3; ch++) {
      float busV    = ina3221.getBusVoltage(ch);
      float shuntV  = ina3221.getShuntVoltage(ch);
      float current = ina3221.getCurrentAmps(ch);
      Serial.printf("CH%d: Bus=%.3fV  Shunt=%.4fV  Current=%.4fA  (%.2fmA)\n",
                    ch + 1, busV, shuntV, current, current * 1000.0f);
    }
    Serial.println("---");
  }

  drawDashboard(t1, t2, t3, waterPresent);

  delay(10);
}

// -------------------------------------------------------
//  TEC MCPWM helpers
// -------------------------------------------------------
void initTecPwmHardware() {
  initTecHalfBridge(tecG1);
  initTecHalfBridge(tecG2);
  initTecHalfBridge(tecG3);
  initTecHalfBridge(tecG4);
  tecAllHalfBridgesOff();
}

void initTecHalfBridge(TecHalfBridge &hb) {
  mcpwm_gpio_init(hb.unit, hb.hiSignal, hb.hiPin);
  mcpwm_gpio_init(hb.unit, hb.loSignal, hb.loPin);

  mcpwm_config_t pwmConfig;
  pwmConfig.frequency = PWM_FREQ;
  pwmConfig.cmpr_a = TEC_DUTY_PERCENT;
  pwmConfig.cmpr_b = TEC_DUTY_PERCENT;
  pwmConfig.counter_mode = MCPWM_UP_COUNTER;
  pwmConfig.duty_mode = MCPWM_DUTY_MODE_0;

  mcpwm_init(hb.unit, hb.timer, &pwmConfig);
  mcpwm_deadtime_enable(hb.unit, hb.timer, MCPWM_ACTIVE_HIGH_COMPLIMENT_MODE,
                        TEC_DEADTIME_100NS, TEC_DEADTIME_100NS);
  mcpwm_stop(hb.unit, hb.timer);
  tecHalfBridgeOff(hb);
}

void tecHalfBridgePwm(TecHalfBridge &hb) {
  mcpwm_set_duty(hb.unit, hb.timer, MCPWM_OPR_A, TEC_DUTY_PERCENT);
  mcpwm_set_duty(hb.unit, hb.timer, MCPWM_OPR_B, TEC_DUTY_PERCENT);
  mcpwm_set_duty_type(hb.unit, hb.timer, MCPWM_OPR_A, MCPWM_DUTY_MODE_0);
  mcpwm_set_duty_type(hb.unit, hb.timer, MCPWM_OPR_B, MCPWM_DUTY_MODE_0);
  mcpwm_start(hb.unit, hb.timer);
}

void tecHalfBridgeLowSideOn(TecHalfBridge &hb) {
  mcpwm_stop(hb.unit, hb.timer);
  mcpwm_set_signal_low(hb.unit, hb.timer, MCPWM_OPR_A);
  mcpwm_set_signal_high(hb.unit, hb.timer, MCPWM_OPR_B);
}

void tecHalfBridgeOff(TecHalfBridge &hb) {
  mcpwm_stop(hb.unit, hb.timer);
  mcpwm_set_signal_low(hb.unit, hb.timer, MCPWM_OPR_A);
  mcpwm_set_signal_low(hb.unit, hb.timer, MCPWM_OPR_B);
}

void tecAllHalfBridgesOff() {
  tecHalfBridgeOff(tecG1);
  tecHalfBridgeOff(tecG2);
  tecHalfBridgeOff(tecG3);
  tecHalfBridgeOff(tecG4);
}

// -------------------------------------------------------
//  TEC neutral
// -------------------------------------------------------
void tecNeutral() {
  tecAllHalfBridgesOff();
  delayMicroseconds(50);
  currentTecMode = TEC_NEUTRAL;
}

// -------------------------------------------------------
//  Force TEC mode — always goes through neutral, no early return
// -------------------------------------------------------
void forceTecMode(TecMode newMode) {
  tecNeutral();

  if (newMode == TEC_NEUTRAL) return;

  delayMicroseconds(50);

  if (newMode == TEC_HEAT) {
    // Bank 1: G1 PWM high/low complementary, G2 low side static
    tecHalfBridgeLowSideOn(tecG2);
    delayMicroseconds(10);
    tecHalfBridgePwm(tecG1);

    // Bank 2: G3 PWM high/low complementary, G4 low side static
    tecHalfBridgeLowSideOn(tecG4);
    delayMicroseconds(10);
    tecHalfBridgePwm(tecG3);

    currentTecMode = TEC_HEAT;

  } else if (newMode == TEC_COOL) {
    // Bank 1: G2 PWM high/low complementary, G1 low side static
    tecHalfBridgeLowSideOn(tecG1);
    delayMicroseconds(10);
    tecHalfBridgePwm(tecG2);

    // Bank 2: G4 PWM high/low complementary, G3 low side static
    tecHalfBridgeLowSideOn(tecG3);
    delayMicroseconds(10);
    tecHalfBridgePwm(tecG4);

    currentTecMode = TEC_COOL;
  }
}

// -------------------------------------------------------
//  Set TEC mode — skips if already in requested mode
// -------------------------------------------------------
void setTecMode(TecMode newMode) {
  if (newMode == currentTecMode) return;
  forceTecMode(newMode);
}

// -------------------------------------------------------
//  Boot screen
// -------------------------------------------------------
void showBootScreen() {
  gfx->fillScreen(COLOR_BG);
  gfx->fillRect(0, 0, 320, 3, COLOR_ACCENT);

  gfx->setTextColor(COLOR_ACCENT);
  gfx->setTextSize(3);
  gfx->setCursor(30, 30);
  gfx->print("FUTURE BLUE");

  gfx->fillRect(30, 72, 260, 1, COLOR_DARKGREY);

  gfx->setTextColor(COLOR_WHITE);
  gfx->setTextSize(2);
  gfx->setCursor(80, 85);
  gfx->print("SYSTEM INIT");

  gfx->setTextColor(COLOR_GREY);
  gfx->setTextSize(1);
  gfx->setCursor(30, 115);
  gfx->print("Thermal monitoring...");
  gfx->setCursor(30, 128);
  gfx->print("Fan control...");
  gfx->setCursor(30, 141);
  gfx->print("Water detection...");

  gfx->fillRect(0, 167, 320, 3, COLOR_ACCENT);
}

// -------------------------------------------------------
//  Random pixel static noise
// -------------------------------------------------------
void drawStaticNoise() {
  for (int i = 0; i < 3000; i++) {
    int x = random(320);
    int y = random(170);
    uint8_t shade = random(256);
    uint16_t color = gfx->color565(shade, shade, shade);
    gfx->drawPixel(x, y, color);
  }
}

// -------------------------------------------------------
//  Main dashboard
// -------------------------------------------------------
void drawDashboard(float t1, float t2, float t3, bool waterPresent) {
  gfx->fillRect(0, 0, 320, 3, COLOR_ACCENT);

  gfx->setTextColor(COLOR_ACCENT);
  gfx->setTextSize(1);
  gfx->setCursor(8, 8);
  gfx->print("FUTUREBLUEBASE");

  gfx->fillRect(0, 18, 320, 1, COLOR_DARKGREY);

  gfx->setTextColor(COLOR_GREY);
  gfx->setTextSize(1);
  gfx->setCursor(8, 24);
  gfx->print("THERMAL");

  drawLabelValue(8,   38, "T1", t1, "C", COLOR_YELLOW);
  drawLabelValue(112, 38, "T2", t2, "C", COLOR_YELLOW);
  drawLabelValue(216, 38, "T3", t3, "C", COLOR_YELLOW);

  gfx->fillRect(0, 70, 320, 1, COLOR_DARKGREY);

  gfx->setTextColor(COLOR_GREY);
  gfx->setTextSize(1);
  gfx->setCursor(8, 78);
  gfx->print("FANS");

  uint8_t fan1Pct = (uint8_t)((fan1Duty / 255.0f) * 100);
  uint8_t fan2Pct = (uint8_t)((fan2Duty / 255.0f) * 100);
  uint8_t pumpPct = waterPresent ? (uint8_t)(((255 - PUMP_DUTY) / 255.0f) * 100) : 0;

  gfx->setTextColor(COLOR_WHITE);
  gfx->setTextSize(1);
  gfx->setCursor(8, 92);
  gfx->print("FAN1");
  gfx->fillRect(8, 104, 90, 18, COLOR_BG);
  gfx->setTextColor(COLOR_ACCENT);
  gfx->setTextSize(2);
  gfx->setCursor(8, 104);
  gfx->print(fan1Pct);
  gfx->print("%");

  gfx->setTextColor(COLOR_WHITE);
  gfx->setTextSize(1);
  gfx->setCursor(112, 92);
  gfx->print("FAN2");
  gfx->fillRect(112, 104, 90, 18, COLOR_BG);
  gfx->setTextColor(COLOR_ACCENT);
  gfx->setTextSize(2);
  gfx->setCursor(112, 104);
  gfx->print(fan2Pct);
  gfx->print("%");

  gfx->setTextColor(COLOR_WHITE);
  gfx->setTextSize(1);
  gfx->setCursor(216, 92);
  gfx->print("PUMP");
  gfx->fillRect(216, 104, 90, 18, COLOR_BG);
  gfx->setTextColor(waterPresent ? COLOR_GREEN : COLOR_RED);
  gfx->setTextSize(2);
  gfx->setCursor(216, 104);
  if (waterPresent) {
    gfx->print(pumpPct);
    gfx->print("%");
  } else {
    gfx->print("OFF");
  }

  gfx->fillRect(0, 130, 320, 1, COLOR_DARKGREY);

  drawStatusBar(waterPresent);

  gfx->fillRect(0, 167, 320, 3, COLOR_ACCENT);
}

// -------------------------------------------------------
//  Temp label + value block
// -------------------------------------------------------
void drawLabelValue(int x, int y, const char* label, float value, const char* unit, uint16_t valueColor) {
  gfx->setTextColor(COLOR_WHITE);
  gfx->setTextSize(1);
  gfx->setCursor(x, y);
  gfx->print(label);

  gfx->fillRect(x, y + 12, 100, 18, COLOR_BG);

  gfx->setTextColor(valueColor);
  gfx->setTextSize(2);
  gfx->setCursor(x, y + 12);
  gfx->print(value, 1);
  gfx->print(unit);
}

// -------------------------------------------------------
//  Water status bar
// -------------------------------------------------------
void drawStatusBar(bool waterPresent) {
  gfx->fillRect(0, 131, 320, 36, COLOR_BG);

  gfx->setTextColor(COLOR_GREY);
  gfx->setTextSize(1);
  gfx->setCursor(8, 138);
  gfx->print("WATER");

  if (waterPresent) {
    gfx->fillRect(60, 134, 12, 12, COLOR_GREEN);
    gfx->setTextColor(COLOR_GREEN);
    gfx->setTextSize(1);
    gfx->setCursor(78, 138);
    gfx->print("PRESENT");
  } else {
    gfx->fillRect(60, 134, 12, 12, COLOR_RED);
    gfx->setTextColor(COLOR_RED);
    gfx->setTextSize(1);
    gfx->setCursor(78, 138);
    gfx->print("NO WATER - PUMP DISABLED");
  }
}

// -------------------------------------------------------
//  Fan / pump helpers
// -------------------------------------------------------
void setFanDutyInverted(int pin, uint8_t duty) {
  ledcWrite(pin, 255 - duty);
}

// -------------------------------------------------------
//  Thermistor
// -------------------------------------------------------
float readThermistorC(int pin) {
  int adc = analogRead(pin);

  if (adc <= 0)    adc = 1;
  if (adc >= 4095) adc = 4094;

  constexpr float ADC_MAX_F = 4095.0f;

  float resistance = SERIES_RESISTOR * ((float)adc / (ADC_MAX_F - (float)adc));

  float invT = logf(resistance / THERM_NOMINAL) / BETA;
  invT += 1.0f / (TEMP_NOMINAL_C + 273.15f);

  return (1.0f / invT) - 273.15f;
}

// -------------------------------------------------------
//  TFT backlight helpers
// -------------------------------------------------------
void setBacklight(uint8_t duty) {
  currentBacklight = duty;
  ledcWrite(TFT_BL, duty);
}

void fadeBacklightTo(uint8_t target, uint8_t stepDelayMs) {
  if (target == currentBacklight) return;

  if (target > currentBacklight) {
    for (int v = currentBacklight; v <= target; v++) {
      ledcWrite(TFT_BL, v);
      delay(stepDelayMs);
    }
  } else {
    for (int v = currentBacklight; v >= target; v--) {
      ledcWrite(TFT_BL, v);
      delay(stepDelayMs);
      if (v == 0) break;
    }
  }

  currentBacklight = target;
}

void updateScreenDimming(uint16_t prox) {
  unsigned long now = millis();

  bool handJustAppeared =
      lastProxValid &&
      (lastProx < PROX_WAKE_THRESHOLD) &&
      (prox >= PROX_WAKE_THRESHOLD);

  if (handJustAppeared) {
    if (screenDimmed) {
      fadeBacklightTo(TFT_BL_BRIGHT);
      screenDimmed = false;
    }
    lastBrightEventMs = now;
  }

  if (!screenDimmed && (now - lastBrightEventMs >= SCREEN_DIM_DELAY_MS)) {
    fadeBacklightTo(TFT_BL_DIM);
    screenDimmed = true;
  }

  lastProx = prox;
  lastProxValid = true;
}

// -------------------------------------------------------
//  RS485
// -------------------------------------------------------
void setupRS485() {
  pinMode(RS485_DE_PIN, OUTPUT);
  digitalWrite(RS485_DE_PIN, LOW);
  Serial1.begin(115200, SERIAL_8N1, RS485_RX_PIN, RS485_TX_PIN);
  Serial.println("RS485 receiver ready");
}

void handleRS485Receive() {
  static char lineBuf[128];
  static size_t idx = 0;

  while (Serial1.available() > 0) {
    char c = (char)Serial1.read();

    if (c == '\r') continue;

    if (c == '\n') {
      lineBuf[idx] = '\0';
      if (idx > 0) {
        Serial.print("RS485 RX: ");
        Serial.println(lineBuf);
      }
      idx = 0;
    } else {
      if (idx < sizeof(lineBuf) - 1) {
        lineBuf[idx++] = c;
      } else {
        lineBuf[idx] = '\0';
        Serial.print("RS485 RX: ");
        Serial.println(lineBuf);
        idx = 0;
      }
    }
  }
}
