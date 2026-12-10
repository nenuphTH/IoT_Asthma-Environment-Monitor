/***************************************************************************
  This is a library for the BME680 gas, humidity, temperature & pressure sensor

  Designed specifically to work with the Adafruit BME680 Breakout
  ----> http://www.adafruit.com/products/3660

  These sensors use I2C or SPI to communicate, 2 or 4 pins are required
  to interface.

  Adafruit invests time and resources providing this open source code,
  please support Adafruit and open-source hardware by purchasing products
  from Adafruit!

  Written by Limor Fried & Kevin Townsend for Adafruit Industries.
  BSD license, all text above must be included in any redistribution
 ***************************************************************************/
/***************************************************************************
  CONNECTED ASTHMA ENVIRONMENT MONITOR
  Board 1 - Monitoring & Control Unit (LoRa SENDER)
  Heltec WiFi LoRa 32 V3 (ESP32-S3 + SX1262)

  Group: Ghalia MESTIRI, Lily CAO, Eitan MELIHAN-CHEININ - MDS2

  What this board does, every measurement cycle:
    1. Reads temperature, humidity and gas resistance from the BME680 (SPI)
    2. Gives each parameter a score (Normal = 10, Warning = 50, Alert = 100)
    3. Computes R = (Ts + Hs + Gs) / 3 and averages it over the last 6 cycles
    4. Classifies the averaged Risk Score: 0-29 NORMAL, 30-59 WARNING, 60-100 ALERT
    5. Opens the ventilation flap from WARNING upwards (or only in ALERT, see
       FLAP_OPENS_AT_WARNING), closes it otherwise
    6. Shows everything on the built-in OLED
    7. Sends a compact 20-byte binary frame to Board 2 over LoRa

  In parallel (every 50 ms), it polls the TMG3993 proximity sensor:
    - Hand detected while the flap is open  -> MANUAL OVERRIDE: flap closes
    - Hand detected while override active   -> override cancelled, back to AUTO
    - Override is also cancelled automatically when the level goes back to
      NORMAL, or after OVERRIDE_TIMEOUT_MS (so the flap can't stay blocked forever)

  The loop never uses long delay() calls: timing is done with millis(), so the
  proximity sensor stays responsive while waiting for the next measurement.

  Libraries (Arduino Library Manager):
    - Adafruit BME680 Library (+ Adafruit Unified Sensor, Adafruit BusIO)
    - Adafruit SSD1306 (+ Adafruit GFX Library)
    - ESP32Servo
    - RadioLib (works with v7.x and v8.x)
    - Grove TMG3993 / Seeed_TMG3993 (https://github.com/Seeed-Studio/Seeed_TMG3993)

  Serial Monitor (115200 baud) commands, useful as a backup during the demo:
    a = force ALERT   w = force WARNING   n = force NORMAL   x = back to real sensors
    h = simulate a hand in front of the TMG3993              ? = help
  Frames sent while a level is forced carry a "SIMULATED" flag, shown on the dashboard.
****************************************************************************/

#include <Wire.h>
#include <SPI.h>
#include <Adafruit_Sensor.h>
#include "Adafruit_BME680.h"
#include <ESP32Servo.h>
#include <Adafruit_GFX.h>
#include <Adafruit_SSD1306.h>
#include "Seeed_TMG3993.h"
#include <RadioLib.h>

// =========================================================================
// ============================ USER SETTINGS ==============================
// =========================================================================

// DEMO MODE: faster cycle so the Risk Score reacts in ~15-20 s instead of ~1 min.
// The algorithm is exactly the same (6-sample moving average), only the period changes.
const bool DEMO_MODE = true;

// BME680 bus: 0 = software SPI (current wiring), 1 = I2C on the same bus as the TMG3993.
// Switch to 1 if the OLED flickers or stays black (GPIO36 is also the OLED power switch).
// I2C wiring: SCK->GPIO42, SDI->GPIO41, CS->3V3, SDO->GND (address 0x76) or 3V3 (0x77).
#define BME_USE_I2C 0
const uint8_t BME_I2C_ADDR = 0x77;

// ---------------------------- Our wiring ---------------------------------
// TMG3993 (I2C)
const int PIN_SDA = 41;
const int PIN_SCL = 42;
// BME680 (software SPI)
const int BME_SCK  = 36;   // "SCK"/"SCL" pin of the BME680  (also Vext = OLED power on Heltec V3!)
const int BME_MOSI = 35;   // "SDI"/"SDA" pin of the BME680  (also the white LED, unused)
const int BME_MISO = 37;   // "SDO" pin of the BME680
const int BME_CS   = 34;   // "CS" pin of the BME680
// Servo signal
const int PIN_SERVO = 7;

// -------------------- Heltec V3 internal pins (do not change) ------------
const int OLED_SDA = 17;
const int OLED_SCL = 18;
const int OLED_RST = 21;
const int VEXT_CTRL_PIN = 36;   // LOW = Vext ON (powers the OLED)

const int LORA_NSS  = 8;
const int LORA_SCK  = 9;
const int LORA_MOSI = 10;
const int LORA_MISO = 11;
const int LORA_RST  = 12;
const int LORA_BUSY = 13;
const int LORA_DIO1 = 14;

// ------------------- LoRa settings (MUST match Board 2) ------------------
// 869.525 MHz is in the 868 MHz ISM band, sub-band "g3" (869.4-869.65 MHz),
// where the EU duty-cycle limit is 10 % instead of 1 %.
const uint32_t LORA_FREQ_HZ    = 869525000UL;
const uint32_t LORA_BW_HZ      = 125000UL;
const uint8_t  LORA_SF         = 7;     // SF7 = short time on air (~50 ms for our 20 bytes)
const uint8_t  LORA_CR         = 5;     // coding rate 4/5
const uint8_t  LORA_SYNC_WORD  = 0x12;  // private network
const int8_t   LORA_TX_POWER   = 14;    // dBm
const uint16_t LORA_PREAMBLE   = 8;

// ------------------------------ Timing -----------------------------------
const unsigned long MEASURE_INTERVAL_MS = DEMO_MODE ? 3000UL  : 10000UL;  // report: 10 s
const unsigned long WARMUP_TIME_MS      = DEMO_MODE ? 20000UL : 60000UL;  // gas heater warm-up
const int           BASELINE_SAMPLES    = 6;
const unsigned long OVERRIDE_TIMEOUT_MS = DEMO_MODE ? 60000UL : 600000UL; // 1 min / 10 min
const unsigned long PROX_POLL_MS        = 50;
const unsigned long OLED_REFRESH_MS     = 500;

// --------------------------- Scoring thresholds --------------------------
// Temperature (deg C): Normal 18-26 | Warning 15-18 or 26-30 | Alert < 15 or > 30
const float TEMP_NORMAL_MIN = 18.0, TEMP_NORMAL_MAX = 26.0;
const float TEMP_WARN_MIN   = 15.0, TEMP_WARN_MAX   = 30.0;
// Humidity (%): Normal 30-50 | Warning 20-30 or 50-60 | Alert < 20 or > 60
const float HUM_NORMAL_MIN = 30.0, HUM_NORMAL_MAX = 50.0;
const float HUM_WARN_MIN   = 20.0, HUM_WARN_MAX   = 60.0;
// Gas resistance (ratio to clean-air baseline): Normal >= 80 % | Warning 60-80 % | Alert < 60 %
const float GAS_NORMAL_RATIO = 0.80;
const float GAS_WARN_RATIO   = 0.60;
// Parameter scores
const int SCORE_NORMAL = 10, SCORE_WARNING = 50, SCORE_ALERT = 100;
// Final Risk Score levels
const float RISK_WARNING_MIN = 30.0;
const float RISK_ALERT_MIN   = 60.0;

// When does the flap open?
//   true  -> from WARNING (Risk Score >= 30): used for the prototype / demo, because a
//            short exposure (breathing on the sensor) rarely pushes the average to 60
//   false -> only in ALERT (Risk Score >= 60): intended behaviour for real-life use
const bool FLAP_OPENS_AT_WARNING = true;

// Gas baseline slowly follows the sensor upwards (BME680 burn-in makes gas
// resistance rise during the first minutes/hours). It never follows it down,
// so a VOC event (resistance drop) is always measured against clean air.
const float BASELINE_TRACK_RATE = 0.10;

// ------------------------- Proximity (TMG3993) ---------------------------
// Raw proximity: 0 (nothing) .. 255 (very close). Hysteresis avoids double triggers.
const uint8_t PROX_THRESHOLD_ON  = 150;   // hand detected above this
const uint8_t PROX_THRESHOLD_OFF = 60;    // hand removed below this
const unsigned long HAND_COOLDOWN_MS = 1500;

// ------------------------------ Servo ------------------------------------
const int SERVO_CLOSED = 20;
const int SERVO_OPEN   = 90;

// =========================================================================
// ============================ DATA TYPES =================================
// =========================================================================

enum RiskLevel : uint8_t {
  LEVEL_NORMAL      = 0,
  LEVEL_WARNING     = 1,
  LEVEL_ALERT       = 2,
  LEVEL_CALIBRATING = 3
};
const char* LEVEL_NAMES[] = { "NORMAL", "WARNING", "ALERT", "CALIBRATING" };

// LoRa frame: 20 bytes, binary, little-endian (both boards are ESP32).
// MUST be identical in the Gateway sketch.
#define PACKET_MAGIC   0xA5
#define PACKET_VERSION 1
#define FLAG_FLAP_OPEN  0x01
#define FLAG_OVERRIDE   0x02
#define FLAG_DEMO       0x04
#define FLAG_FORCED     0x08
#define FLAG_SENSOR_ERR 0x10

struct __attribute__((packed)) TelemetryPacket {
  uint8_t  magic;         // 0xA5, to reject foreign LoRa frames
  uint8_t  version;
  uint16_t seq;           // frame counter (lets the gateway count lost frames)
  int16_t  temp_x100;     // deg C x 100
  uint16_t hum_x100;      // %RH x 100
  uint16_t gas_x10;       // kOhm x 10
  uint8_t  gasRatioPct;   // gas / baseline, in %
  uint16_t risk_x10;      // averaged Risk Score x 10 (0..1000)
  uint16_t instRisk_x10;  // instantaneous R x 10
  uint8_t  tScore;        // 10 / 50 / 100
  uint8_t  hScore;
  uint8_t  gScore;
  uint8_t  level;         // RiskLevel
  uint8_t  flags;         // FLAG_*
};
static_assert(sizeof(TelemetryPacket) == 20, "TelemetryPacket must be 20 bytes");

// =========================================================================
// ============================ OBJECTS ====================================
// =========================================================================

#if BME_USE_I2C
Adafruit_BME680 bme(&Wire);
#else
Adafruit_BME680 bme(BME_CS, BME_MOSI, BME_MISO, BME_SCK);   // software SPI
#endif

TMG3993 tmg;                                                   // uses Wire (41/42)
Adafruit_SSD1306 display(128, 64, &Wire1, OLED_RST);           // built-in OLED on Wire1
SX1262 radio = new Module(LORA_NSS, LORA_DIO1, LORA_RST, LORA_BUSY);
Servo flapServo;

// =========================================================================
// ============================ STATE ======================================
// =========================================================================

// Measurements
float temperature = 0, humidity = 0, pressure = 0, gasResistance = 0;  // gas in kOhm
bool  sensorOk = false;

// Scores
int   temperatureScore = 0, humidityScore = 0, gasScore = 0;
float riskScore = 0;          // instantaneous R
float averageRiskScore = 0;   // moving average = final Risk Score
const int WINDOW_SIZE = 6;
float riskHistory[WINDOW_SIZE] = {0};
int   historyIndex = 0;
int   historyCount = 0;

RiskLevel currentLevel = LEVEL_CALIBRATING;
int forcedLevel = -1;         // -1 = real sensors, otherwise a forced RiskLevel (demo backup)

// Gas baseline
unsigned long startTime = 0;
float gasBaseline = 0, gasSum = 0, gasRatio = 1.0;
int   baselineCount = 0;
bool  baselineReady = false;

// Flap / override
bool flapIsOpen = false;
bool manualOverride = false;
unsigned long overrideStart = 0;

// Proximity
bool tmgOk = false;
bool handPresent = false;
uint8_t lastProximity = 0;
unsigned long lastHandEvent = 0;

// LoRa
bool radioOk = false;
uint16_t txSeq = 0;
uint32_t txOk = 0, txErrors = 0;

// OLED
bool oledOk = false;
char toastMsg[22] = "";
unsigned long toastUntil = 0;

// Scheduling
unsigned long lastMeasure = 0, lastProxPoll = 0, lastOled = 0;
bool firstCycle = true;

// Forward declarations (needed outside the Arduino IDE, e.g. PlatformIO)
void sendTelemetry();
void updateOled();
bool applyFlapLogic();

// =========================================================================
// ============================ HELPERS ====================================
// =========================================================================

void showToast(const char* msg) {
  strncpy(toastMsg, msg, sizeof(toastMsg) - 1);
  toastMsg[sizeof(toastMsg) - 1] = '\0';
  toastUntil = millis() + 2500;
}

// =========================================================================
// ============================ OLED =======================================
// =========================================================================

void initOled() {
  // On Heltec V3 the OLED is powered through Vext (GPIO36, active LOW).
  pinMode(VEXT_CTRL_PIN, OUTPUT);
  digitalWrite(VEXT_CTRL_PIN, LOW);
  delay(100);

  Wire1.begin(OLED_SDA, OLED_SCL);
  // begin(vcc, address, reset, periphBegin=false because Wire1 is already started)
  oledOk = display.begin(SSD1306_SWITCHCAPVCC, 0x3C, true, false);
  if (!oledOk) {
    Serial.println("WARNING: OLED not detected (continuing without display)");
    return;
  }
  display.clearDisplay();
  display.setTextColor(SSD1306_WHITE);
  display.setTextSize(1);
  display.setCursor(0, 0);
  display.println("Asthma Env. Monitor");
  display.println("Board 1 - Sender");
  display.println();
  display.println("Starting...");
  display.display();
}

void oledMessage(const char* line1, const char* line2) {
  if (!oledOk) return;
  display.clearDisplay();
  display.setTextSize(1);
  display.setCursor(0, 0);
  display.println(line1);
  display.println(line2);
  display.display();
}

void updateOled() {
  if (!oledOk) return;
  display.clearDisplay();
  display.setTextSize(1);

  // Line 0: measurements
  display.setCursor(0, 0);
  display.printf("T%5.1fC  H%5.1f%%", temperature, humidity);

  // Line 1: gas
  display.setCursor(0, 9);
  if (baselineReady) display.printf("Gas %6.1fk (%3d%%)", gasResistance, (int)(gasRatio * 100));
  else               display.printf("Gas %6.1fk (calib.)", gasResistance);

  // Line 2: risk score
  display.setCursor(0, 18);
  if (currentLevel == LEVEL_CALIBRATING && forcedLevel < 0) {
    unsigned long elapsed = millis() - startTime;
    if (elapsed < WARMUP_TIME_MS)
      display.printf("Warm-up %lus left", (WARMUP_TIME_MS - elapsed) / 1000 + 1);
    else
      display.printf("Baseline %d/%d", baselineCount, BASELINE_SAMPLES);
  } else {
    display.printf("Risk %5.1f  R=%5.1f", averageRiskScore, riskScore);
  }

  // Lines 3-4: big status
  display.setTextSize(2);
  display.setCursor(0, 28);
  display.print(currentLevel == LEVEL_CALIBRATING ? "CALIB." : LEVEL_NAMES[currentLevel]);
  if (forcedLevel >= 0) { display.setTextSize(1); display.print(" SIM"); }

  // Line 6: flap
  display.setTextSize(1);
  display.setCursor(0, 46);
  display.printf("Flap %s%s", flapIsOpen ? "OPEN  " : "CLOSED", manualOverride ? " MANUAL" : " AUTO");

  // Line 7: toast or radio status
  display.setCursor(0, 56);
  if (millis() < toastUntil) {
    display.print(toastMsg);
  } else {
    if (!radioOk)         display.print("LoRa OFF");
    else                  display.printf("LoRa #%u", txSeq);
    if (!tmgOk)           display.print(" noTMG");
    if (!sensorOk)        display.print(" BME!");
    if (DEMO_MODE)        display.print(" DEMO");
  }
  display.display();
}

// =========================================================================
// ============================ BME680 =====================================
// =========================================================================

void initializeBME680() {
  while (!bme.begin(BME_I2C_ADDR)) {   // address is ignored in SPI mode
    Serial.println("ERROR: BME680 not detected! Check wiring. Retrying...");
    oledMessage("ERROR: BME680", "not detected - check");
    delay(2000);
  }

  bme.setTemperatureOversampling(BME680_OS_8X);
  bme.setHumidityOversampling(BME680_OS_2X);
  bme.setPressureOversampling(BME680_OS_4X);
  bme.setIIRFilterSize(BME680_FILTER_SIZE_3);
  bme.setGasHeater(320, 150);  // 320 deg C for 150 ms

  Serial.println("BME680 initialized successfully!");
}

bool readBME680() {
  // Blocking read (~200 ms because of the gas heater). Acceptable: it only
  // happens once per cycle, and the proximity polling resumes right after.
  if (bme.beginReading() == 0) {
    Serial.println("ERROR: Could not start BME680 measurement.");
    return false;
  }
  if (!bme.endReading()) {
    Serial.println("ERROR: Could not complete BME680 measurement.");
    return false;
  }

  temperature   = bme.temperature;
  humidity      = bme.humidity;
  pressure      = bme.pressure / 100.0;          // hPa
  gasResistance = bme.gas_resistance / 1000.0;   // kOhm

  if (gasResistance <= 0) {
    Serial.println("ERROR: Invalid gas resistance.");
    return false;
  }
  return true;
}

// =========================================================================
// ============================ GAS BASELINE ===============================
// =========================================================================

void updateGasBaseline() {
  // 1) Wait for the gas heater to stabilise
  if (millis() - startTime < WARMUP_TIME_MS) {
    Serial.println("Gas sensor warming up...");
    return;
  }

  // 2) Average BASELINE_SAMPLES readings as clean-air reference
  gasSum += gasResistance;
  baselineCount++;
  Serial.printf("Baseline calibration: %d/%d\n", baselineCount, BASELINE_SAMPLES);

  if (baselineCount >= BASELINE_SAMPLES) {
    gasBaseline = gasSum / BASELINE_SAMPLES;
    baselineReady = true;
    Serial.printf("Gas baseline established: %.1f kOhm\n", gasBaseline);
    showToast("Calibration done");
  }
}

void trackGasBaseline() {
  // Follow the sensor drift upwards only (see BASELINE_TRACK_RATE comment)
  if (gasResistance > gasBaseline) {
    gasBaseline += BASELINE_TRACK_RATE * (gasResistance - gasBaseline);
  }
}

// =========================================================================
// ============================ SCORING ====================================
// =========================================================================

int calculateTemperatureScore(float t) {
  if (t >= TEMP_NORMAL_MIN && t <= TEMP_NORMAL_MAX) return SCORE_NORMAL;
  if (t >= TEMP_WARN_MIN   && t <= TEMP_WARN_MAX)   return SCORE_WARNING;
  return SCORE_ALERT;
}

int calculateHumidityScore(float h) {
  if (h >= HUM_NORMAL_MIN && h <= HUM_NORMAL_MAX) return SCORE_NORMAL;
  if (h >= HUM_WARN_MIN   && h <= HUM_WARN_MAX)   return SCORE_WARNING;
  return SCORE_ALERT;
}

int calculateGasScore(float ratio) {
  // VOCs make the gas resistance DROP, so a low ratio = bad air
  if (ratio >= GAS_NORMAL_RATIO) return SCORE_NORMAL;
  if (ratio >= GAS_WARN_RATIO)   return SCORE_WARNING;
  return SCORE_ALERT;
}

void calculateScores() {
  gasRatio = gasResistance / gasBaseline;

  temperatureScore = calculateTemperatureScore(temperature);
  humidityScore    = calculateHumidityScore(humidity);
  gasScore         = calculateGasScore(gasRatio);

  // Equal weights (see report, section 5)
  riskScore = (temperatureScore + humidityScore + gasScore) / 3.0;
}

void updateMovingAverage() {
  riskHistory[historyIndex] = riskScore;
  historyIndex = (historyIndex + 1) % WINDOW_SIZE;
  if (historyCount < WINDOW_SIZE) historyCount++;

  float sum = 0;
  for (int i = 0; i < historyCount; i++) sum += riskHistory[i];
  averageRiskScore = sum / historyCount;
}

void determineRiskLevel() {
  if (averageRiskScore < RISK_WARNING_MIN)   currentLevel = LEVEL_NORMAL;
  else if (averageRiskScore < RISK_ALERT_MIN) currentLevel = LEVEL_WARNING;
  else                                        currentLevel = LEVEL_ALERT;
}

// =========================================================================
// ============================ FLAP / SERVO ===============================
// =========================================================================

// Moves the servo only if the position changes. Returns true if it moved.
bool setFlap(bool open) {
  if (open == flapIsOpen) return false;
  flapServo.write(open ? SERVO_OPEN : SERVO_CLOSED);
  flapIsOpen = open;
  Serial.println(open ? "ACTION: Opening ventilation flap" : "ACTION: Closing ventilation flap");
  return true;
}

// Does this level require ventilation? (CALIBRATING never opens the flap)
bool levelOpensFlap(RiskLevel level) {
  if (level == LEVEL_ALERT) return true;
  if (level == LEVEL_WARNING) return FLAP_OPENS_AT_WARNING;
  return false;
}

// Central decision: flap open if the level requires it and the user did not override.
bool applyFlapLogic() {
  // Once conditions are back to NORMAL, the override is no longer needed
  if (manualOverride && currentLevel == LEVEL_NORMAL) {
    manualOverride = false;
    Serial.println("Override cleared: conditions back to NORMAL");
  }
  bool shouldOpen = levelOpensFlap(currentLevel) && !manualOverride;
  return setFlap(shouldOpen);
}

void checkOverrideTimeout() {
  if (manualOverride && millis() - overrideStart >= OVERRIDE_TIMEOUT_MS) {
    manualOverride = false;
    Serial.println("Override timeout: back to AUTOMATIC mode");
    showToast("Override expired");
    if (applyFlapLogic()) sendTelemetry();
  }
}

// =========================================================================
// ============================ TMG3993 ====================================
// =========================================================================

void initializeTMG3993() {
  if (!tmg.initialize()) {
    Serial.println("WARNING: TMG3993 not detected - manual override disabled");
    tmgOk = false;
    return;
  }
  tmg.setupRecommendedConfigForProximity();
  tmg.enableEngines(ENABLE_PON | ENABLE_PEN);   // power on + proximity engine
  tmgOk = true;
  Serial.println("TMG3993 initialized successfully!");
}

void onHandDetected() {
  if (manualOverride) {
    manualOverride = false;
    overrideStart = 0;
    Serial.println("HAND: override cancelled -> AUTOMATIC mode");
    showToast("Hand: AUTO mode");
  } else if (flapIsOpen) {
    manualOverride = true;
    overrideStart = millis();
    Serial.println("HAND: MANUAL OVERRIDE -> closing flap");
    showToast("Hand: flap closed");
  } else {
    Serial.println("HAND: detected, flap already closed (no action)");
    showToast("Hand: already closed");
    return;
  }
  applyFlapLogic();
  sendTelemetry();   // tell the dashboard right away, don't wait for next cycle
  updateOled();
}

void checkHandGesture() {
  // A proximity value is ready only when STATUS_PVALID is set; reading it clears the bit
  if (!(tmg.getSTATUS() & STATUS_PVALID)) return;
  lastProximity = tmg.getProximityRaw();

  if (!handPresent && lastProximity >= PROX_THRESHOLD_ON) {
    handPresent = true;
    if (millis() - lastHandEvent >= HAND_COOLDOWN_MS) {
      lastHandEvent = millis();
      onHandDetected();
    }
  } else if (handPresent && lastProximity <= PROX_THRESHOLD_OFF) {
    handPresent = false;
  }
}

// =========================================================================
// ============================ LORA =======================================
// =========================================================================

void initializeLoRa() {
  SPI.begin(LORA_SCK, LORA_MISO, LORA_MOSI, LORA_NSS);

#if RADIOLIB_VERSION_MAJOR >= 8
  radio.tcxoVoltage = RadioLibTCXOVoltage_t::Voltage1V8;   // Heltec V3 TCXO
  ConfigLoRa_t cfg;
  cfg.frequency       = LORA_FREQ_HZ;
  cfg.bandwidth       = LORA_BW_HZ;
  cfg.spreadingFactor = LORA_SF;
  cfg.codingRate      = LORA_CR;
  cfg.syncWord        = LORA_SYNC_WORD;
  cfg.power           = LORA_TX_POWER;
  cfg.preambleLength  = LORA_PREAMBLE;
  int16_t state = radio.begin(cfg);
#else
  int16_t state = radio.begin(LORA_FREQ_HZ / 1.0e6, LORA_BW_HZ / 1.0e3, LORA_SF, LORA_CR,
                              LORA_SYNC_WORD, LORA_TX_POWER, LORA_PREAMBLE,
                              1.8 /* TCXO voltage */, false);
#endif

  if (state != RADIOLIB_ERR_NONE) {
    // Board 1 keeps working locally (sensing + flap) even without LoRa
    Serial.printf("WARNING: LoRa init failed (code %d) - running in local mode\n", state);
    radioOk = false;
    return;
  }
  radioOk = true;
  Serial.printf("LoRa ready: %.3f MHz, SF%d, BW %lu kHz, %d dBm\n",
                LORA_FREQ_HZ / 1.0e6, LORA_SF, (unsigned long)(LORA_BW_HZ / 1000), LORA_TX_POWER);
  Serial.printf("Time on air for %u-byte frame: %lu us\n",
                (unsigned)sizeof(TelemetryPacket),
                (unsigned long)radio.getTimeOnAir(sizeof(TelemetryPacket)));
}

void sendTelemetry() {
  if (!radioOk) return;

  TelemetryPacket p;
  p.magic        = PACKET_MAGIC;
  p.version      = PACKET_VERSION;
  p.seq          = txSeq;
  p.temp_x100    = (int16_t) lroundf(constrain(temperature, -40.0f, 85.0f) * 100.0f);
  p.hum_x100     = (uint16_t)lroundf(constrain(humidity, 0.0f, 100.0f) * 100.0f);
  p.gas_x10      = (uint16_t)lroundf(constrain(gasResistance, 0.0f, 6553.0f) * 10.0f);
  p.gasRatioPct  = baselineReady ? (uint8_t)lroundf(constrain(gasRatio * 100.0f, 0.0f, 255.0f)) : 0;
  p.risk_x10     = (uint16_t)lroundf(constrain(averageRiskScore, 0.0f, 100.0f) * 10.0f);
  p.instRisk_x10 = (uint16_t)lroundf(constrain(riskScore, 0.0f, 100.0f) * 10.0f);
  p.tScore       = temperatureScore;
  p.hScore       = humidityScore;
  p.gScore       = gasScore;
  p.level        = currentLevel;
  p.flags        = (flapIsOpen ? FLAG_FLAP_OPEN : 0)
                 | (manualOverride ? FLAG_OVERRIDE : 0)
                 | (DEMO_MODE ? FLAG_DEMO : 0)
                 | (forcedLevel >= 0 ? FLAG_FORCED : 0)
                 | (!sensorOk ? FLAG_SENSOR_ERR : 0);

  int16_t state = radio.transmit((uint8_t*)&p, sizeof(p));
  if (state == RADIOLIB_ERR_NONE) {
    txOk++;
    Serial.printf("LoRa: frame #%u sent (%u bytes)\n", txSeq, (unsigned)sizeof(p));
  } else {
    txErrors++;
    Serial.printf("LoRa: TX error %d\n", state);
  }
  txSeq++;
}

// =========================================================================
// ============================ SERIAL =====================================
// =========================================================================

void printReport() {
  Serial.println("\n------ BME680 MEASUREMENTS ------");
  Serial.printf("Temperature: %.2f C\n", temperature);
  Serial.printf("Humidity:    %.2f %%\n", humidity);
  Serial.printf("Pressure:    %.1f hPa\n", pressure);
  Serial.printf("Gas:         %.1f kOhm\n", gasResistance);

  if (baselineReady) {
    Serial.printf("Gas baseline: %.1f kOhm (ratio %.0f %%)\n", gasBaseline, gasRatio * 100);
    Serial.printf("Scores: T=%d H=%d G=%d -> R=%.1f\n",
                  temperatureScore, humidityScore, gasScore, riskScore);
    Serial.printf("Risk Score (avg of %d/%d): %.1f\n", historyCount, WINDOW_SIZE, averageRiskScore);
  }
  Serial.printf("Level: %s%s\n", LEVEL_NAMES[currentLevel], forcedLevel >= 0 ? " (FORCED)" : "");
  Serial.printf("Flap: %s (%s)\n", flapIsOpen ? "OPEN" : "CLOSED", manualOverride ? "MANUAL OVERRIDE" : "AUTO");
  if (tmgOk) Serial.printf("Last proximity: %u\n", lastProximity);
  Serial.println("---------------------------------");
}

void printHelp() {
  Serial.println("Commands: a=force ALERT, w=force WARNING, n=force NORMAL, x=real sensors, h=simulate hand");
}

void handleSerialCommands() {
  while (Serial.available()) {
    char c = Serial.read();
    int newForced = -2;   // -2 = no change
    switch (c) {
      case 'a': newForced = LEVEL_ALERT;   break;
      case 'w': newForced = LEVEL_WARNING; break;
      case 'n': newForced = LEVEL_NORMAL;  break;
      case 'x': newForced = -1;            break;
      case 'h': onHandDetected();          break;
      case '?': printHelp();               break;
      default: break;
    }
    if (newForced != -2) {
      forcedLevel = newForced;
      if (forcedLevel >= 0) {
        currentLevel = (RiskLevel)forcedLevel;
        Serial.printf("SIMULATION: level forced to %s\n", LEVEL_NAMES[currentLevel]);
        showToast("SIMULATION ON");
      } else {
        if (baselineReady) determineRiskLevel(); else currentLevel = LEVEL_CALIBRATING;
        Serial.println("SIMULATION OFF: back to real sensors");
        showToast("Real sensors");
      }
      applyFlapLogic();
      sendTelemetry();
      updateOled();
    }
  }
}

// =========================================================================
// ============================ MEASUREMENT CYCLE ==========================
// =========================================================================

void measurementCycle() {
  sensorOk = readBME680();

  if (sensorOk) {
    if (!baselineReady) {
      updateGasBaseline();
      currentLevel = LEVEL_CALIBRATING;
    } else {
      trackGasBaseline();
      calculateScores();
      updateMovingAverage();
      determineRiskLevel();
    }
  }
  // If the read failed we keep the previous values and level

  if (forcedLevel >= 0) currentLevel = (RiskLevel)forcedLevel;

  applyFlapLogic();
  printReport();
  sendTelemetry();
}

// =========================================================================
// ============================ SETUP / LOOP ===============================
// =========================================================================

void setup() {
  Serial.begin(115200);
  delay(1500);
  Serial.println("\n=== Asthma Environment Monitor - Board 1 (Sender) ===");
  if (DEMO_MODE) Serial.println("*** DEMO MODE: 3 s cycle ***");

  initOled();                         // also switches Vext ON
  Wire.begin(PIN_SDA, PIN_SCL);       // I2C bus for TMG3993 (and BME680 if BME_USE_I2C)

  initializeBME680();
  initializeTMG3993();

  flapServo.setPeriodHertz(50);
  flapServo.attach(PIN_SERVO, 500, 2400);
  flapServo.write(SERVO_CLOSED);      // start closed
  flapIsOpen = false;

  initializeLoRa();

  printHelp();
  startTime = millis();
}

void loop() {
  unsigned long now = millis();

  handleSerialCommands();

  if (tmgOk && now - lastProxPoll >= PROX_POLL_MS) {
    lastProxPoll = now;
    checkHandGesture();
  }

  checkOverrideTimeout();

  if (firstCycle || now - lastMeasure >= MEASURE_INTERVAL_MS) {
    firstCycle = false;
    lastMeasure = now;
    measurementCycle();
  }

  if (now - lastOled >= OLED_REFRESH_MS) {
    lastOled = now;
    updateOled();
  }
}