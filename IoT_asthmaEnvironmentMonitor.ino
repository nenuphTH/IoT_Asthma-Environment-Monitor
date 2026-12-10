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
/************************************************************************************
  BME680 - Asthma Environment Monitor
  Based on the Adafruit BME680 example by Limor Fried & Kevin Townsend.
  Original Adafruit example: BSD license.

This is our main code for the project. As we use different parts of open source code,
we keep the coryright notice.


****************************************************************************/

#include <Wire.h>
#include <SPI.h>
#include <Adafruit_Sensor.h>
#include "Adafruit_BME680.h"
#include <ESP32Servo.h>


// SPI pins
#define BME_SCK 36
#define BME_MISO 37
#define BME_MOSI 35
#define BME_CS 34

// ------------------------------------------------------------ VARIABLE STORING --------

//---------------------------------------------------------Create BME680 object (software SPI)
Adafruit_BME680 bme(BME_CS, BME_MOSI, BME_MISO, BME_SCK);

//---------------------------------------------------------Variables storing sensor measurements
float temperature = 0;
float humidity = 0;
float pressure = 0;
float gasResistance = 0; //kOmhs

//--------------------------------------------------------Variables storing individual scores
int temperatureScore = 0;
int humidityScore = 0;
int gasScore = 0;

float riskScore = 0;

const int WINDOW_SIZE = 6;

//------------------------------------------------------- we average the score on 6 measurements 
float riskHistory[WINDOW_SIZE] = {0};
int historyIndex = 0;
int historyCount = 0;

float averageRiskScore = 0;

// ------------------------------------------------------- SERVO CONFIGURATION --------

#define SERVO_PIN 7  // Change if your signal wire uses another GPIO

Servo flapServo;

const int SERVO_CLOSED = 0;
const int SERVO_OPEN = 90;

// -------------------------------------------------------- RISK LEVEL --------

enum RiskLevel {
  NORMAL,
  WARNING,
  ALERT
};

RiskLevel currentRiskLevel = NORMAL;

bool flapIsOpen = false;


// ------------------------------------------------------ GAS BASELINE --------

// Short warm-up for initial testing
const unsigned long WARMUP_TIME = 60000;

// Number of readings used for the baseline
const int BASELINE_SAMPLES = 6;

unsigned long startTime = 0;

float gasBaseline = 0;
float gasSum = 0;

int baselineCount = 0;
bool baselineReady = false;



// -------- SENSOR INITIALIZATION --------

void initializeBME680() {
  if (!bme.begin()) {
    Serial.println("ERROR: BME680 not detected!");
    while (1) {
      delay(1000);
    }
  }

  bme.setTemperatureOversampling(BME680_OS_8X);
  bme.setHumidityOversampling(BME680_OS_2X);
  bme.setPressureOversampling(BME680_OS_4X);
  bme.setIIRFilterSize(BME680_FILTER_SIZE_3);
  bme.setGasHeater(320, 150);

  Serial.println("BME680 initialized successfully!");
}


// -------- SENSOR ACQUISITION --------

bool readBME680() {

  unsigned long endTime = bme.beginReading();

  if (endTime == 0) {
    Serial.println("ERROR: Could not start measurement.");
    return false;
  }

  if (!bme.endReading()) {
    Serial.println("ERROR: Could not complete measurement.");
    return false;
  }

  temperature = bme.temperature;
  humidity = bme.humidity;
  pressure = bme.pressure / 100.0;
  gasResistance = bme.gas_resistance / 1000.0;

  if (gasResistance <= 0) {
    Serial.println("ERROR: Invalid gas resistance.");
    return false;
  }

  return true;
}


// -------- GAS BASELINE CALIBRATION --------

void updateGasBaseline() {

  // Wait for the initial warm-up period
  if (millis() - startTime < WARMUP_TIME) {
    Serial.println("Gas sensor warming up...");
    return;
  }

  // Collect reference measurements
  if (!baselineReady) {

    gasSum += gasResistance;
    baselineCount++;

    Serial.print("Baseline calibration: ");
    Serial.print(baselineCount);
    Serial.print("/");
    Serial.println(BASELINE_SAMPLES);

    if (baselineCount >= BASELINE_SAMPLES) {

      gasBaseline = gasSum / BASELINE_SAMPLES;
      baselineReady = true;

      Serial.print("Gas baseline established: ");
      Serial.print(gasBaseline);
      Serial.println(" kOhms");
    }
  }
}




// -------- INDIVIDUAL SCORING --------

int calculateTemperatureScore(float temp) {
  if (temp >= 18 && temp <= 26) {
    return 10;  // Normal
  }
  else if (temp >= 16 && temp <= 30) {
    return 50;  // Warning
  }
  else {
    return 100; // Alert
  }
}

int calculateHumidityScore(float hum) {
  if (hum >= 30 && hum <= 50) {
    return 10;  // Normal
  }
  else if (hum >= 20 && hum <= 60) {
    return 50;  // Warning
  }
  else {
    return 100; // Alert
  }
}


int calculateGasScore(float gas) {

  float relativeGas = gas / gasBaseline;

  if (relativeGas >= 0.80) {
    return 10;
  }
  else if (relativeGas >= 0.60) {
    return 50;
  }
  else {
    return 100;
  }
}


// ------------------------------------------------------------- COMBINED RISK SCORE --------

void calculateScores() {

  temperatureScore = calculateTemperatureScore(temperature);
  humidityScore = calculateHumidityScore(humidity);
  gasScore = calculateGasScore(gasResistance);

  riskScore = (temperatureScore +
               humidityScore +
               gasScore) / 3.0;
}

void updateMovingAverage() {

  // Store the newest risk score
  riskHistory[historyIndex] = riskScore;

  // Move to the next position
  historyIndex = (historyIndex + 1) % WINDOW_SIZE;

  // Count valid measurements
  if (historyCount < WINDOW_SIZE) {
    historyCount++;
  }

  // Calculate the average
  float sum = 0;

  for (int i = 0; i < historyCount; i++) {
    sum += riskHistory[i];
  }

  averageRiskScore = sum / historyCount;
}

// --------------------------------------------------------- RISK CLASSIFICATION --------

void determineRiskLevel() {

  if (averageRiskScore < 30) {
    currentRiskLevel = NORMAL;
  }
  else if (averageRiskScore < 60) {
    currentRiskLevel = WARNING;
  }
  else {
    currentRiskLevel = ALERT;
  }
}

// ----------------------------------------------------------- SERVO CONTROL --------

void controlServo() {

  bool shouldOpen = (currentRiskLevel == ALERT);

  // Only move the servo when its desired state changes
  if (shouldOpen != flapIsOpen) {

    if (shouldOpen) {
      flapServo.write(SERVO_OPEN);
      Serial.println("ACTION: Opening ventilation flap");
    }
    else {
      flapServo.write(SERVO_CLOSED);
      Serial.println("ACTION: Closing ventilation flap");
    }

    flapIsOpen = shouldOpen;
  }
}


// -------- ---------------------------------------------- SERIAL MONITOR DISPLAY --------

void displayResults() {

  delay(10000);
  Serial.println("\n------ BME680 MEASUREMENTS ------");

  Serial.print("Temperature: ");
  Serial.print(temperature);
  Serial.println(" C");

  Serial.print("Humidity: ");
  Serial.print(humidity);
  Serial.println(" %");

  Serial.print("Gas resistance: ");
  Serial.print(gasResistance);
  Serial.println(" kOhms");

  if (!baselineReady) {
    Serial.println("Waiting for gas calibration...");
    return;
  }

  Serial.println("\n------ INDIVIDUAL SCORES ------");

  Serial.print("Temperature score: ");
  Serial.println(temperatureScore);

  Serial.print("Humidity score: ");
  Serial.println(humidityScore);

  Serial.print("Gas score: ");
  Serial.println(gasScore);

  Serial.println("\n------ COMBINED RISK ------");

  Serial.print("Risk score: ");
  Serial.println(riskScore);

  Serial.println("-------------------------------");

  Serial.print("Moving average: ");
  Serial.println(averageRiskScore);

  Serial.print("Measurements in window: ");
  Serial.print(historyCount);
  Serial.print("/");
  Serial.println(WINDOW_SIZE);

  Serial.print("Final score: ");
  Serial.println(averageRiskScore);


  Serial.print("Risk level: ");
  switch (currentRiskLevel) {

    case NORMAL:
      Serial.println("NORMAL");
      break;

    case WARNING:
      Serial.println("WARNING");
      break;

    case ALERT:
      Serial.println("ALERT");
      break;
  }

  Serial.print("Flap position: ");
  Serial.println(flapIsOpen ? "OPEN" : "CLOSED");

}




// -------- SETUP --------

void setup() {

  Serial.begin(115200);
  delay(2000);

  initializeBME680();

  // Initialize servo
  flapServo.setPeriodHertz(50);
  flapServo.attach(SERVO_PIN, 500, 2400);

  // Start with flap closed
  flapServo.write(SERVO_CLOSED);

  startTime = millis();
}

// -------- MAIN LOOP --------

void loop() {

  if (readBME680()) {

    updateGasBaseline();

    if (baselineReady) 
    {
      calculateScores();
      updateMovingAverage();
      determineRiskLevel();

      currentRiskLevel = ALERT; // TEST ONLY // <----------------------------- A CHANGER TEST

      controlServo();
    }

    displayResults();
  }

  delay(10000);
}