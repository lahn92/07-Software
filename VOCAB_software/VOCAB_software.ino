#include <Arduino.h>
#include "mbed.h"
#include "rtos.h"
#include "platform/Callback.h"
#include "StateMachine.h"
#include "MotorControl.h"
#include "GNSSHandler.h"
#include "WindVaneSensor.h"
#include "Haversine.h"
#include "WaterSensor.h"
#include "Anemometer.h"
#include "SatelliteModem.h"
#include "AnemometerLogger.h"
#include "BatteryLevel.h"

using namespace rtos;
using namespace mbed;

// Pin definitions
const int ledPin = 39;         // LED pin
const int anemometerPin = A3;  // Anemometer pin
const int lightPin = 51;       // LED pin
const int allowSamplePin1 = 13;
const int allowSamplePin2 = 12;

// Timing for LED pattern
const unsigned long onTime = 750;        // 0.75 seconds
const unsigned long offTime = 1250;      // 1.25 seconds
const unsigned long longOnTime = 11250;  // 11.25 seconds

// Objects
WaterSensor waterSensor(A0, A1);
Anemometer anemometer(anemometerPin);                          // Anemometer on A3
AnemometerLogger anemometerLogger(ledPin, anemometer, 60000);  // Logger object, 60000 ms = 1 minute
unsigned long lastWindVaneUpdate = 0;
const unsigned long windVaneInterval = 200;
bool serialOutputEnabledWindVane = true;
bool debugAnemometer = false;  // Debug mode for anemometer
bool debugVindvane = false;    // Debug mode for wind vane
const unsigned long satCheckInterval = 30000;
bool startMSGsent = true;
unsigned long lastSatCheck = 0;
const unsigned long satUpdateInterval = 21600000;  // 6 hours update msg timer
const unsigned long serialinterval = 5000;
unsigned long lastSerialCheck = 0;
unsigned long lastUpdateSent = 0;
double satSavedLat = 0;
double satSavedLon = 0;

// Custom task timer
const unsigned long customTaskInterval = 2000;  // 2 seconds
unsigned long lastCustomTaskTime = 0;

Thread anemometerThread;
Thread batteryThread;
Thread ledThread;

void AnemometerTask() {
  while (true) {
    anemometer.update();
    ThisThread::sleep_for(10);
  }
}

void BatteryTask() {
  while (true) {
    loopBatteryLevel();
    ThisThread::sleep_for(80);
  }
}

void LEDTask() {
  pinMode(lightPin, OUTPUT);
  while (true) {
    for (int i = 0; i < 5; i++) {
      digitalWrite(lightPin, LOW);
      ThisThread::sleep_for(onTime);
      digitalWrite(lightPin, HIGH);
      ThisThread::sleep_for(offTime);
    }

    digitalWrite(lightPin, LOW);
    ThisThread::sleep_for(longOnTime);
    digitalWrite(lightPin, HIGH);
  }
}



void setup() {
  setupMotorControl();
  delay(3000);
  setThrust(0, 0);
  setupGNSS();
  satelliteModem.setup();
  Serial.begin(115200);
  anemometer.setup();
  printCurrentState();

  anemometerThread.start(callback(AnemometerTask));
  batteryThread.start(callback(BatteryTask));
  ledThread.start(callback(LEDTask));
}

void loop() {
  static unsigned long prevLoopTime = 0;
  unsigned long loopStart = millis();
  unsigned long currentMillis = loopStart;

  if (currentMillis - lastSerialCheck >= serialinterval) {
    Serial.println("running");
    lastSerialCheck = currentMillis;
  }

  unsigned long t0 = millis();
  checkSerialCommands();
  checkStateTransition();
  updateStateMachine(currentMillis);
  printCurrentStatePeriodically(currentMillis);

  bool waterDetected = waterSensor.check(debugWater);
  if (waterDetected) {
    Serial.println("Water detected! Sending message...");
    satelliteModem.sendWaterDetectionMessage();
  }

  if (currentMillis - lastWindVaneUpdate >= windVaneInterval) {
    readWindVaneSensor(currentMillis, debugVindvane);
    lastWindVaneUpdate = currentMillis;
  }

  if (currentMillis - lastSatCheck >= satCheckInterval && !startMSGsent) {
    Serial.println("trying to send start msg");
    myGNSS.getFixType();
    satSavedLat = myGNSS.getLatitude() / 10000000.0;
    satSavedLon = myGNSS.getLongitude() / 10000000.0;
    if (satelliteModem.sendMissionStartMessage(satSavedLat, satSavedLon)) {
      Serial.println("true");
      startMSGsent = true;
    } else {
      Serial.println("not sent");
    }
    lastSatCheck = currentMillis;
  }

  if (currentMillis - lastSatCheck >= satCheckInterval && currentMillis - lastUpdateSent >= satUpdateInterval && startMSGsent) {
    Serial.println("trying to send update msg");
    myGNSS.getFixType();
    satSavedLat = myGNSS.getLatitude() / 10000000.0;
    satSavedLon = myGNSS.getLongitude() / 10000000.0;
    if (satelliteModem.sendMissionUpdateMessage(satSavedLat, satSavedLon)) {
      Serial.println("true");
      lastSatCheck = currentMillis;
      lastUpdateSent = currentMillis;
    } else {
      Serial.println("not sent");
      lastSatCheck = currentMillis;
    }
  }

  // ---- Custom 2-second task execution ----
  /*if (currentMillis - lastCustomTaskTime >= customTaskInterval) {
    byte fixType = myGNSS.getFixType();
    Serial.print(F(" Fix: "));
    if (fixType == 0) Serial.print(F("No fix"));
    else if (fixType == 1) Serial.print(F("Dead reckoning"));
    else if (fixType == 2) Serial.print(F("2D"));
    else if (fixType == 3) Serial.print(F("3D"));
    else if (fixType == 4) Serial.print(F("GNSS + Dead reckoning"));
    else if (fixType == 5) Serial.print(F("Time only"));

    byte RTK = myGNSS.getCarrierSolutionType();
    Serial.print(" RTK: ");
    Serial.print(RTK);
    if (RTK == 0) Serial.print(F(" (No solution)"));
    else if (RTK == 1) Serial.print(F(" (High precision floating fix)"));
    else if (RTK == 2) Serial.print(F(" (High precision fix)"));

    Serial.println();
    lastCustomTaskTime = currentMillis;
  }
*/
  unsigned long loopEnd = millis();
  unsigned long loopTime = loopEnd - loopStart;
  //Serial.print("Loop time: ");
  //Serial.print(loopTime);
  //Serial.println(" ms");
}
