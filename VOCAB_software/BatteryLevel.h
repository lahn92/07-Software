#ifndef BATTERY_LEVEL_H
#define BATTERY_LEVEL_H

#include <Arduino.h>

// Define pin constants
const int analogPin = A4;

// Conversion factor
const float conversionFactor = 0.0248;

// Variables for moving average
const int numReadings = 1000;
extern float readings[numReadings];
extern int readIndex;
extern float total;
extern float batAverage;

// Timing for button debounce
extern unsigned long buttonPressMillis;
const long debounceTime = 50;

// Timing for battery level display
extern unsigned long displayMillis;
const long displayDuration = 5000;

// Button state variables
extern bool lastButtonState;
extern bool buttonState;
extern bool displayBatteryLevel;
extern bool startupDisplay;

// Debugging flag
extern bool debugEnabled;

void setupBatteryLevel();
void loopBatteryLevel();
void enableDebug();
void disableDebug();
void handleSerialInput();

#endif // BATTERY_LEVEL_H
