#include "BatteryLevel.h"

// Variables for moving average
float readings[numReadings];
int readIndex = 0;
float total = 0;
float batAverage = 0;

// Standard deviation calculation
float stdDev = 0;

// Timing for button debounce
unsigned long buttonPressMillis = 0;

// Button state variables
bool lastButtonState = LOW;
bool buttonState = LOW;
bool displayBatteryLevel = false;
bool startupDisplay = true;

// Debugging flag
bool debugEnabled = false;

void setupBatteryLevel() {
    Serial.begin(9600);
    pinMode(PC_13, INPUT);
    for (int i = 0; i < numReadings; i++) {
        readings[i] = 0;
    }

    // Start displaying battery level for 15 seconds on startup
    displayBatteryLevel = true;
}

void loopBatteryLevel() {
    handleSerialInput();  // Handle serial input for debugging commands
    unsigned long currentMillis = millis();

    // Calculate moving average and standard deviation
    total = total - readings[readIndex];
    readings[readIndex] = analogRead(analogPin) * conversionFactor - 0.1 - 0.06;
    total = total + readings[readIndex];
    readIndex = (readIndex + 1) % numReadings;
    batAverage = total / numReadings;

    float sum = 0;
    for (int i = 0; i < numReadings; i++) {
        sum += sq(readings[i] - batAverage);
    }
    stdDev = sqrt(sum / numReadings);

    // Check button state
    bool reading = digitalRead(PC_13);

    if (reading != lastButtonState && (currentMillis - buttonPressMillis) > debounceTime) {
        buttonPressMillis = currentMillis;
        if (reading == HIGH) {
            displayBatteryLevel = true;
        }
    }

    lastButtonState = reading;

    // Serial output
    if (debugEnabled) {
        Serial.print("Voltage: ");
        Serial.print((analogRead(analogPin) * conversionFactor - 0.1));
        Serial.print(" V, Voltage avg: ");
        Serial.print(batAverage);
        Serial.print(" V, StdDev: ");
        Serial.println(stdDev);
    }

    delay(100); // Small delay to stabilize readings
}

void enableDebug() {
    debugEnabled = true;
}

void disableDebug() {
    debugEnabled = false;
}

void handleSerialInput() {
    if (Serial.available() > 0) {
        String command = Serial.readStringUntil('\n');
        command.trim();

        if (command.equalsIgnoreCase("DEBUG BATTERY LEVEL ON")) {
            enableDebug();
            Serial.println("Battery level debugging enabled.");
        } else if (command.equalsIgnoreCase("DEBUG BATTERY LEVEL OFF")) {
            disableDebug();
            Serial.println("Battery level debugging disabled.");
        }
    }
}
