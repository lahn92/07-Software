#include <Arduino.h>
#include "WindVaneSensor.h"
#include "StateMachine.h"

int margin = 50;       // Acceptable margin for noise

int readWindVaneSensor(unsigned long currentMillis, bool debugMode) {
    static unsigned long lastUpdateTime = 0;
    if (currentMillis - lastUpdateTime >= 500) {
        lastUpdateTime = currentMillis;
        int sensorValue = analogRead(A2); // Change from A1 to A2
        int relativeWindDirection = getWindRelativeDirection(sensorValue, margin);
        int trueWindDirection = relPosHeadingDegrees + relativeWindDirection;
            while (trueWindDirection >= 360.0) {
              trueWindDirection -= 360.0;
            }
            while (trueWindDirection < 0.0) {
              trueWindDirection += 360.0;
            }
        if (debugMode) {
            Serial.print("Sensor Value: ");
            Serial.print(sensorValue);
            Serial.print(",Relativ wind direction: ");
            Serial.print(relativeWindDirection);
            Serial.print(",True wind direction: ");
            Serial.println(trueWindDirection);
        }
        return trueWindDirection;
    }
}

int getWindRelativeDirection(int sensorValue, int margin) {
    // Predefined sensor values and corresponding directions
    int sensorValues[] = {970, 870, 760, 400, 80, 140, 240, 580};
    int directions[] = {0, 45, 90, 135, 180, 225, 270, 315};
    const int numDirections = 8; // Total number of predefined directions

    // Compare sensorValue with predefined values within the margin
    for (int i = 0; i < numDirections; i++) {
        if (sensorValue >= sensorValues[i] - margin && sensorValue <= sensorValues[i] + margin) {
            return directions[i]; // Return the matching direction
        }
    }

    return -1; // Return -1 if no match is found (error)
}

