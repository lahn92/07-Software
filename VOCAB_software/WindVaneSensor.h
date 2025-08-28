#ifndef WINDVANESENSOR_H
#define WINDVANESENSOR_H

#include <Arduino.h>

int readWindVaneSensor(unsigned long currentMillis, bool debugMode);
int getWindRelativeDirection(int sensorValue, int margin);

#endif
