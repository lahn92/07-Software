#ifndef MOTORCONTROL_H
#define MOTORCONTROL_H

#include <Servo.h>

extern bool debugMode;
extern bool debugThrust;

void setupMotorControl();
void driveRobot();
void setThrust(int leftThrust, int rightThrust);
bool isControllerConnected();

#endif
