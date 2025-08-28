#include <Arduino.h>
#include "MotorControl.h"
#include "StateMachine.h"

Servo escLeft;
Servo escRight;
const int throttlePinLeft = 6;
const int throttlePinRight = 5;

int currentThrottleLeft = 1500;
int currentThrottleRight = 1500;

bool invertLeft = true;    // Set to true to invert left motor direction
bool invertRight = false;  // Set to true to invert right motor direction

const unsigned long rampInterval = 50;
const int throttleIncrement = 100;

unsigned long lastMillis = 0;
unsigned long lastSignalTimeLeft = 0;
unsigned long lastSignalTimeRight = 0;
const unsigned long signalTimeout = 10000;

void setupMotorControl() {
  escLeft.attach(throttlePinLeft);
  escRight.attach(throttlePinRight);
}

void driveRobot() {
  unsigned long rawLeftRight = pulseIn(3, HIGH, 25000);
  unsigned long rawForwardBackward = pulseIn(2, HIGH, 25000);

  if (rawLeftRight == 0) rawLeftRight = 1500;
  if (rawForwardBackward == 0) rawForwardBackward = 1500;

  const float alpha = 0.05;
  static float filteredLeftRight = 1500;
  static float filteredForwardBackward = 1500;
  filteredLeftRight = alpha * rawLeftRight + (1 - alpha) * filteredLeftRight;
  filteredForwardBackward = alpha * rawForwardBackward + (1 - alpha) * filteredForwardBackward;

  const int MIN_PWM = 995;
  const int MAX_PWM = 1995;

  int thrust = map(filteredForwardBackward, MIN_PWM, MAX_PWM, -100, 100);
  int turn = map(filteredLeftRight, MIN_PWM, MAX_PWM, -100, 100);

  int leftThrust = thrust + turn;
  int rightThrust = thrust - turn;

  leftThrust = constrain(leftThrust, -100, 100);
  rightThrust = constrain(rightThrust, -100, 100);

  setThrust(leftThrust, rightThrust);

  if (leftThrust != 0) lastSignalTimeLeft = millis();
  if (rightThrust != 0) lastSignalTimeRight = millis();

  if (debugThrust) {
    Serial.print("Left Thrust: ");
    Serial.print(leftThrust);
    Serial.print(", Right Thrust: ");
    Serial.println(rightThrust);
  }
}

void setThrust(int leftThrust, int rightThrust) {

  //Serial.print("Requested Left: ");
  //Serial.print(leftThrust);
  //Serial.print(" Right: ");
  //Serial.println(rightThrust);

  if (abs(leftThrust) <= 2) leftThrust = 0;
  if (abs(rightThrust) <= 2) rightThrust = 0;



  if (invertLeft) leftThrust = -leftThrust;
  if (invertRight) rightThrust = -rightThrust;

  int targetThrottleLeft = map(leftThrust, -100, 100, 1410, 1610);
  int targetThrottleRight = map(rightThrust, -100, 100, 1410, 1610);

  unsigned long currentMillis = millis();
  if (currentMillis - lastMillis >= rampInterval) {
    // Smooth ramping
    if (abs(currentThrottleLeft - targetThrottleLeft) <= throttleIncrement)
      currentThrottleLeft = targetThrottleLeft;
    else
      currentThrottleLeft += (currentThrottleLeft < targetThrottleLeft) ? throttleIncrement : -throttleIncrement;

    if (abs(currentThrottleRight - targetThrottleRight) <= throttleIncrement)
      currentThrottleRight = targetThrottleRight;
    else
      currentThrottleRight += (currentThrottleRight < targetThrottleRight) ? throttleIncrement : -throttleIncrement;

    escLeft.writeMicroseconds(currentThrottleLeft);
    escRight.writeMicroseconds(currentThrottleRight);
    lastMillis = currentMillis;
  }

  if (debugThrust) {
    Serial.print("Throttle Left: ");
    Serial.println(currentThrottleLeft);
    Serial.print("Throttle Right: ");
    Serial.println(currentThrottleRight);
  }
}

bool isControllerConnected() {
  static int disconnectCounter = 0;
  unsigned long timeout = 30000;

  unsigned long signalLeft = pulseIn(2, HIGH, timeout);
  unsigned long signalRight = pulseIn(3, HIGH, timeout);

  if (signalLeft == 0 || signalRight == 0) {
    disconnectCounter++;
  } else {
    disconnectCounter = 0;
  }

  return disconnectCounter < 5;
}
