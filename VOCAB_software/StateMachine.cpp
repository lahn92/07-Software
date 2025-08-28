#include "StateMachine.h"
#include "MotorControl.h"
#include "GNSSHandler.h"
#include "WindVaneSensor.h"
#include "Haversine.h"
#include "SatelliteModem.h"

State currentState = RC_STATE;
POS_SubState posSubState = DRIFTING;
HaversineOutput result;
SFE_UBLOX_GNSS myGNSS;
double relPosHeadingDegrees = 90;
unsigned long lastSignalTime = 0;
unsigned long posStateEnterTime = 0;

const int allowSamplePin1 = 13;
const int allowSamplePin2 = 12;

unsigned long rcStateEnterTime = 0;
const unsigned long rcOverrideDuration = 3000; // Prevent automatic failsafe for 3 seconds


double savedLat = 0;
double savedLon = 0;
bool hasSaved = false;
unsigned long saveTime = 0;
bool waitForStabilization = false;

bool debugThrust = false;
bool debugGNSS = false;
bool debugState = false;
bool debugWater = false;

SatelliteModem satelliteModem;  // Initialize satelliteModem

extern Anemometer anemometer;  // Declare anemometer as external
extern bool debugAnemometer;   // Declare debugAnemometer as external
extern bool debugVindvane;     // Declare debugVindvane as external


void printCurrentState() {
  switch (currentState) {
    case RC_STATE:
      Serial.println("Current State: RC");
      break;
    case POS_STATE:
      Serial.println("Current State: POS");
      break;
    case LARS_STATE:
      Serial.println("Current State: LARS");
      break;
  }
  printPosSubState();
}

void printPosSubState() {
  switch (posSubState) {
    case DRIFTING:
      Serial.println("POS SubState: DRIFTING");
      break;
    case ALIGNMENT:
      Serial.println("POS SubState: ALIGNMENT");
      break;
    case RETURN_HOME:
      Serial.println("POS SubState: RETURN_HOME");
      break;
  }
}

void checkStateTransition() {
    unsigned long duration = pulseIn(4, HIGH, 25000);  // CH4, 25ms timeout
    unsigned long currentMillis = millis();


    // === Switch to RC_STATE if CH4 pulse is low and not already in RC
    if (duration >= 800 && duration <= 1000 && currentState != RC_STATE) {
        currentState = RC_STATE;
        posSubState = DRIFTING;
        rcStateEnterTime = millis();  // Record when we entered RC
        printCurrentState();
        return;
    }

    // === Switch to POS_STATE if CH4 pulse is high and not already in POS
    if (duration >= 1800 && duration <= 2100 && currentState != POS_STATE) {
        if (currentState == RC_STATE && myGNSS.getFixType() > 0) {
            saveCoordinates();
        }
        currentState = POS_STATE;
        posStateEnterTime = millis();
        printCurrentState();
        return;
    }

    // === Failsafe: no pulse detected on CH4, and signal timeout (only after RC override period)
    if (currentState == RC_STATE && duration == 0 && millis() - lastSignalTime > 1000 && millis() - rcStateEnterTime > rcOverrideDuration) {
        Serial.println("Failsafe: RC signal lost, switching to POS_STATE");
        currentState = POS_STATE;
        posStateEnterTime = millis();
        saveCoordinates();
        printCurrentState();
        return;
    }

    // === POS_STATE -> LARS_STATE transition based on time elapsed
    if (currentState == POS_STATE && millis() - posStateEnterTime >= 300000000) {
        currentState = LARS_STATE;
        posSubState = DRIFTING;

        double latestLat = myGNSS.getLatitude() / 10000000.0;
        double latestLon = myGNSS.getLongitude() / 10000000.0;

        Serial.println("About to send mission complete message **************************************************");
        satelliteModem.sendMissionCompleteMessage(latestLat, latestLon);
        printCurrentState();

        pinMode(allowSamplePin1, OUTPUT);
        pinMode(allowSamplePin2, OUTPUT);
        digitalWrite(allowSamplePin1, LOW);
        digitalWrite(allowSamplePin2, LOW);
    }

    if (debugState) {
        Serial.print("Debug - State: ");
        Serial.print(currentState);
        Serial.print(", SubState: ");
        Serial.println(posSubState);
    }

}



void updateStateMachine(unsigned long currentMillis) {
  static unsigned long lastGnssCheck = 0;
  const unsigned long gnssInterval = 200;  // ms

  switch (currentState) {
    case RC_STATE:
      driveRobot();
      if (!isControllerConnected()) {
        Serial.println("Failsafe: RC signal lost, switching to POS_STATE");
        currentState = POS_STATE;
        posStateEnterTime = millis();
        saveCoordinates();
        printCurrentState();
      }
      break;

    case POS_STATE:
      readWindVaneSensor(currentMillis, debugVindvane);

      if (currentMillis - lastGnssCheck >= gnssInterval) {
        myGNSS.checkUblox();
        myGNSS.checkCallbacks();
        lastGnssCheck = currentMillis;
      }

      printLatLonSpeed();
      updatePosStateMachine(result);
      break;

    case LARS_STATE:
      // Add behavior for LARS state if required
      break;
  }
}


// Helper function to compute signed smallest angular difference
int angleDiff(int target, int current) {
  int diff = (target - current + 360) % 360;
  if (diff > 180) diff -= 360;
  return diff;
}

void safeSetThrust(int left, int right) {
  if (relPosHeadingDegrees != -1) {
    setThrust(left, right);
  } else {
    setThrust(0, 0);
  }
}

void updatePosStateMachine(HaversineOutput result) {
  int diff = angleDiff(result.bearing, relPosHeadingDegrees);

  switch (posSubState) {
    case DRIFTING:
      setThrust(0, 0);
      if (result.distance > 12) {
        posSubState = ALIGNMENT;
      }
      break;

    case ALIGNMENT:
      if (abs(diff) <= 60) {
        posSubState = RETURN_HOME;
        safeSetThrust(0, 0);
        Serial.println("0,0");
      } else if (diff > 0) {
        safeSetThrust(23, -23); // turning right
        Serial.println("right");
      } else {
        safeSetThrust(-23, 23); // turning left
        Serial.println("left");
      }
      break;

    case RETURN_HOME:
      if (abs(diff) <= 15) {
        safeSetThrust(30, 30); // forward
        Serial.println("forward");
      } else if (diff > 0) {
        safeSetThrust(45, 25); // forward and right
        Serial.println("for and right");
      } else {
        safeSetThrust(25, 45); // forward and left
        Serial.println("for and left");
      }

      if (result.distance <= 3) {
        posSubState = DRIFTING;
      }
      break;
  }

  printPosSubState();
}



void printCurrentStatePeriodically(unsigned long currentMillis) {
  static unsigned long lastMillisPrint = 0;
  if (currentMillis - lastMillisPrint >= 2000) {
    printCurrentState();
    lastMillisPrint = currentMillis;
  }

  if (debugState) {
    Serial.print("Debug - Periodic State: ");
    Serial.print(currentState);
    Serial.print(", SubState: ");
    Serial.println(posSubState);
  }
}

void checkSerialCommands() {
  if (Serial.available() > 0) {
    String command = Serial.readStringUntil('\n');
    command.trim();
    if (command == "RC" && currentState != RC_STATE) {
      currentState = RC_STATE;
      posSubState = DRIFTING;  // Ensure posSubState is set to DRIFTING
    } else if (command == "POS" && currentState != POS_STATE) {
      if (currentState == RC_STATE && myGNSS.getFixType()) {
        saveCoordinates();  // Save coordinates before transitioning to POS_STATE
      }
      currentState = POS_STATE;
      posStateEnterTime = millis();
    } else if (command == "LARS" && currentState != LARS_STATE) {
      currentState = LARS_STATE;
      posSubState = DRIFTING;
    } else if (command == "DEBUG THRUST ON") {
      debugThrust = true;
      Serial.println("Thrust debug mode enabled");
    } else if (command == "DEBUG THRUST OFF") {
      debugThrust = false;
      Serial.println("Thrust debug mode disabled");
    } else if (command == "DEBUG GNSS ON") {
      debugGNSS = true;
      Serial.println("GNSS debug mode enabled");
    } else if (command == "DEBUG GNSS OFF") {
      debugGNSS = false;
      Serial.println("GNSS debug mode disabled");
    } else if (command == "DEBUG STATE ON") {
      debugState = true;
      Serial.println("State debug mode enabled");
    } else if (command == "DEBUG STATE OFF") {
      debugState = false;
      Serial.println("State debug mode disabled");
    } else if (command == "DEBUG WATER ON") {
      debugWater = true;
      Serial.println("Water sensor debug mode enabled");
    } else if (command == "DEBUG WATER OFF") {
      debugWater = false;
      Serial.println("Water sensor debug mode disabled");
    } else if (command == "DEBUG ANEMOMETER ON") {
      debugAnemometer = true;
      anemometer.setDebug(true);
      Serial.println("Anemometer debug mode enabled");
    } else if (command == "DEBUG ANEMOMETER OFF") {
      debugAnemometer = false;
      anemometer.setDebug(false);
      Serial.println("Anemometer debug mode disabled");
    } else if (command == "DEBUG VINDVANE ON") {
      debugVindvane = true;
      Serial.println("Wind vane sensor debug mode enabled");
    } else if (command == "DEBUG VINDVANE OFF") {
      debugVindvane = false;
      Serial.println("Wind vane sensor debug mode disabled");
    } else if (command.startsWith("(") && command.endsWith(")")) {
      command = command.substring(1, command.length() - 1);
      int firstComma = command.indexOf(',');
      int secondComma = command.lastIndexOf(',');
      if (firstComma > 0 && secondComma > firstComma) {
        result.distance = command.substring(0, firstComma).toDouble();
        result.bearing = command.substring(firstComma + 1, secondComma).toDouble();
        relPosHeadingDegrees = command.substring(secondComma + 1).toDouble();
        Serial.print("Distance: ");
        Serial.print(result.distance);
        Serial.print(", Bearing: ");
        Serial.print(result.bearing);
        Serial.print(", Heading: ");
        Serial.println(relPosHeadingDegrees);
      } else {
        Serial.println("Invalid command format. Use (D,B,R)");
      }
    } else {
      Serial.println("Invalid command");
    }
    printCurrentState();
  }
}