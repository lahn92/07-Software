#include "SatelliteModem.h"
#include <Arduino.h>
#include "StateMachine.h"
#include "GNSSHandler.h"
#include "BatteryLevel.h"

#define IridiumSerial Serial2
#define DIAGNOSTICS false // Change this to see diagnostics

SatelliteModem::SatelliteModem() : modem(IridiumSerial, -1, 53), lastSendTime(0) {} 

void SatelliteModem::setup() {
    int signalQuality = -1;
    int err;

    // Start the serial port connected to the satellite modem
    IridiumSerial.begin(19200);

    // Begin satellite modem operation
    Serial.println("Starting modem...");
    err = modem.begin();
    if (err != ISBD_SUCCESS) {
        Serial.print("Begin failed: error ");
        Serial.println(err);
        if (err == ISBD_NO_MODEM_DETECTED)
            Serial.println("No modem detected: check wiring.");
        return;
    }

    // Example: Print the firmware revision
    char version[12];
    err = modem.getFirmwareVersion(version, sizeof(version));
    if (err != ISBD_SUCCESS) {
        Serial.print("FirmwareVersion failed: error ");
        Serial.println(err);
        return;
    }
    Serial.print("Firmware Version is ");
    Serial.print(version);
    Serial.println(".");

    // Example: Test the signal quality.
    // This returns a number between 0 and 5.
    // 2 or better is preferred.
    err = modem.getSignalQuality(signalQuality);
    if (err != ISBD_SUCCESS) {
        Serial.print("SignalQuality failed: error ");
        Serial.println(err);
        return;
    }

    Serial.print("On a scale of 0 to 5, signal quality is currently ");
    Serial.print(signalQuality);
    Serial.println(".");
}

void SatelliteModem::sendMissionCompleteMessage(double latitude, double longitude) {
    if (!canSendMessage()) return;

    String message = "MISSION COMPLETE, LARS INITIATED, COORDS: LAT:" + String(latitude, 6) + ", LON: " + String(longitude, 6);

    Serial.print("Latitude to send: ");
    Serial.println(latitude, 6);
    Serial.print("Longitude to send: ");
    Serial.println(longitude, 6);
    Serial.print("Formatted message: ");
    Serial.println(message); // Check if the message is formatted correctly

    int err = modem.sendSBDText(message.c_str());
    if (err != ISBD_SUCCESS) {
        Serial.print("sendSBDText failed: error ");
        Serial.println(err);
        if (err == ISBD_SENDRECEIVE_TIMEOUT)
            Serial.println("Try again with a better view of the sky.");
    } else {
        Serial.println("Hey, it worked!");
        lastSendTime = millis();
    }
        Serial.println(F("Clearing the MO buffer (just in case)."));
    err = modem.clearBuffers(ISBD_CLEAR_MO); // Clear MO buffer
    if (err != ISBD_SUCCESS)
    {
      Serial.print(F("clearBuffers failed: error "));
      Serial.println(err);
      return;
    }
}

void SatelliteModem::sendWaterDetectionMessage() {
    if (!canSendMessage()) return;

    String message = "WATER DETECTION ALERT! Possible water leakage detected.";

    Serial.println("Sending water detection alert...*********************************");

    int err = modem.sendSBDText(message.c_str());
    if (err != ISBD_SUCCESS) {
        Serial.print("sendSBDText failed: error ");
        Serial.println(err);
        if (err == ISBD_SENDRECEIVE_TIMEOUT)
            Serial.println("Try again with a better view of the sky.");
    } else {
        Serial.println("Water detection alert sent successfully!");
        lastSendTime = millis();
    }
        Serial.println(F("Clearing the MO buffer (just in case)."));
    err = modem.clearBuffers(ISBD_CLEAR_MO); // Clear MO buffer
    if (err != ISBD_SUCCESS)
    {
      Serial.print(F("clearBuffers failed: error "));
      Serial.println(err);
      return;
    }
}

bool SatelliteModem::sendMissionStartMessage(double latitude, double longitude) {
    //if (!canSendMessage()) return false;

    String message = "Start Lat" + String(latitude, 6) + "LON" + String(longitude, 6) + "Bat" + String(batAverage, 2) + "V";

    Serial.println("Sending mission start message...");

    int err = modem.sendSBDText(message.c_str());
    if (err != ISBD_SUCCESS) {
        Serial.print("sendSBDText failed: error ");
        Serial.println(err);
        if (err == ISBD_SENDRECEIVE_TIMEOUT)
            Serial.println("Try again with a better view of the sky.");
            return false;
    }
    else {
        Serial.println("Mission start message sent successfully!");
        lastSendTime = millis();
        Serial.println(F("Clearing the MO buffer (just in case)."));
        err = modem.clearBuffers(ISBD_CLEAR_MO); // Clear MO buffer
    
        if (err != ISBD_SUCCESS){
          Serial.print(F("clearBuffers failed: error "));
          Serial.println(err);
        }
        return true;
    }
}

bool SatelliteModem::sendMissionUpdateMessage(double latitude, double longitude) {
    //if (!canSendMessage()) return false;

    String message = "Update Lat" + String(latitude, 6) + "LON" + String(longitude, 6) + "Bat" + String(batAverage, 2) + "V";

    Serial.println("Sending mission update message...");

    int err = modem.sendSBDText(message.c_str());
    if (err != ISBD_SUCCESS) {
        Serial.print("sendSBDText failed: error ");
        Serial.println(err);
        if (err == ISBD_SENDRECEIVE_TIMEOUT)
            Serial.println("Try again with a better view of the sky.");
            return false;
    }
    else {
        Serial.println("Mission update message sent successfully!");
        lastSendTime = millis();
        Serial.println(F("Clearing the MO buffer (just in case)."));
        err = modem.clearBuffers(ISBD_CLEAR_MO); // Clear MO buffer
    
        if (err != ISBD_SUCCESS){
          Serial.print(F("clearBuffers failed: error "));
          Serial.println(err);
        }
        return true;
    }

}

//modem.hasRingAsserted()
void SatelliteModem::checkRingAndRespond() {
    // Check if the RING pin is asserted
    if (modem.hasRingAsserted()) {
        Serial.println("RING detected! Checking for incoming messages...");

        // Retrieve the incoming message
        uint8_t buffer[200];
        size_t bufferSize = sizeof(buffer);

        int err = modem.sendReceiveSBDText(NULL, buffer, bufferSize);
        if (err != ISBD_SUCCESS) {
            Serial.print("sendReceiveSBDText failed: error ");
            Serial.println(err);
            return;
        }

        // Null-terminate the message for safety
        buffer[bufferSize - 1] = '\0';

        Serial.print("Received message: ");
        Serial.println((char*)buffer);  // Cast the buffer to a char pointer and print it as a string


        // Check if the message contains "status"
        String message = String((char*)buffer);  // Cast the buffer to a char pointer
        if (message.indexOf("status") >= 0) {

            myGNSS.getFixType();

            // Compose the response
            String response = "STATUS: lat:" + String(myGNSS.getLatitude()/10000000.0, 3) + " lon:" + String(myGNSS.getLongitude()/10000000.0, 3) + ", BAT: " + String(batAverage, 2) + "V";

            Serial.print("Sending response: ");
            Serial.println(response);

            // Send the response
            err = modem.sendSBDText(response.c_str());
            if (err != ISBD_SUCCESS) {
                Serial.print("sendSBDText failed: error ");
                Serial.println(err);
            } else {
                Serial.println("Response sent successfully!");
            }
        }
    }
      Serial.println("no ring detected");
}

bool SatelliteModem::canSendMessage() {
    if (millis() - lastSendTime >= interval){
      Serial.println("sending possible");
      Serial.println(lastSendTime);
      return true;
    }
    else{
      Serial.println("sending not possible");
      Serial.println(lastSendTime);
      return false;
    }
}

#if DIAGNOSTICS
void ISBDConsoleCallback(IridiumSBD *device, char c) {
    Serial.write(c);
}

void ISBDDiagsCallback(IridiumSBD *device, char c) {
    Serial.write(c);
}
#endif
