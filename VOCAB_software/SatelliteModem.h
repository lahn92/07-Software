#ifndef SATELLITEMODEM_H
#define SATELLITEMODEM_H

#include <IridiumSBD.h>

class SatelliteModem {
public:
    SatelliteModem();
    void setup();
    void sendMissionCompleteMessage(double latitude, double longitude);
    void sendWaterDetectionMessage();
    bool sendMissionStartMessage(double latitude, double longitude);
    bool sendMissionUpdateMessage(double latitude, double longitude);
    void checkRingAndRespond();
//1800000
private:
    IridiumSBD modem;
    const int interval = 1800000; // 30 minutes in milliseconds
    unsigned long lastSendTime;
    bool canSendMessage();
};

#endif
