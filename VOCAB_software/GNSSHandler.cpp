#include <Arduino.h>
#include "GNSSHandler.h"
#include "StateMachine.h"
#include "Haversine.h"

void setupGNSS() {
  Wire.begin(); // Initialize I2C communication
  Wire.setClock(400000);
  while (myGNSS.begin() == false) {
    Serial.println(F("u-blox GNSS not detected at default I2C address. Please check wiring. Retrying..."));
  }
  Serial.println(F("u-blox GNSS module connected. Waiting for valid fix..."));
  while (!myGNSS.getFixType()) {
    Serial.print(".");
  }
  Serial.println(F("GNSS fix acquired!"));

  myGNSS.setAutoRELPOSNEDcallbackPtr(&printRELPOSNEDdata);
}

void saveCoordinates() {
  savedLat = myGNSS.getLatitude() / 10000000.0;
  savedLon = myGNSS.getLongitude() / 10000000.0;
  hasSaved = true;
  saveTime = millis();
  waitForStabilization = true;
  Serial.print("Coordinates saved on entering POS_STATE. Lat: ");
  Serial.print(savedLat, 9);
  Serial.print(", Lon: ");
  Serial.println(savedLon, 9);
}


void printRELPOSNEDdata(UBX_NAV_RELPOSNED_data_t *ubxDataStruct) {
  Serial.println();

  // Print relative position length (horizontal baseline)
  double relLength = ((double)ubxDataStruct->relPosLength / 100.0) +
                     ((double)ubxDataStruct->relPosHPLength / 10000.0);
  Serial.print("relPosLength (m): ");
  Serial.println(relLength, 4);

  // Print raw heading
  double rawHeading = (double)ubxDataStruct->relPosHeading / 100000.0;

  // Print flags as raw hex
  uint16_t flags = ubxDataStruct->flags.all;
  Serial.print("RELPOSNED flags: 0x");
  Serial.println(flags, HEX);

  // Print individual flag bits
  Serial.print("relPosValid: ");
  Serial.println(ubxDataStruct->flags.bits.relPosValid);
  Serial.print("relPosHeadingValid: ");
  Serial.println(ubxDataStruct->flags.bits.relPosHeadingValid);
  Serial.print("carrierSolution (carrSoln): ");
  Serial.println(ubxDataStruct->flags.bits.carrSoln);

  // Check if the heading is valid
  if (ubxDataStruct->flags.bits.relPosValid &&
      ubxDataStruct->flags.bits.relPosHeadingValid &&
      ubxDataStruct->flags.bits.carrSoln == 2) {

    // Apply coordinate frame rotation
    relPosHeadingDegrees = rawHeading - 90.0;
    if (relPosHeadingDegrees < 0.0) {
      relPosHeadingDegrees += 360.0;
    }

    Serial.print("Valid relPosHeading (deg): ");
    Serial.println(relPosHeadingDegrees, 4);

  } else {
    relPosHeadingDegrees = -1;  // Mark as invalid
    Serial.println("relPosHeading is NOT valid (RTK not fixed, or heading not available)");
  }
}



void printLatLonSpeed() {
  int32_t latitude = myGNSS.getHighResLatitude();
  int8_t latitudeHp = myGNSS.getHighResLatitudeHp();
  int32_t longitude = myGNSS.getHighResLongitude();
  int8_t longitudeHp = myGNSS.getHighResLongitudeHp();

  double d_lat = ((double)latitude) / 10000000.0;
  d_lat += ((double)latitudeHp) / 1000000000.0;
  double d_lon = ((double)longitude) / 10000000.0;
  d_lon += ((double)longitudeHp) / 1000000000.0;

  Serial.println();
  Serial.print("Lat (deg): ");
  Serial.print(d_lat, 9);
  Serial.print(", Lon (deg): ");
  Serial.print(d_lon, 9);

  if (currentState == POS_STATE) {
    result = haversine(savedLat, savedLon, d_lat, d_lon);
    result.bearing = result.bearing;
    if (result.bearing < 0) {
      result.bearing += 360;
    }
    Serial.print("Distance to saved point: ");
    Serial.print(result.distance);
    Serial.println(" meters");
    Serial.print("Bearing to saved point: ");
    Serial.print(result.bearing);
    Serial.println(" degrees");
    Serial.print(" FORSKEL *********   ");
    Serial.println(abs(result.bearing- relPosHeadingDegrees));
  }

  if (debugGNSS) {
    Serial.print("Debug - Lat: ");
    Serial.print(d_lat, 9);
    Serial.print(", Lon: ");
    Serial.print(d_lon, 9);
    Serial.print(", Speed: ");
    Serial.println(myGNSS.getGroundSpeed());
  }
}
