#pragma once

#include <stdint.h>

#include <vector>

#include "Geo.h"

// One aircraft report as received from the data source.
struct AircraftFix {
    uint32_t icao = 0; // 24-bit ICAO address; bit 31 set for non-ICAO (TIS-B) addresses
    char callsign[9] = {};
    char type[5] = {};  // ICAO type designator, e.g. "A320"
    char desc[28] = {}; // type in words, e.g. "AIRBUS A-320" (from the aircraft database)
    geo::LatLon position;
    int32_t altFt = 0; // barometric altitude, valid if hasAlt
    bool hasAlt = false;
    bool onGround = false;
    float gsKt = 0;     // ground speed, valid if hasVelocity
    float trackDeg = 0; // true track over ground, valid if hasVelocity
    bool hasVelocity = false;
    int16_t rateFpm = 0; // vertical rate, ft/min, valid if hasRate
    bool hasRate = false;
    float seenPosS = 0;      // age of the position at the time of the response
    bool military = false;   // listed as military in the aircraft database (dbFlags bit 0)
    bool rotorcraft = false; // emitter category A7 (helicopter), as sent by the aircraft

    bool hasCallsign() const { return callsign[0] != '\0'; }
    bool isMoving() const { return hasVelocity && !onGround; }
};

// Result of one poll of the data source.
struct TrafficSnapshot {
    std::vector<AircraftFix> aircraft;
    uint32_t receivedAtMs = 0; // millis() when the response arrived
};
