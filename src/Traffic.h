#pragma once

#include <vector>

#include "Aircraft.h"

// The aircraft currently shown. Merges snapshots by ICAO address, predicts positions between
// snapshots and smooths the correction when a new position arrives.
class Traffic {
  public:
    static constexpr int kTrailLength = 8;

    struct Track {
        AircraftFix fix;
        uint32_t fixAtMs = 0;    // millis() at which fix.position was the true position
        uint32_t lastSeenMs = 0; // millis() of the last snapshot containing this aircraft
        // Old prediction minus the new fix, faded out over kCorrectionMs after an update
        geo::LatLon correction;
        uint32_t correctionAtMs = 0;
        geo::LatLon trail[kTrailLength] = {}; // past positions, oldest first
        int trailCount = 0;
    };

    void merge(const TrafficSnapshot& snapshot);
    void clear() { tracks_.clear(); }

    // Position to show at time `nowMs`.
    geo::LatLon position(const Track& track, uint32_t nowMs) const;

    const std::vector<Track>& tracks() const { return tracks_; }
    const Track* find(uint32_t icao) const;

  private:
    static geo::LatLon predict(const Track& track, uint32_t nowMs);
    static void extendTrail(Track& track, geo::LatLon previousFix);

    std::vector<Track> tracks_;
};
