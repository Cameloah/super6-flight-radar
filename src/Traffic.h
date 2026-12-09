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
        uint32_t fixAtMs = 0;    // millis() at which fix.lat/lon was the true position
        uint32_t lastSeenMs = 0; // millis() of the last snapshot containing this aircraft
        // Difference between the old prediction and the new fix, faded out after an update
        double corrLat = 0;
        double corrLon = 0;
        uint32_t corrAtMs = 0;
        // Past positions, oldest first
        double trailLat[kTrailLength] = {};
        double trailLon[kTrailLength] = {};
        int trailCount = 0;
    };

    void merge(const TrafficSnapshot& snapshot);
    void clear() { tracks_.clear(); }

    // Position to show at time `nowMs`.
    void position(const Track& track, uint32_t nowMs, double& lat, double& lon) const;

    const std::vector<Track>& tracks() const { return tracks_; }

  private:
    void predict(const Track& track, uint32_t nowMs, double& lat, double& lon) const;

    std::vector<Track> tracks_;
};
