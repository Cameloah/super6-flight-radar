#pragma once

#include <list>

#include "Aircraft.h"

// The aircraft currently shown. Merges snapshots by ICAO address, predicts positions between
// snapshots and smooths the correction when a new position arrives.
class Traffic {
  public:
    // Past positions kept per aircraft, at least kTrailSpacingMs apart (except the newest, which
    // is always the previous fix). Together they reach back at least 29 x 24 s = 696 s, enough
    // for the longest trail drawn (648 s, at the largest range).
    static constexpr int kTrailLength = 30;
    static constexpr uint32_t kTrailSpacingMs = 24000;

    // A past position. Float is accurate to a few cm here and halves the memory.
    struct TrailPoint {
        float lat = 0;
        float lon = 0;
        uint32_t atMs = 0; // millis() when the aircraft was there
    };

    // A point on the path behind an aircraft, see path().
    struct PathPoint {
        geo::LatLon position;
        float age = 0; // how long ago, as a fraction of the window: 0 = now, 1 = the window start
    };
    static constexpr int kMaxPathPoints = kTrailLength + 2;

    // Most aircraft tracked at once.
    static constexpr size_t kMaxTracks = 80;

    struct Track {
        AircraftFix fix;
        uint32_t fixAtMs = 0;    // millis() at which fix.position was the true position
        uint32_t lastSeenMs = 0; // millis() of the last snapshot containing this aircraft
        // Old prediction minus the new fix, faded out over kCorrectionMs after an update
        geo::LatLon correction;
        uint32_t correctionAtMs = 0;
        TrailPoint trail[kTrailLength] = {}; // past positions, oldest first
        int trailCount = 0;
    };

    // Adds the snapshot's aircraft and drops those missing for a while. New aircraft are left out
    // while kMaxTracks are tracked (until missing ones are dropped), or when memory runs out.
    void merge(const TrafficSnapshot& snapshot);
    void clear() { tracks_.clear(); }

    // Position to show at time `nowMs`.
    geo::LatLon position(const Track& track, uint32_t nowMs) const;

    // The path flown during the last `windowMs`, newest first: the shown position, the latest fix,
    // the stored past positions, and a last point exactly `windowMs` ago (interpolated), or the
    // oldest one known if the history is shorter. Writes up to kMaxPathPoints; returns how many.
    int path(const Track& track, uint32_t nowMs, uint32_t windowMs, PathPoint* out) const;

    const std::list<Track>& tracks() const { return tracks_; }
    const Track* find(uint32_t icao) const;

  private:
    static geo::LatLon predict(const Track& track, uint32_t nowMs);
    static void extendTrail(Track& track, geo::LatLon previousFix, uint32_t previousFixAtMs);

    // A list, so each track (about 500 bytes) is a block of its own: a vector of them needs one
    // block for all, tens of KB, which the heap often no longer has in one piece while an HTTPS
    // request runs on the other core.
    std::list<Track> tracks_;
};
