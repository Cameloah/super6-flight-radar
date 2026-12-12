#include "Traffic.h"

#include <algorithm>

namespace {

constexpr uint32_t kMaxPredictMs = 30000; // stop extrapolating stale positions
constexpr uint32_t kDropAfterMs = 20000;  // forget aircraft missing from snapshots
constexpr float kMaxPositionAgeS = 30.0F; // ignore positions older than this
constexpr uint32_t kCorrectionMs = 1500;  // time to blend into a new position
constexpr float kTrailMinStepKm = 0.15F;  // trail points closer than this are skipped

} // namespace

geo::LatLon Traffic::predict(const Track& track, uint32_t nowMs) {
    if (!track.fix.isMoving()) {
        return track.fix.position;
    }
    const uint32_t ageMs = std::min(nowMs - track.fixAtMs, kMaxPredictMs);
    const float distKm = track.fix.gsKt * geo::kKnotsToKmPerS * static_cast<float>(ageMs) / 1000.0F;
    return geo::move(track.fix.position, track.fix.trackDeg, distKm);
}

geo::LatLon Traffic::position(const Track& track, uint32_t nowMs) const {
    geo::LatLon shown = predict(track, nowMs);
    const uint32_t sinceCorrection = nowMs - track.correctionAtMs;
    if (sinceCorrection < kCorrectionMs) {
        const double weight = 1.0 - static_cast<double>(sinceCorrection) / kCorrectionMs;
        shown.lat += track.correction.lat * weight;
        shown.lon += track.correction.lon * weight;
    }
    return shown;
}

const Traffic::Track* Traffic::find(uint32_t icao) const {
    const auto it = std::find_if(tracks_.begin(), tracks_.end(),
                                 [icao](const Track& track) { return track.fix.icao == icao; });
    return it != tracks_.end() ? &*it : nullptr;
}

// Remembers the previous true position, unless the aircraft has hardly moved since the last one.
void Traffic::extendTrail(Track& track, geo::LatLon previousFix) {
    if (track.trailCount > 0) {
        const geo::LatLon newest = track.trail[track.trailCount - 1];
        if (geo::toLocalKm(previousFix, newest).length() <= kTrailMinStepKm) {
            return;
        }
    }
    if (track.trailCount == kTrailLength) {
        std::copy(track.trail + 1, track.trail + kTrailLength, track.trail);
        --track.trailCount;
    }
    track.trail[track.trailCount++] = previousFix;
}

void Traffic::merge(const TrafficSnapshot& snapshot) {
    const uint32_t now = snapshot.receivedAtMs;
    for (const AircraftFix& fix : snapshot.aircraft) {
        if (fix.seenPosS > kMaxPositionAgeS) {
            continue;
        }
        const uint32_t fixAt = now - static_cast<uint32_t>(fix.seenPosS * 1000.0F);
        auto it = std::find_if(tracks_.begin(), tracks_.end(),
                               [&](const Track& track) { return track.fix.icao == fix.icao; });
        if (it == tracks_.end()) {
            Track track;
            track.fix = fix;
            track.fixAtMs = fixAt;
            track.lastSeenMs = now;
            tracks_.push_back(track);
            continue;
        }

        // Keep drawing the aircraft where it is now and blend towards the new fix from there
        Track& track = *it;
        const geo::LatLon shown = position(track, now);
        const geo::LatLon previousFix = track.fix.position;
        track.fix = fix;
        track.fixAtMs = fixAt;
        track.lastSeenMs = now;
        const geo::LatLon predicted = predict(track, now);
        track.correction = {shown.lat - predicted.lat, shown.lon - predicted.lon};
        track.correctionAtMs = now;
        extendTrail(track, previousFix);
    }

    tracks_.erase(
        std::remove_if(tracks_.begin(), tracks_.end(),
                       [now](const Track& track) { return now - track.lastSeenMs > kDropAfterMs; }),
        tracks_.end());
}
