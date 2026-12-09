#include "Traffic.h"

#include <algorithm>

#include "Geo.h"

namespace {

constexpr uint32_t kMaxPredictMs = 30000;  // stop extrapolating stale positions
constexpr uint32_t kDropAfterMs = 20000;   // forget aircraft missing from snapshots
constexpr float kMaxPositionAgeS = 30.0F;  // ignore positions older than this
constexpr uint32_t kCorrectionMs = 1500;   // time to blend into a new position
constexpr float kTrailMinStepKm = 0.15F;

} // namespace

void Traffic::predict(const Track& track, uint32_t nowMs, double& lat, double& lon) const {
    lat = track.fix.lat;
    lon = track.fix.lon;
    if (!track.fix.hasVelocity || track.fix.onGround) {
        return;
    }
    const uint32_t ageMs = std::min(nowMs - track.fixAtMs, kMaxPredictMs);
    geo::move(lat, lon, track.fix.trackDeg, track.fix.gsKt * geo::kKnotsToKmPerS * ageMs / 1000.0F);
}

void Traffic::position(const Track& track, uint32_t nowMs, double& lat, double& lon) const {
    predict(track, nowMs, lat, lon);
    const uint32_t sinceCorrection = nowMs - track.corrAtMs;
    if (sinceCorrection < kCorrectionMs) {
        const double weight = 1.0 - static_cast<double>(sinceCorrection) / kCorrectionMs;
        lat += track.corrLat * weight;
        lon += track.corrLon * weight;
    }
}

void Traffic::merge(const TrafficSnapshot& snapshot) {
    const uint32_t now = snapshot.receivedAtMs;
    for (const AircraftFix& fix : snapshot.aircraft) {
        if (fix.seenPosS > kMaxPositionAgeS) {
            continue;
        }
        const uint32_t fixAt = now - static_cast<uint32_t>(fix.seenPosS * 1000.0F);
        auto it = std::find_if(tracks_.begin(), tracks_.end(),
                               [&](const Track& t) { return t.fix.icao == fix.icao; });
        if (it == tracks_.end()) {
            Track track;
            track.fix = fix;
            track.fixAtMs = fixAt;
            track.lastSeenMs = now;
            tracks_.push_back(track);
            continue;
        }

        Track& track = *it;
        // Where the aircraft is drawn right now, and where the new fix says it is
        double shownLat;
        double shownLon;
        position(track, now, shownLat, shownLon);
        Track updated = track;
        updated.fix = fix;
        updated.fixAtMs = fixAt;
        double newLat;
        double newLon;
        predict(updated, now, newLat, newLon);

        // Trail: remember the last true position if the aircraft has moved
        float dx;
        float dy;
        const int last = track.trailCount - 1;
        geo::toLocalKm(track.fix.lat, track.fix.lon,
                       last >= 0 ? track.trailLat[last] : 0, last >= 0 ? track.trailLon[last] : 0,
                       dx, dy);
        if (last < 0 || dx * dx + dy * dy > kTrailMinStepKm * kTrailMinStepKm) {
            if (updated.trailCount == kTrailLength) {
                std::copy(updated.trailLat + 1, updated.trailLat + kTrailLength, updated.trailLat);
                std::copy(updated.trailLon + 1, updated.trailLon + kTrailLength, updated.trailLon);
                --updated.trailCount;
            }
            updated.trailLat[updated.trailCount] = track.fix.lat;
            updated.trailLon[updated.trailCount] = track.fix.lon;
            ++updated.trailCount;
        }

        updated.corrLat = shownLat - newLat;
        updated.corrLon = shownLon - newLon;
        updated.corrAtMs = now;
        updated.lastSeenMs = now;
        track = updated;
    }

    tracks_.erase(std::remove_if(tracks_.begin(), tracks_.end(),
                                 [&](const Track& t) { return now - t.lastSeenMs > kDropAfterMs; }),
                  tracks_.end());
}
