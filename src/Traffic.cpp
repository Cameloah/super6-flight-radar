#include "Traffic.h"

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <new>

namespace {

constexpr uint32_t kMaxPredictMs = 30000; // stop extrapolating stale positions
constexpr uint32_t kDropAfterMs = 20000;  // forget aircraft missing from snapshots
constexpr float kMaxPositionAgeS = 30.0F; // ignore positions older than this
constexpr uint32_t kCorrectionMs = 1500;  // time to blend into a new position

bool fitsInt16(int32_t value) {
    return value >= INT16_MIN && value <= INT16_MAX;
}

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

geo::LatLon Traffic::trailPosition(const Track& track, const TrailPoint& point) {
    return {track.trailOrigin.lat + point.lat * kTrailStepDeg,
            track.trailOrigin.lon + point.lon * kTrailStepDeg};
}

uint32_t Traffic::trailTimeMs(const Track& track, const TrailPoint& point) {
    return track.trailOriginMs +
           static_cast<uint32_t>(point.ticks * static_cast<int32_t>(kTrailTickMs));
}

// Moves the trail origin by whole steps, so the points keep their exact positions and times, and
// drops the points that no longer fit.
void Traffic::moveTrailOrigin(Track& track, int32_t lat, int32_t lon, int32_t ticks) {
    track.trailOrigin.lat += lat * kTrailStepDeg;
    track.trailOrigin.lon = geo::wrapLon(track.trailOrigin.lon + lon * kTrailStepDeg);
    track.trailOriginMs += static_cast<uint32_t>(ticks * static_cast<int32_t>(kTrailTickMs));
    int kept = 0;
    for (int i = 0; i < track.trailCount; ++i) {
        const TrailPoint& point = track.trail[i];
        const int32_t newLat = point.lat - lat;
        const int32_t newLon = point.lon - lon;
        const int32_t newTicks = point.ticks - ticks;
        if (fitsInt16(newLat) && fitsInt16(newLon) && fitsInt16(newTicks)) {
            track.trail[kept++] = {static_cast<int16_t>(newLat), static_cast<int16_t>(newLon),
                                   static_cast<int16_t>(newTicks)};
        }
    }
    track.trailCount = kept;
}

// Remembers the previous fix. It replaces the newest stored point while that one is still closer
// than kTrailSpacingMs to the one before, so the points stay spread out over time but the newest
// is always recent.
void Traffic::extendTrail(Track& track, geo::LatLon previousFix, uint32_t previousFixAtMs) {
    if (track.trailCount == 0) {
        track.trailOrigin = previousFix;
        track.trailOriginMs = previousFixAtMs;
    }
    int32_t lat =
        static_cast<int32_t>(lround((previousFix.lat - track.trailOrigin.lat) / kTrailStepDeg));
    int32_t lon = static_cast<int32_t>(
        lround(geo::wrapLon(previousFix.lon - track.trailOrigin.lon) / kTrailStepDeg));
    int32_t ticks =
        static_cast<int32_t>(lround(static_cast<int32_t>(previousFixAtMs - track.trailOriginMs) /
                                    static_cast<double>(kTrailTickMs)));
    if (!fitsInt16(lat) || !fitsInt16(lon) || !fitsInt16(ticks)) {
        moveTrailOrigin(track, lat, lon, ticks); // the new point becomes the origin
        lat = lon = ticks = 0;
    }
    const TrailPoint point{static_cast<int16_t>(lat), static_cast<int16_t>(lon),
                           static_cast<int16_t>(ticks)};

    const int count = track.trailCount;
    if (count >= 2 &&
        trailTimeMs(track, track.trail[count - 1]) - trailTimeMs(track, track.trail[count - 2]) <
            kTrailSpacingMs) {
        track.trail[count - 1] = point;
        return;
    }
    if (count == kTrailLength) {
        std::copy(track.trail + 1, track.trail + kTrailLength, track.trail);
        --track.trailCount;
    }
    track.trail[track.trailCount++] = point;
}

int Traffic::path(const Track& track, uint32_t nowMs, uint32_t windowMs, PathPoint* out) const {
    if (windowMs == 0) {
        return 0;
    }
    // Corners of the path, newest first, with the time the aircraft was there
    struct Corner {
        geo::LatLon position;
        uint32_t atMs = 0;
    };
    Corner corners[kTrailLength + 2];
    int cornerCount = 0;
    corners[cornerCount++] = {position(track, nowMs), nowMs};
    corners[cornerCount++] = {track.fix.position, track.fixAtMs};
    for (int i = track.trailCount - 1; i >= 0; --i) {
        const TrailPoint& point = track.trail[i];
        corners[cornerCount++] = {trailPosition(track, point), trailTimeMs(track, point)};
    }

    const auto ageMs = [nowMs](uint32_t atMs) {
        return static_cast<int32_t>(nowMs - atMs) > 0 ? nowMs - atMs : 0;
    };
    int count = 0;
    out[count++] = {corners[0].position, 0};
    for (int i = 1; i < cornerCount; ++i) {
        const uint32_t newerAge = ageMs(corners[i - 1].atMs);
        const uint32_t age = std::max(ageMs(corners[i].atMs), newerAge);
        if (age >= windowMs) {
            // The window starts on this stretch: end the path where the aircraft was back then
            const double t = static_cast<double>(windowMs - newerAge) / (age - newerAge);
            const geo::LatLon& newer = corners[i - 1].position;
            const geo::LatLon& older = corners[i].position;
            out[count++] = {{newer.lat + (older.lat - newer.lat) * t,
                             newer.lon + geo::wrapLon(older.lon - newer.lon) * t},
                            1.0F};
            return count;
        }
        out[count++] = {corners[i].position,
                        static_cast<float>(age) / static_cast<float>(windowMs)};
    }
    return count; // the history is shorter than the window
}

void Traffic::merge(const TrafficSnapshot& snapshot) {
    const uint32_t now = snapshot.receivedAtMs;
    bool full = tracks_.size() >= kMaxTracks; // no room for new aircraft in this snapshot
    for (const AircraftFix& fix : snapshot.aircraft) {
        if (fix.seenPosS > kMaxPositionAgeS) {
            continue;
        }
        const uint32_t fixAt = now - static_cast<uint32_t>(fix.seenPosS * 1000.0F);
        auto it = std::find_if(tracks_.begin(), tracks_.end(),
                               [&](const Track& track) { return track.fix.icao == fix.icao; });
        if (it == tracks_.end()) {
            if (full) {
                continue;
            }
            try {
                Track& track = tracks_.emplace_back();
                track.fix = fix;
                track.fixAtMs = fixAt;
                track.lastSeenMs = now;
                full = tracks_.size() >= kMaxTracks;
            } catch (const std::bad_alloc&) {
                // Out of memory (the list is unchanged): no new aircraft until the next snapshot,
                // which may find some again
                full = true;
            }
            continue;
        }

        // Keep drawing the aircraft where it is now and blend towards the new fix from there
        Track& track = *it;
        const geo::LatLon shown = position(track, now);
        const geo::LatLon previousFix = track.fix.position;
        const uint32_t previousFixAt = track.fixAtMs;
        track.fix = fix;
        track.fixAtMs = fixAt;
        track.lastSeenMs = now;
        const geo::LatLon predicted = predict(track, now);
        track.correction = {shown.lat - predicted.lat, shown.lon - predicted.lon};
        track.correctionAtMs = now;
        if (static_cast<int32_t>(fixAt - previousFixAt) > 0) { // a newer position, not a repeat
            extendTrail(track, previousFix, previousFixAt);
        }
    }

    tracks_.remove_if([now](const Track& track) { return now - track.lastSeenMs > kDropAfterMs; });
}
