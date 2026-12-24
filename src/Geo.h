#pragma once

#include <math.h>

// Small-area geometry and unit conversions. Distances in km, angles in degrees, x east, y north.
//
// The ESP32-S3 has a hardware FPU for float only; double maths runs in software and is many
// times slower. Positions are kept in double (a float has only ~2 m resolution at 8° E), but
// anything computed per frame works in float on offsets relative to a nearby point.
namespace geo {

constexpr double kEarthRadiusKm = 6371.0088;
constexpr double kDegToRad = M_PI / 180.0;
constexpr float kDegToRadF = static_cast<float>(kDegToRad);
constexpr double kKmPerDegLat = kEarthRadiusKm * kDegToRad;

// Units
constexpr float kFeetToMetres = 0.3048F;
constexpr float kKnotsToKmh = 1.852F;
constexpr float kKnotsToKmPerS = kKnotsToKmh / 3600.0F;

struct LatLon {
    double lat = 0;
    double lon = 0;
};

// Offset on the local tangent plane, km (x east, y north); also used for screen offsets.
struct Vec2 {
    float x = 0;
    float y = 0;

    float lengthSquared() const { return x * x + y * y; }
    float length() const { return sqrtf(lengthSquared()); }
    Vec2 operator-(Vec2 other) const { return {x - other.x, y - other.y}; }
};

// Longitude difference folded into -180..180, so it works across the date line.
inline double wrapLon(double deltaLon) {
    while (deltaLon > 180.0) {
        deltaLon -= 360.0;
    }
    while (deltaLon < -180.0) {
        deltaLon += 360.0;
    }
    return deltaLon;
}

// Positions relative to a centre on a flat tangent plane (fine for a few hundred km). The cosine
// of the centre latitude is computed once, so projecting many points is cheap.
class LocalProjection {
  public:
    explicit LocalProjection(LatLon centre)
        : centre_(centre), kmPerDegLon_(kKmPerDegLat * cos(centre.lat * kDegToRad)) {}

    Vec2 toKm(LatLon point) const {
        return {static_cast<float>(wrapLon(point.lon - centre_.lon) * kmPerDegLon_),
                static_cast<float>((point.lat - centre_.lat) * kKmPerDegLat)};
    }

  private:
    LatLon centre_;
    double kmPerDegLon_;
};

// Offset of `point` from `centre`, for a single point (see LocalProjection for many).
inline Vec2 toLocalKm(LatLon centre, LatLon point) {
    return LocalProjection(centre).toKm(point);
}

// Position after moving `distKm` along a track (dead reckoning). The offset is small, so it is
// worked out in float; only the sum is double.
inline LatLon move(LatLon from, float trackDeg, float distKm) {
    constexpr float kKmPerDegLatF = static_cast<float>(kKmPerDegLat);
    const float track = trackDeg * kDegToRadF;
    const float latRad = static_cast<float>(from.lat) * kDegToRadF;
    const float dLat = distKm * cosf(track) / kKmPerDegLatF;
    const float dLon = distKm * sinf(track) / (kKmPerDegLatF * cosf(latRad));
    return {from.lat + static_cast<double>(dLat), from.lon + static_cast<double>(dLon)};
}

// Great-circle distance (haversine). In double: for occasional use, not per aircraft per frame.
inline double distanceKm(LatLon a, LatLon b) {
    const double dLat = (b.lat - a.lat) * kDegToRad;
    const double dLon = wrapLon(b.lon - a.lon) * kDegToRad;
    const double sinLat = sin(dLat / 2);
    const double sinLon = sin(dLon / 2);
    const double h =
        sinLat * sinLat + cos(a.lat * kDegToRad) * cos(b.lat * kDegToRad) * sinLon * sinLon;
    return 2 * kEarthRadiusKm * asin(sqrt(h < 1 ? h : 1));
}

// Whether `at` could be on a flight from `from` to `to`: the detour through it is at most
// 100 km plus 10 % of the direct distance. Real flights stay well inside that (airways, holding);
// a route that belongs to another flight on the same flight number is usually far outside.
inline bool isOnTheWay(LatLon from, LatLon to, LatLon at) {
    const double direct = distanceKm(from, to);
    const double detour = distanceKm(from, at) + distanceKm(at, to) - direct;
    return detour <= 100.0 + 0.1 * direct;
}

} // namespace geo
