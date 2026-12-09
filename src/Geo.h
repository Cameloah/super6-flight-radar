#pragma once

#include <math.h>

// Small-area geometry. Distances in km, angles in degrees, x east, y north.
namespace geo {

constexpr double kEarthRadiusKm = 6371.0088;
constexpr double kDegToRad = M_PI / 180.0;
constexpr float kKnotsToKmPerS = 1.852F / 3600.0F;

inline double wrapLon(double deltaLon) {
    while (deltaLon > 180.0) {
        deltaLon -= 360.0;
    }
    while (deltaLon < -180.0) {
        deltaLon += 360.0;
    }
    return deltaLon;
}

// Position relative to a home point on a flat tangent plane (fine for a few hundred km).
inline void toLocalKm(double homeLat, double homeLon, double lat, double lon, float& x, float& y) {
    x = static_cast<float>(wrapLon(lon - homeLon) * kDegToRad * kEarthRadiusKm *
                           cos(homeLat * kDegToRad));
    y = static_cast<float>((lat - homeLat) * kDegToRad * kEarthRadiusKm);
}

// Moves a position by a distance along a track (dead reckoning).
inline void move(double& lat, double& lon, float trackDeg, float distKm) {
    const double track = trackDeg * kDegToRad;
    const double dLat = distKm * cos(track) / kEarthRadiusKm;
    const double dLon = distKm * sin(track) / (kEarthRadiusKm * cos(lat * kDegToRad));
    lat += dLat / kDegToRad;
    lon += dLon / kDegToRad;
}

} // namespace geo
