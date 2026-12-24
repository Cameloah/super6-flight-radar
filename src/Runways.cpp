#include "Runways.h"

#include <algorithm>

#include "Palette.h"
#include "RunwayData.h"

using geo::Vec2;

namespace {

constexpr float kRebuildKm = 40;        // centre this far from the anchor: rebuild the list
constexpr float kMaxDistanceKm = 370;   // largest range (300 km) + kRebuildKm + margin
constexpr size_t kMaxRunways = 256;     // RAM cap; the nearest ones are kept
constexpr float kLargeOnlyAboveKm = 60; // at larger ranges only large airports are drawn
constexpr float kLabelsUpToKm = 40;     // airport codes only when zoomed in this far
constexpr float kMinHalfWidthPx = 1.0F; // runways stay visible when zoomed out

// Projects the table's micro-degree coordinates around an anchor. The differences are exact
// integers, so the rest can be done in float (the FPU's precision) without losing accuracy, and
// runways far away are ruled out with a cheap integer comparison first.
class MicroDegreeProjection {
  public:
    explicit MicroDegreeProjection(geo::LatLon anchor)
        : lat_(static_cast<int32_t>(lround(anchor.lat * 1e6))),
          lon_(static_cast<int32_t>(lround(anchor.lon * 1e6))),
          kmPerMicroDegLat_(static_cast<float>(geo::kKmPerDegLat * 1e-6)),
          kmPerMicroDegLon_(
              static_cast<float>(geo::kKmPerDegLat * 1e-6 * cos(anchor.lat * geo::kDegToRad))),
          maxDeltaLat_(static_cast<int32_t>(kMaxDistanceKm / kmPerMicroDegLat_) + 1) {}

    // False if the record is too far north or south to be within kMaxDistanceKm.
    bool mayBeNear(const RunwayRecord& record) const {
        return abs(record.lat1 - lat_) <= maxDeltaLat_;
    }

    Vec2 toKm(int32_t lat, int32_t lon) const {
        int32_t deltaLon = lon - lon_;
        if (deltaLon > 180000000) { // across the date line
            deltaLon -= 360000000;
        } else if (deltaLon < -180000000) {
            deltaLon += 360000000;
        }
        return {static_cast<float>(deltaLon) * kmPerMicroDegLon_,
                static_cast<float>(lat - lat_) * kmPerMicroDegLat_};
    }

  private:
    int32_t lat_;
    int32_t lon_;
    float kmPerMicroDegLat_;
    float kmPerMicroDegLon_;
    int32_t maxDeltaLat_;
};

} // namespace

void Runways::setCentre(geo::LatLon centre) {
    if (hasAnchor_) {
        offset_ = geo::toLocalKm(anchor_, centre);
        if (offset_.length() < kRebuildKm) {
            return;
        }
    }
    rebuild(centre);
}

void Runways::rebuild(geo::LatLon anchor) {
    anchor_ = anchor;
    hasAnchor_ = true;
    offset_ = {};
    runways_.clear();
    labels_.clear();

    const MicroDegreeProjection projection(anchor);
    const auto project = [&projection](const RunwayRecord& record) {
        Runway runway;
        runway.end1 = projection.toKm(record.lat1, record.lon1);
        runway.end2 = projection.toKm(record.lat2, record.lon2);
        runway.halfWidthKm = static_cast<float>(record.widthM) / 2000.0F;
        runway.airport = record.airport;
        return runway;
    };
    const auto distanceKm = [](const Runway& runway) {
        return Vec2{(runway.end1.x + runway.end2.x) / 2, (runway.end1.y + runway.end2.y) / 2}
            .length();
    };

    // Around busy regions more runways are within reach than fit: keep the nearest. The first
    // pass finds the distance of the kMaxRunways-th nearest (a max-heap of the nearest so far),
    // the second keeps everything up to it, in table order so airports stay grouped.
    std::vector<float> nearest;
    nearest.reserve(kMaxRunways);
    for (const RunwayRecord& record : kRunwayRecords) {
        if (!projection.mayBeNear(record)) {
            continue;
        }
        const float distance = distanceKm(project(record));
        if (distance > kMaxDistanceKm) {
            continue;
        }
        if (nearest.size() < kMaxRunways) {
            nearest.push_back(distance);
            std::push_heap(nearest.begin(), nearest.end());
        } else if (distance < nearest.front()) {
            std::pop_heap(nearest.begin(), nearest.end());
            nearest.back() = distance;
            std::push_heap(nearest.begin(), nearest.end());
        }
    }
    const float limitKm = nearest.size() < kMaxRunways ? kMaxDistanceKm : nearest.front();
    runways_.reserve(nearest.size());
    for (const RunwayRecord& record : kRunwayRecords) {
        if (!projection.mayBeNear(record)) {
            continue;
        }
        const Runway runway = project(record);
        if (distanceKm(runway) <= limitKm && runways_.size() < kMaxRunways) {
            runways_.push_back(runway);
        }
    }

    // One label per airport, at the mean of its runway midpoints (records are grouped by airport)
    for (size_t i = 0; i < runways_.size();) {
        const uint16_t airport = runways_[i].airport;
        Vec2 sum;
        int count = 0;
        for (; i < runways_.size() && runways_[i].airport == airport; ++i, ++count) {
            sum.x += (runways_[i].end1.x + runways_[i].end2.x) / 2;
            sum.y += (runways_[i].end1.y + runways_[i].end2.y) / 2;
        }
        labels_.push_back(
            {{sum.x / static_cast<float>(count), sum.y / static_cast<float>(count)}, airport});
    }
}

void Runways::draw(LGFX_Sprite& gfx, Vec2 origin, float pxPerKm, float rangeKm) const {
    const bool largeOnly = rangeKm > kLargeOnlyAboveKm;
    const float limitKm = rangeKm * 1.05F; // a little past the outer ring, then the bezel cuts it
    const auto toScreen = [&](Vec2 km) {
        return Vec2{origin.x + km.x * pxPerKm, origin.y - km.y * pxPerKm};
    };

    for (const Runway& runway : runways_) {
        if (largeOnly && kRunwayAirports[runway.airport].large == 0) {
            continue;
        }
        const Vec2 end1 = runway.end1 - offset_; // relative to the centre
        const Vec2 end2 = runway.end2 - offset_;
        if (end1.length() > limitKm && end2.length() > limitKm) {
            continue; // both ends outside the shown circle
        }
        const Vec2 a = toScreen(end1);
        const Vec2 b = toScreen(end2);
        const float halfWidthPx = std::max(runway.halfWidthKm * pxPerKm, kMinHalfWidthPx);
        gfx.drawWideLine(a.x, a.y, b.x, b.y, halfWidthPx, palette::kRunway);
    }

    if (rangeKm > kLabelsUpToKm) {
        return;
    }
    gfx.setFont(&fonts::Font0);
    gfx.setTextDatum(top_center);
    gfx.setTextColor(palette::kRunwayLabel);
    for (const Label& label : labels_) {
        const Vec2 at = label.at - offset_;
        if (at.lengthSquared() > rangeKm * rangeKm * 0.8F) {
            continue; // near the rim the text would be cut by the bezel
        }
        // Below the airport, clear of the runways at small ranges
        const Vec2 screen = toScreen(at);
        gfx.drawString(kRunwayAirports[label.airport].ident, screen.x, screen.y + 6);
    }
}
