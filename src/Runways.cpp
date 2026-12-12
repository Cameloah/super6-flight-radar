#include "Runways.h"

#include <algorithm>

#include "Palette.h"
#include "RunwayData.h"

using geo::Vec2;

namespace {

constexpr float kRebuildKm = 40;        // centre this far from the anchor: rebuild the list
constexpr float kMaxDistanceKm = 220;   // largest range (150 km) + kRebuildKm + margin
constexpr size_t kMaxRunways = 256;     // RAM cap; more than enough even around big hubs
constexpr float kLargeOnlyAboveKm = 60; // at larger ranges only large airports are drawn
constexpr float kLabelsUpToKm = 40;     // airport codes only when zoomed in this far
constexpr float kMinHalfWidthPx = 1.0F; // runways stay visible when zoomed out

geo::LatLon fromMicroDegrees(int32_t lat, int32_t lon) {
    return {lat * 1e-6, lon * 1e-6};
}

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

    const geo::LocalProjection projection(anchor);
    for (const RunwayRecord& record : kRunwayRecords) {
        Runway runway;
        runway.end1 = projection.toKm(fromMicroDegrees(record.lat1, record.lon1));
        runway.end2 = projection.toKm(fromMicroDegrees(record.lat2, record.lon2));
        const Vec2 middle{(runway.end1.x + runway.end2.x) / 2, (runway.end1.y + runway.end2.y) / 2};
        if (middle.length() > kMaxDistanceKm) {
            continue;
        }
        if (runways_.size() >= kMaxRunways) {
            break;
        }
        runway.halfWidthKm = static_cast<float>(record.widthM) / 2000.0F;
        runway.airport = record.airport;
        runways_.push_back(runway);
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
