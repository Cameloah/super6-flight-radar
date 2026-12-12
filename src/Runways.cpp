#include "Runways.h"

#include "Geo.h"
#include "RunwayData.h"

namespace {

constexpr float kRebuildKm = 40;        // centre this far from the anchor: rebuild the list
constexpr float kMaxDistanceKm = 220;   // largest range (150 km) + kRebuildKm + margin
constexpr size_t kMaxRunways = 256;     // RAM cap; more than enough even around big hubs
constexpr float kLargeOnlyAboveKm = 60; // at larger ranges only large airports are drawn
constexpr float kLabelsUpToKm = 40;     // airport codes only when zoomed in this far
constexpr float kMinHalfWidthPx = 1.0F; // runways stay visible when zoomed out

constexpr uint16_t rgb(uint8_t r, uint8_t g, uint8_t b) {
    return static_cast<uint16_t>(((r & 0xF8) << 8) | ((g & 0xFC) << 3) | (b >> 3));
}
constexpr uint16_t kRunwayColor = rgb(95, 105, 100);
constexpr uint16_t kLabelColor = rgb(120, 135, 128);

} // namespace

void Runways::setCentre(double lat, double lon) {
    if (!isnan(anchorLat_)) {
        geo::toLocalKm(anchorLat_, anchorLon_, lat, lon, offsetX_, offsetY_);
        if (offsetX_ * offsetX_ + offsetY_ * offsetY_ < kRebuildKm * kRebuildKm) {
            return;
        }
    }
    rebuild(lat, lon);
}

void Runways::rebuild(double lat, double lon) {
    anchorLat_ = lat;
    anchorLon_ = lon;
    offsetX_ = 0;
    offsetY_ = 0;
    near_.clear();
    labels_.clear();

    for (const RunwayRecord& r : kRunwayRecords) {
        Near n;
        geo::toLocalKm(lat, lon, r.lat1 * 1e-6, r.lon1 * 1e-6, n.x1, n.y1);
        geo::toLocalKm(lat, lon, r.lat2 * 1e-6, r.lon2 * 1e-6, n.x2, n.y2);
        const float mx = (n.x1 + n.x2) / 2;
        const float my = (n.y1 + n.y2) / 2;
        if (mx * mx + my * my > kMaxDistanceKm * kMaxDistanceKm) {
            continue;
        }
        if (near_.size() >= kMaxRunways) {
            break;
        }
        n.halfWidthKm = r.widthM / 2000.0F;
        n.airport = r.airport;
        near_.push_back(n);
    }

    // One label per airport, at the mean of its runway midpoints (records are grouped by airport)
    for (size_t i = 0; i < near_.size();) {
        const uint16_t airport = near_[i].airport;
        float sx = 0;
        float sy = 0;
        int count = 0;
        for (; i < near_.size() && near_[i].airport == airport; ++i, ++count) {
            sx += (near_[i].x1 + near_[i].x2) / 2;
            sy += (near_[i].y1 + near_[i].y2) / 2;
        }
        labels_.push_back({sx / count, sy / count, airport});
    }
}

void Runways::draw(LGFX_Sprite& gfx, int cx, int cy, float pxPerKm, float rangeKm) const {
    const bool largeOnly = rangeKm > kLargeOnlyAboveKm;
    const float limitKm = rangeKm * 1.05F; // a little past the outer ring, then the bezel cuts it

    for (const Near& anchored : near_) {
        if (largeOnly && !kRunwayAirports[anchored.airport].large) {
            continue;
        }
        Near n = anchored; // relative to the centre
        n.x1 -= offsetX_;
        n.x2 -= offsetX_;
        n.y1 -= offsetY_;
        n.y2 -= offsetY_;
        // Skip runways with both ends outside the shown circle
        if (n.x1 * n.x1 + n.y1 * n.y1 > limitKm * limitKm &&
            n.x2 * n.x2 + n.y2 * n.y2 > limitKm * limitKm) {
            continue;
        }
        const float r = std::max(n.halfWidthKm * pxPerKm, kMinHalfWidthPx);
        gfx.drawWideLine(cx + n.x1 * pxPerKm, cy - n.y1 * pxPerKm, cx + n.x2 * pxPerKm,
                         cy - n.y2 * pxPerKm, r, kRunwayColor);
    }

    if (rangeKm > kLabelsUpToKm) {
        return;
    }
    gfx.setFont(&fonts::Font0);
    gfx.setTextDatum(top_center);
    gfx.setTextColor(kLabelColor);
    for (Label l : labels_) {
        l.x -= offsetX_;
        l.y -= offsetY_;
        if (l.x * l.x + l.y * l.y > rangeKm * rangeKm * 0.8F) {
            continue; // near the rim the text would be cut by the bezel
        }
        // Below the airport, clear of the runways at small ranges
        gfx.drawString(kRunwayAirports[l.airport].ident, cx + l.x * pxPerKm,
                       cy - l.y * pxPerKm + 6);
    }
}
