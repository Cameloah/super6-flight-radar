#include "Radar.h"

#include "Geo.h"

namespace {

constexpr int kCenter = 120;  // x centre; the y centre is cy_ (depends on the band)
constexpr int kRadius = 114;      // outer ring, = rangeKm
constexpr int kRimRadius = 117;   // aircraft beyond the range are shown as dots here
constexpr float kRimMaxFactor = 1.6F; // ... if closer than this many ranges
constexpr int kLineHeight = 8;        // label lines, Font0
constexpr float kRotorRadius = 7;      // helicopter rotor blade length, px
constexpr float kRotorDegPerMs = 0.3F; // rotor animation speed

constexpr uint16_t rgb(uint8_t r, uint8_t g, uint8_t b) {
    return static_cast<uint16_t>(((r & 0xF8) << 8) | ((g & 0xFC) << 3) | (b >> 3));
}

constexpr uint16_t kBackground = rgb(6, 12, 10);
constexpr uint16_t kRing = rgb(0, 80, 40);
constexpr uint16_t kText = rgb(0, 190, 90);

uint16_t dim(uint16_t color, float factor) {
    const uint8_t r = ((color >> 11) & 0x1F) * factor;
    const uint8_t g = ((color >> 5) & 0x3F) * factor;
    const uint8_t b = (color & 0x1F) * factor;
    return static_cast<uint16_t>((r << 11) | (g << 5) | b);
}

uint16_t hsv(float hueDeg, float s, float v) {
    const float c = v * s;
    const float h = fmodf(hueDeg, 360.0F) / 60.0F;
    const float x = c * (1 - fabsf(fmodf(h, 2) - 1));
    float r = 0;
    float g = 0;
    float b = 0;
    if (h < 1) {
        r = c, g = x;
    } else if (h < 2) {
        r = x, g = c;
    } else if (h < 3) {
        g = c, b = x;
    } else if (h < 4) {
        g = x, b = c;
    } else if (h < 5) {
        r = x, b = c;
    } else {
        r = c, b = x;
    }
    const float m = v - c;
    return rgb((r + m) * 255, (g + m) * 255, (b + m) * 255);
}

} // namespace

uint16_t Radar::altitudeColor(const AircraftFix& fix) {
    if (fix.onGround || !fix.hasAlt) {
        return rgb(150, 150, 150);
    }
    // Green near the ground, through teal and cyan to blue at cruise altitude
    const float t = constrain(fix.altFt / 40000.0F, 0.0F, 1.0F);
    return hsv(120.0F + t * 115.0F, 0.85F, 1.0F);
}

void Radar::drawScope(LGFX_Sprite& gfx, const View& view, uint32_t nowMs) {
    gfx.fillScreen(kBackground);
    for (int i = 1; i <= 3; ++i) {
        gfx.drawCircle(kCenter, cy_, kRadius * i / 3, kRing);
    }
    for (int deg = 0; deg < 360; deg += 30) { // ticks on the outer ring
        const float a = deg * DEG_TO_RAD;
        const int inner = deg % 90 == 0 ? kRadius - 8 : kRadius - 4;
        gfx.drawLine(kCenter + sinf(a) * inner, cy_ - cosf(a) * inner,
                     kCenter + sinf(a) * kRadius, cy_ - cosf(a) * kRadius, kRing);
    }

    if (view.sweep) {
        const float sweepDeg = fmodf(nowMs * 0.09F, 360.0F); // one turn every 4 s
        for (int i = 0; i < 20; ++i) {
            const float a = (sweepDeg - i * 1.5F) * DEG_TO_RAD;
            gfx.drawLine(kCenter, cy_, kCenter + sinf(a) * kRadius, cy_ - cosf(a) * kRadius,
                         rgb(0, 70 - i * 3, 35 - i * 1.5F));
        }
    }

    gfx.setFont(&fonts::Font0);
    gfx.setTextDatum(middle_center);
    gfx.setTextColor(rgb(200, 200, 200));
    gfx.drawString("N", kCenter, cy_ - kRadius + 14);
    gfx.setTextColor(kText);
    gfx.drawString(view.rangeLabel, kCenter, cy_ + kRadius - 14);
    gfx.fillCircle(kCenter, cy_, 2, rgb(220, 220, 220));
}

void Radar::drawTrack(LGFX_Sprite& gfx, const Traffic& traffic, const Traffic::Track& track,
                      const View& view, uint32_t nowMs) {
    const float pxPerKm = kRadius / view.rangeKm;
    const uint16_t color = altitudeColor(track.fix);

    double lat;
    double lon;
    traffic.position(track, nowMs, lat, lon);
    float xKm;
    float yKm;
    geo::toLocalKm(view.homeLat, view.homeLon, lat, lon, xKm, yKm);
    const float distKm = sqrtf(xKm * xKm + yKm * yKm);

    if (distKm > view.rangeKm) {
        if (distKm < view.rangeKm * kRimMaxFactor) {
            gfx.fillCircle(kCenter + xKm / distKm * kRimRadius, cy_ - yKm / distKm * kRimRadius, 2,
                           color);
        }
        return;
    }
    const float x = kCenter + xKm * pxPerKm;
    const float y = cy_ - yKm * pxPerKm;

    // Trail: past positions, fading out towards the oldest
    float prevX = x;
    float prevY = y;
    for (int i = track.trailCount - 1; i >= 0; --i) {
        float tx;
        float ty;
        geo::toLocalKm(view.homeLat, view.homeLon, track.trailLat[i], track.trailLon[i], tx, ty);
        const float px = kCenter + tx * pxPerKm;
        const float py = cy_ - ty * pxPerKm;
        const float fade = 0.55F * (i + 1) / (track.trailCount + 1);
        gfx.drawLine(prevX, prevY, px, py, dim(color, fade));
        prevX = px;
        prevY = py;
    }

    const bool moving = track.fix.hasVelocity && !track.fix.onGround;
    const float a = moving ? track.fix.trackDeg * DEG_TO_RAD : 0.0F;
    const float sa = sinf(a);
    const float ca = cosf(a);
    if (moving && view.showVector) { // speed vector, length grows with ground speed
        const float len = 8.0F + track.fix.gsKt / 30.0F;
        gfx.drawLine(x, y, x + sa * len, y - ca * len, dim(color, 0.6F));
    }
    if (track.fix.rotorcraft) {
        // Helicopter: tail boom pointing back, and a spinning two-blade rotor (an X)
        gfx.drawLine(x, y, x - sa * 8, y + ca * 8, color);
        const float spin = fmodf(nowMs * kRotorDegPerMs, 90.0F) * DEG_TO_RAD;
        for (const float blade : {spin, spin + static_cast<float>(HALF_PI)}) {
            const float sb = sinf(blade) * kRotorRadius;
            const float cb = cosf(blade) * kRotorRadius;
            gfx.drawLine(x - sb, y + cb, x + sb, y - cb, color);
        }
        gfx.fillCircle(x, y, 2, color);
    } else if (moving) {
        // Arrowhead pointing along the track
        gfx.fillTriangle(x + sa * 6, y - ca * 6,                          // nose
                         x - sa * 4 + ca * 4, y + ca * 4 + sa * 4,        // left wing
                         x - sa * 4 - ca * 4, y + ca * 4 - sa * 4, color); // right wing
    } else {
        gfx.fillCircle(x, y, 3, color);
    }

    // Label on the side facing the centre, so it stays on the round screen: callsign, and the
    // aircraft type below it (dimmer). Without a callsign the type takes the first line.
    const bool hasCallsign = track.fix.callsign[0] != '\0';
    const char* line1 = hasCallsign ? track.fix.callsign : track.fix.type;
    const char* line2 = hasCallsign && view.showType ? track.fix.type : "";
    if (line1[0] != '\0') {
        const int lines = line2[0] != '\0' ? 2 : 1;
        const float labelX = x < kCenter ? x + 8 : x - 8;
        // First line 9 px below the aircraft, or the block ends 9 px above it
        const float firstY = y < cy_ ? y + 9 : y - 9 - (lines - 1) * kLineHeight;
        gfx.setTextDatum(x < kCenter ? middle_left : middle_right);
        // Military aircraft: name plate in red instead of the altitude colour
        const uint16_t labelColor = track.fix.military ? rgb(255, 60, 60) : color;
        gfx.setTextColor(labelColor);
        gfx.drawString(line1, labelX, firstY);
        if (lines == 2) {
            gfx.setTextColor(dim(labelColor, 0.7F));
            gfx.drawString(line2, labelX, firstY + kLineHeight);
        }
    }
}

void Radar::draw(lgfx::LGFX_Device& lcd, LGFX_Sprite& band, const Traffic& traffic,
                 const View& view, uint32_t nowMs) {
    // The scene is drawn once per band into the same buffer and pushed band by band.
    const int bandHeight = band.height();
    for (int top = 0; top < lcd.height(); top += bandHeight) {
        cy_ = kCenter - top;
        drawScope(band, view, nowMs);
        if (view.runways != nullptr) {
            view.runways->draw(band, kCenter, cy_, kRadius / view.rangeKm, view.rangeKm);
        }
        for (const Traffic::Track& track : traffic.tracks()) {
            drawTrack(band, traffic, track, view, nowMs);
        }
        if (traffic.tracks().empty() && view.status.length() > 0) {
            band.setFont(&fonts::Font0);
            band.setTextDatum(middle_center);
            band.setTextColor(kText);
            band.drawString(view.status, kCenter, cy_ + 24);
        }
        band.pushSprite(&lcd, 0, top);
    }
}
