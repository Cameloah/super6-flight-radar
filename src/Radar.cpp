#include "Radar.h"

#include "Geo.h"

namespace {

constexpr int kCenter = 120;           // x centre; the y centre is cy_ (depends on the band)
constexpr int kRadius = 114;           // outer ring, = rangeKm
constexpr int kRimRadius = 117;        // aircraft beyond the range are shown as dots here
constexpr float kRimMaxFactor = 1.6F;  // ... if closer than this many ranges
constexpr int kLineHeight = 8;         // label lines, Font0
constexpr float kRotorRadius = 7;      // helicopter rotor blade length, px
constexpr float kRotorDegPerMs = 0.3F; // rotor animation speed
constexpr float kDimFactor = 0.35F;    // other aircraft in focus mode
constexpr int kSelectRadius = 10;      // ring around the selected aircraft
// Info panel in focus mode, relative to the radar centre (the box stays inside the round screen)
constexpr int kPanelHalfWidth = 80;
constexpr int kPanelTop = 30;
constexpr int kPanelBottom = 87;
constexpr float kPanelSwitchPx =
    15; // the panel changes sides once the aircraft is this far past the middle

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
        gfx.drawLine(kCenter + sinf(a) * inner, cy_ - cosf(a) * inner, kCenter + sinf(a) * kRadius,
                     cy_ - cosf(a) * kRadius, kRing);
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
    if (!view.markHome) {
        gfx.fillCircle(kCenter, cy_, 2, rgb(220, 220, 220)); // home
    }
}

void Radar::drawTrack(LGFX_Sprite& gfx, const Traffic& traffic, const Traffic::Track& track,
                      const View& view, uint32_t nowMs, Emphasis emphasis) {
    const float pxPerKm = kRadius / view.rangeKm;
    const uint16_t color = emphasis == Emphasis::Dimmed ? dim(altitudeColor(track.fix), kDimFactor)
                                                        : altitudeColor(track.fix);

    double lat;
    double lon;
    traffic.position(track, nowMs, lat, lon);
    float xKm;
    float yKm;
    geo::toLocalKm(view.centreLat, view.centreLon, lat, lon, xKm, yKm);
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
        geo::toLocalKm(view.centreLat, view.centreLon, track.trailLat[i], track.trailLon[i], tx,
                       ty);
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
        gfx.fillTriangle(x + sa * 6, y - ca * 6,                           // nose
                         x - sa * 4 + ca * 4, y + ca * 4 + sa * 4,         // left wing
                         x - sa * 4 - ca * 4, y + ca * 4 - sa * 4, color); // right wing
    } else {
        gfx.fillCircle(x, y, 3, color);
    }

    if (emphasis == Emphasis::Selected) {
        gfx.drawCircle(x, y, kSelectRadius, rgb(230, 230, 230)); // details are in the info panel
        return;
    }
    if (emphasis == Emphasis::Dimmed) {
        return; // no label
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
    const Traffic::Track* selected = nullptr;
    if (view.focus) {
        for (const Traffic::Track& track : traffic.tracks()) {
            if (track.fix.icao == view.selectedIcao) {
                selected = &track;
            }
        }
    }
    if (selected != nullptr) {
        updatePanelSide(traffic, *selected, view, nowMs);
    }

    const int bandHeight = band.height();
    for (int top = 0; top < lcd.height(); top += bandHeight) {
        cy_ = kCenter - top;
        drawScope(band, view, nowMs);
        if (view.runways != nullptr) {
            view.runways->draw(band, kCenter, cy_, kRadius / view.rangeKm, view.rangeKm);
        }
        if (view.markHome) {
            drawHomeMarker(band, view);
        }
        // Focus: panel background first, so the dimmed aircraft stay visible through it; the
        // selected aircraft and the panel text go on top.
        if (selected != nullptr) {
            drawPanelBox(band);
        }
        for (const Traffic::Track& track : traffic.tracks()) {
            if (&track != selected) {
                drawTrack(band, traffic, track, view, nowMs,
                          view.focus ? Emphasis::Dimmed : Emphasis::Normal);
            }
        }
        if (selected != nullptr) {
            drawTrack(band, traffic, *selected, view, nowMs, Emphasis::Selected);
            drawPanelText(band, *selected, view);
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

void Radar::drawHomeMarker(LGFX_Sprite& gfx, const View& view) {
    float xKm;
    float yKm;
    geo::toLocalKm(view.centreLat, view.centreLon, view.homeLat, view.homeLon, xKm, yKm);
    if (xKm * xKm + yKm * yKm > view.rangeKm * view.rangeKm) {
        return;
    }
    const float pxPerKm = kRadius / view.rangeKm;
    const int x = kCenter + xKm * pxPerKm;
    const int y = cy_ - yKm * pxPerKm;
    // Small house: square with a roof
    const uint16_t color = rgb(220, 220, 220);
    gfx.drawRect(x - 3, y - 1, 7, 5, color);
    gfx.drawLine(x - 4, y - 1, x, y - 5, color);
    gfx.drawLine(x, y - 5, x + 4, y - 1, color);
}

// The info panel goes to the half away from the selected aircraft, with some hysteresis so it
// does not flip back and forth while the aircraft crosses the middle.
void Radar::updatePanelSide(const Traffic& traffic, const Traffic::Track& selected,
                            const View& view, uint32_t nowMs) {
    double lat;
    double lon;
    traffic.position(selected, nowMs, lat, lon);
    float xKm;
    float yKm;
    geo::toLocalKm(view.centreLat, view.centreLon, lat, lon, xKm, yKm);
    const float yPx = -yKm * kRadius / view.rangeKm; // screen y below the centre, px
    if (yPx > kPanelSwitchPx) {
        panelUp_ = true;
    } else if (yPx < -kPanelSwitchPx) {
        panelUp_ = false;
    }
}

int Radar::panelTop() const {
    return panelUp_ ? cy_ - kPanelBottom : cy_ + kPanelTop;
}

void Radar::drawPanelBox(LGFX_Sprite& gfx) {
    const int top = panelTop();
    gfx.fillRoundRect(kCenter - kPanelHalfWidth, top, kPanelHalfWidth * 2, kPanelBottom - kPanelTop,
                      6, kBackground);
    gfx.drawRoundRect(kCenter - kPanelHalfWidth, top, kPanelHalfWidth * 2, kPanelBottom - kPanelTop,
                      6, kRing);
}

// Panel content: callsign, type in words, altitude with climb/descent arrow and speed, and the
// route if known.
void Radar::drawPanelText(LGFX_Sprite& gfx, const Traffic::Track& track, const View& view) {
    const AircraftFix& fix = track.fix;
    const int top = panelTop();
    const uint16_t color = altitudeColor(fix);
    const uint16_t textColor = rgb(200, 210, 205);
    gfx.setTextDatum(middle_center);

    gfx.setFont(&fonts::Font2);
    gfx.setTextColor(fix.military ? rgb(255, 60, 60) : color);
    const char* name =
        fix.callsign[0] != '\0' ? fix.callsign : (fix.type[0] != '\0' ? fix.type : "?");
    gfx.drawString(name, kCenter, top + 10);

    gfx.setFont(&fonts::Font0);
    gfx.setTextColor(textColor);
    gfx.drawString(fix.desc[0] != '\0' ? fix.desc : fix.type, kCenter, top + 24);

    // Altitude, then an arrow when climbing or descending, then the ground speed
    char alt[16];
    if (fix.onGround) {
        strlcpy(alt, "GND", sizeof(alt));
    } else if (fix.hasAlt) {
        if (view.metric) {
            snprintf(alt, sizeof(alt), "%ld m", lroundf(fix.altFt * 0.3048F / 10) * 10);
        } else {
            snprintf(alt, sizeof(alt), "%ld ft", static_cast<long>(fix.altFt));
        }
    } else {
        strlcpy(alt, "alt ?", sizeof(alt));
    }
    char speed[12] = "";
    if (fix.hasVelocity) {
        if (view.metric) {
            snprintf(speed, sizeof(speed), "%d km/h", static_cast<int>(lroundf(fix.gsKt * 1.852F)));
        } else {
            snprintf(speed, sizeof(speed), "%d kt", static_cast<int>(lroundf(fix.gsKt)));
        }
    }
    constexpr int kArrowGap = 14; // room for the arrow between the two values
    const int altWidth = gfx.textWidth(alt);
    const int total = altWidth + kArrowGap + gfx.textWidth(speed);
    const int left = kCenter - total / 2;
    const int rowY = top + 35;
    gfx.setTextDatum(middle_left);
    gfx.setTextColor(color);
    gfx.drawString(alt, left, rowY);
    const int ax = left + altWidth + kArrowGap / 2;
    if (fix.hasRate && !fix.onGround && abs(fix.rateFpm) >= 300) {
        if (fix.rateFpm > 0) {
            gfx.fillTriangle(ax, rowY - 4, ax - 3, rowY + 2, ax + 3, rowY + 2, color);
        } else {
            gfx.fillTriangle(ax, rowY + 4, ax - 3, rowY - 2, ax + 3, rowY - 2, color);
        }
    }
    gfx.setTextColor(textColor);
    gfx.drawString(speed, left + altWidth + kArrowGap, rowY);

    if (view.route.length() > 0) {
        gfx.setTextDatum(middle_center);
        gfx.setTextColor(kText);
        gfx.drawString(view.route, kCenter, top + 47);
    }
}
