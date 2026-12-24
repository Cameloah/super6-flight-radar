#include "Radar.h"

#include "Palette.h"

using geo::Vec2;
using palette::dim;

namespace {

constexpr int kRadius = 114;            // outer ring, = rangeKm
constexpr int kRimRadius = 117;         // aircraft beyond the range are shown as dots here
constexpr float kRimMaxFactor = 1.6F;   // ... if closer than this many ranges
constexpr int kLineHeight = 8;          // label lines, Font0
constexpr float kRotorRadius = 7;       // helicopter rotor blade length, px
constexpr float kRotorDegPerMs = 0.3F;  // rotor animation speed
constexpr float kSweepDegPerMs = 0.09F; // one turn every 4 s
constexpr float kDimFactor = 0.35F;     // other aircraft in focus mode
constexpr int kSelectRadius = 10;       // ring around the selected aircraft
constexpr int kClimbArrowFpm = 300;     // climb/descent arrow from this vertical rate
// Trails show the last stretch of flight, for a time that grows with the range, so they look the
// same at every zoom: an airliner at cruise speed draws a trail as long as the radius, a faster
// aircraft a longer one. (At 150 km that is 648 s, see Traffic::kTrailLength.)
constexpr float kTrailReferenceKt = 450;
constexpr float kTrailRadiusFraction = 1.0F;
constexpr float kTrailBrightness = 0.55F; // next to the aircraft, fading to 0 at the end
// Info panel in focus mode, relative to the radar centre (the box stays inside the round screen)
constexpr int kPanelHalfWidth = 80;
constexpr int kPanelTop = 30;
constexpr int kPanelBottom = 87;
constexpr float kPanelSwitchPx = 15; // the panel changes sides this far past the middle
constexpr int kPanelTextWidth = kPanelHalfWidth * 2 - 12; // room for a line of text in the panel

// Splits text into at most two lines that are each at most maxWidth wide. Text that does not fit in
// two lines ends in "..".
void wrapTwoLines(LGFX_Sprite& gfx, const char* text, int maxWidth, char* line1, char* line2,
                  size_t size) {
    strlcpy(line1, text, size);
    line2[0] = '\0';
    if (gfx.textWidth(line1) <= maxWidth) {
        return;
    }
    // The longest start of the text that fits, then back to the last break in it
    size_t fit = strlen(line1);
    while (fit > 1 && gfx.textWidth(line1) > maxWidth) {
        line1[--fit] = '\0';
    }
    // Break at a space so model names stay whole, else after a '-' or '/', else where it is full
    size_t cut = fit;
    while (cut > 0 && text[cut] != ' ' && text[cut - 1] != ' ') {
        --cut;
    }
    if (cut == 0) {
        cut = fit;
        while (cut > 0 && text[cut - 1] != '-' && text[cut - 1] != '/') {
            --cut;
        }
    }
    if (cut == 0) {
        cut = fit;
    }
    line1[cut] = '\0';
    while (cut > 0 && line1[cut - 1] == ' ') {
        line1[--cut] = '\0';
    }
    const char* rest = text + cut;
    while (*rest == ' ') {
        ++rest;
    }
    strlcpy(line2, rest, size);
    if (gfx.textWidth(line2) > maxWidth) {
        size_t len = strlen(line2);
        while (len > 0 && gfx.textWidth(line2) + gfx.textWidth("..") > maxWidth) {
            line2[--len] = '\0';
        }
        while (len > 0 && line2[len - 1] == ' ') {
            line2[--len] = '\0';
        }
        strlcat(line2, "..", size);
    }
}

uint16_t hsv(float hueDeg, float s, float v) {
    const float c = v * s;
    const float h = fmodf(hueDeg, 360.0F) / 60.0F;
    const float x = c * (1 - fabsf(fmodf(h, 2) - 1));
    float r = 0;
    float g = 0;
    float b = 0;
    switch (static_cast<int>(h)) {
    case 0:
        r = c;
        g = x;
        break;
    case 1:
        r = x;
        g = c;
        break;
    case 2:
        g = c;
        b = x;
        break;
    case 3:
        g = x;
        b = c;
        break;
    case 4:
        r = x;
        b = c;
        break;
    default:
        r = c;
        b = x;
        break;
    }
    const float m = v - c;
    const auto channel = [m](float value) { return static_cast<uint8_t>((value + m) * 255); };
    return palette::rgb(channel(r), channel(g), channel(b));
}

uint32_t trailWindowMs(float rangeKm) {
    const float seconds =
        rangeKm * kTrailRadiusFraction / (kTrailReferenceKt * geo::kKnotsToKmPerS);
    return static_cast<uint32_t>(seconds * 1000.0F);
}

// Point on a circle around `centre`, at `deg` clockwise from north (screen y is down).
Vec2 polar(Vec2 centre, float deg, float radius) {
    const float a = deg * geo::kDegToRadF;
    return {centre.x + sinf(a) * radius, centre.y - cosf(a) * radius};
}

} // namespace

uint16_t Radar::altitudeColor(const AircraftFix& fix) {
    if (fix.onGround || !fix.hasAlt) {
        return palette::kNoAltitude;
    }
    // Green near the ground, through teal and cyan to blue at cruise altitude
    const float t = constrain(static_cast<float>(fix.altFt) / 40000.0F, 0.0F, 1.0F);
    return hsv(120.0F + t * 115.0F, 0.85F, 1.0F);
}

void Radar::begin() {
    blips_.reserve(Traffic::kMaxTracks);
}

void Radar::draw(lgfx::LGFX_Device& lcd, LGFX_Sprite& band, const Traffic& traffic,
                 const View& view, uint32_t nowMs) {
    project(traffic, view, nowMs);
    if (selected_ != nullptr) {
        updatePanelSide(*selected_);
    }

    // The same scene is drawn into each band, shifted up by the band's top
    const int bandHeight = band.height();
    for (int top = 0; top < lcd.height(); top += bandHeight) {
        const Vec2 origin{lcd.width() / 2.0F, lcd.height() / 2.0F - static_cast<float>(top)};
        drawScope(band, origin, view, nowMs);
        if (view.runways != nullptr) {
            view.runways->draw(band, origin, kRadius / view.rangeKm, view.rangeKm);
        }
        if (view.markHome) {
            drawHomeMarker(band, origin, view);
        }
        // Focus: panel background first, so the dimmed aircraft stay visible through it; the
        // selected aircraft and the panel text go on top.
        if (selected_ != nullptr) {
            drawPanelBox(band, origin);
        }
        for (const Blip& blip : blips_) {
            if (&blip != selected_) {
                drawBlip(band, origin, blip, view, nowMs);
            }
        }
        if (selected_ != nullptr) {
            drawBlip(band, origin, *selected_, view, nowMs);
            drawPanelText(band, origin, *selected_->fix, view);
        }
        if (traffic.tracks().empty() && view.status[0] != '\0') {
            band.setFont(&fonts::Font0);
            band.setTextDatum(middle_center);
            band.setTextColor(palette::kScopeText);
            band.drawString(view.status, origin.x, origin.y + 24);
        }
        band.pushSprite(&lcd, 0, top);
    }
}

void Radar::project(const Traffic& traffic, const View& view, uint32_t nowMs) {
    const geo::LocalProjection projection(view.centre);
    const float pxPerKm = kRadius / view.rangeKm;
    const auto toPx = [&](geo::LatLon position) {
        const Vec2 km = projection.toKm(position);
        return Vec2{km.x * pxPerKm, -km.y * pxPerKm};
    };

    const uint32_t trailMs = trailWindowMs(view.rangeKm);
    Traffic::PathPoint path[Traffic::kMaxPathPoints];
    blips_.clear();
    selected_ = nullptr;
    for (const Traffic::Track& track : traffic.tracks()) {
        const bool selected = view.focus && track.fix.icao == view.selectedIcao;
        Blip blip;
        blip.fix = &track.fix;
        blip.px = toPx(traffic.position(track, nowMs));
        const float distPx = blip.px.length();
        if (distPx > kRadius) {
            if (distPx >= kRadius * kRimMaxFactor && !selected) {
                continue; // too far to show (the selected one stays, for its info panel)
            }
            blip.onRim = true;
            blip.px = {blip.px.x / distPx * kRimRadius, blip.px.y / distPx * kRimRadius};
        } else {
            blip.trailCount = traffic.path(track, nowMs, trailMs, path);
            for (int i = 0; i < blip.trailCount; ++i) {
                const Vec2 px = toPx(path[i].position);
                blip.trail[i] = {static_cast<int16_t>(lroundf(px.x)),
                                 static_cast<int16_t>(lroundf(px.y)),
                                 static_cast<uint8_t>(lroundf(path[i].age * 255))};
            }
        }
        blip.emphasis = selected     ? Emphasis::Selected
                        : view.focus ? Emphasis::Dimmed
                                     : Emphasis::Normal;
        const uint16_t color = altitudeColor(track.fix);
        blip.color = blip.emphasis == Emphasis::Dimmed ? dim(color, kDimFactor) : color;
        blips_.push_back(blip);
    }
    // Looked up after the vector is complete, as push_back may move its elements
    for (const Blip& blip : blips_) {
        if (blip.emphasis == Emphasis::Selected) {
            selected_ = &blip;
        }
    }
}

// The info panel goes to the half away from the selected aircraft, with some hysteresis so it
// does not flip back and forth while the aircraft crosses the middle.
void Radar::updatePanelSide(const Blip& selected) {
    if (selected.px.y > kPanelSwitchPx) {
        panelUp_ = true;
    } else if (selected.px.y < -kPanelSwitchPx) {
        panelUp_ = false;
    }
}

void Radar::drawScope(LGFX_Sprite& gfx, Vec2 origin, const View& view, uint32_t nowMs) const {
    gfx.fillScreen(palette::kBackground);
    for (int i = 1; i <= 3; ++i) {
        gfx.drawCircle(origin.x, origin.y, kRadius * i / 3, palette::kRing);
    }
    for (int deg = 0; deg < 360; deg += 30) { // ticks on the outer ring, longer at N/E/S/W
        const Vec2 inner = polar(origin, deg, deg % 90 == 0 ? kRadius - 8 : kRadius - 4);
        const Vec2 outer = polar(origin, deg, kRadius);
        gfx.drawLine(inner.x, inner.y, outer.x, outer.y, palette::kRing);
    }

    if (view.sweep) { // a bright line with a fading tail of 20 older ones
        const float sweepDeg = fmodf(static_cast<float>(nowMs) * kSweepDegPerMs, 360.0F);
        for (int i = 0; i < 20; ++i) {
            const Vec2 tip = polar(origin, sweepDeg - static_cast<float>(i) * 1.5F, kRadius);
            const auto green = static_cast<uint8_t>(70 - i * 3);
            gfx.drawLine(origin.x, origin.y, tip.x, tip.y, palette::rgb(0, green, green / 2));
        }
    }

    char rangeLabel[12];
    snprintf(rangeLabel, sizeof(rangeLabel), "%d km", static_cast<int>(lroundf(view.rangeKm)));
    gfx.setFont(&fonts::Font0);
    gfx.setTextDatum(middle_center);
    gfx.setTextColor(palette::kNorth);
    gfx.drawString("N", origin.x, origin.y - kRadius + 14);
    gfx.setTextColor(palette::kScopeText);
    gfx.drawString(rangeLabel, origin.x, origin.y + kRadius - 14);
    if (!view.markHome) {
        gfx.fillCircle(origin.x, origin.y, 2, palette::kHome);
    }
}

// Small house at the home position, while the centre is elsewhere (follow mode).
void Radar::drawHomeMarker(LGFX_Sprite& gfx, Vec2 origin, const View& view) const {
    const Vec2 km = geo::toLocalKm(view.centre, view.home);
    if (km.length() > view.rangeKm) {
        return;
    }
    const float pxPerKm = kRadius / view.rangeKm;
    const int x = static_cast<int>(origin.x + km.x * pxPerKm);
    const int y = static_cast<int>(origin.y - km.y * pxPerKm);
    gfx.drawRect(x - 3, y - 1, 7, 5, palette::kHome);
    gfx.drawLine(x - 4, y - 1, x, y - 5, palette::kHome);
    gfx.drawLine(x, y - 5, x + 4, y - 1, palette::kHome);
}

void Radar::drawBlip(LGFX_Sprite& gfx, Vec2 origin, const Blip& blip, const View& view,
                     uint32_t nowMs) const {
    const Vec2 at{origin.x + blip.px.x, origin.y + blip.px.y};
    if (blip.onRim) {
        gfx.fillCircle(at.x, at.y, 2, blip.color);
        return;
    }
    drawTrail(gfx, origin, blip);
    drawSymbol(gfx, at, blip, view, nowMs);
    switch (blip.emphasis) {
    case Emphasis::Selected:
        gfx.drawCircle(at.x, at.y, kSelectRadius, palette::kSelection); // details in the panel
        break;
    case Emphasis::Normal:
        if (!blip.fix->onGround) { // parked aircraft crowd the airports, so no labels there
            drawLabel(gfx, at, blip, view);
        }
        break;
    case Emphasis::Dimmed:
        break; // no label
    }
}

// The path behind the aircraft, fading out with age.
void Radar::drawTrail(LGFX_Sprite& gfx, Vec2 origin, const Blip& blip) const {
    const int x0 = static_cast<int>(origin.x);
    const int y0 = static_cast<int>(origin.y);
    for (int i = 1; i < blip.trailCount; ++i) {
        const TrailPoint& newer = blip.trail[i - 1];
        const TrailPoint& older = blip.trail[i];
        const float age = static_cast<float>(newer.age + older.age) / (2 * 255.0F);
        gfx.drawLine(x0 + newer.x, y0 + newer.y, x0 + older.x, y0 + older.y,
                     dim(blip.color, kTrailBrightness * (1.0F - age)));
    }
}

void Radar::drawSymbol(LGFX_Sprite& gfx, Vec2 at, const Blip& blip, const View& view,
                       uint32_t nowMs) const {
    const AircraftFix& fix = *blip.fix;
    const bool moving = fix.isMoving();
    const float heading = moving ? fix.trackDeg * geo::kDegToRadF : 0.0F;
    const float sa = sinf(heading);
    const float ca = cosf(heading);
    const uint16_t color = blip.color;

    if (moving && view.showVector) { // heading line, longer with ground speed
        const float length = 8.0F + fix.gsKt / 30.0F;
        gfx.drawLine(at.x, at.y, at.x + sa * length, at.y - ca * length, dim(color, 0.6F));
    }
    if (fix.rotorcraft) {
        // Helicopter: tail boom pointing back, and a spinning two-blade rotor (an X)
        gfx.drawLine(at.x, at.y, at.x - sa * 8, at.y + ca * 8, color);
        const float spinDeg = fmodf(static_cast<float>(nowMs) * kRotorDegPerMs, 90.0F);
        for (const float bladeDeg : {spinDeg, spinDeg + 90.0F}) {
            const Vec2 tip = polar(at, bladeDeg, kRotorRadius);
            const Vec2 opposite = polar(at, bladeDeg + 180.0F, kRotorRadius);
            gfx.drawLine(opposite.x, opposite.y, tip.x, tip.y, color);
        }
        gfx.fillCircle(at.x, at.y, 2, color);
    } else if (moving) {
        // Arrowhead pointing along the track
        gfx.fillTriangle(at.x + sa * 6, at.y - ca * 6,                   // nose
                         at.x - sa * 4 + ca * 4, at.y + ca * 4 + sa * 4, // left wing
                         at.x - sa * 4 - ca * 4, at.y + ca * 4 - sa * 4, // right wing
                         color);
    } else {
        gfx.fillCircle(at.x, at.y, 3, color);
    }
}

// Callsign, and the aircraft type below it (dimmer), on the side facing the centre so it stays
// on the round screen. Without a callsign the type takes the first line.
void Radar::drawLabel(LGFX_Sprite& gfx, Vec2 at, const Blip& blip, const View& view) const {
    const AircraftFix& fix = *blip.fix;
    const char* line1 = fix.hasCallsign() ? fix.callsign : fix.type;
    const char* line2 = fix.hasCallsign() && view.showType ? fix.type : "";
    if (line1[0] == '\0') {
        return;
    }
    const int lines = line2[0] != '\0' ? 2 : 1;
    const bool leftHalf = blip.px.x < 0;
    const float x = leftHalf ? at.x + 8 : at.x - 8;
    // First line 9 px below the aircraft, or the block ends 9 px above it
    const float firstY =
        blip.px.y < 0 ? at.y + 9 : at.y - 9 - static_cast<float>((lines - 1) * kLineHeight);
    const uint16_t color = fix.military ? palette::kMilitary : blip.color;
    gfx.setTextDatum(leftHalf ? middle_left : middle_right);
    gfx.setTextColor(color);
    gfx.drawString(line1, x, firstY);
    if (lines == 2) {
        gfx.setTextColor(dim(color, 0.7F));
        gfx.drawString(line2, x, firstY + kLineHeight);
    }
}

int Radar::panelTop(Vec2 origin) const {
    return static_cast<int>(origin.y) + (panelUp_ ? -kPanelBottom : kPanelTop);
}

void Radar::drawPanelBox(LGFX_Sprite& gfx, Vec2 origin) const {
    const int left = static_cast<int>(origin.x) - kPanelHalfWidth;
    const int top = panelTop(origin);
    constexpr int kWidth = kPanelHalfWidth * 2;
    constexpr int kHeight = kPanelBottom - kPanelTop;
    gfx.fillRoundRect(left, top, kWidth, kHeight, 6, palette::kBackground);
    gfx.drawRoundRect(left, top, kWidth, kHeight, 6, palette::kRing);
}

// Callsign, type in words, altitude with climb/descent arrow and speed, and the route if known.
void Radar::drawPanelText(LGFX_Sprite& gfx, Vec2 origin, const AircraftFix& fix,
                          const View& view) const {
    const int centreX = static_cast<int>(origin.x);
    const int top = panelTop(origin);
    const uint16_t color = altitudeColor(fix);

    const char* name = fix.hasCallsign() ? fix.callsign : (fix.type[0] != '\0' ? fix.type : "?");
    // A long type description takes two lines; the other lines then move closer together.
    gfx.setFont(&fonts::Font0);
    char desc1[sizeof(fix.desc)];
    char desc2[sizeof(fix.desc)];
    wrapTwoLines(gfx, fix.desc[0] != '\0' ? fix.desc : fix.type, kPanelTextWidth, desc1, desc2,
                 sizeof(desc1));
    const bool wrapped = desc2[0] != '\0';

    gfx.setTextDatum(middle_center);
    gfx.setFont(&fonts::Font2);
    gfx.setTextColor(fix.military ? palette::kMilitary : color);
    gfx.drawString(name, centreX, top + (wrapped ? 9 : 10));

    gfx.setFont(&fonts::Font0);
    gfx.setTextColor(palette::kPanelText);
    if (wrapped) {
        gfx.drawString(desc1, centreX, top + 21);
        gfx.drawString(desc2, centreX, top + 21 + kLineHeight);
    } else {
        gfx.drawString(desc1, centreX, top + 24);
    }

    // Altitude, then an arrow when climbing or descending, then the ground speed
    char altitude[16];
    if (fix.onGround) {
        strlcpy(altitude, "GND", sizeof(altitude));
    } else if (!fix.hasAlt) {
        strlcpy(altitude, "alt ?", sizeof(altitude));
    } else if (view.metric) {
        const long metres = lroundf(static_cast<float>(fix.altFt) * geo::kFeetToMetres / 10) * 10;
        snprintf(altitude, sizeof(altitude), "%ld m", metres);
    } else {
        snprintf(altitude, sizeof(altitude), "%ld ft", static_cast<long>(fix.altFt));
    }
    char speed[12] = "";
    if (fix.hasVelocity) {
        const float value = view.metric ? fix.gsKt * geo::kKnotsToKmh : fix.gsKt;
        snprintf(speed, sizeof(speed), "%ld %s", lroundf(value), view.metric ? "km/h" : "kt");
    }
    constexpr int kArrowGap = 14; // room for the arrow between the two values
    const int altitudeWidth = gfx.textWidth(altitude);
    const int left = centreX - (altitudeWidth + kArrowGap + gfx.textWidth(speed)) / 2;
    const int rowY = top + (wrapped ? 40 : 35);
    gfx.setTextDatum(middle_left);
    gfx.setTextColor(color);
    gfx.drawString(altitude, left, rowY);
    const int arrowX = left + altitudeWidth + kArrowGap / 2;
    if (fix.hasRate && !fix.onGround && abs(fix.rateFpm) >= kClimbArrowFpm) {
        const int tip = fix.rateFpm > 0 ? -4 : 4; // up or down
        gfx.fillTriangle(arrowX, rowY + tip, arrowX - 3, rowY - tip / 2, arrowX + 3, rowY - tip / 2,
                         color);
    }
    gfx.setTextColor(palette::kPanelText);
    gfx.drawString(speed, left + altitudeWidth + kArrowGap, rowY);

    if (view.route[0] != '\0') {
        gfx.setTextDatum(middle_center);
        gfx.setTextColor(view.routeFits ? palette::kScopeText : palette::kStaleRoute);
        gfx.drawString(view.route, centreX, top + (wrapped ? 50 : 47));
    }
}
