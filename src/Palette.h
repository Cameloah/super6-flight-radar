#pragma once

#include <stdint.h>

// Colours of the radar, as RGB565 for the display. All colours are named here, so the look can be
// changed in one place.
namespace palette {

constexpr uint16_t rgb(uint8_t r, uint8_t g, uint8_t b) {
    return static_cast<uint16_t>((static_cast<unsigned>(r & 0xF8U) << 8U) |
                                 (static_cast<unsigned>(g & 0xFCU) << 3U) |
                                 (static_cast<unsigned>(b) >> 3U));
}

// `color` with each channel scaled by `factor` (0..1).
inline uint16_t dim(uint16_t color, float factor) {
    const auto scale = [factor](unsigned channel) {
        return static_cast<unsigned>(static_cast<float>(channel) * factor);
    };
    const unsigned value = color;
    const unsigned r = scale((value >> 11U) & 0x1FU);
    const unsigned g = scale((value >> 5U) & 0x3FU);
    const unsigned b = scale(value & 0x1FU);
    return static_cast<uint16_t>((r << 11U) | (g << 5U) | b);
}

// Scope
constexpr uint16_t kBackground = rgb(6, 12, 10);
constexpr uint16_t kRing = rgb(0, 80, 40);
constexpr uint16_t kScopeText = rgb(0, 190, 90);     // range, status, route
constexpr uint16_t kStaleRoute = rgb(110, 115, 112); // route that cannot be the current one
constexpr uint16_t kNorth = rgb(200, 200, 200);
constexpr uint16_t kHome = rgb(220, 220, 220);

// Traffic
constexpr uint16_t kNoAltitude = rgb(150, 150, 150); // on the ground or altitude unknown
constexpr uint16_t kMilitary = rgb(255, 60, 60);     // label of military aircraft
constexpr uint16_t kSelection = rgb(230, 230, 230);  // ring around the selected aircraft
constexpr uint16_t kPanelText = rgb(200, 210, 205);

// Runways
constexpr uint16_t kRunway = rgb(95, 105, 100);
constexpr uint16_t kRunwayLabel = rgb(120, 135, 128);

// Start screen
constexpr uint16_t kTitle = rgb(0, 210, 100);
constexpr uint16_t kSubtitle = rgb(170, 190, 180);
constexpr uint16_t kDetail = rgb(110, 130, 120);
constexpr uint16_t kStatusOk = rgb(255, 255, 255);
constexpr uint16_t kStatusBusy = rgb(220, 220, 220);
constexpr uint16_t kStatusWarning = rgb(255, 190, 60);

} // namespace palette
