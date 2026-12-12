#pragma once

#define LGFX_USE_V1
#include <LovyanGFX.hpp>

#include "Runways.h"
#include "Traffic.h"

// Draws the radar scope and the traffic on the 240x240 display. The frame is drawn into a sprite
// of full width and part height (e.g. 240x120) band by band, so a full frame buffer is not needed
// and nothing is drawn on the panel itself: no flicker.
class Radar {
  public:
    struct View {
        double centreLat = 0; // radar centre: home, or the followed aircraft
        double centreLon = 0;
        bool markHome = false; // centre is not home: show a home marker at homeLat/homeLon
        double homeLat = 0;
        double homeLon = 0;
        float rangeKm = 10; // distance at the outer ring
        bool sweep = true;
        bool showType = true;             // aircraft type below the callsign
        bool showVector = true;           // heading line ahead of the aircraft, length by speed
        bool metric = false;              // altitude in m and speed in km/h instead of ft and kt
        const Runways* runways = nullptr; // drawn under the traffic if set
        const char* rangeLabel = "";
        String status; // shown when there is no traffic to show
        // Focus: the selected aircraft is highlighted with an info panel, the others dimmed
        bool focus = false;
        uint32_t selectedIcao = 0;
        String route; // of the selected aircraft, e.g. "FRA > JFK  New York"; may be empty
    };

    void draw(lgfx::LGFX_Device& lcd, LGFX_Sprite& band, const Traffic& traffic, const View& view,
              uint32_t nowMs);

    static uint16_t altitudeColor(const AircraftFix& fix);

  private:
    void drawScope(LGFX_Sprite& gfx, const View& view, uint32_t nowMs);
    enum class Emphasis : uint8_t { Normal, Dimmed, Selected };
    void drawTrack(LGFX_Sprite& gfx, const Traffic& traffic, const Traffic::Track& track,
                   const View& view, uint32_t nowMs, Emphasis emphasis);
    void drawHomeMarker(LGFX_Sprite& gfx, const View& view);
    void updatePanelSide(const Traffic& traffic, const Traffic::Track& selected, const View& view,
                         uint32_t nowMs);
    int panelTop() const;
    void drawPanelBox(LGFX_Sprite& gfx);
    void drawPanelText(LGFX_Sprite& gfx, const Traffic::Track& track, const View& view);

    int cy_ = 120;         // y of the radar centre in the current band
    bool panelUp_ = false; // info panel in the upper half (the selected aircraft is in the lower)
};
