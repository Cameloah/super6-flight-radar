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
        double homeLat = 0;
        double homeLon = 0;
        float rangeKm = 10;  // distance at the outer ring
        bool sweep = true;
        bool showType = true; // aircraft type below the callsign
        bool showVector = true; // heading line ahead of the aircraft, length by speed
        const Runways* runways = nullptr; // drawn under the traffic if set
        const char* rangeLabel = "";
        String status;       // shown when there is no traffic to show
    };

    void draw(lgfx::LGFX_Device& lcd, LGFX_Sprite& band, const Traffic& traffic, const View& view,
              uint32_t nowMs);

    static uint16_t altitudeColor(const AircraftFix& fix);

  private:
    void drawScope(LGFX_Sprite& gfx, const View& view, uint32_t nowMs);
    void drawTrack(LGFX_Sprite& gfx, const Traffic& traffic, const Traffic::Track& track,
                   const View& view, uint32_t nowMs);

    int cy_ = 120; // y of the radar centre in the current band
};
