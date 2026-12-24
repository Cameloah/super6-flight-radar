#pragma once

#define LGFX_USE_V1
#include <LovyanGFX.hpp>

#include <vector>

#include "Geo.h"
#include "Runways.h"
#include "Traffic.h"

// Draws the radar scope and the traffic on the 240x240 display. The frame is drawn into a sprite
// of full width and part height (e.g. 240x120) band by band, so a full frame buffer is not needed
// and nothing is drawn on the panel itself: no flicker. Positions are worked out once per frame
// and shared by the bands.
class Radar {
  public:
    struct View {
        geo::LatLon centre;    // radar centre: home, or the followed aircraft
        geo::LatLon home;      //
        bool markHome = false; // centre is not home: show a house at `home`
        float rangeKm = 10;    // distance at the outer ring
        bool sweep = true;
        bool showType = true;             // aircraft type below the callsign
        bool showVector = true;           // heading line ahead of the aircraft, length by speed
        bool metric = false;              // altitude in m and speed in km/h instead of ft and kt
        const Runways* runways = nullptr; // drawn under the traffic if set
        const char* status = "";          // shown when there is no traffic to show
        // Focus: the selected aircraft is highlighted with an info panel, the others dimmed
        bool focus = false;
        uint32_t selectedIcao = 0;
        const char* route = ""; // of the selected aircraft, e.g. "FRA > JFK  New York"
        bool routeFits = true;  // false: the route is out of date (aircraft far off it), greyed
    };

    // Reserves room for the most aircraft there can be. Call at start-up, while memory is still in
    // one piece: growing later needs a large block that a fragmented heap may not have.
    void begin();

    void draw(lgfx::LGFX_Device& lcd, LGFX_Sprite& band, const Traffic& traffic, const View& view,
              uint32_t nowMs);

    static uint16_t altitudeColor(const AircraftFix& fix);

  private:
    enum class Emphasis : uint8_t { Normal, Dimmed, Selected };

    // A trail point on screen: px from the radar centre, and its age (0 = now, 255 = the start
    // of the trail). Small, as every aircraft carries up to Traffic::kMaxPathPoints of them.
    struct TrailPoint {
        int16_t x = 0;
        int16_t y = 0;
        uint8_t age = 0;
    };

    // One aircraft as it appears in this frame. Screen offsets are in pixels from the radar
    // centre, x to the right and y down.
    struct Blip {
        const AircraftFix* fix = nullptr;
        geo::Vec2 px;
        bool onRim = false; // beyond the range: drawn as a dot on the outer ring
        uint16_t color = 0;
        Emphasis emphasis = Emphasis::Normal;
        // Path behind the aircraft, newest first, starting at the aircraft itself
        TrailPoint trail[Traffic::kMaxPathPoints];
        int trailCount = 0;
    };

    void project(const Traffic& traffic, const View& view, uint32_t nowMs);
    void updatePanelSide(const Blip& selected);

    // Drawing; `origin` is where the radar centre is in the sprite.
    void drawScope(LGFX_Sprite& gfx, geo::Vec2 origin, const View& view, uint32_t nowMs) const;
    void drawHomeMarker(LGFX_Sprite& gfx, geo::Vec2 origin, const View& view) const;
    void drawBlip(LGFX_Sprite& gfx, geo::Vec2 origin, const Blip& blip, const View& view,
                  uint32_t nowMs) const;
    void drawTrail(LGFX_Sprite& gfx, geo::Vec2 origin, const Blip& blip) const;
    void drawSymbol(LGFX_Sprite& gfx, geo::Vec2 at, const Blip& blip, const View& view,
                    uint32_t nowMs) const;
    void drawLabel(LGFX_Sprite& gfx, geo::Vec2 at, const Blip& blip, const View& view) const;
    void drawPanelBox(LGFX_Sprite& gfx, geo::Vec2 origin) const;
    void drawPanelText(LGFX_Sprite& gfx, geo::Vec2 origin, const AircraftFix& fix,
                       const View& view) const;
    int panelTop(geo::Vec2 origin) const;

    std::vector<Blip> blips_; // this frame's aircraft; room for all reserved in begin()
    const Blip* selected_ = nullptr;
    bool panelUp_ = false; // info panel in the upper half (the selected aircraft is in the lower)
};
