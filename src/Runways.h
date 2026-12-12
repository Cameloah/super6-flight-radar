#pragma once

#define LGFX_USE_V1
#include <LovyanGFX.hpp>

#include <vector>

#include "Geo.h"

// Runways of large and medium airports near the radar centre, from a table built into the firmware
// (tools/gen_runways.py). The ones within reach are converted to local km around an anchor point
// once; while the centre moves (follow mode) they are only shifted, until it is kRebuildKm away.
class Runways {
  public:
    // Sets the radar centre. Cheap enough to call every frame: the runway list is only rebuilt
    // when the centre is far from the anchor it was built for.
    void setCentre(geo::LatLon centre);

    // Draws the runways and, when zoomed in, the airport codes. `origin`: radar centre in the
    // sprite.
    void draw(LGFX_Sprite& gfx, geo::Vec2 origin, float pxPerKm, float rangeKm) const;

  private:
    struct Runway {
        geo::Vec2 end1; // km from the anchor
        geo::Vec2 end2;
        float halfWidthKm = 0;
        uint16_t airport = 0; // index into kRunwayAirports
    };
    struct Label {
        geo::Vec2 at;         // airport centre (mean of its runway midpoints), km from the anchor
        uint16_t airport = 0; // index into kRunwayAirports
    };

    void rebuild(geo::LatLon anchor);

    geo::LatLon anchor_;
    bool hasAnchor_ = false;
    geo::Vec2 offset_; // centre relative to the anchor, km
    std::vector<Runway> runways_;
    std::vector<Label> labels_;
};
