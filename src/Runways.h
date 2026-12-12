#pragma once

#define LGFX_USE_V1
#include <LovyanGFX.hpp>

#include <vector>

// Runways of large and medium airports near home, from a table built into the firmware
// (tools/gen_runways.py). The ones within reach are converted to local km once per home position,
// so drawing a frame only has to scale them.
class Runways {
  public:
    // Picks the runways within kMaxDistanceKm of the new home. Cheap enough to call every frame:
    // it only does work when the home actually moved.
    void setHome(double lat, double lon);

    // Draws the runways and, when zoomed in, the airport codes. cx/cy: radar centre in the sprite.
    void draw(LGFX_Sprite& gfx, int cx, int cy, float pxPerKm, float rangeKm) const;

  private:
    struct Near {
        float x1, y1, x2, y2; // runway ends, km from home (x east, y north)
        float halfWidthKm;
        uint16_t airport;     // index into kRunwayAirports
    };
    struct Label {
        float x, y;           // airport centre (mean of its runway midpoints), km from home
        uint16_t airport;
    };

    double homeLat_ = NAN;
    double homeLon_ = NAN;
    std::vector<Near> near_;
    std::vector<Label> labels_;
};
