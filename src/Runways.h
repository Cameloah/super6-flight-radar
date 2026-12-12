#pragma once

#define LGFX_USE_V1
#include <LovyanGFX.hpp>

#include <vector>

// Runways of large and medium airports near the radar centre, from a table built into the firmware
// (tools/gen_runways.py). The ones within reach are converted to local km around an anchor point
// once; while the centre moves (follow mode) they are only shifted, until it is kRebuildKm away.
class Runways {
  public:
    // Sets the radar centre. Cheap enough to call every frame: the runway list is only rebuilt
    // when the centre is far from the anchor it was built for.
    void setCentre(double lat, double lon);

    // Draws the runways and, when zoomed in, the airport codes. cx/cy: radar centre in the sprite.
    void draw(LGFX_Sprite& gfx, int cx, int cy, float pxPerKm, float rangeKm) const;

  private:
    struct Near {
        float x1, y1, x2, y2; // runway ends, km from the anchor (x east, y north)
        float halfWidthKm;
        uint16_t airport;     // index into kRunwayAirports
    };
    struct Label {
        float x, y;           // airport centre (mean of its runway midpoints), km from the anchor
        uint16_t airport;
    };

    void rebuild(double lat, double lon);

    double anchorLat_ = NAN;
    double anchorLon_ = NAN;
    float offsetX_ = 0; // centre relative to the anchor, km
    float offsetY_ = 0;
    std::vector<Near> near_;
    std::vector<Label> labels_;
};
