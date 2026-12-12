#pragma once

#include <ProjectUtils.h>

#include "Geo.h"

// The user's settings, stored by ProjectUtils and edited on the device's home page. The storage
// keys are used only inside this class, so a typo cannot slip into the rest of the code.
class RadarSettings {
  public:
    // Range at the outer ring: any value in this span from the web slider
    static constexpr float kMinRangeKm = 2;
    static constexpr float kMaxRangeKm = 150;

    void begin(pu::RamLog& log);

    // Fields on the home page, in the "Location" and "Display" sections
    void addLocationFields(pu::Page& page);
    void addDisplayFields(pu::Page& page);

    // Home position; (0, 0) means not set.
    geo::LatLon home() const;
    bool hasHome() const;
    void setHome(geo::LatLon home);

    float rangeKm() const; // within kMinRangeKm..kMaxRangeKm
    void setRangeKm(float rangeKm);

    int brightnessPercent() const;
    bool sweep() const;
    bool showType() const;   // aircraft type below the callsign
    bool showVector() const; // heading line
    bool runways() const;
    bool metric() const; // m and km/h instead of ft and kt

  private:
    pu::Settings store_;
};
