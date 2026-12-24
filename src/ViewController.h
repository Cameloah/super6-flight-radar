#pragma once

#include <stdint.h>

#include <optional>

#include "Button.h"
#include "Geo.h"
#include "Traffic.h"

// What the radar shows, driven by the button: the mode, the selected aircraft, and the smoothly
// animated range and centre. No hardware dependency, so it is tested on the host.
//
//   Radar  - normal view around home. Tap: next range. Long: Focus on the nearest aircraft.
//   Focus  - one aircraft selected with an info panel, the others dimmed. Tap: next aircraft
//            (by distance). Long: Follow it. Back: Radar.
//   Follow - the radar centre moves with the selected aircraft. Tap: next range. Back: Focus.
class ViewController {
  public:
    enum class Mode : uint8_t { Radar, Focus, Follow };

    // Range presets the button steps through, km: those below the maximum range, then the
    // maximum itself
    static constexpr float kPresetsKm[] = {5, 10, 25, 50, 100, 200};
    // Animation: the shown range and centre close ~63 % of the gap to the target every kEaseMs
    static constexpr float kEaseMs = 150;

    // The view around which aircraft are selected: home and the set range; and the largest
    // range the button steps to.
    struct Area {
        geo::LatLon home;
        float rangeKm = 10;
        float maxRangeKm = 150;
    };

    // Applies a gesture. Returns the new range if the gesture asks for one.
    std::optional<float> handle(Button::Gesture gesture, const Traffic& traffic, const Area& area,
                                uint32_t nowMs);

    // The selected aircraft can disappear (out of the data area, or no longer received): selects
    // the nearest one instead, or goes back to Radar when there is none.
    void checkSelection(const Traffic& traffic, const Area& area, uint32_t nowMs);

    // Back to Radar, e.g. after the home position changed.
    void reset() { mode_ = Mode::Radar; }

    Mode mode() const { return mode_; }
    bool isFocused() const { return mode_ != Mode::Radar; }
    uint32_t selectedIcao() const { return selectedIcao_; }

    // Range and centre to draw at `nowMs`, moving smoothly towards the targets. Call once per
    // frame; the centre is the followed aircraft in Follow mode, home otherwise.
    float shownRangeKm(float targetKm, uint32_t nowMs);
    geo::LatLon shownCentre(const Traffic& traffic, geo::LatLon home, uint32_t nowMs);

    // The preset after `currentKm`, or `maxKm` after the last preset below it; after `maxKm`
    // the smallest preset again.
    static float nextPresetKm(float currentKm, float maxKm);

  private:
    // Selects the aircraft nearest to home (first) or the next farther one after the current
    // selection, wrapping around. Only aircraft inside the range count. False if there is none.
    bool select(bool first, const Traffic& traffic, const Area& area, uint32_t nowMs);

    Mode mode_ = Mode::Radar;
    uint32_t selectedIcao_ = 0;

    float shownRangeKm_ = 0; // 0: not shown yet
    uint32_t rangeAtMs_ = 0;
    geo::LatLon shownCentre_;
    bool hasCentre_ = false;
    uint32_t centreAtMs_ = 0;
};
