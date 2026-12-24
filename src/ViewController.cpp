#include "ViewController.h"

#include <algorithm>
#include <utility>
#include <vector>

namespace {

// Fraction of the remaining gap to close after `elapsedMs` (exponential easing).
float easeStep(uint32_t elapsedMs) {
    return 1.0F - expf(-static_cast<float>(elapsedMs) / ViewController::kEaseMs);
}

} // namespace

std::optional<float> ViewController::handle(Button::Gesture gesture, const Traffic& traffic,
                                            const Area& area, uint32_t nowMs) {
    switch (gesture) {
    case Button::Gesture::Tap:
        if (mode_ == Mode::Focus) {
            select(false, traffic, area, nowMs);
            return std::nullopt;
        }
        return nextPresetKm(area.rangeKm, area.maxRangeKm);
    case Button::Gesture::Long:
        if (mode_ == Mode::Radar && select(true, traffic, area, nowMs)) {
            mode_ = Mode::Focus;
        } else if (mode_ == Mode::Focus) {
            mode_ = Mode::Follow;
        }
        return std::nullopt;
    case Button::Gesture::Back:
        mode_ = mode_ == Mode::Follow ? Mode::Focus : Mode::Radar;
        return std::nullopt;
    case Button::Gesture::None:
        return std::nullopt;
    }
    return std::nullopt;
}

void ViewController::checkSelection(const Traffic& traffic, const Area& area, uint32_t nowMs) {
    if (mode_ == Mode::Radar || traffic.find(selectedIcao_) != nullptr) {
        return;
    }
    mode_ = select(true, traffic, area, nowMs) ? Mode::Focus : Mode::Radar;
}

bool ViewController::select(bool first, const Traffic& traffic, const Area& area, uint32_t nowMs) {
    const geo::LocalProjection projection(area.home);
    std::vector<std::pair<float, uint32_t>> candidates; // distance, ICAO address
    for (const Traffic::Track& track : traffic.tracks()) {
        const float distKm = projection.toKm(traffic.position(track, nowMs)).length();
        if (distKm <= area.rangeKm) {
            candidates.emplace_back(distKm, track.fix.icao);
        }
    }
    if (candidates.empty()) {
        return false;
    }
    std::sort(candidates.begin(), candidates.end());
    size_t next = 0;
    if (!first) {
        const auto current =
            std::find_if(candidates.begin(), candidates.end(), [this](const auto& candidate) {
                return candidate.second == selectedIcao_;
            });
        if (current != candidates.end()) {
            next = (current - candidates.begin() + 1) % candidates.size();
        }
    }
    selectedIcao_ = candidates[next].second;
    return true;
}

float ViewController::shownRangeKm(float targetKm, uint32_t nowMs) {
    // Evenly in log scale, so zooming feels the same at every range
    if (shownRangeKm_ <= 0) {
        shownRangeKm_ = targetKm;
    } else {
        shownRangeKm_ *= powf(targetKm / shownRangeKm_, easeStep(nowMs - rangeAtMs_));
        if (fabsf(shownRangeKm_ - targetKm) < targetKm * 0.002F) {
            shownRangeKm_ = targetKm;
        }
    }
    rangeAtMs_ = nowMs;
    return shownRangeKm_;
}

geo::LatLon ViewController::shownCentre(const Traffic& traffic, geo::LatLon home, uint32_t nowMs) {
    geo::LatLon target = home;
    if (mode_ == Mode::Follow) {
        if (const Traffic::Track* followed = traffic.find(selectedIcao_)) {
            target = traffic.position(*followed, nowMs);
        }
    }
    if (!hasCentre_) {
        shownCentre_ = target;
        hasCentre_ = true;
    } else {
        const double step = easeStep(nowMs - centreAtMs_);
        shownCentre_.lat += (target.lat - shownCentre_.lat) * step;
        shownCentre_.lon += geo::wrapLon(target.lon - shownCentre_.lon) * step;
    }
    centreAtMs_ = nowMs;
    return shownCentre_;
}

float ViewController::nextPresetKm(float currentKm, float maxKm) {
    constexpr float kSlackKm = 0.5F; // a range set on the slider counts as the preset it is near
    if (currentKm >= maxKm - kSlackKm) {
        return kPresetsKm[0];
    }
    for (const float preset : kPresetsKm) {
        if (preset > currentKm + kSlackKm && preset < maxKm - kSlackKm) {
            return preset;
        }
    }
    return maxKm;
}
