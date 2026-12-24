#include "RadarSettings.h"

#include <algorithm>

namespace {

constexpr const char* kLat = "lat";
constexpr const char* kLon = "lon";
constexpr const char* kRangeKm = "rangeKm";
constexpr const char* kMaxRangeKmKey = "maxRangeKm";
constexpr const char* kBrightness = "brightness";
constexpr const char* kSweep = "sweep";
constexpr const char* kShowType = "showType";
constexpr const char* kShowVector = "showVector";
constexpr const char* kRunways = "runways";
constexpr const char* kMetric = "metric";

} // namespace

void RadarSettings::begin(pu::RamLog& log) {
    store_.begin("radar", &log);
    store_.define(kLat, 0.0);
    store_.define(kLon, 0.0);
    store_.define(kRangeKm, 10.0F);
    store_.define(kMaxRangeKmKey, 150.0F);
    store_.define(kBrightness, 60);
    store_.define(kSweep, true);
    store_.define(kShowType, true);
    store_.define(kShowVector, true);
    store_.define(kRunways, true);
    store_.define(kMetric, false);
    store_.loadAll();
}

void RadarSettings::addLocationFields(pu::Page& page) {
    page.number(store_, kLat, "Latitude").min(-90).max(90).step(0.0001);
    page.number(store_, kLon, "Longitude").min(-180).max(180).step(0.0001);
}

void RadarSettings::addDisplayFields(pu::Page& page) {
    page.slider(store_, kRangeKm, "Range")
        .min(kMinRangeKm)
        .max([this]() { return static_cast<double>(maxRangeKm()); })
        .step(1)
        .unit("km");
    page.slider(store_, kMaxRangeKmKey, "Max range")
        .min(kMinMaxRangeKm)
        .max(kMaxRangeKm)
        .step(5)
        .unit("km")
        .onChange([this]() { setRangeKm(rangeKm()); }); // keep the range within the new maximum
    page.slider(store_, kBrightness, "Brightness").unit("%");
    page.toggle(store_, kSweep, "Radar sweep");
    page.toggle(store_, kShowType, "Aircraft type in labels");
    page.toggle(store_, kShowVector, "Heading line");
    page.toggle(store_, kRunways, "Runways");
    page.toggle(store_, kMetric, "Metric units (m, km/h)");
}

geo::LatLon RadarSettings::home() const {
    return {store_.getDouble(kLat), store_.getDouble(kLon)};
}

bool RadarSettings::hasHome() const {
    const geo::LatLon position = home();
    return position.lat != 0 || position.lon != 0;
}

void RadarSettings::setHome(geo::LatLon home) {
    store_.set(kLat, home.lat);
    store_.set(kLon, home.lon);
}

float RadarSettings::rangeKm() const {
    return std::clamp(store_.getFloat(kRangeKm), kMinRangeKm, maxRangeKm());
}

float RadarSettings::maxRangeKm() const {
    return std::clamp(store_.getFloat(kMaxRangeKmKey), kMinMaxRangeKm, kMaxRangeKm);
}

void RadarSettings::setRangeKm(float rangeKm) {
    store_.set(kRangeKm, rangeKm);
}

int RadarSettings::brightnessPercent() const {
    return store_.getInt(kBrightness);
}

bool RadarSettings::sweep() const {
    return store_.getBool(kSweep);
}

bool RadarSettings::showType() const {
    return store_.getBool(kShowType);
}

bool RadarSettings::showVector() const {
    return store_.getBool(kShowVector);
}

bool RadarSettings::runways() const {
    return store_.getBool(kRunways);
}

bool RadarSettings::metric() const {
    return store_.getBool(kMetric);
}
