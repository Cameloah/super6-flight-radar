// Super6 - Desktop Flight Radar
//
// Live air traffic around a set location on a round 240x240 display. Aircraft data comes from
// adsb.fi in a background task (AdsbClient), is tracked and extrapolated between polls (Traffic)
// and drawn into a full-screen sprite that is pushed in one go, so nothing flickers (Radar).

#include <Arduino.h>
#include <HTTPClient.h>
#include <ProjectUtils.h>
#include <WiFi.h>

#include <algorithm>
#include <vector>

#include "AdsbClient.h"
#include "Button.h"
#include "Display.h"
#include "Geo.h"
#include "Pins.h"
#include "Radar.h"
#include "Runways.h"
#include "Traffic.h"

namespace {

pu::Config config;
pu::Settings radarSettings;

Display lcd;
LGFX_Sprite band(&lcd); // half-screen frame buffer, see Radar

AdsbClient adsb;
float framesPerSecond = 0;    // measured over the last second
uint32_t bootScreenUntil = 0; // the start screen stays until then, then the radar takes over

constexpr pu::Semver kVersion{1, 0, 0};
Traffic traffic;
Radar radar;
Runways runways;

constexpr int kSize = 240;
// Data is requested for a larger radius than shown, for the dots at the rim
constexpr float kFetchRangeFactor = 1.6F;
// Range at the outer ring: any value in this span from the web slider, presets from the button
constexpr float kMinRangeKm = 2;
constexpr float kMaxRangeKm = 150;
const float kPresetsKm[] = {5, 10, 25, 50, 100};
constexpr uint32_t kFrameMs = 33; // about 30 frames per second
// Zoom animation: the shown range closes ~63 % of the gap to the set range every kZoomTauMs
constexpr float kZoomTauMs = 150;

float targetRangeKm() {
    return constrain(radarSettings.getFloat("rangeKm"), kMinRangeKm, kMaxRangeKm);
}

// Moves the shown range towards the set one; evenly in log scale, so zooming feels uniform.
float shownRangeKm(uint32_t nowMs) {
    static float shown = 0;
    static uint32_t lastMs = 0;
    const float target = targetRangeKm();
    if (shown <= 0) {
        shown = target;
    } else {
        const float step = 1.0F - expf(-static_cast<float>(nowMs - lastMs) / kZoomTauMs);
        shown *= powf(target / shown, step);
        if (fabsf(shown - target) < target * 0.002F) {
            shown = target;
        }
    }
    lastMs = nowMs;
    return shown;
}

Button button;

// Button-driven view modes:
//   Radar  - normal view around home. Tap: next range. Long: Focus on the nearest aircraft.
//   Focus  - one aircraft selected with an info panel, the others dimmed. Tap: next aircraft
//            (by distance). Long: Follow it. Back: Radar.
//   Follow - the radar centre moves with the selected aircraft. Tap: next range. Back: Focus.
enum class Mode : uint8_t { Radar, Focus, Follow };
Mode mode = Mode::Radar;
uint32_t selectedIcao = 0;

void nextRangePreset() {
    float next = kPresetsKm[0]; // after the largest back to the first
    for (const float preset : kPresetsKm) {
        if (preset > targetRangeKm() + 0.5F) {
            next = preset;
            break;
        }
    }
    radarSettings.set("rangeKm", next);
}

const Traffic::Track* findTrack(uint32_t icao) {
    for (const Traffic::Track& track : traffic.tracks()) {
        if (track.fix.icao == icao) {
            return &track;
        }
    }
    return nullptr;
}

// Selects the aircraft nearest to home (first == true) or the next farther one after the current
// selection, wrapping around. Only aircraft inside the shown range count. Returns false if there
// is none.
bool selectAircraft(bool first) {
    const double homeLat = radarSettings.getDouble("lat");
    const double homeLon = radarSettings.getDouble("lon");
    const float rangeKm = targetRangeKm();
    std::vector<std::pair<float, uint32_t>> candidates; // distance, icao
    for (const Traffic::Track& track : traffic.tracks()) {
        double lat;
        double lon;
        traffic.position(track, millis(), lat, lon);
        float x;
        float y;
        geo::toLocalKm(homeLat, homeLon, lat, lon, x, y);
        const float dist = sqrtf(x * x + y * y);
        if (dist <= rangeKm) {
            candidates.emplace_back(dist, track.fix.icao);
        }
    }
    if (candidates.empty()) {
        return false;
    }
    std::sort(candidates.begin(), candidates.end());
    size_t next = 0;
    if (!first) {
        for (size_t i = 0; i < candidates.size(); ++i) {
            if (candidates[i].second == selectedIcao) {
                next = (i + 1) % candidates.size();
                break;
            }
        }
    }
    selectedIcao = candidates[next].second;
    return true;
}

void handleButton() {
    switch (button.update(digitalRead(pins::kButton) == LOW, millis())) {
    case Button::Gesture::Tap:
        if (mode == Mode::Focus) {
            selectAircraft(false);
        } else {
            nextRangePreset();
        }
        break;
    case Button::Gesture::Long:
        if (mode == Mode::Radar && selectAircraft(true)) {
            mode = Mode::Focus;
        } else if (mode == Mode::Focus) {
            mode = Mode::Follow;
        }
        break;
    case Button::Gesture::Back:
        mode = mode == Mode::Follow ? Mode::Focus : Mode::Radar;
        break;
    case Button::Gesture::None:
        break;
    }
}

// The selected aircraft can disappear (out of the data area, or no longer received): fall back to
// the nearest one in Focus, or to the radar when there is none.
void checkSelection() {
    if (mode == Mode::Radar || findTrack(selectedIcao) != nullptr) {
        return;
    }
    mode = selectAircraft(true) ? Mode::Focus : Mode::Radar;
}

// Radar centre: home, or the followed aircraft. Eased like the zoom, so entering and leaving
// Follow pans smoothly.
void radarCentre(uint32_t nowMs, double& lat, double& lon) {
    static double shownLat = NAN;
    static double shownLon = NAN;
    static uint32_t lastMs = 0;
    lat = radarSettings.getDouble("lat");
    lon = radarSettings.getDouble("lon");
    const Traffic::Track* followed = mode == Mode::Follow ? findTrack(selectedIcao) : nullptr;
    if (followed != nullptr) {
        traffic.position(*followed, nowMs, lat, lon);
    }
    if (isnan(shownLat)) {
        shownLat = lat;
        shownLon = lon;
    } else {
        const double step = 1.0 - exp(-static_cast<double>(nowMs - lastMs) / kZoomTauMs);
        shownLat += (lat - shownLat) * step;
        shownLon += geo::wrapLon(lon - shownLon) * step;
        lat = shownLat;
        lon = shownLon;
    }
    lastMs = nowMs;
}

// The data area follows the radar centre; it is moved in steps so the query does not change
// every frame.
void updateQuery(double lat, double lon) {
    constexpr float kRequeryKm = 3;
    static double lastLat = NAN;
    static double lastLon = NAN;
    static float lastRange = -1;
    const float rangeKm = targetRangeKm();
    float dx = kRequeryKm;
    float dy = 0;
    if (!isnan(lastLat)) {
        geo::toLocalKm(lastLat, lastLon, lat, lon, dx, dy);
    }
    if (dx * dx + dy * dy >= kRequeryKm * kRequeryKm || rangeKm != lastRange) {
        lastLat = lat;
        lastLon = lon;
        lastRange = rangeKm;
        adsb.setQuery(lat, lon, rangeKm * kFetchRangeFactor);
    }
}

String locationStatus = "not set";

// Approximate location from the public IP address (city level, typically a few km off).
// Browser geolocation is not an option: browsers only allow it on HTTPS pages.
void locateByIp() {
    HTTPClient http;
    http.begin("http://ip-api.com/json/?fields=status,message,lat,lon,city");
    const int code = http.GET();
    if (code != 200) {
        locationStatus = "lookup failed (HTTP " + String(code) + ")";
        http.end();
        return;
    }
    JsonDocument doc;
    const DeserializationError err = deserializeJson(doc, http.getStream());
    http.end();
    if (err || doc["status"] != "success") {
        locationStatus = "lookup failed: " + String(doc["message"] | err.c_str());
        return;
    }
    radarSettings.set("lat", doc["lat"].as<double>());
    radarSettings.set("lon", doc["lon"].as<double>());
    locationStatus = "near " + doc["city"].as<String>() + " (from IP address)";
    ProjectUtils.log().info("Location set from IP: %s", locationStatus.c_str());
}

void buildHomePage() {
    pu::Page& home = ProjectUtils.web().home("Super6");
    home.section("Location");
    home.number(radarSettings, "lat", "Latitude").min(-90).max(90).step(0.0001);
    home.number(radarSettings, "lon", "Longitude").min(-180).max(180).step(0.0001);
    home.button("Locate me (approximate)", locateByIp);
    home.value("Location", []() { return locationStatus; });
    home.section("Display");
    home.slider(radarSettings, "rangeKm", "Range")
        .min(kMinRangeKm)
        .max(kMaxRangeKm)
        .step(1)
        .unit("km");
    home.slider(radarSettings, "brightness", "Brightness").unit("%");
    home.toggle(radarSettings, "sweep", "Radar sweep");
    home.toggle(radarSettings, "showType", "Aircraft type in labels");
    home.toggle(radarSettings, "showVector", "Heading line");
    home.toggle(radarSettings, "runways", "Runways");
    home.toggle(radarSettings, "metric", "Metric units (m, km/h)");
    home.section("Traffic");
    home.value("Aircraft shown", []() { return static_cast<double>(traffic.tracks().size()); })
        .decimals(0);
    home.value("Data", []() { return adsb.status(); });
    home.value("Frame rate", []() { return static_cast<double>(framesPerSecond); })
        .unit("fps")
        .decimals(0);
}

String versionText() {
    return "v" + String(kVersion.major) + "." + String(kVersion.minor) + "." +
           String(kVersion.patch);
}

// Start screen: project name, firmware version and the WiFi state below. Drawn straight onto the
// panel; it changes only twice, so there is nothing to flicker.
void drawBootScreen(const String& status, const String& detail, uint16_t statusColor) {
    constexpr int kCenter = kSize / 2;
    lcd.startWrite();
    lcd.fillScreen(lcd.color565(6, 12, 10));
    lcd.drawCircle(kCenter, kCenter, 114, lcd.color565(0, 80, 40));
    lcd.setTextDatum(middle_center);

    lcd.setFont(&fonts::FreeSansBold18pt7b);
    lcd.setTextColor(lcd.color565(0, 210, 100));
    lcd.drawString("Super6", kCenter, 78);
    lcd.setFont(&fonts::Font2);
    lcd.setTextColor(lcd.color565(170, 190, 180));
    lcd.drawString("Desktop Flight Radar", kCenter, 108);
    lcd.setTextColor(lcd.color565(110, 130, 120));
    lcd.drawString(versionText(), kCenter, 128);

    lcd.drawFastHLine(kCenter - 40, 146, 80, lcd.color565(0, 80, 40));
    lcd.setTextColor(statusColor);
    lcd.drawString(status, kCenter, 164);
    lcd.setFont(&fonts::Font0);
    lcd.setTextColor(lcd.color565(110, 130, 120));
    lcd.drawString(detail, kCenter, 184);
    lcd.endWrite();
}

// Applies changed settings: brightness, and a new home clears the traffic (and the selection).
void applySettings() {
    static double lastLat = NAN;
    static double lastLon = NAN;
    static int lastBrightness = -1;

    const double lat = radarSettings.getDouble("lat");
    const double lon = radarSettings.getDouble("lon");
    if (lat != lastLat || lon != lastLon) {
        lastLat = lat;
        lastLon = lon;
        traffic.clear();
        mode = Mode::Radar;
    }
    const int brightness = radarSettings.getInt("brightness");
    if (brightness != lastBrightness) {
        lastBrightness = brightness;
        lcd.setBrightness(map(brightness, 0, 100, 0, 255));
    }
}

} // namespace

void setup() {
    Serial.begin(115200);
    pinMode(pins::kButton, INPUT_PULLUP);

    // Allocate the 57 KB band buffer first, while internal RAM is still in one piece.
    lcd.init();
    band.setColorDepth(16);
    band.createSprite(kSize, kSize / 2);

    lcd.setBrightness(150);
    drawBootScreen("Connecting to WiFi...", "", lcd.color565(220, 220, 220));

    // The Super Mini's tiny chip antenna and LDO can't handle full TX power: WiFi neither
    // connects nor shows its access point. Lower it every time the radio starts.
    WiFi.onEvent(
        [](arduino_event_id_t, arduino_event_info_t) { WiFi.setTxPower(WIFI_POWER_8_5dBm); },
        ARDUINO_EVENT_WIFI_STA_START);
    WiFi.onEvent(
        [](arduino_event_id_t, arduino_event_info_t) { WiFi.setTxPower(WIFI_POWER_8_5dBm); },
        ARDUINO_EVENT_WIFI_AP_START);

    config.deviceName = "Super6";
    config.firmwareVersion = kVersion;
    config.githubRepo = "Cameloah/super6-flight-radar";
    ProjectUtils.begin(config); // waits while WiFi connects

    if (WiFi.isConnected()) {
        drawBootScreen(WiFi.localIP().toString(), ProjectUtils.wifi().hostname() + ".local",
                       lcd.color565(255, 255, 255));
    } else if (ProjectUtils.wifi().portalActive()) {
        drawBootScreen("WiFi setup", "Join '" + ProjectUtils.wifi().deviceName() + "'",
                       lcd.color565(255, 190, 60));
    } else {
        drawBootScreen("No WiFi", "retrying in the background", lcd.color565(255, 190, 60));
    }
    bootScreenUntil = millis() + 4000;

    radarSettings.begin("radar", &ProjectUtils.log());
    radarSettings.define("lat", 0.0);
    radarSettings.define("lon", 0.0);
    radarSettings.define("rangeKm", 10.0F);
    radarSettings.define("brightness", 60);
    radarSettings.define("sweep", true);
    radarSettings.define("showType", true);
    radarSettings.define("showVector", true);
    radarSettings.define("runways", true);
    radarSettings.define("metric", false);
    radarSettings.loadAll();

    buildHomePage();
    adsb.begin();
    updateQuery(radarSettings.getDouble("lat"), radarSettings.getDouble("lon"));
    applySettings();
    ProjectUtils.log().info("Frame buffer %s", band.getBuffer() ? "ok" : "FAILED");
}

void loop() {
    ProjectUtils.loop();
    handleButton();

    applySettings();

    TrafficSnapshot snapshot;
    if (adsb.takeSnapshot(snapshot)) {
        traffic.merge(snapshot);
    }
    checkSelection();

    static uint32_t lastFrame = 0;
    const uint32_t sinceFrame = millis() - lastFrame;
    if (sinceFrame < kFrameMs || static_cast<int32_t>(millis() - bootScreenUntil) < 0) {
        // Sleep instead of spinning so the core idles between frames; short
        // enough that button presses are still sampled every few ms.
        delay(sinceFrame < kFrameMs ? std::min<uint32_t>(kFrameMs - sinceFrame, 5) : 5);
        return;
    }
    {
        lastFrame = millis();
        Radar::View view;
        radarCentre(lastFrame, view.centreLat, view.centreLon);
        updateQuery(view.centreLat, view.centreLon);
        view.homeLat = radarSettings.getDouble("lat");
        view.homeLon = radarSettings.getDouble("lon");
        view.markHome = mode == Mode::Follow;
        view.focus = mode != Mode::Radar;
        view.selectedIcao = selectedIcao;
        const Traffic::Track* selected = view.focus ? findTrack(selectedIcao) : nullptr;
        AdsbClient::Route route;
        if (selected != nullptr && adsb.route(selected->fix.callsign, route)) {
            char text[32];
            snprintf(text, sizeof(text), "%s > %s  %s", route.from, route.to, route.toCity);
            view.route = text;
        }
        view.rangeKm = shownRangeKm(lastFrame);
        static char rangeLabel[12];
        snprintf(rangeLabel, sizeof(rangeLabel), "%.0f km", view.rangeKm);
        view.rangeLabel = rangeLabel;
        view.sweep = radarSettings.getBool("sweep");
        view.showType = radarSettings.getBool("showType");
        view.showVector = radarSettings.getBool("showVector");
        view.metric = radarSettings.getBool("metric");
        if (radarSettings.getBool("runways")) {
            runways.setCentre(view.centreLat, view.centreLon);
            view.runways = &runways;
        }
        view.status = WiFi.isConnected() ? adsb.status() : String("WiFi setup");
        radar.draw(lcd, band, traffic, view, millis());

        static uint32_t fpsSince = lastFrame;
        static uint32_t frames = 0;
        ++frames;
        if (lastFrame - fpsSince >= 1000) {
            framesPerSecond = frames * 1000.0F / static_cast<float>(lastFrame - fpsSince);
            fpsSince = lastFrame;
            frames = 0;
        }
    }
}
