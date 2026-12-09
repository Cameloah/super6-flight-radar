// Super6 - Desktop Flight Radar
//
// Live air traffic around a set location on a round 240x240 display. Aircraft data comes from
// adsb.fi in a background task (AdsbClient), is tracked and extrapolated between polls (Traffic)
// and drawn into a full-screen sprite that is pushed in one go, so nothing flickers (Radar).

#include <Arduino.h>
#include <ProjectUtils.h>
#include <HTTPClient.h>
#include <WiFi.h>

#include "AdsbClient.h"
#include "Display.h"
#include "Pins.h"
#include "Radar.h"
#include "Traffic.h"

namespace {

pu::Config config;
pu::Settings radarSettings;

Display lcd;
LGFX_Sprite band(&lcd); // half-screen frame buffer, see Radar

AdsbClient adsb;
uint32_t frameTimeUs = 0; // time to draw and send the last frame
Traffic traffic;
Radar radar;

constexpr int kSize = 240;
// Data is requested for a larger radius than shown, for the dots at the rim
constexpr float kFetchRangeFactor = 1.6F;
const float kRangesKm[] = {5, 10, 25, 50, 100};
const char* const kRangeNames[] = {"5 km", "10 km", "25 km", "50 km", "100 km"};
constexpr int kRangeCount = sizeof(kRangesKm) / sizeof(kRangesKm[0]);

int rangeIndex() {
    const String name = radarSettings.getString("range");
    for (int i = 0; i < kRangeCount; ++i) {
        if (name == kRangeNames[i]) {
            return i;
        }
    }
    return 1;
}

void handleButton() {
    static bool wasPressed = false;
    static uint32_t changedAt = 0;
    const bool pressed = digitalRead(pins::kButton) == LOW;
    if (pressed != wasPressed && millis() - changedAt > 30) { // debounce
        wasPressed = pressed;
        changedAt = millis();
        if (!pressed) { // tap on release: next range
            radarSettings.set("range", kRangeNames[(rangeIndex() + 1) % kRangeCount]);
        }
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
    home.select(radarSettings, "range", "Range", {"5 km", "10 km", "25 km", "50 km", "100 km"});
    home.slider(radarSettings, "brightness", "Brightness").unit("%");
    home.toggle(radarSettings, "sweep", "Radar sweep");
    home.toggle(radarSettings, "showType", "Aircraft type in labels");
    home.section("Traffic");
    home.value("Aircraft shown", []() { return static_cast<double>(traffic.tracks().size()); })
        .decimals(0);
    home.value("Data", []() { return adsb.status(); });
    home.value("Frame time", []() { return frameTimeUs / 1000.0; }).unit("ms").decimals(1);
}

// Applies changed settings: new query area, brightness. Clears the traffic if the home moved.
void applySettings() {
    static double lastLat = NAN;
    static double lastLon = NAN;
    static float lastRange = -1;
    static int lastBrightness = -1;

    const double lat = radarSettings.getDouble("lat");
    const double lon = radarSettings.getDouble("lon");
    const float rangeKm = kRangesKm[rangeIndex()];
    if (lat != lastLat || lon != lastLon || rangeKm != lastRange) {
        if (lat != lastLat || lon != lastLon) {
            traffic.clear();
        }
        lastLat = lat;
        lastLon = lon;
        lastRange = rangeKm;
        adsb.setQuery(lat, lon, rangeKm * kFetchRangeFactor);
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

    config.deviceName = "Super6";
    config.firmwareVersion = pu::Semver{0, 3, 0};
    config.githubRepo = "Cameloah/super6-flight-radar";
    ProjectUtils.begin(config);

    radarSettings.begin("radar", &ProjectUtils.log());
    radarSettings.define("lat", 0.0);
    radarSettings.define("lon", 0.0);
    radarSettings.define("range", "10 km");
    radarSettings.define("brightness", 60);
    radarSettings.define("sweep", true);
    radarSettings.define("showType", true);
    radarSettings.loadAll();

    buildHomePage();
    adsb.begin(); // before applySettings(), which sets the query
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

    static uint32_t lastFrame = 0;
    if (millis() - lastFrame >= 33) { // ~30 fps
        lastFrame = millis();
        Radar::View view;
        view.homeLat = radarSettings.getDouble("lat");
        view.homeLon = radarSettings.getDouble("lon");
        view.rangeKm = kRangesKm[rangeIndex()];
        view.rangeLabel = kRangeNames[rangeIndex()];
        view.sweep = radarSettings.getBool("sweep");
        view.showType = radarSettings.getBool("showType");
        view.status = WiFi.isConnected() ? adsb.status() : String("WiFi setup");
        const uint32_t started = micros();
        radar.draw(lcd, band, traffic, view, millis());
        frameTimeUs = micros() - started;
    }
}
