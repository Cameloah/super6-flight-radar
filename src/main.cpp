// Super6 - Desktop Flight Radar
//
// First milestone: display bring-up. Draws the radar scope into a full-screen sprite
// (frame buffer in internal RAM, pushed in one go: no flicker), reads the button and
// offers the location and range settings on the device's web page.

#include <Arduino.h>
#include <ProjectUtils.h>
#include <HTTPClient.h>
#include <WiFi.h>

#include "Display.h"
#include "Pins.h"

namespace {

pu::Config config;
pu::Settings radarSettings;

Display lcd;
LGFX_Sprite frame(&lcd);

constexpr int kSize = 240;
constexpr int kCenter = kSize / 2;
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

void drawScope(float sweepDeg) {
    frame.fillScreen(0x0841);
    const uint16_t ring = frame.color565(0, 90, 40);
    for (int r = 38; r <= 114; r += 38) {
        frame.drawCircle(kCenter, kCenter, r, ring);
    }
    frame.drawFastHLine(kCenter - 114, kCenter, 228, ring);
    frame.drawFastVLine(kCenter, kCenter - 114, 228, ring);

    // Sweep line with a short fading wedge behind it
    for (int i = 0; i < 24; ++i) {
        const float a = (sweepDeg - i * 1.5F - 90.0F) * DEG_TO_RAD;
        const uint8_t g = 200 - i * 8;
        frame.drawLine(kCenter, kCenter, kCenter + cosf(a) * 114, kCenter + sinf(a) * 114,
                       frame.color565(0, g, g / 3));
    }

    frame.setTextColor(TFT_WHITE);
    frame.setTextDatum(middle_center);
    frame.drawString("N", kCenter, 10);
    frame.drawString("S", kCenter, kSize - 10);
    frame.drawString("E", kSize - 10, kCenter);
    frame.drawString("W", 10, kCenter);

    frame.setTextColor(frame.color565(0, 200, 90));
    frame.drawString(String(kRangesKm[rangeIndex()], 0) + " km", kCenter, kCenter + 60);
    frame.drawString(WiFi.isConnected() ? WiFi.localIP().toString() : "WiFi setup",
                     kCenter, kCenter + 76);

    frame.fillCircle(kCenter, kCenter, 2, TFT_WHITE);
    frame.pushSprite(0, 0);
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
}

} // namespace

void setup() {
    Serial.begin(115200);
    pinMode(pins::kButton, INPUT_PULLUP);

    // Allocate the 115 KB frame buffer first, while internal RAM is still in one piece.
    lcd.init();
    frame.setColorDepth(16);
    frame.createSprite(kSize, kSize);

    config.deviceName = "Super6";
    config.firmwareVersion = pu::Semver{0, 1, 0};
    config.githubRepo = "Cameloah/super6-flight-radar";
    ProjectUtils.begin(config);

    radarSettings.begin("radar", &ProjectUtils.log());
    radarSettings.define("lat", 0.0);
    radarSettings.define("lon", 0.0);
    radarSettings.define("range", "10 km");
    radarSettings.define("brightness", 60);
    radarSettings.loadAll();

    buildHomePage();
    ProjectUtils.log().info("Frame buffer %s", frame.getBuffer() ? "ok" : "FAILED");
}

void loop() {
    ProjectUtils.loop();
    handleButton();

    static uint32_t lastFrame = 0;
    if (millis() - lastFrame >= 33) { // ~30 fps
        lastFrame = millis();
        lcd.setBrightness(map(radarSettings.getInt("brightness"), 0, 100, 0, 255));
        drawScope(fmodf(millis() * 0.09F, 360.0F)); // one turn every 4 s
    }
}
