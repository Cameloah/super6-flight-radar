// Super6 - Desktop Flight Radar
//
// Live air traffic around a set location on a round 240x240 display. Aircraft data comes from
// adsb.fi in a background task (AdsbClient), is tracked and extrapolated between polls (Traffic)
// and drawn band by band into a sprite that is pushed to the panel, so nothing flickers (Radar).
// The button switches between the views (ViewController); settings live on the device's web page.

#include <Arduino.h>
#include <ProjectUtils.h>
#include <WiFi.h>

#include <algorithm>

#include "AdsbClient.h"
#include "BootScreen.h"
#include "Button.h"
#include "Display.h"
#include "FirmwareVersion.h" // generated from the git tag by tools/firmware_version.py
#include "IpLocation.h"
#include "Palette.h"
#include "Pins.h"
#include "Radar.h"
#include "RadarSettings.h"
#include "Runways.h"
#include "Traffic.h"
#include "ViewController.h"

namespace {

constexpr pu::Semver kVersion{kFirmwareMajor, kFirmwareMinor, kFirmwarePatch};
constexpr uint32_t kFrameMs = 33;        // about 30 frames per second
constexpr uint32_t kMaxSleepMs = 5;      // between frames; keeps the button responsive
constexpr uint32_t kBootScreenMs = 4000; // how long the start screen stays
// After power is plugged in, the LCD needs longer than the ESP32 to come up: initialised too
// early, it ignores the commands and stays black. A press of the reset button does not cut the
// LCD's power, so only a power-on start waits.
constexpr uint32_t kLcdPowerUpMs = 500;
constexpr float kStartBrightnessPercent = 75; // until the settings are loaded
constexpr float kFadePercentPerMs = 0.4F;     // brightness changes fade: 0 to 100 % in 250 ms
// A stuck network: WiFi connected, but no answer from adsb.fi for this long
constexpr uint32_t kStuckNetworkMs = 2 * 60 * 1000;
constexpr uint32_t kRestartAfterMs = 5 * 60 * 1000; // after restarting WiFi, if still stuck
constexpr float kFetchRangeFactor = 1.6F; // data radius / shown range, for the dots on the rim
constexpr float kRequeryKm = 3;           // the data area follows the centre in steps this big

pu::Config config;
RadarSettings settings;
Display lcd;
LGFX_Sprite band(&lcd); // half-screen frame buffer, see Radar
AdsbClient adsb;
Traffic traffic;
Radar radar;
Runways runways;
Button button;
ViewController view;

uint32_t bootScreenUntil = 0;
bool updateFailed = false; // an automatic update at boot failed: its message stays on screen
float framesPerSecond = 0; // measured over the last second
String locationStatus = "not set";

// Frames drawn per second, averaged over about a second.
class FrameCounter {
  public:
    void count(uint32_t nowMs) {
        ++frames_;
        if (nowMs - since_ >= 1000) {
            framesPerSecond =
                static_cast<float>(frames_) * 1000.0F / static_cast<float>(nowMs - since_);
            since_ = nowMs;
            frames_ = 0;
        }
    }

  private:
    uint32_t since_ = 0;
    uint32_t frames_ = 0;
} frameCounter;

ViewController::Area selectionArea() {
    return {settings.home(), settings.rangeKm(), settings.maxRangeKm()};
}

void handleButton(uint32_t nowMs) {
    const bool pressed = digitalRead(pins::kButton) == LOW;
    const Button::Gesture gesture = button.update(pressed, nowMs);
    if (const auto rangeKm = view.handle(gesture, traffic, selectionArea(), nowMs)) {
        settings.setRangeKm(*rangeKm);
    }
}

// The data area follows the radar centre in steps, so the query does not change every frame.
void updateQuery(geo::LatLon centre) {
    static geo::LatLon queried;
    static float queriedRangeKm = -1;
    const float rangeKm = settings.rangeKm();
    const bool moved = geo::toLocalKm(queried, centre).length() >= kRequeryKm;
    if (moved || rangeKm != queriedRangeKm) {
        queried = centre;
        queriedRangeKm = rangeKm;
        adsb.setQuery(centre, rangeKm * kFetchRangeFactor);
    }
}

// Reacts to changed settings: a new home clears the traffic and the selection.
void applySettings() {
    static geo::LatLon lastHome{NAN, NAN};

    const geo::LatLon home = settings.home();
    if (home.lat != lastHome.lat || home.lon != lastHome.lon) {
        lastHome = home;
        traffic.clear();
        view.reset();
    }
}

// Backlight PWM level for a brightness in percent. Squared: the eye sees light roughly as its
// square root, so equal steps of the slider look like equal steps of brightness.
uint8_t backlightLevel(float percent) {
    if (percent <= 0) {
        return 0;
    }
    const float fraction = std::min(percent, 100.0F) / 100.0F;
    return static_cast<uint8_t>(std::max(1L, lroundf(fraction * fraction * 255)));
}

// Fades the backlight towards the set brightness. The settings page sends new values in steps
// while the slider is dragged; this smooths them out.
void fadeBacklight(uint32_t nowMs) {
    static float shown = kStartBrightnessPercent;
    static uint32_t lastMs = nowMs;
    static uint8_t lastLevel = backlightLevel(kStartBrightnessPercent);

    const auto target = static_cast<float>(settings.brightnessPercent());
    const float maxStep = static_cast<float>(nowMs - lastMs) * kFadePercentPerMs;
    lastMs = nowMs;
    shown += std::clamp(target - shown, -maxStep, maxStep);
    const uint8_t level = backlightLevel(shown);
    if (level != lastLevel) {
        lastLevel = level;
        lcd.setBrightness(level);
    }
}

// Recovers from a stuck network: WiFi stays connected but no traffic passes (seen after the heap
// ran out during a request). Nothing else notices, as the connection is never reported lost.
// First the WiFi connection is restarted; if no answer comes after that either, the device.
void checkNetwork(uint32_t nowMs) {
    static uint32_t wifiRestartedAtMs = 0; // 0: not restarted
    if (wifiRestartedAtMs != 0 &&
        static_cast<int32_t>(adsb.lastAnswerMs() - wifiRestartedAtMs) > 0) {
        wifiRestartedAtMs = 0; // it helped
    }
    const uint32_t unansweredMs = adsb.unansweredForMs(nowMs);
    if (wifiRestartedAtMs == 0 && unansweredMs >= kStuckNetworkMs) {
        ProjectUtils.log().warn("No answer for %lu s with WiFi connected: restarting WiFi",
                                static_cast<unsigned long>(unansweredMs / 1000));
        wifiRestartedAtMs = nowMs | 1U;
        WiFi.disconnect(false, false);
        WiFi.reconnect();
    } else if (wifiRestartedAtMs != 0 && nowMs - wifiRestartedAtMs >= kRestartAfterMs &&
               unansweredMs >= kStuckNetworkMs) {
        ProjectUtils.log().warn("Still no answer after restarting WiFi: restarting");
        delay(100);
        ESP.restart();
    }
}

// Runs on the main loop (web callbacks do), so the display stands still during the request.
void locateMe() {
    const IpLocation location = locateByIp();
    if (!location.found) {
        locationStatus = location.place;
        return;
    }
    settings.setHome(location.position);
    locationStatus = "near " + location.place + " (from IP address)";
    ProjectUtils.log().info("Location set from IP: %s", locationStatus.c_str());
}

void buildHomePage() {
    pu::Page& home = ProjectUtils.web().home("Super6");
    home.section("Location");
    settings.addLocationFields(home);
    home.button("Locate me (approximate)", locateMe);
    home.value("Location", []() { return locationStatus; });
    home.section("Display");
    settings.addDisplayFields(home);
    home.section("Traffic");
    home.value("Aircraft shown", []() { return static_cast<double>(traffic.tracks().size()); })
        .decimals(0);
    home.value("Data", []() { return adsb.status(); });
    home.value("Frame rate", []() { return static_cast<double>(framesPerSecond); })
        .unit("fps")
        .decimals(0);
}

// Route line for the info panel, e.g. "FRA > JFK  New York"; empty if unknown. Returns false if
// the route cannot be the one the aircraft is flying (out of date), true otherwise.
bool routeText(const Traffic::Track* selected, char* out, size_t size) {
    AdsbClient::Route route;
    if (selected == nullptr || !adsb.route(selected->fix.callsign, route)) {
        out[0] = '\0';
        return true;
    }
    snprintf(out, size, "%s > %s  %s", route.from, route.to, route.toCity);
    return route.fits(selected->fix.position);
}

// Runs 30 times a second: no heap allocations in here, so memory does not fragment over time.
void drawFrame(uint32_t nowMs) {
    Radar::View frame;
    frame.centre = view.shownCentre(traffic, settings.home(), nowMs);
    updateQuery(frame.centre);
    frame.home = settings.home();
    frame.markHome = view.mode() == ViewController::Mode::Follow;
    frame.focus = view.isFocused();
    frame.selectedIcao = view.selectedIcao();
    char route[40];
    frame.routeFits =
        routeText(frame.focus ? traffic.find(view.selectedIcao()) : nullptr, route, sizeof(route));
    frame.route = route;
    frame.rangeKm = view.shownRangeKm(settings.rangeKm(), nowMs);
    frame.sweep = settings.sweep();
    frame.showType = settings.showType();
    frame.showVector = settings.showVector();
    frame.metric = settings.metric();
    if (settings.runways()) {
        runways.setCentre(frame.centre);
        frame.runways = &runways;
    }
    char status[AdsbClient::kStatusSize] = "WiFi setup";
    if (WiFi.isConnected()) {
        adsb.status(status, sizeof(status));
    }
    frame.status = status;
    radar.draw(lcd, band, traffic, frame, nowMs);
    frameCounter.count(nowMs);
}

void showConnectionOnBootScreen() {
    if (WiFi.isConnected()) {
        const String host = ProjectUtils.wifi().hostname() + ".local";
        drawBootScreen(lcd, kFirmwareVersionText, WiFi.localIP().toString().c_str(), host.c_str(),
                       palette::kStatusOk);
    } else if (ProjectUtils.wifi().portalActive()) {
        const String join = "Join '" + ProjectUtils.wifi().deviceName() + "'";
        drawBootScreen(lcd, kFirmwareVersionText, "WiFi setup", join.c_str(),
                       palette::kStatusWarning);
    } else {
        drawBootScreen(lcd, kFirmwareVersionText, "No WiFi", "retrying in the background",
                       palette::kStatusWarning);
    }
}

// A firmware update from GitHub: at boot (automatic updates) or started on the update page. The
// device restarts once it is installed; if it fails, the start screen or radar comes back.
void showUpdate(pu::UpdateState state, const String& tag, int percent) {
    if (state == pu::UpdateState::Installing) {
        if (percent == 0) {
            adsb.pause(); // not enough memory for its HTTPS connection next to the download
            const String status = "Updating to " + tag;
            drawBootScreen(lcd, kFirmwareVersionText, status.c_str(), "", palette::kStatusBusy);
        }
        drawProgressBar(lcd, percent);
    } else if (state == pu::UpdateState::Installed) {
        const String status = tag + " installed";
        drawBootScreen(lcd, kFirmwareVersionText, status.c_str(), "Restarting...",
                       palette::kStatusOk);
    } else if (state == pu::UpdateState::Failed) {
        drawBootScreen(lcd, kFirmwareVersionText, "Update failed", "details in the web log",
                       palette::kStatusWarning);
        adsb.resume();
        updateFailed = true;
        bootScreenUntil = millis() + kBootScreenMs; // the radar waits as after a start
    }
}

// The Super Mini's tiny chip antenna and LDO can't handle full TX power: WiFi neither connects nor
// shows its access point. Lowered every time the radio starts.
void limitWifiTxPower() {
    const auto lower = [](arduino_event_id_t, arduino_event_info_t) {
        WiFi.setTxPower(WIFI_POWER_8_5dBm);
    };
    WiFi.onEvent(lower, ARDUINO_EVENT_WIFI_STA_START);
    WiFi.onEvent(lower, ARDUINO_EVENT_WIFI_AP_START);
}

} // namespace

void setup() {
    Serial.begin(115200);
    pinMode(pins::kButton, INPUT_PULLUP);

    if (esp_reset_reason() == ESP_RST_POWERON) {
        delay(kLcdPowerUpMs);
    }
    // Allocate the 57 KB band buffer and the aircraft list first, while internal RAM is still in
    // one piece.
    lcd.init();
    band.setColorDepth(16);
    band.createSprite(lcd.width(), lcd.height() / 2);
    radar.begin();

    lcd.setBrightness(backlightLevel(kStartBrightnessPercent));
    drawBootScreen(lcd, kFirmwareVersionText, "Connecting to WiFi...", "", palette::kStatusBusy);

    limitWifiTxPower();
    config.deviceName = "Super6";
    config.firmwareVersion = kVersion;
    config.githubRepo = "Cameloah/super6-flight-radar";
    config.onUpdateProgress = showUpdate;
    ProjectUtils.begin(config); // waits while WiFi connects
    if (!updateFailed) {
        showConnectionOnBootScreen();
    }
    bootScreenUntil = millis() + kBootScreenMs;

    settings.begin(ProjectUtils.log());
    buildHomePage();
    adsb.begin(ProjectUtils.log());
    updateQuery(settings.home());
    applySettings();
    ProjectUtils.log().info("Frame buffer %s", band.getBuffer() != nullptr ? "ok" : "FAILED");
}

void loop() {
    ProjectUtils.loop();
    const uint32_t now = millis();
    handleButton(now);
    applySettings();
    fadeBacklight(now);
    checkNetwork(now);

    TrafficSnapshot snapshot;
    if (adsb.takeSnapshot(snapshot)) {
        traffic.merge(snapshot);
    }
    view.checkSelection(traffic, selectionArea(), now);

    static uint32_t lastFrame = 0;
    const uint32_t sinceFrame = now - lastFrame;
    const bool bootScreenShown = static_cast<int32_t>(now - bootScreenUntil) < 0;
    if (sinceFrame < kFrameMs || bootScreenShown) {
        // Sleep instead of spinning, so the core idles between frames
        delay(sinceFrame < kFrameMs ? std::min(kFrameMs - sinceFrame, kMaxSleepMs) : kMaxSleepMs);
        return;
    }
    lastFrame = now;
    drawFrame(now);
}
