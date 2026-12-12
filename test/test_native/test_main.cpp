// Host-side unit tests for the hardware-independent parts. Run with: pio test -e native

#include <unity.h>

#include <initializer_list>
#include <string>
#include <utility>

#include "Button.h"
#include "Geo.h"
#include "Traffic.h"

void setUp() {}
void tearDown() {}

// ---------- Button ----------

// Plays a script of (pressed, duration in ms) steps, polling every 5 ms like the main loop, and
// returns the gestures seen as letters: T(ap), L(ong), B(ack).
std::string gestures(std::initializer_list<std::pair<bool, int>> steps) {
    Button button;
    std::string seen;
    uint32_t now = 1000;
    auto run = [&](bool pressed, int durationMs) {
        for (int elapsed = 0; elapsed < durationMs; elapsed += 5, now += 5) {
            switch (button.update(pressed, now)) {
            case Button::Gesture::Tap:
                seen += 'T';
                break;
            case Button::Gesture::Long:
                seen += 'L';
                break;
            case Button::Gesture::Back:
                seen += 'B';
                break;
            case Button::Gesture::None:
                break;
            }
        }
    };
    for (const auto& [pressed, durationMs] : steps) {
        run(pressed, durationMs);
    }
    run(false, 1000); // released afterwards, so pending taps come out
    return seen;
}

void test_button_tap() {
    TEST_ASSERT_EQUAL_STRING("T", gestures({{true, 120}}).c_str());
}

void test_button_long_press_is_reported_once() {
    TEST_ASSERT_EQUAL_STRING("L", gestures({{true, 800}}).c_str());
    TEST_ASSERT_EQUAL_STRING("L", gestures({{true, 3000}}).c_str());
}

void test_button_two_taps() {
    TEST_ASSERT_EQUAL_STRING("TT", gestures({{true, 120}, {false, 600}, {true, 120}}).c_str());
    TEST_ASSERT_EQUAL_STRING("TT", gestures({{true, 120}, {false, 150}, {true, 120}}).c_str());
}

void test_button_tap_then_immediate_long_press_is_back() {
    TEST_ASSERT_EQUAL_STRING("B", gestures({{true, 120}, {false, 150}, {true, 800}}).c_str());
}

void test_button_tap_pause_long_press() {
    TEST_ASSERT_EQUAL_STRING("TL", gestures({{true, 120}, {false, 600}, {true, 800}}).c_str());
}

void test_button_long_press_then_tap() {
    TEST_ASSERT_EQUAL_STRING("LT", gestures({{true, 800}, {false, 200}, {true, 120}}).c_str());
}

void test_button_ignores_contact_bounce() {
    TEST_ASSERT_EQUAL_STRING("T", gestures({{true, 10}, {false, 10}, {true, 120}}).c_str());
}

// ---------- Geometry ----------

void test_geo_wrap_lon() {
    TEST_ASSERT_DOUBLE_WITHIN(1e-9, -170.0, geo::wrapLon(190.0));
    TEST_ASSERT_DOUBLE_WITHIN(1e-9, 170.0, geo::wrapLon(-190.0));
    TEST_ASSERT_DOUBLE_WITHIN(1e-9, 45.0, geo::wrapLon(45.0));
}

void test_geo_local_km() {
    float x = 0;
    float y = 0;
    geo::toLocalKm(47.0, 8.0, 48.0, 8.0, x, y); // one degree north: about 111.2 km
    TEST_ASSERT_FLOAT_WITHIN(0.01F, 0.0F, x);
    TEST_ASSERT_FLOAT_WITHIN(0.1F, 111.2F, y);
    geo::toLocalKm(60.0, 8.0, 60.0, 9.0, x, y); // one degree east at 60 N: half of that
    TEST_ASSERT_FLOAT_WITHIN(0.1F, 55.6F, x);
    TEST_ASSERT_FLOAT_WITHIN(0.01F, 0.0F, y);
    geo::toLocalKm(0.0, 179.5, 0.0, -179.5, x, y); // across the date line: 1 degree east
    TEST_ASSERT_FLOAT_WITHIN(0.1F, 111.2F, x);
}

void test_geo_move_round_trip() {
    double lat = 47.0;
    double lon = 8.0;
    geo::move(lat, lon, 30.0F, 10.0F); // 10 km to the north-north-east
    float x = 0;
    float y = 0;
    geo::toLocalKm(47.0, 8.0, lat, lon, x, y);
    TEST_ASSERT_FLOAT_WITHIN(0.01F, 5.0F, x);
    TEST_ASSERT_FLOAT_WITHIN(0.01F, 8.66F, y);
}

// ---------- Traffic ----------

constexpr double kLat = 47.0;
constexpr double kLon = 8.0;

AircraftFix eastbound(uint32_t icao, double lon, float seenPosS = 0) {
    AircraftFix fix;
    fix.icao = icao;
    fix.lat = kLat;
    fix.lon = lon;
    fix.gsKt = 360; // 0.1 NM per second = 185.2 m/s
    fix.trackDeg = 90;
    fix.hasVelocity = true;
    fix.seenPosS = seenPosS;
    return fix;
}

TrafficSnapshot snapshot(uint32_t atMs, std::initializer_list<AircraftFix> fixes) {
    TrafficSnapshot result;
    result.receivedAtMs = atMs;
    result.aircraft = fixes;
    return result;
}

// Shown position of the only track, in km east/north of (kLat, kLon).
std::pair<float, float> shownKm(const Traffic& traffic, uint32_t atMs) {
    double lat = 0;
    double lon = 0;
    traffic.position(traffic.tracks().front(), atMs, lat, lon);
    float x = 0;
    float y = 0;
    geo::toLocalKm(kLat, kLon, lat, lon, x, y);
    return {x, y};
}

void test_traffic_predicts_along_the_track() {
    Traffic traffic;
    traffic.merge(snapshot(10000, {eastbound(1, kLon)}));
    TEST_ASSERT_EQUAL(1, traffic.tracks().size());
    TEST_ASSERT_FLOAT_WITHIN(0.01F, 0.0F, shownKm(traffic, 10000).first);
    const auto [x, y] = shownKm(traffic, 20000);
    TEST_ASSERT_FLOAT_WITHIN(0.01F, 1.852F, x);
    TEST_ASSERT_FLOAT_WITHIN(0.01F, 0.0F, y);
}

void test_traffic_accounts_for_the_position_age() {
    Traffic traffic;
    traffic.merge(snapshot(10000, {eastbound(1, kLon, 2.0F)})); // position 2 s old on arrival
    TEST_ASSERT_FLOAT_WITHIN(0.01F, 0.370F, shownKm(traffic, 10000).first);
}

void test_traffic_ignores_stale_positions() {
    Traffic traffic;
    traffic.merge(snapshot(60000, {eastbound(1, kLon, 31.0F)}));
    TEST_ASSERT_EQUAL(0, traffic.tracks().size());
}

void test_traffic_does_not_move_aircraft_on_the_ground() {
    Traffic traffic;
    AircraftFix fix = eastbound(1, kLon);
    fix.onGround = true;
    traffic.merge(snapshot(10000, {fix}));
    TEST_ASSERT_FLOAT_WITHIN(0.001F, 0.0F, shownKm(traffic, 20000).first);
}

void test_traffic_blends_a_correction_smoothly() {
    Traffic traffic;
    traffic.merge(snapshot(10000, {eastbound(1, kLon)}));
    // 5 s later the predicted position is 0.926 km east; the new fix says 1.5 km east
    const double lon = kLon + 1.5 / (111.195 * cos(kLat * geo::kDegToRad));
    const float before = shownKm(traffic, 15000).first;
    traffic.merge(snapshot(15000, {eastbound(1, lon)}));
    TEST_ASSERT_FLOAT_WITHIN(0.01F, before, shownKm(traffic, 15000).first);         // no jump
    TEST_ASSERT_FLOAT_WITHIN(0.01F, 1.5F + 0.2778F, shownKm(traffic, 16500).first); // blended in
}

void test_traffic_drops_aircraft_missing_from_snapshots() {
    Traffic traffic;
    traffic.merge(snapshot(10000, {eastbound(1, kLon), eastbound(2, kLon)}));
    traffic.merge(snapshot(20000, {eastbound(2, kLon)}));
    TEST_ASSERT_EQUAL(2, traffic.tracks().size()); // 1 missing for 10 s: still kept
    traffic.merge(snapshot(31000, {eastbound(2, kLon)}));
    TEST_ASSERT_EQUAL(1, traffic.tracks().size());
    TEST_ASSERT_EQUAL_UINT32(2, traffic.tracks().front().fix.icao);
}

void test_traffic_trail_keeps_the_last_positions() {
    Traffic traffic;
    for (int i = 0; i < 12; ++i) { // 1 km steps, more than the trail holds
        const double lon = kLon + i / (111.195 * cos(kLat * geo::kDegToRad));
        traffic.merge(snapshot(10000 + i * 1000, {eastbound(1, lon)}));
    }
    const Traffic::Track& track = traffic.tracks().front();
    TEST_ASSERT_EQUAL(Traffic::kTrailLength, track.trailCount);
    float x = 0;
    float y = 0;
    geo::toLocalKm(kLat, kLon, track.trailLat[Traffic::kTrailLength - 1],
                   track.trailLon[Traffic::kTrailLength - 1], x, y);
    TEST_ASSERT_FLOAT_WITHIN(0.01F, 10.0F, x); // newest trail point: the previous fix
}

int main() {
    UNITY_BEGIN();
    RUN_TEST(test_button_tap);
    RUN_TEST(test_button_long_press_is_reported_once);
    RUN_TEST(test_button_two_taps);
    RUN_TEST(test_button_tap_then_immediate_long_press_is_back);
    RUN_TEST(test_button_tap_pause_long_press);
    RUN_TEST(test_button_long_press_then_tap);
    RUN_TEST(test_button_ignores_contact_bounce);
    RUN_TEST(test_geo_wrap_lon);
    RUN_TEST(test_geo_local_km);
    RUN_TEST(test_geo_move_round_trip);
    RUN_TEST(test_traffic_predicts_along_the_track);
    RUN_TEST(test_traffic_accounts_for_the_position_age);
    RUN_TEST(test_traffic_ignores_stale_positions);
    RUN_TEST(test_traffic_does_not_move_aircraft_on_the_ground);
    RUN_TEST(test_traffic_blends_a_correction_smoothly);
    RUN_TEST(test_traffic_drops_aircraft_missing_from_snapshots);
    RUN_TEST(test_traffic_trail_keeps_the_last_positions);
    return UNITY_END();
}
