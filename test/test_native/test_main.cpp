// Host-side unit tests for the hardware-independent parts. Run with: pio test -e native

#include <unity.h>

#include <initializer_list>
#include <string>
#include <utility>

#include "Button.h"
#include "Geo.h"
#include "Traffic.h"
#include "ViewController.h"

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

constexpr geo::LatLon kHome{47.0, 8.0};

// `km` east of kHome, on the same latitude.
geo::LatLon east(double km) {
    return {kHome.lat, kHome.lon + km / (geo::kKmPerDegLat * cos(kHome.lat * geo::kDegToRad))};
}

void test_geo_wrap_lon() {
    TEST_ASSERT_DOUBLE_WITHIN(1e-9, -170.0, geo::wrapLon(190.0));
    TEST_ASSERT_DOUBLE_WITHIN(1e-9, 170.0, geo::wrapLon(-190.0));
    TEST_ASSERT_DOUBLE_WITHIN(1e-9, 45.0, geo::wrapLon(45.0));
}

void test_geo_local_km() {
    geo::Vec2 km = geo::toLocalKm({47.0, 8.0}, {48.0, 8.0}); // one degree north: about 111.2 km
    TEST_ASSERT_FLOAT_WITHIN(0.01F, 0.0F, km.x);
    TEST_ASSERT_FLOAT_WITHIN(0.1F, 111.2F, km.y);
    km = geo::toLocalKm({60.0, 8.0}, {60.0, 9.0}); // one degree east at 60 N: half of that
    TEST_ASSERT_FLOAT_WITHIN(0.1F, 55.6F, km.x);
    TEST_ASSERT_FLOAT_WITHIN(0.01F, 0.0F, km.y);
    km = geo::toLocalKm({0.0, 179.5}, {0.0, -179.5}); // across the date line: 1 degree east
    TEST_ASSERT_FLOAT_WITHIN(0.1F, 111.2F, km.x);
}

void test_geo_move_round_trip() {
    const geo::LatLon moved = geo::move(kHome, 30.0F, 10.0F); // 10 km to the north-north-east
    const geo::Vec2 km = geo::toLocalKm(kHome, moved);
    TEST_ASSERT_FLOAT_WITHIN(0.01F, 5.0F, km.x);
    TEST_ASSERT_FLOAT_WITHIN(0.01F, 8.66F, km.y);
}

// ---------- Traffic ----------

AircraftFix eastbound(uint32_t icao, geo::LatLon position, float seenPosS = 0) {
    AircraftFix fix;
    fix.icao = icao;
    fix.position = position;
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

// Shown position of the only track, km from kHome.
geo::Vec2 shownKm(const Traffic& traffic, uint32_t atMs) {
    return geo::toLocalKm(kHome, traffic.position(traffic.tracks().front(), atMs));
}

void test_traffic_predicts_along_the_track() {
    Traffic traffic;
    traffic.merge(snapshot(10000, {eastbound(1, kHome)}));
    TEST_ASSERT_EQUAL(1, traffic.tracks().size());
    TEST_ASSERT_FLOAT_WITHIN(0.01F, 0.0F, shownKm(traffic, 10000).x);
    const geo::Vec2 km = shownKm(traffic, 20000);
    TEST_ASSERT_FLOAT_WITHIN(0.01F, 1.852F, km.x);
    TEST_ASSERT_FLOAT_WITHIN(0.01F, 0.0F, km.y);
}

void test_traffic_accounts_for_the_position_age() {
    Traffic traffic;
    traffic.merge(snapshot(10000, {eastbound(1, kHome, 2.0F)})); // position 2 s old on arrival
    TEST_ASSERT_FLOAT_WITHIN(0.01F, 0.370F, shownKm(traffic, 10000).x);
}

void test_traffic_ignores_stale_positions() {
    Traffic traffic;
    traffic.merge(snapshot(60000, {eastbound(1, kHome, 31.0F)}));
    TEST_ASSERT_EQUAL(0, traffic.tracks().size());
}

void test_traffic_does_not_move_aircraft_on_the_ground() {
    Traffic traffic;
    AircraftFix fix = eastbound(1, kHome);
    fix.onGround = true;
    traffic.merge(snapshot(10000, {fix}));
    TEST_ASSERT_FLOAT_WITHIN(0.001F, 0.0F, shownKm(traffic, 20000).x);
}

void test_traffic_blends_a_correction_smoothly() {
    Traffic traffic;
    traffic.merge(snapshot(10000, {eastbound(1, kHome)}));
    // 5 s later the predicted position is 0.926 km east; the new fix says 1.5 km east
    const float before = shownKm(traffic, 15000).x;
    traffic.merge(snapshot(15000, {eastbound(1, east(1.5))}));
    TEST_ASSERT_FLOAT_WITHIN(0.01F, before, shownKm(traffic, 15000).x);         // no jump
    TEST_ASSERT_FLOAT_WITHIN(0.01F, 1.5F + 0.2778F, shownKm(traffic, 16500).x); // blended in
}

void test_traffic_drops_aircraft_missing_from_snapshots() {
    Traffic traffic;
    traffic.merge(snapshot(10000, {eastbound(1, kHome), eastbound(2, kHome)}));
    traffic.merge(snapshot(20000, {eastbound(2, kHome)}));
    TEST_ASSERT_EQUAL(2, traffic.tracks().size()); // 1 missing for 10 s: still kept
    traffic.merge(snapshot(31000, {eastbound(2, kHome)}));
    TEST_ASSERT_EQUAL(1, traffic.tracks().size());
    TEST_ASSERT_NOT_NULL(traffic.find(2));
    TEST_ASSERT_NULL(traffic.find(1));
}

void test_traffic_trail_keeps_the_last_positions() {
    Traffic traffic;
    for (int i = 0; i < 12; ++i) { // 1 km steps, more than the trail holds
        traffic.merge(snapshot(10000 + i * 1000, {eastbound(1, east(i))}));
    }
    const Traffic::Track& track = traffic.tracks().front();
    TEST_ASSERT_EQUAL(Traffic::kTrailLength, track.trailCount);
    const geo::Vec2 newest = geo::toLocalKm(kHome, track.trail[Traffic::kTrailLength - 1]);
    TEST_ASSERT_FLOAT_WITHIN(0.01F, 10.0F, newest.x); // the previous fix
}

// ---------- ViewController ----------

using Gesture = Button::Gesture;
using Mode = ViewController::Mode;

// Three aircraft 2, 4 and 30 km east of home, standing still.
Traffic threeAircraft() {
    Traffic traffic;
    AircraftFix fixes[3] = {eastbound(4, east(4)), eastbound(2, east(2)), eastbound(30, east(30))};
    for (AircraftFix& fix : fixes) {
        fix.hasVelocity = false;
    }
    traffic.merge(snapshot(1000, {fixes[0], fixes[1], fixes[2]}));
    return traffic;
}

void test_view_range_presets_cycle() {
    TEST_ASSERT_EQUAL_FLOAT(10, ViewController::nextPresetKm(5));
    TEST_ASSERT_EQUAL_FLOAT(25, ViewController::nextPresetKm(12)); // between presets: next up
    TEST_ASSERT_EQUAL_FLOAT(5, ViewController::nextPresetKm(100)); // after the largest: first
    TEST_ASSERT_EQUAL_FLOAT(5, ViewController::nextPresetKm(150));
}

void test_view_tap_in_radar_mode_asks_for_the_next_range() {
    ViewController view;
    const Traffic traffic = threeAircraft();
    const auto range = view.handle(Gesture::Tap, traffic, {kHome, 10}, 1000);
    TEST_ASSERT_TRUE(range.has_value());
    TEST_ASSERT_EQUAL_FLOAT(25, *range);
    TEST_ASSERT_TRUE(view.mode() == Mode::Radar);
}

void test_view_focus_selects_by_distance_within_range() {
    ViewController view;
    const Traffic traffic = threeAircraft();
    const ViewController::Area area{kHome, 10}; // the one 30 km away is outside
    view.handle(Gesture::Long, traffic, area, 1000);
    TEST_ASSERT_TRUE(view.mode() == Mode::Focus);
    TEST_ASSERT_EQUAL_UINT32(2, view.selectedIcao()); // nearest first
    TEST_ASSERT_FALSE(view.handle(Gesture::Tap, traffic, area, 1000).has_value());
    TEST_ASSERT_EQUAL_UINT32(4, view.selectedIcao());
    view.handle(Gesture::Tap, traffic, area, 1000);
    TEST_ASSERT_EQUAL_UINT32(2, view.selectedIcao()); // wrapped around
}

void test_view_focus_needs_an_aircraft_in_range() {
    ViewController view;
    const Traffic traffic = threeAircraft();
    view.handle(Gesture::Long, traffic, {kHome, 1}, 1000);
    TEST_ASSERT_TRUE(view.mode() == Mode::Radar);
}

void test_view_follow_and_back() {
    ViewController view;
    const Traffic traffic = threeAircraft();
    const ViewController::Area area{kHome, 10};
    view.handle(Gesture::Long, traffic, area, 1000);
    view.handle(Gesture::Long, traffic, area, 1000);
    TEST_ASSERT_TRUE(view.mode() == Mode::Follow);
    view.handle(Gesture::Back, traffic, area, 1000);
    TEST_ASSERT_TRUE(view.mode() == Mode::Focus);
    view.handle(Gesture::Back, traffic, area, 1000);
    TEST_ASSERT_TRUE(view.mode() == Mode::Radar);
}

void test_view_lost_selection_falls_back_to_the_nearest() {
    ViewController view;
    Traffic traffic = threeAircraft();
    const ViewController::Area area{kHome, 10};
    view.handle(Gesture::Long, traffic, area, 1000); // selects 2
    AircraftFix four = eastbound(4, east(4));
    four.hasVelocity = false;
    traffic.merge(snapshot(25000, {four})); // 2 and 30 are gone
    view.checkSelection(traffic, area, 25000);
    TEST_ASSERT_TRUE(view.mode() == Mode::Focus);
    TEST_ASSERT_EQUAL_UINT32(4, view.selectedIcao());
    traffic.clear();
    view.checkSelection(traffic, area, 25000);
    TEST_ASSERT_TRUE(view.mode() == Mode::Radar);
}

void test_view_range_eases_in_log_scale() {
    ViewController view;
    TEST_ASSERT_EQUAL_FLOAT(10, view.shownRangeKm(10, 0)); // first frame: no animation
    const float after = view.shownRangeKm(40, 150);        // one time constant later
    // 63 % of the way in log scale: 10 * 4^0.632 = 24.0
    TEST_ASSERT_FLOAT_WITHIN(0.2F, 24.0F, after);
    TEST_ASSERT_EQUAL_FLOAT(40, view.shownRangeKm(40, 2000)); // settles exactly
}

void test_view_centre_follows_the_aircraft() {
    ViewController view;
    const Traffic traffic = threeAircraft();
    const ViewController::Area area{kHome, 10};
    view.shownCentre(traffic, kHome, 1000);
    view.handle(Gesture::Long, traffic, area, 1000);
    view.handle(Gesture::Long, traffic, area, 1000); // follow aircraft 2, 2 km east
    TEST_ASSERT_FLOAT_WITHIN(0.01F, 0.0F,
                             geo::toLocalKm(kHome, view.shownCentre(traffic, kHome, 1000)).x);
    TEST_ASSERT_FLOAT_WITHIN(0.01F, 2.0F,
                             geo::toLocalKm(kHome, view.shownCentre(traffic, kHome, 3000)).x);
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
    RUN_TEST(test_view_range_presets_cycle);
    RUN_TEST(test_view_tap_in_radar_mode_asks_for_the_next_range);
    RUN_TEST(test_view_focus_selects_by_distance_within_range);
    RUN_TEST(test_view_focus_needs_an_aircraft_in_range);
    RUN_TEST(test_view_follow_and_back);
    RUN_TEST(test_view_lost_selection_falls_back_to_the_nearest);
    RUN_TEST(test_view_range_eases_in_log_scale);
    RUN_TEST(test_view_centre_follows_the_aircraft);
    return UNITY_END();
}
