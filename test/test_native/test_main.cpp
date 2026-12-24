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

void test_geo_distance() {
    const geo::LatLon paris{48.7233, 2.3794}; // Orly
    const geo::LatLon milan{45.6306, 8.7281}; // Malpensa
    TEST_ASSERT_DOUBLE_WITHIN(5.0, 590.0, geo::distanceKm(paris, milan));
    TEST_ASSERT_DOUBLE_WITHIN(0.1, 111.2, geo::distanceKm({0.0, 179.5}, {0.0, -179.5}));
}

void test_geo_route_is_checked_against_the_position() {
    const geo::LatLon orly{48.7233, 2.3794};
    const geo::LatLon malpensa{45.6306, 8.7281};
    const geo::LatLon linate{45.4451, 9.2767};
    const geo::LatLon copenhagen{55.6179, 12.6560};
    const geo::LatLon nearAnklam{53.5, 13.2}; // a flight Milan to Copenhagen was seen here
    TEST_ASSERT_TRUE(geo::isOnTheWay(linate, copenhagen, nearAnklam));
    TEST_ASSERT_FALSE(geo::isOnTheWay(orly, malpensa, nearAnklam)); // stale route, same number
    TEST_ASSERT_TRUE(geo::isOnTheWay(orly, malpensa, orly));        // still at the gate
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

// New aircraft wait until there is room.
void test_traffic_tracks_at_most_kMaxTracks_aircraft() {
    Traffic traffic;
    TrafficSnapshot many;
    many.receivedAtMs = 10000;
    for (uint32_t icao = 1; icao <= Traffic::kMaxTracks + 5; ++icao) {
        many.aircraft.push_back(eastbound(icao, kHome));
    }
    traffic.merge(many);
    TEST_ASSERT_EQUAL(Traffic::kMaxTracks, traffic.tracks().size());
    TEST_ASSERT_NULL(traffic.find(Traffic::kMaxTracks + 1));

    // 1-10 go missing: at first they still fill the list, then they are dropped
    TrafficSnapshot rest;
    for (uint32_t icao = 11; icao <= Traffic::kMaxTracks + 5; ++icao) {
        rest.aircraft.push_back(eastbound(icao, kHome));
    }
    rest.receivedAtMs = 31000;
    traffic.merge(rest);
    TEST_ASSERT_NULL(traffic.find(Traffic::kMaxTracks + 1));
    TEST_ASSERT_EQUAL(Traffic::kMaxTracks - 10, traffic.tracks().size());
    rest.receivedAtMs = 36000;
    traffic.merge(rest);
    TEST_ASSERT_NOT_NULL(traffic.find(Traffic::kMaxTracks + 5));
    TEST_ASSERT_EQUAL(Traffic::kMaxTracks - 5, traffic.tracks().size());
}

// An aircraft flying east at 360 kt (0.1852 km/s), reported every 7 s: fix i at 10 s + 7 s * i.
constexpr double kKmPerSecond = 0.1852;
constexpr uint32_t kFixEveryMs = 7000;
uint32_t fixTime(int i) {
    return 10000 + kFixEveryMs * i;
}
Traffic flownFixes(int fixes) {
    Traffic traffic;
    for (int i = 0; i < fixes; ++i) {
        traffic.merge(snapshot(fixTime(i), {eastbound(1, east(kKmPerSecond * 7 * i))}));
    }
    return traffic;
}

void test_traffic_trail_points_are_spread_over_time() {
    const Traffic traffic = flownFixes(150); // 17.5 minutes
    const Traffic::Track& track = traffic.tracks().front();
    TEST_ASSERT_EQUAL(Traffic::kTrailLength, track.trailCount);
    const auto atMs = [&track](int i) { return Traffic::trailTimeMs(track, track.trail[i]); };
    TEST_ASSERT_EQUAL_UINT32(fixTime(148), atMs(Traffic::kTrailLength - 1)); // previous fix
    for (int i = 1; i < Traffic::kTrailLength - 1; ++i) {
        TEST_ASSERT_TRUE(atMs(i) - atMs(i - 1) >= Traffic::kTrailSpacingMs);
    }
    // Reaches back far enough for the longest trail drawn (648 s)
    TEST_ASSERT_TRUE(atMs(Traffic::kTrailLength - 1) - atMs(0) >= 648000);
}

// After 70 minutes the newest point is too far from the trail origin (54 min, 777 km) for its
// 16-bit steps: the origin moves, and the points keep their exact positions and times.
void test_traffic_trail_survives_a_moved_origin() {
    const Traffic traffic = flownFixes(600);
    const Traffic::Track& track = traffic.tracks().front();
    TEST_ASSERT_EQUAL(Traffic::kTrailLength, track.trailCount);
    for (int i = 0; i < track.trailCount; ++i) {
        const uint32_t atMs = Traffic::trailTimeMs(track, track.trail[i]);
        TEST_ASSERT_EQUAL_UINT32(0, (atMs - fixTime(0)) % kFixEveryMs); // the time of a fix
        const int fix = static_cast<int>((atMs - fixTime(0)) / kFixEveryMs);
        const geo::LatLon expected = east(kKmPerSecond * 7 * fix);
        const geo::LatLon stored = Traffic::trailPosition(track, track.trail[i]);
        TEST_ASSERT_DOUBLE_WITHIN(Traffic::kTrailStepDeg, expected.lat, stored.lat);
        TEST_ASSERT_DOUBLE_WITHIN(Traffic::kTrailStepDeg, expected.lon, stored.lon);
    }
    TEST_ASSERT_EQUAL_UINT32(fixTime(598),
                             Traffic::trailTimeMs(track, track.trail[Traffic::kTrailLength - 1]));
}

void test_traffic_path_ends_exactly_at_the_window() {
    const Traffic traffic = flownFixes(8);
    const Traffic::Track& track = traffic.tracks().front();
    Traffic::PathPoint path[Traffic::kMaxPathPoints];
    const uint32_t now = fixTime(7) + 3000;
    const double lastFixKm = kKmPerSecond * 7 * 7;

    // 5 s: from the aircraft back past the latest fix (3 s ago) to where it was 5 s ago
    TEST_ASSERT_EQUAL(3, traffic.path(track, now, 5000, path));
    TEST_ASSERT_FLOAT_WITHIN(0.01F, lastFixKm + 3 * kKmPerSecond,
                             geo::toLocalKm(kHome, path[0].position).x);
    TEST_ASSERT_FLOAT_WITHIN(0.01F, lastFixKm, geo::toLocalKm(kHome, path[1].position).x);
    TEST_ASSERT_FLOAT_WITHIN(0.001F, 0.6F, path[1].age);
    TEST_ASSERT_FLOAT_WITHIN(0.01F, lastFixKm - 2 * kKmPerSecond,
                             geo::toLocalKm(kHome, path[2].position).x);
    TEST_ASSERT_EQUAL_FLOAT(1.0F, path[2].age);

    // 20 s: over stored points; the path is straight, so the end is 20 s of flight back
    const int count = traffic.path(track, now, 20000, path);
    TEST_ASSERT_FLOAT_WITHIN(0.01F, lastFixKm - 17 * kKmPerSecond,
                             geo::toLocalKm(kHome, path[count - 1].position).x);
    TEST_ASSERT_EQUAL_FLOAT(1.0F, path[count - 1].age);
}

void test_traffic_path_is_shorter_while_the_history_is() {
    const Traffic traffic = flownFixes(1);
    Traffic::PathPoint path[Traffic::kMaxPathPoints];
    TEST_ASSERT_EQUAL(2, traffic.path(traffic.tracks().front(), fixTime(0) + 2000, 60000, path));
    TEST_ASSERT_FLOAT_WITHIN(0.001F, 2.0F / 60, path[1].age); // the only fix, 2 s ago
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
    TEST_ASSERT_EQUAL_FLOAT(10, ViewController::nextPresetKm(5, 150));
    TEST_ASSERT_EQUAL_FLOAT(25, ViewController::nextPresetKm(12, 150)); // between presets: next up
    TEST_ASSERT_EQUAL_FLOAT(150, ViewController::nextPresetKm(100, 150)); // then the maximum
    TEST_ASSERT_EQUAL_FLOAT(5, ViewController::nextPresetKm(150, 150));   // after it: first
}

void test_view_range_presets_stop_at_the_maximum() {
    TEST_ASSERT_EQUAL_FLOAT(200, ViewController::nextPresetKm(100, 300));
    TEST_ASSERT_EQUAL_FLOAT(300, ViewController::nextPresetKm(200, 300));
    TEST_ASSERT_EQUAL_FLOAT(40, ViewController::nextPresetKm(25, 40));   // presets above: skipped
    TEST_ASSERT_EQUAL_FLOAT(100, ViewController::nextPresetKm(50, 100)); // a preset as maximum
    TEST_ASSERT_EQUAL_FLOAT(5, ViewController::nextPresetKm(100, 100));
    TEST_ASSERT_EQUAL_FLOAT(5, ViewController::nextPresetKm(120, 100)); // above the maximum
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
    RUN_TEST(test_geo_distance);
    RUN_TEST(test_geo_route_is_checked_against_the_position);
    RUN_TEST(test_traffic_predicts_along_the_track);
    RUN_TEST(test_traffic_accounts_for_the_position_age);
    RUN_TEST(test_traffic_ignores_stale_positions);
    RUN_TEST(test_traffic_does_not_move_aircraft_on_the_ground);
    RUN_TEST(test_traffic_blends_a_correction_smoothly);
    RUN_TEST(test_traffic_drops_aircraft_missing_from_snapshots);
    RUN_TEST(test_traffic_tracks_at_most_kMaxTracks_aircraft);
    RUN_TEST(test_traffic_trail_points_are_spread_over_time);
    RUN_TEST(test_traffic_trail_survives_a_moved_origin);
    RUN_TEST(test_traffic_path_ends_exactly_at_the_window);
    RUN_TEST(test_traffic_path_is_shorter_while_the_history_is);
    RUN_TEST(test_view_range_presets_cycle);
    RUN_TEST(test_view_range_presets_stop_at_the_maximum);
    RUN_TEST(test_view_tap_in_radar_mode_asks_for_the_next_range);
    RUN_TEST(test_view_focus_selects_by_distance_within_range);
    RUN_TEST(test_view_focus_needs_an_aircraft_in_range);
    RUN_TEST(test_view_follow_and_back);
    RUN_TEST(test_view_lost_selection_falls_back_to_the_nearest);
    RUN_TEST(test_view_range_eases_in_log_scale);
    RUN_TEST(test_view_centre_follows_the_aircraft);
    return UNITY_END();
}
