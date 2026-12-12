#pragma once

#include <Arduino.h>

#include <mutex>

#include "Aircraft.h"

// Polls adsb.fi open data in a background task, so the slow HTTPS request never stalls the
// display. The main loop sets the query and picks up finished snapshots. Also looks up flight
// routes (adsbdb.com) for the selected aircraft, between the polls.
class AdsbClient {
  public:
    // Departure and destination airport codes and the destination city of a flight.
    struct Route {
        char from[5] = {};
        char to[5] = {};
        char toCity[24] = {};
    };

    void begin();

    // Area to query. A position of (0, 0) means "not set": no requests are made.
    void setQuery(geo::LatLon centre, float radiusKm);

    // Moves the newest snapshot into `out`. Returns false if there is none since the last call.
    bool takeSnapshot(TrafficSnapshot& out);

    String status() const;

    // Route of a flight by callsign. An unknown callsign is looked up in the background; until
    // that is done, and when no route is known, false is returned.
    bool route(const char* callsign, Route& out);

  private:
    enum class RouteState : uint8_t { Empty, Pending, Found, None };
    struct RouteEntry {
        char callsign[9] = {};
        RouteState state = RouteState::Empty;
        Route route;
    };
    static constexpr int kRouteCacheSize = 8;

    static void taskMain(void* self);
    void run();
    bool fetch(geo::LatLon centre, float radiusKm, TrafficSnapshot& out, String& error);
    void setStatus(const String& text);
    void wait(uint32_t ms); // sleeps, but answers route lookups meanwhile
    void lookUpPendingRoute();
    static bool fetchRoute(const char* callsign, Route& out);

    mutable std::mutex mutex_; // guards everything below
    geo::LatLon centre_;
    float radiusKm_ = 0;
    TrafficSnapshot pending_;
    bool hasPending_ = false;
    String status_ = "starting";
    RouteEntry routes_[kRouteCacheSize];
    int nextRouteSlot_ = 0;
};
