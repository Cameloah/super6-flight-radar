#pragma once

#include <Arduino.h>
#include <freertos/FreeRTOS.h>
#include <freertos/semphr.h>

#include "Aircraft.h"

// Polls adsb.fi open data in a background task, so the slow HTTPS request never stalls the
// display. The main loop sets the query and picks up finished snapshots.
class AdsbClient {
  public:
    void begin();

    // Area to query. A latitude and longitude of both 0 means "not set": no requests are made.
    void setQuery(double lat, double lon, float radiusKm);

    // Moves the newest snapshot into `out`. Returns false if there is none since the last call.
    bool takeSnapshot(TrafficSnapshot& out);

    String status() const;

    // Route of a flight by callsign, from adsbdb.com: departure and destination airport codes
    // and the destination city. An unknown callsign is looked up in the background; until that
    // is done, and when no route is known, false is returned.
    struct Route {
        char from[5] = {};
        char to[5] = {};
        char toCity[24] = {};
    };
    bool route(const char* callsign, Route& out);

  private:
    static void taskMain(void* self);
    void run();
    bool fetch(double lat, double lon, float radiusKm, TrafficSnapshot& out, String& error);
    void setStatus(const String& text);
    void wait(uint32_t ms); // sleeps, but answers route lookups meanwhile
    bool fetchRoute(const char* callsign, Route& out);

    enum class RouteState : uint8_t { Empty, Pending, Found, None };
    struct RouteEntry {
        char callsign[9] = {};
        RouteState state = RouteState::Empty;
        Route route;
    };
    static constexpr int kRouteCacheSize = 8;
    RouteEntry routes_[kRouteCacheSize];
    int nextRouteSlot_ = 0;

    SemaphoreHandle_t mutex_ = nullptr;
    double lat_ = 0;
    double lon_ = 0;
    float radiusKm_ = 0;
    TrafficSnapshot pending_;
    bool hasPending_ = false;
    String status_ = "starting";
};
