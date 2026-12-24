#pragma once

#include <Arduino.h>

#include <atomic>
#include <mutex>

#include "Aircraft.h"

namespace pu {
class RamLog;
}

// Polls adsb.fi open data in a background task, so the slow HTTPS request never stalls the
// display. The main loop sets the query and picks up finished snapshots. Also looks up flight
// routes (adsbdb.com) for the selected aircraft, between the polls.
class AdsbClient {
  public:
    // Departure and destination airport codes and the destination city of a flight, and where
    // the airports are (if known), to check the route against the aircraft's position.
    struct Route {
        char from[5] = {};
        char to[5] = {};
        char toCity[24] = {};
        geo::LatLon fromPosition;
        geo::LatLon toPosition;
        bool hasPositions = false;

        // False if the aircraft at `position` is too far off this route to be flying it: route
        // databases go out of date when a flight number is reused for another route. Such a
        // route is still shown, greyed out.
        bool fits(geo::LatLon position) const {
            return !hasPositions || geo::isOnTheWay(fromPosition, toPosition, position);
        }
    };

    static constexpr size_t kStatusSize = 48;

    // Starts the background task. Errors and recoveries go to `log` (the device's web log).
    void begin(pu::RamLog& log);

    // Area to query. A position of (0, 0) means "not set": no requests are made.
    void setQuery(geo::LatLon centre, float radiusKm);

    // Moves the newest snapshot into `out`. Returns false if there is none since the last call.
    bool takeSnapshot(TrafficSnapshot& out);

    // What the data source is doing, e.g. "23 aircraft, 840 ms" or "error: HTTP 503".
    void status(char* out, size_t size) const;
    String status() const;

    // Route of a flight by callsign. An unknown callsign is looked up in the background; until
    // that is done, and when no route is known, false is returned. A lookup that failed (network
    // error) is tried again after a while.
    bool route(const char* callsign, Route& out);

    // How long requests have gone without any answer from the server (not even an HTTP error),
    // while WiFi is connected; 0 while they are answered or none are made.
    uint32_t unansweredForMs(uint32_t nowMs) const;
    // millis() of the last answer from the server; 0 if none yet.
    uint32_t lastAnswerMs() const { return lastAnswerMs_; }

    // Stops and resumes the requests, e.g. for a firmware update, which needs the memory of a
    // second HTTPS connection. Pausing waits for a running request to finish (a few seconds at
    // most); none starts until resumed.
    void pause();
    void resume();

  private:
    enum class RouteState : uint8_t { Empty, Pending, Found, None, Failed };
    struct RouteEntry {
        char callsign[9] = {};
        RouteState state = RouteState::Empty;
        uint32_t failedAtMs = 0; // when state is Failed
        Route route;
    };
    static constexpr int kRouteCacheSize = 8;

    static void taskMain(void* self);
    void run();
    bool fetch(geo::LatLon centre, float radiusKm, TrafficSnapshot& out, char* error,
               size_t errorSize);
    void setStatus(const char* text);
    void reportError(const char* error);
    void wait(uint32_t ms); // sleeps, but answers route lookups meanwhile
    void lookUpPendingRoute();
    static RouteState fetchRoute(const char* callsign, Route& out);

    pu::RamLog* log_ = nullptr;
    char lastError_[kStatusSize] = {}; // used by the task only: logs each new error once
    std::atomic<bool> paused_{false};
    std::mutex requestMutex_; // held by the task during each request; pause() waits for it
    std::atomic<uint32_t> unansweredSinceMs_{0}; // see unansweredForMs(); 0: not unanswered
    std::atomic<uint32_t> lastAnswerMs_{0};

    mutable std::mutex mutex_; // guards everything below
    geo::LatLon centre_;
    float radiusKm_ = 0;
    TrafficSnapshot pending_;
    bool hasPending_ = false;
    char status_[kStatusSize] = "starting";
    RouteEntry routes_[kRouteCacheSize];
    int nextRouteSlot_ = 0;
};
