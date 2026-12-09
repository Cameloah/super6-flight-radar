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

  private:
    static void taskMain(void* self);
    void run();
    bool fetch(double lat, double lon, float radiusKm, TrafficSnapshot& out, String& error);
    void setStatus(const String& text);

    SemaphoreHandle_t mutex_ = nullptr;
    double lat_ = 0;
    double lon_ = 0;
    float radiusKm_ = 0;
    TrafficSnapshot pending_;
    bool hasPending_ = false;
    String status_ = "starting";
};
