#include "AdsbClient.h"

#include <ArduinoJson.h>
#include <HTTPClient.h>
#include <WiFi.h>
#include <WiFiClientSecure.h>

#include <ProjectUtils.h>

#include <algorithm>

using Lock = std::lock_guard<std::mutex>;

namespace {

constexpr uint32_t kPollIntervalMs = 5000; // adsb.fi allows 1 request per second
constexpr uint32_t kErrorBackoffMs = 15000;
constexpr uint32_t kIdleCheckMs = 1000;   // while there is no WiFi or no location
constexpr uint32_t kRouteRetryMs = 60000; // after a failed route lookup
constexpr uint16_t kHttpTimeoutMs = 8000;
constexpr size_t kMaxAircraft = 80;
constexpr float kMaxRadiusNm = 250.0F; // adsb.fi limit
constexpr const char* kUserAgent = "Super6-FlightRadar";

void copyTrimmed(char* dest, size_t size, const char* src) {
    if (src == nullptr) {
        dest[0] = '\0';
        return;
    }
    strlcpy(dest, src, size);
    for (size_t i = strlen(dest); i > 0 && dest[i - 1] == ' '; --i) {
        dest[i - 1] = '\0';
    }
}

// "3c6444" -> 0x3c6444; non-ICAO addresses ("~...") get bit 31 set.
uint32_t parseHex(const char* hex) {
    if (hex == nullptr) {
        return 0;
    }
    const bool nonIcao = hex[0] == '~';
    const uint32_t value = strtoul(nonIcao ? hex + 1 : hex, nullptr, 16) & 0xFFFFFFU;
    return nonIcao ? (value | 0x80000000UL) : value;
}

// HTTPS GET for public, read-only data. Like the library's GitHub updater, the server certificate
// is not checked. The response is read as HTTP/1.0 (no chunked encoding), so it can be parsed
// straight from the stream.
int get(HTTPClient& http, WiFiClientSecure& client, const String& url) {
    client.setInsecure();
    http.useHTTP10(true);
    http.setTimeout(kHttpTimeoutMs);
    http.setUserAgent(kUserAgent);
    if (!http.begin(client, url)) {
        return HTTPC_ERROR_CONNECTION_REFUSED;
    }
    return http.GET();
}

// Skips whitespace and commas and returns the next character without consuming it.
// Returns -1 at the end of the data or after a timeout.
int skipSeparators(WiFiClient& stream, uint32_t timeoutMs = 5000) {
    const uint32_t started = millis();
    while (millis() - started < timeoutMs) {
        const int c = stream.peek();
        if (c == -1) {
            if (stream.connected() == 0 && stream.available() <= 0) {
                return -1;
            }
            delay(1);
        } else if (c == ',' || isspace(c) != 0) {
            stream.read();
        } else {
            return c;
        }
    }
    return -1;
}

// Fields kept from each aircraft object of the adsb.fi response.
JsonDocument aircraftFilter() {
    JsonDocument filter;
    for (const char* key : {"hex", "flight", "t", "desc", "lat", "lon", "alt_baro", "gs", "track",
                            "seen_pos", "dst", "dbFlags", "category", "baro_rate", "geom_rate"}) {
        filter[key] = true;
    }
    return filter;
}

// One aircraft object of the response. False if it has no position.
bool parseAircraft(const JsonDocument& ac, AircraftFix& fix) {
    if (!ac["lat"].is<double>() || !ac["lon"].is<double>()) {
        return false;
    }
    fix.icao = parseHex(ac["hex"]);
    copyTrimmed(fix.callsign, sizeof(fix.callsign), ac["flight"]);
    copyTrimmed(fix.type, sizeof(fix.type), ac["t"]);
    copyTrimmed(fix.desc, sizeof(fix.desc), ac["desc"]);
    fix.position = {ac["lat"].as<double>(), ac["lon"].as<double>()};
    if (ac["alt_baro"].is<const char*>()) {
        fix.onGround = true; // "ground"
    } else if (ac["alt_baro"].is<int32_t>()) {
        fix.altFt = ac["alt_baro"];
        fix.hasAlt = true;
    }
    if (ac["gs"].is<float>() && ac["track"].is<float>()) {
        fix.gsKt = ac["gs"];
        fix.trackDeg = ac["track"];
        fix.hasVelocity = true;
    }
    fix.seenPosS = ac["seen_pos"] | 0.0F;
    for (const char* rateKey : {"baro_rate", "geom_rate"}) {
        if (ac[rateKey].is<int>()) {
            fix.rateFpm = static_cast<int16_t>(std::clamp(ac[rateKey].as<int>(), -32000, 32000));
            fix.hasRate = true;
            break;
        }
    }
    fix.military = ((ac["dbFlags"] | 0U) & 1U) != 0;
    fix.rotorcraft = strcmp(ac["category"] | "", "A7") == 0;
    return true;
}

// Collects aircraft, keeping only the kMaxAircraft nearest when there are more.
class NearestAircraft {
  public:
    explicit NearestAircraft(std::vector<AircraftFix>& out) : out_(out) {
        out_.clear();
        out_.reserve(kMaxAircraft);
        distances_.reserve(kMaxAircraft);
    }

    void add(const AircraftFix& fix, float distance) {
        if (out_.size() < kMaxAircraft) {
            out_.push_back(fix);
            distances_.push_back(distance);
            return;
        }
        const auto farthest = std::max_element(distances_.begin(), distances_.end());
        if (distance < *farthest) {
            out_[farthest - distances_.begin()] = fix;
            *farthest = distance;
        }
    }

  private:
    std::vector<AircraftFix>& out_;
    std::vector<float> distances_; // of out_
};

} // namespace

void AdsbClient::begin(pu::RamLog& log) {
    log_ = &log;
    // Core 0, next to the WiFi stack; the main loop and rendering stay on core 1.
    xTaskCreatePinnedToCore(taskMain, "adsb", 8192, this, 1, nullptr, 0);
}

void AdsbClient::setQuery(geo::LatLon centre, float radiusKm) {
    const Lock lock(mutex_);
    centre_ = centre;
    radiusKm_ = radiusKm;
}

bool AdsbClient::takeSnapshot(TrafficSnapshot& out) {
    const Lock lock(mutex_);
    if (!hasPending_) {
        return false;
    }
    out = std::move(pending_);
    pending_ = TrafficSnapshot();
    hasPending_ = false;
    return true;
}

void AdsbClient::status(char* out, size_t size) const {
    const Lock lock(mutex_);
    strlcpy(out, status_, size);
}

String AdsbClient::status() const {
    char text[kStatusSize];
    status(text, sizeof(text));
    return text;
}

void AdsbClient::setStatus(const char* text) {
    const Lock lock(mutex_);
    strlcpy(status_, text, sizeof(status_));
}

// Shows the error, and logs it unless it is the same as the last one (the request is repeated
// every few seconds, the log would fill up with it).
void AdsbClient::reportError(const char* error) {
    char text[kStatusSize];
    snprintf(text, sizeof(text), "error: %s", error);
    setStatus(text);
    if (strcmp(error, lastError_) != 0) {
        strlcpy(lastError_, error, sizeof(lastError_));
        log_->warn("adsb.fi: %s", error);
    }
}

bool AdsbClient::route(const char* callsign, Route& out) {
    if (callsign[0] == '\0') {
        return false;
    }
    const Lock lock(mutex_);
    for (RouteEntry& entry : routes_) {
        if (entry.state != RouteState::Empty && strcmp(entry.callsign, callsign) == 0) {
            if (entry.state == RouteState::Failed && millis() - entry.failedAtMs >= kRouteRetryMs) {
                entry.state = RouteState::Pending;
            }
            out = entry.route;
            return entry.state == RouteState::Found;
        }
    }
    // Unknown: queue a lookup in the oldest slot
    RouteEntry& slot = routes_[nextRouteSlot_];
    nextRouteSlot_ = (nextRouteSlot_ + 1) % kRouteCacheSize;
    strlcpy(slot.callsign, callsign, sizeof(slot.callsign));
    slot.state = RouteState::Pending;
    slot.route = Route();
    return false;
}

void AdsbClient::wait(uint32_t ms) {
    const uint32_t started = millis();
    while (millis() - started < ms) {
        lookUpPendingRoute();
        vTaskDelay(pdMS_TO_TICKS(100));
    }
}

void AdsbClient::lookUpPendingRoute() {
    char callsign[sizeof(RouteEntry::callsign)] = {};
    {
        const Lock lock(mutex_);
        const auto pending =
            std::find_if(std::begin(routes_), std::end(routes_), [](const RouteEntry& entry) {
                return entry.state == RouteState::Pending;
            });
        if (pending == std::end(routes_)) {
            return;
        }
        strlcpy(callsign, pending->callsign, sizeof(callsign));
    }
    if (!WiFi.isConnected()) {
        return;
    }
    Route route;
    const RouteState result = fetchRoute(callsign, route); // without the lock: takes a while
    const Lock lock(mutex_);
    for (RouteEntry& entry : routes_) {
        if (entry.state == RouteState::Pending && strcmp(entry.callsign, callsign) == 0) {
            entry.route = route;
            entry.state = result;
            entry.failedAtMs = millis();
        }
    }
}

// adsbdb.com answers {"response":{"flightroute":{"origin":{...},"destination":{...}}}}, or 404
// with {"response":"unknown callsign"}. Returns Found, None (no route known) or Failed (network
// or server error: worth trying again later).
AdsbClient::RouteState AdsbClient::fetchRoute(const char* callsign, Route& out) {
    WiFiClientSecure client;
    HTTPClient http;
    const int code = get(http, client, String("https://api.adsbdb.com/v0/callsign/") + callsign);
    if (code != HTTP_CODE_OK) {
        http.end();
        return code == HTTP_CODE_NOT_FOUND ? RouteState::None : RouteState::Failed;
    }
    JsonDocument filter;
    const JsonObject routeFilter = filter["response"]["flightroute"].to<JsonObject>();
    for (const char* end : {"origin", "destination"}) {
        routeFilter[end]["iata_code"] = true;
        routeFilter[end]["icao_code"] = true;
        routeFilter[end]["municipality"] = true;
    }
    JsonDocument doc;
    const DeserializationError error =
        deserializeJson(doc, http.getStream(), DeserializationOption::Filter(filter));
    http.end();
    const JsonObject origin = doc["response"]["flightroute"]["origin"];
    const JsonObject destination = doc["response"]["flightroute"]["destination"];
    if (error) {
        return RouteState::Failed; // cut off mid-way
    }
    if (origin.isNull() || destination.isNull()) {
        return RouteState::None;
    }
    // IATA codes (FRA) are the familiar ones; some airports only have an ICAO code
    strlcpy(out.from, origin["iata_code"] | origin["icao_code"] | "", sizeof(out.from));
    strlcpy(out.to, destination["iata_code"] | destination["icao_code"] | "", sizeof(out.to));
    strlcpy(out.toCity, destination["municipality"] | "", sizeof(out.toCity));
    return out.from[0] != '\0' || out.to[0] != '\0' ? RouteState::Found : RouteState::None;
}

void AdsbClient::taskMain(void* self) {
    static_cast<AdsbClient*>(self)->run();
}

void AdsbClient::run() {
    for (;;) {
        geo::LatLon centre;
        float radiusKm = 0;
        {
            const Lock lock(mutex_);
            centre = centre_;
            radiusKm = radiusKm_;
        }
        if (!WiFi.isConnected()) {
            setStatus("waiting for WiFi");
            vTaskDelay(pdMS_TO_TICKS(kIdleCheckMs));
            continue;
        }
        if (centre.lat == 0 && centre.lon == 0) {
            setStatus("location not set");
            vTaskDelay(pdMS_TO_TICKS(kIdleCheckMs));
            continue;
        }

        const uint32_t started = millis();
        TrafficSnapshot snapshot;
        char error[kStatusSize] = {};
        if (!fetch(centre, radiusKm, snapshot, error, sizeof(error))) {
            reportError(error);
            wait(kErrorBackoffMs);
            continue;
        }
        if (lastError_[0] != '\0') {
            log_->info("adsb.fi: working again");
            lastError_[0] = '\0';
        }
        const uint32_t elapsed = millis() - started;
        {
            const Lock lock(mutex_);
            snprintf(status_, sizeof(status_), "%u aircraft, %lu ms",
                     static_cast<unsigned>(snapshot.aircraft.size()),
                     static_cast<unsigned long>(elapsed));
            pending_ = std::move(snapshot);
            hasPending_ = true;
        }
        wait(elapsed < kPollIntervalMs ? kPollIntervalMs - elapsed : 0);
    }
}

bool AdsbClient::fetch(geo::LatLon centre, float radiusKm, TrafficSnapshot& out, char* error,
                       size_t errorSize) {
    const float radiusNm = std::clamp(radiusKm / geo::kKnotsToKmh, 1.0F, kMaxRadiusNm);
    const String url = "https://opendata.adsb.fi/api/v3/lat/" + String(centre.lat, 4) + "/lon/" +
                       String(centre.lon, 4) + "/dist/" + String(lroundf(radiusNm));
    WiFiClientSecure client;
    HTTPClient http;
    const int code = get(http, client, url);
    if (code != HTTP_CODE_OK) {
        if (code < 0) {
            strlcpy(error, HTTPClient::errorToString(code).c_str(), errorSize);
        } else {
            snprintf(error, errorSize, "HTTP %d", code);
        }
        http.end();
        return false;
    }

    // The response is {"ac":[{...},{...}],...}. Each aircraft object is parsed on its own,
    // straight from the stream and keeping only the fields used, so memory use does not grow
    // with the number of aircraft.
    WiFiClient& stream = http.getStream();
    if (!stream.find("\"ac\":[")) {
        http.end();
        strlcpy(error, "no aircraft list", errorSize);
        return false;
    }
    const JsonDocument filter = aircraftFilter();
    NearestAircraft nearest(out.aircraft);
    JsonDocument ac;
    for (;;) {
        const int next = skipSeparators(stream);
        if (next == ']' || next == -1) {
            break; // end of the list (or of the data)
        }
        const DeserializationError parseError =
            deserializeJson(ac, stream, DeserializationOption::Filter(filter));
        if (parseError) {
            http.end();
            snprintf(error, errorSize, "JSON %s", parseError.c_str());
            return false;
        }
        AircraftFix fix;
        if (parseAircraft(ac, fix)) {
            nearest.add(fix, ac["dst"] | 0.0F);
        }
    }
    http.end();
    out.receivedAtMs = millis();
    return true;
}
