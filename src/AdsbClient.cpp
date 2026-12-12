#include "AdsbClient.h"

#include <ArduinoJson.h>
#include <HTTPClient.h>
#include <WiFi.h>
#include <WiFiClientSecure.h>

#include <algorithm>

namespace {

constexpr uint32_t kPollIntervalMs = 5000;  // adsb.fi allows 1 request per second
constexpr uint32_t kErrorBackoffMs = 15000;
constexpr size_t kMaxAircraft = 80;
constexpr float kMaxRadiusNm = 250.0F;     // adsb.fi limit

class Lock {
  public:
    explicit Lock(SemaphoreHandle_t mutex) : mutex_(mutex) { xSemaphoreTake(mutex_, portMAX_DELAY); }
    ~Lock() { xSemaphoreGive(mutex_); }

  private:
    SemaphoreHandle_t mutex_;
};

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

uint32_t parseHex(const char* hex) {
    if (hex == nullptr) {
        return 0;
    }
    const bool nonIcao = hex[0] == '~';
    const uint32_t value = strtoul(nonIcao ? hex + 1 : hex, nullptr, 16) & 0xFFFFFF;
    return nonIcao ? (value | 0x80000000UL) : value;
}

// Skips whitespace and commas and returns the next character without consuming it.
// Returns -1 at the end of the data or after a timeout.
int skipSeparators(WiFiClient& stream, uint32_t timeoutMs = 5000) {
    const uint32_t started = millis();
    while (millis() - started < timeoutMs) {
        const int c = stream.peek();
        if (c == -1) {
            if (!stream.connected() && stream.available() <= 0) {
                return -1;
            }
            delay(1);
        } else if (c == ',' || c == ' ' || c == '\n' || c == '\r' || c == '\t') {
            stream.read();
        } else {
            return c;
        }
    }
    return -1;
}

} // namespace

void AdsbClient::begin() {
    mutex_ = xSemaphoreCreateMutex();
    // Core 0, next to the WiFi stack; the main loop and rendering stay on core 1.
    xTaskCreatePinnedToCore(taskMain, "adsb", 8192, this, 1, nullptr, 0);
}

void AdsbClient::setQuery(double lat, double lon, float radiusKm) {
    Lock lock(mutex_);
    lat_ = lat;
    lon_ = lon;
    radiusKm_ = radiusKm;
}

bool AdsbClient::takeSnapshot(TrafficSnapshot& out) {
    Lock lock(mutex_);
    if (!hasPending_) {
        return false;
    }
    out = std::move(pending_);
    pending_ = TrafficSnapshot();
    hasPending_ = false;
    return true;
}

String AdsbClient::status() const {
    Lock lock(mutex_);
    return status_;
}

void AdsbClient::setStatus(const String& text) {
    Lock lock(mutex_);
    status_ = text;
}

bool AdsbClient::route(const char* callsign, Route& out) {
    if (callsign[0] == '\0') {
        return false;
    }
    Lock lock(mutex_);
    for (const RouteEntry& entry : routes_) {
        if (entry.state != RouteState::Empty && strcmp(entry.callsign, callsign) == 0) {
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
        char callsign[9] = {};
        {
            Lock lock(mutex_);
            for (const RouteEntry& entry : routes_) {
                if (entry.state == RouteState::Pending) {
                    strlcpy(callsign, entry.callsign, sizeof(callsign));
                    break;
                }
            }
        }
        if (callsign[0] == '\0' || !WiFi.isConnected()) {
            vTaskDelay(pdMS_TO_TICKS(100));
            continue;
        }
        Route route;
        const bool found = fetchRoute(callsign, route);
        Lock lock(mutex_);
        for (RouteEntry& entry : routes_) {
            if (entry.state == RouteState::Pending && strcmp(entry.callsign, callsign) == 0) {
                entry.route = route;
                entry.state = found ? RouteState::Found : RouteState::None;
            }
        }
    }
}

// adsbdb.com answers {"response":{"flightroute":{"origin":{...},"destination":{...}}}}, or 404
// with {"response":"unknown callsign"}.
bool AdsbClient::fetchRoute(const char* callsign, Route& out) {
    WiFiClientSecure client;
    client.setInsecure(); // public, read-only data; see fetch()
    HTTPClient http;
    http.useHTTP10(true);
    http.setTimeout(8000);
    http.setUserAgent("Super6-FlightRadar");
    if (!http.begin(client, String("https://api.adsbdb.com/v0/callsign/") + callsign)) {
        return false;
    }
    const int code = http.GET();
    if (code != 200) {
        http.end();
        return false;
    }
    JsonDocument filter;
    JsonObject route = filter["response"]["flightroute"].to<JsonObject>();
    for (const char* end : {"origin", "destination"}) {
        route[end]["iata_code"] = true;
        route[end]["icao_code"] = true;
        route[end]["municipality"] = true;
    }
    JsonDocument doc;
    const DeserializationError err =
        deserializeJson(doc, http.getStream(), DeserializationOption::Filter(filter));
    http.end();
    JsonObject origin = doc["response"]["flightroute"]["origin"];
    JsonObject destination = doc["response"]["flightroute"]["destination"];
    if (err || origin.isNull() || destination.isNull()) {
        return false;
    }
    // IATA codes (FRA) are the familiar ones; some airports only have an ICAO code
    strlcpy(out.from, origin["iata_code"] | origin["icao_code"] | "", sizeof(out.from));
    strlcpy(out.to, destination["iata_code"] | destination["icao_code"] | "", sizeof(out.to));
    strlcpy(out.toCity, destination["municipality"] | "", sizeof(out.toCity));
    return out.from[0] != '\0' || out.to[0] != '\0';
}

void AdsbClient::taskMain(void* self) {
    static_cast<AdsbClient*>(self)->run();
}

void AdsbClient::run() {
    for (;;) {
        double lat;
        double lon;
        float radiusKm;
        {
            Lock lock(mutex_);
            lat = lat_;
            lon = lon_;
            radiusKm = radiusKm_;
        }
        if (!WiFi.isConnected()) {
            setStatus("waiting for WiFi");
            vTaskDelay(pdMS_TO_TICKS(1000));
            continue;
        }
        if (lat == 0 && lon == 0) {
            setStatus("location not set");
            vTaskDelay(pdMS_TO_TICKS(1000));
            continue;
        }

        const uint32_t started = millis();
        TrafficSnapshot snapshot;
        String error;
        if (fetch(lat, lon, radiusKm, snapshot, error)) {
            const size_t count = snapshot.aircraft.size();
            {
                Lock lock(mutex_);
                pending_ = std::move(snapshot);
                hasPending_ = true;
                status_ = String(count) + " aircraft, " + String(millis() - started) + " ms";
            }
            const uint32_t elapsed = millis() - started;
            wait(elapsed < kPollIntervalMs ? kPollIntervalMs - elapsed : 0);
        } else {
            setStatus("error: " + error);
            wait(kErrorBackoffMs);
        }
    }
}

bool AdsbClient::fetch(double lat, double lon, float radiusKm, TrafficSnapshot& out,
                       String& error) {
    const float radiusNm = constrain(radiusKm / 1.852F, 1.0F, kMaxRadiusNm);
    const String url = "https://opendata.adsb.fi/api/v3/lat/" + String(lat, 4) + "/lon/" +
                       String(lon, 4) + "/dist/" + String(static_cast<int>(lroundf(radiusNm)));

    // The data is public and read-only; like the library's GitHub updater, the server
    // certificate is not checked.
    WiFiClientSecure client;
    client.setInsecure();
    HTTPClient http;
    http.useHTTP10(true); // no chunked encoding, so the body can be parsed straight from the stream
    http.setTimeout(8000);
    http.setUserAgent("Super6-FlightRadar");
    if (!http.begin(client, url)) {
        error = "connect";
        return false;
    }
    const int code = http.GET();
    if (code != 200) {
        error = "HTTP " + String(code);
        Serial.printf("adsb.fi %s -> %d: %.200s\n", url.c_str(), code, http.getString().c_str());
        http.end();
        return false;
    }

    // The response is {"ac":[{...},{...}],...}. Each aircraft object is parsed on its own,
    // straight from the stream and keeping only the fields used, so memory use does not grow
    // with the number of aircraft.
    WiFiClient& stream = http.getStream();
    if (!stream.find("\"ac\":[")) {
        http.end();
        error = "no aircraft list";
        return false;
    }
    JsonDocument filter;
    for (const char* key : {"hex", "flight", "t", "lat", "lon", "alt_baro", "gs", "track",
                            "seen_pos", "dst", "dbFlags", "category", "desc", "baro_rate",
                            "geom_rate"}) {
        filter[key] = true;
    }

    out.aircraft.clear();
    out.aircraft.reserve(kMaxAircraft);
    std::vector<float> distances; // of out.aircraft, to keep the nearest when there are too many
    distances.reserve(kMaxAircraft);
    JsonDocument ac;
    for (;;) {
        const int next = skipSeparators(stream);
        if (next == ']' || next == -1) {
            break; // end of list (or of data)
        }
        const DeserializationError parseError =
            deserializeJson(ac, stream, DeserializationOption::Filter(filter));
        if (parseError) {
            http.end();
            error = String("JSON ") + parseError.c_str();
            return false;
        }

        if (!ac["lat"].is<double>() || !ac["lon"].is<double>()) {
            continue; // no position
        }
        AircraftFix fix;
        fix.icao = parseHex(ac["hex"]);
        copyTrimmed(fix.callsign, sizeof(fix.callsign), ac["flight"]);
        copyTrimmed(fix.type, sizeof(fix.type), ac["t"]);
        copyTrimmed(fix.desc, sizeof(fix.desc), ac["desc"]);
        fix.lat = ac["lat"];
        fix.lon = ac["lon"];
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
            if (!fix.hasRate && ac[rateKey].is<int>()) {
                fix.rateFpm = constrain(ac[rateKey].as<int>(), -32000, 32000);
                fix.hasRate = true;
            }
        }
        fix.military = (ac["dbFlags"] | 0) & 1;
        fix.rotorcraft = strcmp(ac["category"] | "", "A7") == 0;
        const float distance = ac["dst"] | 0.0F;

        if (out.aircraft.size() < kMaxAircraft) {
            out.aircraft.push_back(fix);
            distances.push_back(distance);
        } else {
            const auto farthest = std::max_element(distances.begin(), distances.end());
            if (distance < *farthest) {
                const size_t index = farthest - distances.begin();
                out.aircraft[index] = fix;
                *farthest = distance;
            }
        }
    }
    http.end();
    out.receivedAtMs = millis();
    return true;
}
