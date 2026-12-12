#include "IpLocation.h"

#include <ArduinoJson.h>
#include <HTTPClient.h>

IpLocation locateByIp() {
    constexpr uint16_t kTimeoutMs = 5000;
    IpLocation result;
    HTTPClient http;
    http.setTimeout(kTimeoutMs);
    http.setConnectTimeout(kTimeoutMs);
    http.begin("http://ip-api.com/json/?fields=status,message,lat,lon,city");
    const int code = http.GET();
    if (code != HTTP_CODE_OK) {
        http.end();
        result.place = "lookup failed (HTTP " + String(code) + ")";
        return result;
    }
    JsonDocument doc;
    const DeserializationError error = deserializeJson(doc, http.getStream());
    http.end();
    if (error || doc["status"] != "success") {
        result.place = "lookup failed: " + String(doc["message"] | error.c_str());
        return result;
    }
    result.found = true;
    result.position = {doc["lat"].as<double>(), doc["lon"].as<double>()};
    result.place = doc["city"].as<String>();
    return result;
}
