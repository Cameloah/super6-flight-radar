#pragma once

#include <Arduino.h>

#include "Geo.h"

// Approximate location from the public IP address, via ip-api.com. City level at best: the
// database places the address block of the internet provider, which can be far off. Browser
// geolocation is not an option: browsers only allow it on HTTPS pages.
struct IpLocation {
    bool found = false;
    geo::LatLon position;
    String place; // city name if found, otherwise what went wrong
};

// Blocks for the HTTP request (up to a few seconds).
IpLocation locateByIp();
