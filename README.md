# Super6 – Desktop Flight Radar

A small desktop radar that shows live air traffic around a set location on a 1.28" round display.
Aircraft data comes over WiFi from crowdsourced ADS-B networks (no radio receiver on board).

## Hardware

| Part | Details |
| --- | --- |
| MCU | ESP32-S3 Super Mini (ESP32-S3FN8: 8 MB flash, **no PSRAM**) |
| Display | Waveshare 1.28" LCD Module, GC9A01, 240×240, SPI, no touch |
| Input | One push button to GND |
| Housing | 3D printed, sources in [`enclosure/`](enclosure) |

### Wiring

| LCD pin | ESP32-S3 GPIO | Note |
| --- | --- | --- |
| VCC | 3V3 | |
| GND | GND | |
| DIN | 11 | FSPI MOSI |
| CLK | 12 | FSPI SCLK |
| CS | 10 | |
| DC | 9 | |
| RST | 8 | |
| BL | 7 | PWM brightness |
| **Button** | 4 | other side to GND, internal pull-up |

Pins are defined in [`include/Pins.h`](include/Pins.h).

## Building

```sh
pio run -t upload -t monitor     # USB
pio run -e ota -t upload         # over WiFi
```

On first start the device opens a WiFi access point (`Super6 …`). Connect and enter your WiFi.
Location, range and brightness are set on the device's home page. "Locate me" fills in an
approximate location from the public IP address (ip-api.com); fine-tune it by hand if needed.

## Design

Built on [ProjectUtils-esp32](https://github.com/Cameloah/ProjectUtils-esp32) (WiFi portal, settings,
web console, OTA and GitHub-release updates) and [LovyanGFX](https://github.com/lovyan03/LovyanGFX).

**Data**
- Primary source [adsb.fi](https://github.com/adsbfi/opendata) open data (no key), radius query
  around the location, polled every ~5 s. Fallback: airplanes.live.
- Positions are dead-reckoned between polls (track + ground speed) so aircraft move smoothly.
- Route lookup by callsign (e.g. adsbdb.com) for the detail view, cached.

**Rendering**
- Full-screen 16-bit sprite (115 KB) in internal RAM, pushed per frame over DMA at ~30 fps. No
  partial redraws, no flicker.
- Range rings, compass letters, optional sweep.
- Aircraft: heading symbol, speed vector, label (callsign / altitude) pointing towards the centre,
  colour by altitude, short fading trail.
- Aircraft beyond the outer ring: dot on the bezel at the correct bearing.
- Optional runway overlay for nearby airports.

**Button**
- Tap: next range. Double tap: cycle the detail view through the nearest aircraft.
  Long press: menu or WiFi reset (to be decided).

**Other**
- Night dimming by time of day (NTP).
- Web home page with live aircraft list and all settings.

Reference projects: [MatixYo/ESP32-Plane-Radar](https://github.com/MatixYo/ESP32-Plane-Radar) (MIT),
[arvis91/deskradar](https://github.com/arvis91/deskradar).

## Status

- [x] Display bring-up, frame buffer, button, settings page
- [ ] adsb.fi client and aircraft model
- [ ] Radar rendering with aircraft, interpolation
- [ ] Detail view and route lookup
- [ ] Enclosure
