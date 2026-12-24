# Super6 – Desktop Flight Radar

A small desktop radar that shows live air traffic around a set location on a 1.28" round display.
Aircraft data comes over WiFi from crowdsourced ADS-B networks (no radio receiver on board).

## Hardware

| Part | Details |
| --- | --- |
| MCU | ESP32-S3 Super Mini (ESP32-S3FN8: 8 MB flash, **no PSRAM**) |
| Display | Waveshare 1.28" LCD Module, GC9A01, 240×240, SPI, no touch |
| Input | The board's BOOT button (GPIO 0) |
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

The button is the board's own BOOT button (GPIO 0), so it needs no wiring. Holding it while
powering on or resetting starts the USB bootloader instead of the firmware.

Pins are defined in [`include/Pins.h`](include/Pins.h).

## Building

```sh
pio run -t upload -t monitor     # USB
pio run -e ota -t upload         # over WiFi
```

On first start the device opens a WiFi access point (`Super6 …`). Connect and enter your WiFi.
Location, range and brightness are set on the device's home page. "Locate me" fills in an
approximate location from the public IP address (ip-api.com); fine-tune it by hand if needed.

## Development

```sh
pio test -e native                  # unit tests on the host (gestures, geometry, traffic)
python3 scripts/run_clang_tidy.py   # static analysis with the rules in .clang-tidy
pre-commit install                  # once: formats and lints every commit
```

The code style is set by `.clang-format` and checked by clang-tidy. GitHub Actions runs the
formatting check, the unit tests, the firmware build and clang-tidy on every push and pull request.

**Version:** taken from the git tag at build time (`tools/firmware_version.py`). A build from a
tagged commit is `v1.2.3`; later commits show as `v1.2.3-4-gabc1234`, uncommitted changes add
`-dirty`. To release: commit, tag `vX.Y.Z`, then build and attach `firmware.bin` to the GitHub
release.

**HTTPS:** server certificates are checked against Mozilla's root certificates, built into the
firmware from `data/cert/x509_crt_bundle.bin`. Refresh it now and then with
`uv run --with cryptography tools/gen_cert_bundle.py`; extra roots the device needs are in
`tools/certs/`.

**Library versions** are pinned exactly in `platformio.ini`; update them on purpose, then test.

## Design

Built on [ProjectUtils-esp32](https://github.com/Cameloah/ProjectUtils-esp32) (WiFi portal, settings,
web console, OTA and GitHub-release updates) and [LovyanGFX](https://github.com/lovyan03/LovyanGFX).

**Data**
- Primary source [adsb.fi](https://github.com/adsbfi/opendata) open data (no key), radius query
  around the location, polled every ~5 s. Fallback: airplanes.live.
- Positions are dead-reckoned between polls (track + ground speed) so aircraft move smoothly.
- Route lookup by callsign (e.g. adsbdb.com) for the detail view, cached.

**Rendering**
- The frame is drawn into a half-screen 16-bit sprite (57 KB) in two bands and pushed band by
  band at ~30 fps: no partial redraws on the panel, no flicker. A full 115 KB frame buffer left too
  little RAM for the HTTPS requests (about 50 KB each) without PSRAM.
- Range rings, compass letters, optional sweep.
- Aircraft: heading symbol, speed vector, label (callsign / altitude) pointing towards the centre,
  colour by altitude, fading trail. The trail covers a time that grows with the range, so it looks
  the same at every zoom: an airliner at cruise (450 kt) draws one as long as the radius.
- Aircraft on the ground have no label, so airports stay readable.
- Aircraft beyond the outer ring: dot on the bezel at the correct bearing.
- Runways of large and medium airports (switch on the home page), airport codes when zoomed in.
  Data from [OurAirports](https://ourairports.com/data/) (public domain), built into the firmware
  as `src/RunwayData.h`; regenerate with `python3 tools/gen_runways.py`.

**Button**
Three gestures: **tap**, **long press** (0.6 s, reacts while held) and **back** (a tap
immediately followed by a long press).

A tap steps through the ranges 5, 10, 25, 50, 100 and 200 km, as far as they are below the
"Max range" set on the home page, then the max range itself, then back to 5 km. The range
slider on the home page goes up to the same max range (at most 300 km).

| Mode | Tap | Long press | Back |
| --- | --- | --- | --- |
| Radar | next range preset | focus on the nearest aircraft | – |
| Focus: one aircraft highlighted, others dimmed without labels; info panel with callsign, type, altitude with climb/descent arrow, speed and route ([adsbdb.com](https://www.adsbdb.com)) | next aircraft by distance | follow it | radar |
| Follow: the radar centre moves with the aircraft, home marked with a house | next range preset | – | focus |

**Other**
- Night dimming by time of day (NTP).
- Web home page with live aircraft list, frame rate and all settings; altitude and speed in
  aviation units (ft, kt) or metric (m, km/h).
- Chip temperature on the device info page (`/info`).

Reference projects: [MatixYo/ESP32-Plane-Radar](https://github.com/MatixYo/ESP32-Plane-Radar) (MIT),
[arvis91/deskradar](https://github.com/arvis91/deskradar).

## Status

- [x] Display bring-up, frame buffer, button, settings page
- [x] adsb.fi client (background task, streamed parsing, nearest 80 aircraft)
- [x] Radar rendering with aircraft, interpolation, trails, altitude colours, rim dots
- [x] Focus and follow modes with detail panel and route lookup
- [ ] Enclosure
