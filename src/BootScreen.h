#pragma once

#define LGFX_USE_V1
#include <LovyanGFX.hpp>

// Start screen: project name, firmware version, and the WiFi state below. Drawn straight onto
// the panel; it changes only twice, so there is nothing to flicker.
void drawBootScreen(lgfx::LGFX_Device& lcd, const char* version, const char* status,
                    const char* detail, uint16_t statusColor);
