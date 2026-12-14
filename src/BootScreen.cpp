#include "BootScreen.h"

#include <algorithm>

#include "Palette.h"

void drawBootScreen(lgfx::LGFX_Device& lcd, const char* version, const char* status,
                    const char* detail, uint16_t statusColor) {
    const int centre = lcd.width() / 2;
    lcd.startWrite();
    lcd.fillScreen(palette::kBackground);
    lcd.drawCircle(centre, centre, 114, palette::kRing);
    lcd.setTextDatum(middle_center);

    lcd.setFont(&fonts::FreeSansBold18pt7b);
    lcd.setTextColor(palette::kTitle);
    lcd.drawString("Super6", centre, 78);
    lcd.setFont(&fonts::Font2);
    lcd.setTextColor(palette::kSubtitle);
    lcd.drawString("Desktop Flight Radar", centre, 108);
    lcd.setTextColor(palette::kDetail);
    lcd.drawString(version, centre, 128);

    lcd.drawFastHLine(centre - 40, 146, 80, palette::kRing);
    lcd.setTextColor(statusColor);
    lcd.drawString(status, centre, 164);
    lcd.setFont(&fonts::Font0);
    lcd.setTextColor(palette::kDetail);
    lcd.drawString(detail, centre, 184);
    lcd.endWrite();
}

void drawProgressBar(lgfx::LGFX_Device& lcd, int percent) {
    constexpr int kWidth = 100;
    constexpr int kHeight = 8;
    constexpr int kTop = 180;
    const int left = lcd.width() / 2 - kWidth / 2;
    const int filled = (kWidth - 4) * std::clamp(percent, 0, 100) / 100;
    lcd.startWrite();
    lcd.drawRect(left, kTop, kWidth, kHeight, palette::kRing);
    lcd.fillRect(left + 2, kTop + 2, filled, kHeight - 4, palette::kStatusOk);
    lcd.endWrite();
}
